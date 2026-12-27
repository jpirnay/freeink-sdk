// blockInTightHeap against a model of ESP-IDF's allocator: its size classes,
// its rounding, growing in place.
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "BlockInTightHeap.h"

#define CHECK(cond)                                       \
  do {                                                    \
    if (!(cond)) {                                        \
      std::printf("FAIL line %d: %s\n", __LINE__, #cond); \
      std::exit(1);                                       \
    }                                                     \
  } while (0)

// One region as a row of blocks. Steps as tlsf_control_functions.h
// (mapping_search, tlsf_fit_size) and tlsf_realloc.
class ModelHeap {
 public:
  struct Block {
    size_t at, size;
    bool isFree;
  };
  static constexpr size_t kHeader = 4;

  // `sizes`: free blocks, each with a used one behind it.
  ModelHeap(const std::vector<size_t>& sizes, size_t steps) : steps_(steps) {
    for (const size_t size : sizes) {
      add(size, true);
      add(64, false);
    }
  }

  size_t largestFreeBlock() const {
    size_t largest = 0;
    for (const Block& b : blocks_)
      if (b.isFree && b.size > largest) largest = b.size;
    return largest / step(largest) * step(largest);
  }
  void* allocate(size_t size) {
    ++requests;
    const size_t from = (size + step(size) - 1) / step(size) * step(size);
    for (size_t i = 0; i < blocks_.size(); ++i) {
      if (!blocks_[i].isFree || blocks_[i].size < from) continue;
      blocks_[i].isFree = false;
      trim(i, size);
      return pointer(blocks_[i]);
    }
    return nullptr;
  }
  void* grow(void* block, size_t size) {
    const size_t i = find(block);
    if (i + 1 < blocks_.size() && blocks_[i + 1].isFree && blocks_[i].size + blocks_[i + 1].size + kHeader >= size) {
      blocks_[i].size += blocks_[i + 1].size + kHeader;
      blocks_.erase(blocks_.begin() + i + 1);
      trim(i, size);
      return block;
    }
    void* const other = allocate(size);
    if (other) {
      release(block);
      ++moves;
    }
    return other;
  }
  void release(void* block) {
    const size_t i = find(block);
    blocks_[i].isFree = true;
    if (i + 1 < blocks_.size() && blocks_[i + 1].isFree) {
      blocks_[i].size += blocks_[i + 1].size + kHeader;
      blocks_.erase(blocks_.begin() + i + 1);
    }
  }

  std::vector<size_t> freeSizes() const {
    std::vector<size_t> sizes;
    for (const Block& b : blocks_)
      if (b.isFree) sizes.push_back(b.size);
    return sizes;
  }
  size_t sizeOf(void* block) const { return blocks_[find(block)].size; }

  int moves = 0;
  int requests = 0;

 private:
  size_t step(size_t size) const {
    size_t power = 1;
    while (power * 2 <= size) power *= 2;
    return power / steps_ ? power / steps_ : 1;
  }
  void add(size_t size, bool isFree) {
    blocks_.push_back({end_, size, isFree});
    end_ += size + kHeader;
  }
  void trim(size_t i, size_t size) {
    if (blocks_[i].size < size + kHeader + 12) return;
    const Block rest{blocks_[i].at + size + kHeader, blocks_[i].size - size - kHeader, true};
    blocks_[i].size = size;
    blocks_.insert(blocks_.begin() + i + 1, rest);
  }
  // An address as the allocator would give one; never read.
  static void* pointer(const Block& b) { return reinterpret_cast<void*>(b.at + 0x1000); }
  size_t find(const void* block) const {
    for (size_t i = 0; i < blocks_.size(); ++i)
      if (pointer(blocks_[i]) == block) return i;
    CHECK(!"a block the heap does not know");
    return 0;
  }

  std::vector<Block> blocks_;
  size_t steps_;
  size_t end_ = 0;
};

static void takesTheBlockThatHoldsIt(size_t size, size_t block, size_t steps) {
  ModelHeap heap({4096, block, 9000}, steps);
  CHECK(heap.allocate(size) == nullptr);  // what the reader met
  uint8_t* const got = blockInTightHeap(heap, size);
  CHECK(got != nullptr);
  CHECK(heap.sizeOf(got) >= size);
  CHECK(heap.moves == 0);
}

static void refusesWhatHoldsLess(size_t size, size_t block, size_t steps) {
  ModelHeap heap({4096, block, 9000}, steps);
  CHECK(heap.allocate(size) == nullptr);
  const std::vector<size_t> before = heap.freeSizes();
  CHECK(blockInTightHeap(heap, size) == nullptr);
  CHECK(heap.freeSizes() == before);  // nothing kept, nothing split
  CHECK(heap.moves == 0);
}

int main() {
  constexpr size_t kX3 = 52272, kX4 = 48000;
  // 52,484 bytes free in one piece and the frame refused: measured on an X3.
  takesTheBlockThatHoldsIt(kX3, 52484, 16);
  takesTheBlockThatHoldsIt(kX4, 48400, 16);
  for (const size_t steps : {8, 16, 32}) {
    for (const size_t size : {kX3, kX4}) {
      for (size_t block = size - 9000; block < size + 9000; block += 4) {
        ModelHeap ordinary({4096, block, 9000}, steps);
        if (ordinary.allocate(size)) continue;  // the ordinary request is enough
        if (block >= size)
          takesTheBlockThatHoldsIt(size, block, steps);
        else
          refusesWhatHoldsLess(size, block, steps);
      }
    }
  }
  // Two blocks of the same class, and the one that does not hold the frame
  // comes first: refused as before.
  refusesWhatHoldsLess(kX3, 51300, 16);
  ModelHeap two({51300, 52484}, 16);
  const std::vector<size_t> before = two.freeSizes();
  CHECK(blockInTightHeap(two, kX3) == nullptr);
  CHECK(two.freeSizes() == before);
  // A heap with nothing near is not asked.
  ModelHeap small({20000, 30000}, 16);
  CHECK(blockInTightHeap(small, kX3) == nullptr);
  CHECK(small.requests == 0);
  std::puts("PASS: a frame's block in a tight heap");
}
