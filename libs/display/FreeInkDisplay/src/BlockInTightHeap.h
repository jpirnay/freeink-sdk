#pragma once

#include <cstddef>
#include <cstdint>

// A block of `size` bytes from a heap that has just refused them, where one that holds them is free all the same.
//
// ESP-IDF's allocator (TLSF) looks for a large request from the next step of its size class on, and passes over a free
// block between the two. On the ESP32-C3 a step is 1/16 of the power of two below (heap regions of 16 to 256 KB): the
// X3's 52,272-byte frame is looked for from 53,248 bytes on, the X4's 48,000 from 49,152. It reports its largest block
// rounded down to such a step, and a request of that size gets one. What the block has beyond it stays free right behind
// and is taken by growing, in place.
//
// Where there is not enough behind it, growing looks for another block, as the first request did, and is refused as
// that was: the small block goes back, and the answer is nullptr. Only if another task has freed a larger block since
// the first request does growing move this one there. That does no harm: nothing has been written to it yet, and the
// caller fills the whole frame.
//
// `Heap` has largestFreeBlock(), allocate(size), grow(block, size) and release(block): the allocator's, or a model of
// it in the host test.
template <typename Heap>
uint8_t* blockInTightHeap(Heap& heap, const size_t size) {
  const size_t largest = heap.largestFreeBlock();
  // No step is more than an eighth. A block smaller by more than one does not hold `size`.
  if (largest >= size || largest < size - size / 8) return nullptr;
  void* const block = heap.allocate(largest);
  if (!block) return nullptr;
  if (void* const grown = heap.grow(block, size)) return static_cast<uint8_t*>(grown);
  heap.release(block);
  return nullptr;
}
