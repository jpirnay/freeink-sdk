// LookupFlag filtering through GDEF ported from Free-Ink/freeink-sdk (PR #197, d2e6f09, by Georg Kaindl). Reworked
// here for the resolved entries, binary-searched GDEF reads, and HarfBuzz's treatment of reserved flag bits, unknown
// glyph classes and an unreadable GDEF header.
#include "Gpos.h"

#include <string.h>

#include "OpenType.h"

namespace freeink {
namespace font {
namespace gpos {

namespace {

using otl::View;

constexpr uint32_t kTagKern = otl::tag("kern");
constexpr uint32_t kTagLatn = otl::tag("latn");
constexpr uint32_t kTagDflt = otl::tag("DFLT");
constexpr uint32_t kTagDfltLower = otl::tag("dflt");
// The script a shaper takes Latin text's lookups from, by preference.
constexpr uint32_t kPrimaryScripts[] = {kTagLatn, kTagDflt};
// The resolved entries keep their flags in the offsets' top bits.
constexpr uint32_t kEntryFlags = kLookupStart | kFallbackLookup;
// A kern feature lists a handful of lookups; more is malformed or hostile.
constexpr unsigned kMaxKernLookups = 64;
// Reads a walk may make: a hostile table costs bounded time. Resolving is done
// once per font, so it may read more than a single stateless query.
constexpr unsigned kQueryBudget = 4096;
constexpr unsigned kResolveBudget = 65536;

// Every set bit in a ValueFormat contributes one uint16 to its ValueRecord
// (placements, advances, and device-table offsets alike).
unsigned valueRecordSize(unsigned valueFormat) {
  unsigned bits = valueFormat & 0xFFFFu;
  unsigned count = 0;
  while (bits) {
    count += bits & 1u;
    bits >>= 1;
  }
  return count * 2;
}

constexpr unsigned kXAdvanceBit = 0x0004;

// Byte offset of the XAdvance field inside a ValueRecord: one uint16 per set
// bit below it (XPlacement 0x0001, YPlacement 0x0002).
unsigned xAdvanceOffset(unsigned valueFormat) {
  unsigned offset = 0;
  if (valueFormat & 0x0001) offset += 2;
  if (valueFormat & 0x0002) offset += 2;
  return offset;
}

// A PairPos subtable's Coverage table (the first glyphs it kerns), or an
// empty View: also for a subtable of another format, or one with no X-advance
// data to kern with.
View kernCoverage(View subtable) {
  const unsigned format = subtable.u16(0);
  if ((format != 1 && format != 2) || (subtable.u16(4) & kXAdvanceBit) == 0) return View{};
  return subtable.sub(subtable.u16(2));
}

// Where a PairPos subtable lists `left` among the first glyphs it kerns (its
// coverage index), or -1: also for a subtable of another format, or one with
// no X-advance data to kern with. Format 2 resolves every covered left glyph
// to a (possibly zero) record through its class matrix.
int leftCoverage(View subtable, unsigned left) {
  const View coverage = kernCoverage(subtable);
  return coverage.data != nullptr ? otl::coverageIndex(coverage, left) : -1;
}

// A PairPos subtable's adjustment for (left, right), `left` at `coverage`
// (leftCoverage()). `found` distinguishes a genuine record (even a zero-valued
// one — format 2 matrices are dense, and a matched pair must stop the lookup's
// subtables exactly as a shaper's would) from "this subtable does not kern
// the pair".
int32_t pairAdjustment(View subtable, int coverage, unsigned left, unsigned right, bool& found) {
  found = false;
  const unsigned format = subtable.u16(0);
  const unsigned valueFormat1 = subtable.u16(4);
  const unsigned valueFormat2 = subtable.u16(6);
  const unsigned len1 = valueRecordSize(valueFormat1);
  const unsigned len2 = valueRecordSize(valueFormat2);
  const unsigned advanceAt = xAdvanceOffset(valueFormat1);

  if (format == 1) {
    const unsigned setCount = subtable.u16(8);
    if (unsigned(coverage) >= setCount || !subtable.has(10, size_t(setCount) * 2)) return 0;
    View set = subtable.sub(subtable.u16(10 + unsigned(coverage) * 2));
    const unsigned pairCount = set.u16(0);
    const size_t recordSize = 2 + size_t(len1) + len2;
    if (!set.has(2, size_t(pairCount) * recordSize)) return 0;
    // PairValueRecords are sorted by SecondGlyph.
    unsigned low = 0;
    unsigned high = pairCount;
    while (low < high) {
      const unsigned middle = (low + high) / 2;
      if (set.u16(2 + middle * recordSize) < right)
        low = middle + 1;
      else
        high = middle;
    }
    if (low >= pairCount || set.u16(2 + low * recordSize) != right) return 0;
    found = true;
    return set.s16(2 + low * recordSize + 2 + advanceAt);
  }

  const unsigned class1Count = subtable.u16(12);
  const unsigned class2Count = subtable.u16(14);
  const unsigned class1 = otl::glyphClass(subtable.sub(subtable.u16(8)), left);
  const unsigned class2 = otl::glyphClass(subtable.sub(subtable.u16(10)), right);
  if (class1 >= class1Count || class2 >= class2Count) return 0;
  const size_t recordSize = size_t(len1) + len2;
  const size_t record = 16 + (size_t(class1) * class2Count + class2) * recordSize;
  if (!subtable.has(16, size_t(class1Count) * class2Count * recordSize)) return 0;
  found = true;
  return subtable.s16(record + advanceAt);
}

// LookupFlag bits that skip glyphs by their GDEF class (OpenType chapter 2).
// RightToLeft (0x0001) only concerns cursive attachment, and the reserved
// bits (0x00E0) are ignored, as HarfBuzz ignores them.
constexpr unsigned kIgnoreBaseGlyphs = 0x0002;
constexpr unsigned kIgnoreLigatures = 0x0004;
constexpr unsigned kIgnoreMarks = 0x0008;
constexpr unsigned kUseMarkFilteringSet = 0x0010;
constexpr unsigned kMarkAttachmentType = 0xFF00;
constexpr unsigned kSkippingFlags =
    kIgnoreBaseGlyphs | kIgnoreLigatures | kIgnoreMarks | kUseMarkFilteringSet | kMarkAttachmentType;

// GDEF's GlyphClassDef values. Any other value counts as unclassified, as in
// HarfBuzz.
enum class GlyphClass : unsigned { Unclassified = 0, Base = 1, Ligature = 2, Mark = 3, Component = 4 };

// The font's GDEF as lookup flags read it. Empty, every glyph unclassified,
// for a font without one or one whose header cannot be read: such a font
// kerns as one without GDEF. Every read is a binary search (OpenType.h), so
// classifying a glyph costs bounded time whatever the counts say.
class Gdef {
 public:
  Gdef(const uint8_t* bytes, size_t size) {
    const View table{bytes, size};
    if (bytes != nullptr && table.has(0, 12) && table.u16(0) == 1) table_ = table;
  }
  bool empty() const { return table_.data == nullptr; }
  View classDef() const { return table_.sub(table_.u16(4)); }
  GlyphClass glyphClass(unsigned glyph) const {
    return static_cast<GlyphClass>(otl::glyphClass(table_.sub(table_.u16(4)), glyph));
  }
  unsigned markAttachmentClass(unsigned glyph) const { return otl::glyphClass(table_.sub(table_.u16(10)), glyph); }
  // Whether mark glyph set `set` (GDEF 1.2 and later) holds `glyph`. A set the
  // table does not have holds nothing.
  bool inMarkGlyphSet(unsigned set, unsigned glyph) const {
    if (table_.u16(2) < 2 || !table_.has(12, 2)) return false;
    const View sets = table_.sub(table_.u16(12));
    const unsigned count = sets.u16(2);
    if (sets.u16(0) != 1 || set >= count || !sets.has(4, size_t(count) * 4)) return false;
    return otl::coverageIndex(sets.sub(sets.u32(4 + size_t(set) * 4)), glyph) >= 0;
  }

 private:
  View table_;
};

// One glyph of the pair, its GDEF class read at most once a query, and only
// when a lookup has flags to test it against.
struct PairGlyph {
  unsigned glyph;
  bool classRead = false;
  GlyphClass glyphClass = GlyphClass::Unclassified;

  GlyphClass classIn(const Gdef& gdef) {
    if (!classRead) {
      glyphClass = gdef.glyphClass(glyph);
      classRead = true;
    }
    return glyphClass;
  }
};

// Whether a lookup with these flags skips the glyph (HarfBuzz's
// check_glyph_property): a base glyph or ligature by its own flag, a mark by
// IgnoreMarks, else by its mark glyph set or, without one, its mark
// attachment class.
bool skips(const Gdef& gdef, const unsigned flags, const unsigned markSet, PairGlyph& glyph) {
  switch (glyph.classIn(gdef)) {
    case GlyphClass::Base:
      return (flags & kIgnoreBaseGlyphs) != 0;
    case GlyphClass::Ligature:
      return (flags & kIgnoreLigatures) != 0;
    case GlyphClass::Mark:
      break;
    case GlyphClass::Unclassified:
    case GlyphClass::Component:
    default:
      return false;
  }
  if (flags & kIgnoreMarks) return true;
  if (flags & kUseMarkFilteringSet) return !gdef.inMarkGlyphSet(markSet, glyph.glyph);
  if (flags & kMarkAttachmentType) return (gdef.markAttachmentClass(glyph.glyph) & 0xFFu) != flags >> 8;
  return false;
}

// The kern lookups that apply, sorted (LookupList order, the order a shaper applies them) and without repeats, each
// with its tier (Gpos.h): primary when the 'kern' feature of the primary script's DefaultLangSys (latn's, else DFLT's)
// lists it, else fallback when another named script's does. A lookup only DFLT or dflt lists beside them is left out,
// and `leftOut` (when given) says whether one was.
unsigned kernLookups(View gpos, uint16_t (&out)[kMaxKernLookups], bool (&fallback)[kMaxKernLookups], unsigned& work,
                     const unsigned budget, bool* leftOut = nullptr) {
  View scripts = gpos.sub(gpos.u16(4));
  View features = gpos.sub(gpos.u16(6));
  View lookups = gpos.sub(gpos.u16(8));
  const unsigned scriptCount = scripts.u16(0);
  const unsigned featureCount = features.u16(0);
  const unsigned lookupCount = lookups.u16(0);
  // Counts are 16-bit fields with no artificial low cap: `.has()` prevents
  // out-of-bounds reads, while the `work` budget bounds the walk.
  if (!scripts.has(2, size_t(scriptCount) * 6) || !features.has(2, size_t(featureCount) * 6) ||
      !lookups.has(2, size_t(lookupCount) * 2)) {
    return 0;
  }
  const auto defaultLangSys = [&](const unsigned s) -> View {
    const View script = scripts.sub(scripts.u16(2 + size_t(s) * 6 + 4));
    const View langSys = script.has(0, 4) ? script.sub(script.u16(0)) : View{};
    return langSys.has(0, 6) && langSys.has(6, size_t(langSys.u16(4)) * 2) ? langSys : View{};
  };
  unsigned primary = scriptCount;
  for (const uint32_t wanted : kPrimaryScripts) {
    for (unsigned s = 0; s < scriptCount && primary == scriptCount && ++work <= budget; ++s) {
      if (scripts.u32(2 + size_t(s) * 6) == wanted && defaultLangSys(s).data != nullptr) primary = s;
    }
  }
  constexpr uint8_t kByPrimary = 1;
  constexpr uint8_t kByNamed = 2;
  uint8_t listedBy[kMaxKernLookups] = {};
  unsigned count = 0;
  const auto addFeature = [&](const unsigned featureIndex, const uint8_t lister) {
    if (++work > budget || featureIndex >= featureCount) return;
    const size_t record = 2 + size_t(featureIndex) * 6;
    if (features.u32(record) != kTagKern) return;
    View feature = features.sub(features.u16(record + 4));
    const unsigned lookupIndexCount = feature.u16(2);
    if (!feature.has(4, size_t(lookupIndexCount) * 2)) return;
    for (unsigned i = 0; i < lookupIndexCount && ++work <= budget; ++i) {
      const unsigned index = feature.u16(4 + i * 2);
      if (index >= lookupCount) continue;
      unsigned at = 0;
      while (at < count && out[at] < index) ++at;
      if (at < count && out[at] == index) {
        listedBy[at] |= lister;
        continue;
      }
      if (count == kMaxKernLookups) continue;
      memmove(out + at + 1, out + at, (count - at) * sizeof out[0]);
      memmove(listedBy + at + 1, listedBy + at, (count - at) * sizeof listedBy[0]);
      out[at] = uint16_t(index);
      listedBy[at] = lister;
      ++count;
    }
  };
  for (unsigned s = 0; s < scriptCount && ++work <= budget; ++s) {
    const View langSys = defaultLangSys(s);
    if (langSys.data == nullptr) continue;
    const uint32_t tag = scripts.u32(2 + size_t(s) * 6);
    // A shaper takes DFLT's lookups only for text in a script the font has no record for, so a lookup DFLT alone
    // lists reaches none of the scripts it names.
    const uint8_t lister = (s == primary ? kByPrimary : 0) | (tag != kTagDflt && tag != kTagDfltLower ? kByNamed : 0);
    const unsigned requiredFeatureIndex = langSys.u16(2);
    const unsigned featureIndexCount = langSys.u16(4);
    if (requiredFeatureIndex != 0xFFFFu) addFeature(requiredFeatureIndex, lister);
    for (unsigned i = 0; i < featureIndexCount && work <= budget; ++i) addFeature(langSys.u16(6 + i * 2), lister);
  }
  unsigned kept = 0;
  if (leftOut != nullptr) *leftOut = false;
  for (unsigned k = 0; k < count; ++k) {
    if (listedBy[k] == 0) {  // only a DFLT that is not the primary lists it
      if (leftOut != nullptr) *leftOut = true;
      continue;
    }
    out[kept] = out[k];
    fallback[kept] = (listedBy[k] & kByPrimary) == 0;
    ++kept;
  }
  return kept;
}

// For each kern lookup with a PairPos subtable, in the order they apply:
// `visitLookup(lookup, fallback)`, then `visitSubtable(subtable)` for each of
// those subtables. False when the budget ran out before the last of them.
template <typename VisitLookup, typename VisitSubtable>
bool forEachKernLookup(View gpos, const unsigned budget, VisitLookup visitLookup, VisitSubtable visitSubtable,
                       bool* leftOut = nullptr) {
  unsigned work = 0;
  uint16_t indices[kMaxKernLookups];
  bool fallback[kMaxKernLookups];
  const unsigned count = kernLookups(gpos, indices, fallback, work, budget, leftOut);
  View lookups = gpos.sub(gpos.u16(8));
  for (unsigned k = 0; k < count; ++k) {
    View lookup = lookups.sub(lookups.u16(2 + size_t(indices[k]) * 2));
    const unsigned type = lookup.u16(0);
    const unsigned subtableCount = lookup.u16(4);
    if ((type != 2 && type != 9) || !lookup.has(6, size_t(subtableCount) * 2)) continue;
    bool visited = false;
    for (unsigned j = 0; j < subtableCount; ++j) {
      if (++work > budget) return false;
      View subtable = lookup.sub(lookup.u16(6 + j * 2));
      if (type == 9) {
        // Extension Positioning: format 1 wraps another lookup type at a
        // 32-bit offset. Unwrap it if it wraps a pair adjustment (2).
        if (!subtable.has(0, 8) || subtable.u16(0) != 1 || subtable.u16(2) != 2) continue;
        subtable = subtable.sub(subtable.u32(4));
      }
      if (subtable.data == nullptr) continue;
      if (!visited) visitLookup(lookup, fallback[k]);
      visited = true;
      visitSubtable(subtable);
    }
  }
  return work <= budget;
}

// A Coverage table's glyphs as ranges, in table order: format 1 a range of one
// glyph each, format 2 its ranges, at most otl::kMaxRanges of them.
class CoverageRanges {
 public:
  explicit CoverageRanges(View coverage) : coverage_(coverage) {
    const unsigned format = coverage.u16(0);
    const unsigned raw = coverage.u16(2);
    const unsigned count = raw < otl::kMaxRanges ? raw : otl::kMaxRanges;
    if ((format == 1 || format == 2) && coverage.has(4, size_t(count) * (format == 1 ? 2 : 6))) {
      format_ = format;
      count_ = count;
    }
  }

  // The next range, false past the last one.
  bool next(unsigned& first, unsigned& last) {
    if (at_ >= count_) return false;
    const size_t record = 4 + size_t(at_) * (format_ == 1 ? 2 : 6);
    first = coverage_.u16(record);
    last = format_ == 1 ? first : coverage_.u16(record + 2);
    // OpenType requires them sorted and apart; the merge in coveragesMeet() relies on it.
    if (first > last || (at_ > 0 && first <= previousLast_)) sorted_ = false;
    previousLast_ = last;
    ++at_;
    return true;
  }
  bool sorted() const { return sorted_; }

 private:
  View coverage_;
  unsigned format_ = 0;
  unsigned count_ = 0;
  unsigned at_ = 0;
  unsigned previousLast_ = 0;
  bool sorted_ = true;
};

// Whether two Coverage tables share a glyph, by a merge of their ranges. True
// as well for ranges out of order and past the budget: the caller then takes
// the font's pairs to have changed.
bool coveragesMeet(View a, View b, unsigned& work, const unsigned budget) {
  CoverageRanges rangesA(a);
  CoverageRanges rangesB(b);
  unsigned aFirst = 0, aLast = 0, bFirst = 0, bLast = 0;
  bool haveA = rangesA.next(aFirst, aLast);
  bool haveB = rangesB.next(bFirst, bLast);
  while (haveA && haveB) {
    if (++work > budget || !rangesA.sorted() || !rangesB.sorted()) return true;
    if (aLast < bFirst) {
      haveA = rangesA.next(aFirst, aLast);
    } else if (bLast < aFirst) {
      haveB = rangesB.next(bFirst, bLast);
    } else {
      return true;
    }
  }
  return false;
}

// What a shaper does with the kern feature's lookups for one pair: each lookup
// that skips neither glyph adds the adjustment of its first subtable that
// matches the pair. `covered` is whether a subtable of a lookup that does not
// skip the left glyph covers it.
class Accumulator {
 public:
  Accumulator(unsigned left, unsigned right, const uint8_t* gdefBytes, size_t gdefSize)
      : gdef_(gdefBytes, gdefSize), left_{left}, right_{right} {}

  int32_t total() const { return total_; }
  bool covered() const { return covered_; }

  // A lookup starts: its subtables' matches start afresh, and its flags decide
  // what is looked up in them, once one covers the left glyph.
  void startLookup(View lookup) {
    lookup_ = lookup;
    matched_ = false;
    mode_ = Mode::Unread;
  }

  void apply(View subtable) {
    if (matched_ || mode_ == Mode::Skip || (mode_ == Mode::CoverOnly && covered_)) return;
    const int coverage = leftCoverage(subtable, left_.glyph);
    if (coverage < 0) return;
    // Only now are the flags needed: a pair whose left glyph no subtable
    // covers never reads GDEF.
    if (mode_ == Mode::Unread) mode_ = modeFor(lookup_);
    if (mode_ == Mode::Skip) return;
    covered_ = true;
    if (mode_ == Mode::CoverOnly) return;
    bool found = false;
    const int32_t value = pairAdjustment(subtable, coverage, left_.glyph, right_.glyph, found);
    if (found) {
      total_ += value;
      matched_ = true;
    }
  }

 private:
  // What a lookup does with the pair: kern it, skip it (it skips the left
  // glyph: no right glyph kerns with it), or only find whether it covers the
  // left glyph (it skips just the right one). Unread until a subtable covers
  // the left glyph.
  enum class Mode : uint8_t { Unread, Match, CoverOnly, Skip };

  Mode modeFor(View lookup) {
    const unsigned flags = lookup.u16(2);
    if ((flags & kSkippingFlags) == 0 || gdef_.empty()) return Mode::Match;
    unsigned markSet = 0;
    if (flags & kUseMarkFilteringSet) {
      // The set's index follows the subtable offsets.
      const size_t at = 6 + size_t(lookup.u16(4)) * 2;
      if (!lookup.has(at, 2)) return Mode::Skip;
      markSet = lookup.u16(at);
    }
    if (skips(gdef_, flags, markSet, left_)) return Mode::Skip;
    return skips(gdef_, flags, markSet, right_) ? Mode::CoverOnly : Mode::Match;
  }

  const Gdef gdef_;
  PairGlyph left_;
  PairGlyph right_;
  View lookup_;  // the current lookup
  int32_t total_ = 0;
  bool covered_ = false;
  bool matched_ = false;  // in the current lookup
  Mode mode_ = Mode::Unread;
};

// The two tiers of one pair: the primary lookups' sum when one of them covers the left glyph, else the fallback
// lookups' sum. Once a primary lookup covers it, the fallback ones are not read.
class TieredSum {
 public:
  TieredSum(unsigned left, unsigned right, const uint8_t* gdefBytes, size_t gdefSize)
      : primary_(left, right, gdefBytes, gdefSize), fallback_(left, right, gdefBytes, gdefSize) {}

  int32_t total() const { return primary_.covered() ? primary_.total() : fallback_.total(); }
  bool covered() const { return primary_.covered() || fallback_.covered(); }

  void startLookup(View lookup, const bool fallback) {
    current_ = fallback ? &fallback_ : &primary_;
    current_->startLookup(lookup);
  }
  void apply(View subtable) {
    if (current_ == &fallback_ && primary_.covered()) return;
    current_->apply(subtable);
  }

 private:
  Accumulator primary_;
  Accumulator fallback_;
  Accumulator* current_ = &primary_;
};

// The glyphs GDEF classes as marks, as ranges where they lie together (Bookerly and Noto Sans: 45 and 43 runs), held
// in RAM and binary-searched; past kMaxRanges of them, each glyph is looked up in GDEF itself.
class MarkGlyphs {
 public:
  explicit MarkGlyphs(const Gdef& gdef) : gdef_(gdef) {
    const View classes = gdef.classDef();
    const unsigned format = classes.u16(0);
    if (format == 1) {
      const unsigned start = classes.u16(2);
      const unsigned count = classes.u16(4) < otl::kMaxRanges ? classes.u16(4) : otl::kMaxRanges;
      if (!classes.has(6, size_t(count) * 2)) return;
      for (unsigned i = 0; i < count; ++i) {
        if (classes.u16(6 + i * 2) == unsigned(GlyphClass::Mark)) add(start + i, start + i);
      }
    } else if (format == 2) {
      const unsigned count = classes.u16(2) < otl::kMaxRanges ? classes.u16(2) : otl::kMaxRanges;
      if (!classes.has(4, size_t(count) * 6)) return;
      for (unsigned i = 0; i < count; ++i) {
        const size_t record = 4 + size_t(i) * 6;
        if (classes.u16(record + 4) == unsigned(GlyphClass::Mark)) add(classes.u16(record), classes.u16(record + 2));
      }
    }
  }

  bool any() const { return count_ != 0 || overflow_; }
  bool isMark(unsigned glyph) const {
    if (overflow_) return gdef_.glyphClass(glyph) == GlyphClass::Mark;
    // GDEF lists its ranges in glyph order, so these are sorted: the last range starting at or before the glyph.
    unsigned low = 0;
    unsigned high = count_;
    while (low < high) {
      const unsigned middle = (low + high) / 2;
      if (first_[middle] <= glyph)
        low = middle + 1;
      else
        high = middle;
    }
    return low != 0 && glyph <= last_[low - 1];
  }

 private:
  static constexpr unsigned kMaxRanges = 128;

  void add(unsigned first, unsigned last) {
    // An unsorted (malformed) list cannot be searched: look each glyph up in GDEF instead.
    if (overflow_ || last < first) return;
    if (count_ != 0 && first <= last_[count_ - 1]) {
      overflow_ = true;
      return;
    }
    if (count_ != 0 && first == last_[count_ - 1] + 1u) {
      last_[count_ - 1] = uint16_t(last);
    } else if (count_ == kMaxRanges) {
      overflow_ = true;
    } else {
      first_[count_] = uint16_t(first);
      last_[count_] = uint16_t(last);
      ++count_;
    }
  }

  const Gdef& gdef_;
  uint16_t first_[kMaxRanges] = {};
  uint16_t last_[kMaxRanges] = {};
  unsigned count_ = 0;
  bool overflow_ = false;
};

// Glyph checks KernsByGdefClass() makes at most; past them it answers true. Real kern tables need tens of thousands.
constexpr unsigned kMaxGlyphChecks = 1u << 18;

// Whether a PairPos subtable can kern a pair holding a mark: one in its coverage (a first glyph), or among its second
// glyphs (format 1's pair records, the glyphs format 2's ClassDef2 gives a class). Counts its glyph checks in `work`.
bool pairsHoldAMark(View subtable, const MarkGlyphs& marks, unsigned& work) {
  const auto anyMarkIn = [&](View classOrCoverage, const bool classDef) {
    const unsigned format = classOrCoverage.u16(0);
    if (format == 1) {
      // Coverage: a glyph list; ClassDef: a start and a class each, glyphs of class 0 not counting.
      const unsigned start = classDef ? classOrCoverage.u16(2) : 0;
      const size_t at = classDef ? 6 : 4;
      const unsigned raw = classOrCoverage.u16(classDef ? 4 : 2);
      const unsigned count = raw < otl::kMaxRanges ? raw : otl::kMaxRanges;
      if (!classOrCoverage.has(at, size_t(count) * 2)) return false;
      for (unsigned i = 0; i < count; ++i) {
        if (++work > kMaxGlyphChecks) return true;
        const unsigned value = classOrCoverage.u16(at + i * 2);
        if (classDef ? (value != 0 && marks.isMark(start + i)) : marks.isMark(value)) return true;
      }
      return false;
    }
    if (format == 2) {
      const unsigned raw = classOrCoverage.u16(2);
      const unsigned count = raw < otl::kMaxRanges ? raw : otl::kMaxRanges;
      if (!classOrCoverage.has(4, size_t(count) * 6)) return false;
      for (unsigned i = 0; i < count; ++i) {
        const size_t record = 4 + size_t(i) * 6;
        if (classDef && classOrCoverage.u16(record + 4) == 0) continue;
        for (unsigned glyph = classOrCoverage.u16(record); glyph <= classOrCoverage.u16(record + 2); ++glyph) {
          if (++work > kMaxGlyphChecks) return true;
          if (marks.isMark(glyph)) return true;
        }
      }
    }
    return false;
  };
  if (anyMarkIn(subtable.sub(subtable.u16(2)), false)) return true;
  if (subtable.u16(0) == 2) return anyMarkIn(subtable.sub(subtable.u16(10)), true);
  // Format 1: every pair record's second glyph.
  const unsigned len1 = valueRecordSize(subtable.u16(4));
  const unsigned len2 = valueRecordSize(subtable.u16(6));
  const size_t recordSize = 2 + size_t(len1) + len2;
  const unsigned setCount = subtable.u16(8);
  if (!subtable.has(10, size_t(setCount) * 2)) return false;
  for (unsigned i = 0; i < setCount; ++i) {
    const View set = subtable.sub(subtable.u16(10 + i * 2));
    const unsigned pairCount = set.u16(0);
    if (!set.has(2, size_t(pairCount) * recordSize)) continue;
    for (unsigned k = 0; k < pairCount; ++k) {
      if (++work > kMaxGlyphChecks) return true;
      if (marks.isMark(set.u16(2 + k * recordSize))) return true;
    }
  }
  return false;
}

}  // namespace

bool KernsByGdefClass(const uint8_t* gposBytes, size_t gposSize, const uint8_t* gdefBytes, size_t gdefSize) {
  const Gdef gdef(gdefBytes, gdefSize);
  const View gpos{gposBytes, gposSize};
  if (gposBytes == nullptr || gdef.empty() || !gpos.has(0, 10)) return false;
  const MarkGlyphs marks(gdef);
  bool kerns = false;
  unsigned flags = 0;
  unsigned work = 0;
  forEachKernLookup(
      gpos, kResolveBudget, [&](View lookup, bool) { flags = lookup.u16(2); },
      [&](View subtable) {
        if (kerns || (flags & kSkippingFlags) == 0) return;
        if (flags & (kIgnoreBaseGlyphs | kIgnoreLigatures)) {
          kerns = true;  // most of a font's glyphs are base glyphs; ligatures kern as letters do
        } else if (marks.any()) {
          kerns = pairsHoldAMark(subtable, marks, work);
        }
      });
  return kerns;
}

bool SplitsKernByScript(const uint8_t* gposBytes, size_t gposSize) {
  const View gpos{gposBytes, gposSize};
  if (gposBytes == nullptr || !gpos.has(0, 10)) return false;
  // The union kerned a pair otherwise only through a lookup now left out, or a fallback lookup that covers a left
  // glyph a primary one covers: a glyph either tier alone covers kerns by the same lookups as before.
  constexpr unsigned kMaxPrimaryCoverages = 64;
  View primary[kMaxPrimaryCoverages];
  unsigned primaryCount = 0;
  bool inFallback = false;
  bool overflow = false;
  bool leftOut = false;
  const bool walked = forEachKernLookup(
      gpos, kResolveBudget, [&](View, bool fallback) { inFallback = fallback; },
      [&](View subtable) {
        const View coverage = kernCoverage(subtable);
        if (inFallback || coverage.data == nullptr) return;
        if (primaryCount == kMaxPrimaryCoverages) {
          overflow = true;
          return;
        }
        primary[primaryCount++] = coverage;
      },
      &leftOut);
  if (!walked || overflow || leftOut) return true;
  if (primaryCount == 0) return false;
  bool meets = false;
  unsigned work = 0;
  const bool walkedAgain = forEachKernLookup(
      gpos, kResolveBudget, [&](View, bool fallback) { inFallback = fallback; },
      [&](View subtable) {
        const View coverage = kernCoverage(subtable);
        if (meets || !inFallback || coverage.data == nullptr) return;
        for (unsigned i = 0; i < primaryCount && !meets; ++i) {
          meets = coveragesMeet(primary[i], coverage, work, kResolveBudget);
        }
      });
  return meets || !walkedAgain;
}

int32_t PairKernAdjustment(const uint8_t* gposBytes, size_t gposSize, uint32_t leftGlyph, uint32_t rightGlyph,
                           const uint8_t* gdefBytes, size_t gdefSize) {
  if (gposBytes == nullptr || leftGlyph == 0 || rightGlyph == 0) return 0;
  const View gpos{gposBytes, gposSize};
  if (!gpos.has(0, 10)) return 0;
  TieredSum sum(leftGlyph, rightGlyph, gdefBytes, gdefSize);
  forEachKernLookup(
      gpos, kQueryBudget, [&](View lookup, bool fallback) { sum.startLookup(lookup, fallback); },
      [&](View subtable) { sum.apply(subtable); });
  return sum.total();
}

int32_t PairKernAdjustment(const uint8_t* gposBytes, size_t gposSize, uint32_t leftGlyph, uint32_t rightGlyph) {
  return PairKernAdjustment(gposBytes, gposSize, leftGlyph, rightGlyph, nullptr, 0);
}

unsigned ResolveKernSubtables(const uint8_t* gposBytes, size_t gposSize, uint32_t* subtables, unsigned capacity) {
  // An offset must leave the entry flags' bits free: no real GPOS table comes near 1 GiB.
  if (gposBytes == nullptr || gposSize > ~kEntryFlags) return 0;
  const View gpos{gposBytes, gposSize};
  if (!gpos.has(0, 10)) return 0;
  unsigned count = 0;
  const auto add = [&](View table, const uint32_t mark) {
    if (subtables != nullptr && count < capacity) subtables[count] = uint32_t(table.data - gposBytes) | mark;
    ++count;
  };
  forEachKernLookup(
      gpos, kResolveBudget,
      [&](View lookup, bool fallback) { add(lookup, kLookupStart | (fallback ? kFallbackLookup : 0)); },
      [&](View subtable) { add(subtable, 0); });
  return count;
}

int32_t PairKernAdjustment(const uint8_t* gposBytes, size_t gposSize, const uint32_t* subtables, unsigned count,
                           uint32_t leftGlyph, uint32_t rightGlyph, const uint8_t* gdefBytes, size_t gdefSize,
                           bool* covered) {
  TieredSum sum(leftGlyph, rightGlyph, gdefBytes, gdefSize);
  if (gposBytes != nullptr && subtables != nullptr && leftGlyph != 0 && rightGlyph != 0) {
    const View gpos{gposBytes, gposSize};
    for (unsigned i = 0; i < count; ++i) {
      // A lookup whose entry cannot be read still starts afresh, unflagged.
      const View table = gpos.sub(subtables[i] & ~kEntryFlags);
      if (subtables[i] & kLookupStart) {
        sum.startLookup(table, (subtables[i] & kFallbackLookup) != 0);
      } else if (table.data != nullptr) {
        sum.apply(table);
      }
    }
  }
  if (covered != nullptr) *covered = sum.covered();
  return sum.total();
}

int32_t PairKernAdjustment(const uint8_t* gposBytes, size_t gposSize, const uint32_t* subtables, unsigned count,
                           uint32_t leftGlyph, uint32_t rightGlyph, bool* covered) {
  return PairKernAdjustment(gposBytes, gposSize, subtables, count, leftGlyph, rightGlyph, nullptr, 0, covered);
}

}  // namespace gpos
}  // namespace font
}  // namespace freeink
