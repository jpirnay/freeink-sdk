#pragma once

// FreeInk SDK — minimal OpenType GPOS pair-kerning reader.
//
// FreeType's FT_Get_Kerning() reads only the legacy 'kern' table, but fonts
// built with modern toolchains (fontmake, Glyphs, current Google Fonts
// releases, all CFF/.otf fonts) ship their kerning exclusively in the GPOS
// table's 'kern' feature — interpreting that is normally HarfBuzz's job,
// which is too heavy to vendor here for one lookup type. This reads exactly
// the 'kern' feature's Pair Adjustment lookups (type 2, and 9 wrapping 2) in
// both PairPos formats (1: per-glyph pair sets, 2: class matrices),
// bounds-checked and capped against malformed/hostile font data, in the same
// style as the GSUB ligature reader (see Gsub.h).
//
// A shaper applies only the kern lookups of the run's script. This API has
// no script input, so the lookups of the 'kern' feature of each script's
// DefaultLangSys (its required feature included) come in two tiers. The
// primary tier is latn's, else DFLT's: what a shaper applies to Latin text.
// The fallback tier is the lookups the other named scripts list besides.
// A pair whose left glyph a primary lookup covers (one that does not skip
// it, below) takes the primary tier's adjustment; any other pair takes the
// fallback tier's. So a font that splits its kern lookups by script kerns
// Latin by latn's alone, and Greek or Cyrillic letters by the lookups their
// scripts add. When every script points at the same lookups, as most fonts
// do, both tiers together are those lookups. A lookup that DFLT (or dflt)
// alone lists is left out beside a primary script: a shaper takes DFLT's
// lookups only for a script the font has no record for. Unlike a shaper,
// these readers do not fall back to the legacy 'kern' table (KernTable.h)
// for a script without kern lookups, and named language systems are not
// consulted: there is no language input. Within a tier the lookups apply as
// a shaper applies them: in LookupList order, the first subtable that
// matches the pair in each, their adjustments added.
//
// Only the FIRST value record's X-advance adjustment is returned (how much
// the left glyph's advance changes before drawing the right glyph) — that is
// the entirety of horizontal pair kerning. Placement adjustments, second-
// glyph records, and mark/cursive attachment are out of scope.
//
// A lookup's LookupFlag can tell it to skip glyphs by their class in the
// font's GDEF table: base glyphs, ligatures, marks, or the marks outside one
// mark attachment class or one mark glyph set. Given the GDEF table, these
// readers apply those flags to the pair's two glyphs as HarfBuzz does: a
// lookup that skips either glyph does not kern the pair. A shaper would also
// look past a skipped glyph to the next one (kern 'A' with 'V' across a mark
// between them); with adjacent pairs only, these readers cannot. Without GDEF
// (null, or one whose header they cannot read) every glyph is unclassified and
// no lookup skips it, which is how the overloads without GDEF read every font.
// RightToLeft and the reserved flag bits change nothing for a pair adjustment.

#include <stddef.h>
#include <stdint.h>

namespace freeink {
namespace font {
namespace gpos {

// Returns the X-advance adjustment for drawing `rightGlyph` after
// `leftGlyph`, in FONT UNITS (FUnits, typically negative), or 0 when no
// active lookup covers the pair (or the table is absent/malformed). Scale by
// the face's x_scale (FT_MulFix) for 26.6 pixels at the current size.
// `gposBytes`/`gposSize` is the raw content of the font's 'GPOS' table (e.g.
// from FT_Load_Sfnt_Table), not the whole font file.
//
// `gdefBytes`/`gdefSize` is the font's 'GDEF' table, whose glyph classes the
// lookup flags read (null when the font has none).
//
// It walks the script, feature and lookup lists on every call; a caller that
// kerns many pairs of one font resolves them once (below).
int32_t PairKernAdjustment(const uint8_t* gposBytes, size_t gposSize, uint32_t leftGlyph, uint32_t rightGlyph,
                           const uint8_t* gdefBytes, size_t gdefSize);
// The same without GDEF: every glyph unclassified.
int32_t PairKernAdjustment(const uint8_t* gposBytes, size_t gposSize, uint32_t leftGlyph, uint32_t rightGlyph);

// Whether GDEF changes how this font kerns: a lookup ResolveKernSubtables()
// resolves (the 'kern' feature's, see above) skips base glyphs or ligatures, or
// skips marks (IgnoreMarks, a MarkAttachmentType, UseMarkFilteringSet) and can
// kern a pair holding a mark (one in its coverage, or among its second
// glyphs: format 1's records, the glyphs format 2's ClassDef2 classes). False
// without a GDEF these readers read. A caller that kept pairs kerned without
// GDEF (a cache from before) need drop them only for such a font. A format 2
// subtable kerning the glyphs its ClassDef2 leaves in class 0 is not looked
// at. Bounded: past about 260,000 glyph checks the answer is true.
bool KernsByGdefClass(const uint8_t* gposBytes, size_t gposSize, const uint8_t* gdefBytes, size_t gdefSize);

// Whether these readers can kern a pair of this font otherwise than every script's kern lookups applied together (as
// they did before the tiers): a kern lookup only DFLT lists is left out, or a fallback lookup covers a left glyph a
// primary one covers. False when each glyph kerns by the same lookups as before: most fonts, whose scripts list the
// same lookups or kern each its own letters. True as well past the walk's budget or 64 primary subtables. A caller
// keeping pairs kerned the old way need drop them only for a font this is true of.
bool SplitsKernByScript(const uint8_t* gposBytes, size_t gposSize);

// --- Resolved once, for many pairs ---

// The kern feature's lookups in the order they apply, each followed by its
// PairPos subtables, as byte offsets from the start of the GPOS table (so they
// stay valid when the caller's copy or mapping of the table moves). A lookup's
// entry has kLookupStart set: the resolved overload reads its LookupFlag
// there, and its subtables' matches start afresh.
constexpr uint32_t kLookupStart = 0x80000000u;
// Set beside kLookupStart on a lookup of the fallback tier (see above).
constexpr uint32_t kFallbackLookup = 0x40000000u;

// Writes up to `capacity` entries (lookups and subtables) to `subtables`
// (null: only count) and returns how many the font has: more than `capacity`
// when they did not all fit. 0 when the font does not kern, or the table is
// too malformed to walk. A lookup with no PairPos subtable has no entry.
unsigned ResolveKernSubtables(const uint8_t* gposBytes, size_t gposSize, uint32_t* subtables, unsigned capacity);

// PairKernAdjustment over resolved entries, without the walk. It gives the
// per-call overload's value for the same GDEF when two things hold: that walk
// stays within its budget (kQueryBudget reads per call, where resolving
// allows kResolveBudget; both in Gpos.cpp), and the caller passes every entry
// ResolveKernSubtables() found. A table too large for the per-call walk can
// kern differently here, as the resolved entries reach further; a caller
// that keeps only the first ones kerns with those alone. This overload has no
// budget of its own: it reads each of the `count` entries it is given.
// `covered`, when not null, is set to whether any subtable of a lookup that
// does not skip `leftGlyph` covers it, whatever the right glyph (a lookup's
// flags skip a glyph by the glyph's class alone); it is false when either
// glyph is 0 (the value is then 0). A caller remembering pairs need not
// remember the ones whose left glyph kerns with nothing.
int32_t PairKernAdjustment(const uint8_t* gposBytes, size_t gposSize, const uint32_t* subtables, unsigned count,
                           uint32_t leftGlyph, uint32_t rightGlyph, const uint8_t* gdefBytes, size_t gdefSize,
                           bool* covered = nullptr);
// The same without GDEF: every glyph unclassified.
int32_t PairKernAdjustment(const uint8_t* gposBytes, size_t gposSize, const uint32_t* subtables, unsigned count,
                           uint32_t leftGlyph, uint32_t rightGlyph, bool* covered = nullptr);

}  // namespace gpos
}  // namespace font
}  // namespace freeink
