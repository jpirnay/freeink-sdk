#pragma once

// Remotes that describe themselves as a touch screen (HID Digitizer page): the video-app remotes and rings, whose
// arrow keys send a finger's swipe and whose other keys send a tap at a fixed place. No byte of such a report names a
// key: contact bits and coordinates change on every frame. The key is the gesture, known at lift-off.

#include <stddef.h>
#include <stdint.h>

namespace freeink {
namespace touch {

struct Field {
  uint16_t bit = 0;
  uint8_t size = 0;  // 0 = not declared
};

// Where a report holds its first contact. reportBytes 0 = the Report Map declares no such report.
struct Layout {
  uint8_t reportId = 0;
  uint8_t reportBytes = 0;
  Field tip;
  Field x;
  Field y;
  uint32_t xMax = 0;
  uint32_t yMax = 0;
};

// Reads the first input report of a Digitizer application collection that has a Tip Switch and absolute X and Y. A map
// this walk does not cover (Push/Pop, long items, more than 8 report ids, coordinates below zero) gives none, and the
// report stays with the byte decode.
inline Layout layoutOf(const uint8_t* map, const size_t len) {
  constexpr uint32_t kDigitizerPage = 0x0D;
  constexpr uint32_t kTipSwitch = kDigitizerPage << 16 | 0x42;
  constexpr uint32_t kX = 0x010030;
  constexpr uint32_t kY = 0x010031;
  constexpr uint8_t kMaxUsages = 8;
  constexpr uint8_t kMaxIds = 8;

  Layout found;
  uint32_t page = 0, size = 0, count = 0, logicalMax = 0;
  bool belowZero = false;
  uint8_t id = 0;
  uint32_t usages[kMaxUsages];
  uint8_t usageCount = 0;
  uint8_t depth = 0;
  bool inDigitizer = false;
  struct {
    uint8_t id;
    uint32_t bits;
  } reports[kMaxIds] = {};
  uint8_t reportCount = 0;

  for (size_t i = 0; map != nullptr && i < len;) {
    const uint8_t prefix = map[i];
    const size_t n = (prefix & 3) == 3 ? 4 : (prefix & 3);
    if (prefix == 0xFE || i + n >= len) return {};
    uint32_t value = 0;
    for (size_t b = 0; b < n; ++b) value |= static_cast<uint32_t>(map[i + 1 + b]) << (8 * b);
    i += 1 + n;

    switch (prefix & 0xFC) {
      case 0x04:  // Usage Page
        page = value;
        continue;
      case 0x14:  // Logical Minimum, signed
        belowZero = n != 0 && (value >> (8 * n - 1) & 1) != 0;
        continue;
      case 0x24:  // Logical Maximum
        logicalMax = value;
        continue;
      case 0x74:  // Report Size
        size = value;
        continue;
      case 0x84:  // Report ID
        id = static_cast<uint8_t>(value);
        continue;
      case 0x94:  // Report Count
        count = value;
        continue;
      case 0xA4:  // Push
      case 0xB4:  // Pop
        return {};
      case 0x08:  // Usage; a 4-byte one carries its page
        if (usageCount < kMaxUsages) usages[usageCount++] = n == 4 ? value : page << 16 | value;
        continue;
      case 0xA0:  // Collection
        if (depth++ == 0) inDigitizer = usageCount != 0 && usages[0] >> 16 == kDigitizerPage;
        break;
      case 0xC0:  // End Collection
        if (depth != 0 && --depth == 0) inDigitizer = false;
        break;
      case 0x80: {  // Input
        uint8_t slot = 0;
        while (slot < reportCount && reports[slot].id != id) ++slot;
        if (slot == kMaxIds || size > 32 || count > 0xFF) return {};
        if (slot == reportCount) reports[reportCount++].id = id;
        const bool constant = value & 0x01;
        const bool relative = value & 0x04;
        const bool ours = found.tip.size == 0 || found.reportId == id;
        for (uint32_t k = 0; inDigitizer && !constant && ours && k < count && k < usageCount; ++k) {
          const Field field{static_cast<uint16_t>(reports[slot].bits + k * size), static_cast<uint8_t>(size)};
          if (usages[k] == kTipSwitch && found.tip.size == 0) {
            found.tip = field;
            found.reportId = id;
          } else if ((usages[k] == kX || usages[k] == kY) && found.tip.size != 0) {
            if (relative || belowZero) return {};
            Field& axis = usages[k] == kX ? found.x : found.y;
            if (axis.size != 0) continue;  // a second finger
            axis = field;
            const uint32_t widest = size >= 32 ? 0xFFFFFFFFu : (1u << size) - 1;
            (usages[k] == kX ? found.xMax : found.yMax) = logicalMax != 0 && logicalMax < widest ? logicalMax : widest;
          }
        }
        reports[slot].bits += size * count;
        break;
      }
      default:
        if ((prefix & 0x0C) != 0) continue;  // other global and local items; Output and Feature end the usages
        break;
    }
    usageCount = 0;  // local items last until the next main item
  }

  if (found.tip.size == 0 || found.x.size == 0 || found.y.size == 0) return {};
  for (uint8_t s = 0; s < reportCount; ++s) {
    if (reports[s].id != found.reportId) continue;
    const uint32_t bytes = (reports[s].bits + 7) / 8;
    if (bytes > 0xFF) return {};
    found.reportBytes = static_cast<uint8_t>(bytes);
  }
  return found;
}

// The value of a field; the caller has checked the report's length.
inline uint32_t read(const uint8_t* data, const Field field) {
  uint32_t value = 0;
  for (uint8_t i = 0; i < field.size; ++i) {
    const uint32_t bit = field.bit + i;
    value |= static_cast<uint32_t>(data[bit / 8] >> (bit % 8) & 1) << i;
  }
  return value;
}

// What a contact was. The numbers are part of RawButtonEvent::code(), which apps store: never renumber.
enum Gesture : uint8_t {
  kNone = 0,
  kSwipeRight = 1,
  kSwipeLeft = 2,
  kSwipeUp = 3,
  kSwipeDown = 4,
  kTap = 0x10,  // + column + 3 * row of the ninth of the surface it was on
};

// The arrow key that points where the finger went; 0 for a tap.
inline uint8_t usageFor(const uint8_t gesture) {
  switch (gesture) {
    case kSwipeRight:
      return 0x4F;
    case kSwipeLeft:
      return 0x50;
    case kSwipeDown:
      return 0x51;
    case kSwipeUp:
      return 0x52;
    default:
      return 0;
  }
}

// One contact from touch-down to lift-off.
class Tracker {
 public:
  void reset(const Layout& layout) {
    layout_ = layout;
    down_ = false;
  }

  // Whether this report is the touch report: then no other decode may read it.
  bool owns(const uint8_t reportId, const uint8_t* data, const size_t len) const {
    return layout_.reportBytes != 0 && reportId == layout_.reportId &&
           (len == layout_.reportBytes || (len == layout_.reportBytes + 1u && data[0] == reportId));
  }

  // Feeds a report owns() took. The gesture on the report that ends it, kNone otherwise; downMs() then says when it
  // began. A contact still down after `lostMs` without a report lost its lift-off: the next one starts anew.
  uint8_t feed(const uint8_t* data, const size_t len, const uint32_t nowMs, const uint32_t lostMs) {
    if (len > layout_.reportBytes) ++data;  // leads with its report id
    if (read(data, layout_.tip) != 0) {
      endX_ = read(data, layout_.x);
      endY_ = read(data, layout_.y);
      if (!down_ || nowMs - lastMs_ > lostMs) {
        startX_ = endX_;
        startY_ = endY_;
        downMs_ = nowMs;
      }
      down_ = true;
      lastMs_ = nowMs;
      return kNone;
    }
    if (!down_) return kNone;
    down_ = false;
    return classify();  // by the last contact: a lift-off may carry no position
  }

  uint32_t downMs() const { return downMs_; }

 private:
  // A finger that moved less than this share of the surface stayed where it was.
  static constexpr uint32_t kSwipeMinPermille = 50;

  static uint32_t permille(const uint32_t a, const uint32_t b, const uint32_t max) {
    const uint32_t distance = a > b ? a - b : b - a;
    return distance >= max ? 1000 : static_cast<uint32_t>(uint64_t{distance} * 1000 / max);
  }
  static uint8_t third(const uint32_t at, const uint32_t max) {
    return at >= max ? 2 : static_cast<uint8_t>(uint64_t{at} * 3 / max);
  }

  uint8_t classify() const {
    const uint32_t across = permille(startX_, endX_, layout_.xMax);
    const uint32_t along = permille(startY_, endY_, layout_.yMax);
    if (across < kSwipeMinPermille && along < kSwipeMinPermille) {
      return static_cast<uint8_t>(kTap + third(startX_, layout_.xMax) + 3 * third(startY_, layout_.yMax));
    }
    if (across >= along) return endX_ > startX_ ? kSwipeRight : kSwipeLeft;
    return endY_ > startY_ ? kSwipeDown : kSwipeUp;
  }

  Layout layout_;
  bool down_ = false;
  uint32_t startX_ = 0, startY_ = 0, endX_ = 0, endY_ = 0;
  uint32_t downMs_ = 0, lastMs_ = 0;
};

}  // namespace touch
}  // namespace freeink
