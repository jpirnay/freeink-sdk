// The protocol checker: what each controller's datasheet asks of the order of commands, judged on the writes the
// driver sent over the recording bus (stubs/EpdBus.h). It judges sequencing only. The models judge RAM windows and
// write lengths (a RAM write outside its window, or longer than it, is UNVERIFIED there), and the capability contract
// (Contract.h) judges the facade's refusals.
//
// The rules, with the sheets that state them (Witch Reader's docs/vendor/; printed page numbers):
//  P1 BUSY         After a command that starts a long operation, nothing goes out until the driver has looked at
//                  BUSY (a wait, the bus's settle after a cmdNoWait(), a poll that found it idle) or reset the
//                  controller. SSD1677: "When Busy is High, the operation of the chip should not be interrupted, and
//                  command should not be sent" (p. 9). UC8179c and UC8253c: during a refresh the other commands are
//                  ignored (p. 46, p. 47). SSD2677: "will not response to all read & write commands during BUSY_N=0"
//                  (p. 14).
//  P2 Transaction  No command or data through cmd()/data() while a transaction is open, and no BUSY wait inside one.
//                  On the device the inner transaction takes the bus lock the outer one holds: the X3 gray deadlock,
//                  c2d711a0.
//  P3 Power        UltraChip only. No PON while powered: on the X3's UC8179c a redundant PON gives no BUSY edge and
//                  the wait runs out its 1 s ceiling (ed391067). No DRF while powered off: POF turns off the booster
//                  and the source and gate drivers (UC8179c p. 15), so the refresh drives nothing.
//  P4 Sleep        Nothing after deep sleep until a hardware reset. SSD1677 p. 24, UC8179c p. 17 and p. 52,
//                  UC8253c p. 20, SSD2677 p. 20.
//  P5 Clock        The SPI clock is at most the sheet's write limit, 20 MHz on all four: SSD1677 p. 6, SSD2677 p. 5,
//                  UC8179c p. 3, UC8253c p. 3 (fc3d764d).
//
// What the sheets list and this does not check, on purpose:
//  - Commands that pull BUSY for a short internal step: the SSD1677's LUT write 0x32 (p. 31), the UltraChip's DSP
//    0x11, TRES 0x61, PTL 0x90 and LUTOPT 0x2A (UC8179c p. 46). No driver waits after them, no sheet gives the
//    length of the step, and no failure has been traced to one.
//  - The UC8279: there is no sheet at hand. It is judged as its UC8179c sibling, which its drivers' command numbers
//    follow.
//  - The SSD1677's deep sleep: its sheet lists mode 00 (normal) and 11 (enter) for 0x10 (p. 24). The Picco's
//    waveforms send 01, which other Solomon parts take as deep sleep mode 1; any mode other than 00 counts here.
#pragma once
#include <bitset>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "Model.h"

namespace sim {

struct ProtocolFinding {
  const char* rule;  // "P1 busy" ...
  std::string what;
};

inline const char* name(CommandSet set) {
  switch (set) {
    case CommandSet::None:
      return "none";
    case CommandSet::Ssd1677:
      return "SSD1677";
    case CommandSet::Ssd2677:
      return "SSD2677";
    case CommandSet::UltraChip:
      return "UltraChip";
  }
  return "?";
}

// The commands after which the controller is busy until the driver looks (P1). The bus stub's BUSY pin reads busy
// after them too.
inline std::bitset<256> busyCommands(CommandSet set) {
  std::bitset<256> b;
  switch (set) {
    case CommandSet::None:
      break;
    case CommandSet::Ssd1677:
      // SW reset (p. 25), HV and VCI detection (p. 25-26), master activation (p. 27), auto RAM writes (p. 34-35).
      for (int c : {0x12, 0x14, 0x15, 0x20, 0x46, 0x47}) b.set(c);
      break;
    case CommandSet::Ssd2677:
      // POF, PON (p. 18-19), DRF (p. 14).
      for (int c : {0x02, 0x04, 0x12}) b.set(c);
      break;
    case CommandSet::UltraChip:
      // POF, PON, DRF, AUTO: "Flag" in the UC8179c's BUSY_N table (p. 46) and the UC8253c's (p. 47). DSLP is P4's.
      for (int c : {0x02, 0x04, 0x12, 0x17}) b.set(c);
      break;
  }
  return b;
}

// P5: the highest SPI write clock the sheet allows; 0 where the panel has no controller on the recorded bus.
inline uint32_t maxSpiHz(CommandSet set) { return set == CommandSet::None ? 0 : 20000000u; }

// The write that puts the controller in deep sleep (P4). The harness also takes it as the moment the controller's RAM
// is lost (PanelModel::loseRam).
inline bool entersDeepSleep(CommandSet set, const freeink::EpdBus::Write& w) {
  if (w.marker || w.bytes.empty()) return false;
  switch (set) {
    case CommandSet::None:
      return false;
    case CommandSet::Ssd1677:
      return w.command == 0x10 && (w.bytes[0] & 0x03) != 0;
    case CommandSet::Ssd2677:
      // 0xA5 enters at once; 0xA7 after PON, DRF and POF (p. 20).
      return w.command == 0x07 && (w.bytes[0] == 0xA5 || w.bytes[0] == 0xA7);
    case CommandSet::UltraChip:
      return w.command == 0x07 && w.bytes[0] == 0xA5;  // executed only with the check code (UC8179c p. 17)
  }
  return false;
}

class ProtocolChecker {
 public:
  explicit ProtocolChecker(CommandSet set) : _set(set), _busyAfter(busyCommands(set)) {}
  CommandSet set() const { return _set; }

  // One write, in the order it went out. `waitsInTransaction` is the bus's running count of BUSY waits made while a
  // transaction was open.
  void feed(const freeink::EpdBus::Write& w, unsigned waitsInTransaction, std::vector<ProtocolFinding>& out) {
    if (_set == CommandSet::None || w.marker) return;
    char buf[200];
    if (waitsInTransaction != _waitsInTxnSeen) {
      _waitsInTxnSeen = waitsInTransaction;
      std::snprintf(buf, sizeof buf, "a BUSY wait inside an open transaction, before 0x%02X", w.command);
      out.push_back({"P2 transaction", buf});
    }
    if (w.resetsBefore) {
      _busy = _asleep = _powered = false;
      _powerKnown = true;
    }
    if (_asleep) {
      std::snprintf(buf, sizeof buf, "0x%02X after deep sleep (0x%02X) without a hardware reset", w.command, _sleepCmd);
      out.push_back({"P4 sleep", buf});
      _asleep = false;  // once per sleep
      _busy = false;
    }
    if (_busy) {
      if (!w.checksBefore) {
        std::snprintf(buf, sizeof buf, "0x%02X while 0x%02X may still run: no BUSY check between", w.command, _busyCmd);
        out.push_back({"P1 busy", buf});
      }
      _busy = false;
    }
    if (w.duringTransaction) {
      std::snprintf(buf, sizeof buf, "0x%02X through cmd()/data() while a transaction is open", w.command);
      out.push_back({"P2 transaction", buf});
    }
    if (_set == CommandSet::UltraChip) power(w, out);
    if (_busyAfter.test(w.command)) {
      _busy = true;
      _busyCmd = w.command;
    }
    if (entersDeepSleep(_set, w)) {
      _asleep = true;
      _sleepCmd = w.command;
    }
  }

 private:
  // P3. Until the first reset the state before begin() is unknown, and nothing is judged.
  void power(const freeink::EpdBus::Write& w, std::vector<ProtocolFinding>& out) {
    switch (w.command) {
      case 0x04:  // PON
        if (_powerKnown && _powered) out.push_back({"P3 power", "PON while the rails are already up"});
        _powered = true;
        break;
      case 0x02:  // POF
        _powered = false;
        break;
      case 0x12:  // DRF
        if (_powerKnown && !_powered) out.push_back({"P3 power", "DRF with the rails off"});
        break;
      case 0x17:  // AUTO: PON, DRF, POF (UC8179c p. 18)
        _powered = false;
        break;
      default:
        break;
    }
  }

  CommandSet _set;
  std::bitset<256> _busyAfter;
  bool _busy = false, _asleep = false, _powered = false, _powerKnown = false;
  uint8_t _busyCmd = 0, _sleepCmd = 0;
  unsigned _waitsInTxnSeen = 0;
};

// A deviation a board keeps on purpose: matched on the board id's prefix and the rule. Each states why.
struct ProtocolAllowance {
  const char* boardPrefix;
  const char* rule;
  const char* reason;
};
inline const std::vector<ProtocolAllowance>& protocolAllowances() {
  static const std::vector<ProtocolAllowance> all = {
      {"x4-ssd1677", "P5 clock",
       "40 MHz with FREEINK_X4_OVERCLOCK_SPI (BoardConfig.h, the X4 profile), which Witch Reader builds its X4 with "
       "and the c3 flavour mirrors; the SDK's default is 10 MHz. fc3d764d capped only the UltraChip panels"},
  };
  return all;
}
inline const ProtocolAllowance* protocolAllowed(const std::string& boardId, const char* rule) {
  for (const auto& a : protocolAllowances())
    if (boardId.rfind(a.boardPrefix, 0) == 0 && std::string(rule) == a.rule) return &a;
  return nullptr;
}

}  // namespace sim
