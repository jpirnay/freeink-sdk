#pragma once
// Recording stand-in for src/bus/EpdBus.h: the SDK's own (test/host/pro_stubs/EpdBus.h), completed with the calls the
// X3 drivers make. Every command and the data bytes that follow it are kept in order, as they go over the wire: the
// plane helpers send the rows the real bus sends (EpdBus.cpp:523-560). For the protocol checker (Protocol.h) each
// command also carries what came before it since the last one: BUSY checks (a wait, the settle before a write that
// follows a cmdNoWait(), or a poll that found the panel idle), hardware resets, and whether it went out inside an open
// transaction. The clock begin() was given is kept.
//
// BUSY: after a command in `busyAfter` (the checker installs its command set's), isBusy() answers busy for
// kBusyPolls polls, then idle. A driver that only looks whether the operation started sees it running and must wait
// later; one that polls until idle gets there. A wait, a settle or a reset ends it.
#include <bitset>
#include <cassert>
#include <cstdint>
#include <functional>
#include <vector>
namespace freeink {
enum class BusyPolarity { ActiveHigh, ActiveLow, X3TwoPhase, UcIdleHigh, ActiveLowReady };
struct EpdPins {
  int8_t sclk, mosi, cs, dc, rst, busy, powerEnable = -1;
};
class EpdBus {
 public:
  struct Write {
    uint8_t command;
    std::vector<uint8_t> bytes;
    unsigned transactions = 0;
    uint8_t checksBefore = 0;        // waits and idle polls since the previous command
    uint8_t resetsBefore = 0;        // hardware resets since the previous command
    bool duringTransaction = false;  // sent through cmd() while a transaction was open
    bool marker = false;             // not a command: a model's own note in the stream (murphyResetMarker())
  };
  class Transaction {
   public:
    Transaction() = default;
    explicit Transaction(EpdBus& bus) : _bus(&bus) {
      assert(!_bus->transaction);
      _bus->transaction = true;
      if (!_bus->writes.empty()) ++_bus->writes.back().transactions;
    }
    ~Transaction() { end(); }
    Transaction(const Transaction&) = delete;
    Transaction& operator=(const Transaction&) = delete;
    Transaction(Transaction&& other) noexcept : _bus(other._bus) { other._bus = nullptr; }
    Transaction& operator=(Transaction&& other) noexcept {
      if (this != &other) {
        end();
        _bus = other._bus;
        other._bus = nullptr;
      }
      return *this;
    }
    void end() {
      if (_bus) {
        assert(_bus->transaction);
        _bus->transaction = false;
        _bus = nullptr;
      }
    }
    void cmd(uint8_t c) {
      _bus->push(c);
      _bus->writes.back().transactions = 1;
    }
    void data(uint8_t d) { writeBytes(&d, 1); }
    uint8_t transfer(uint8_t d) {
      writeBytes(&d, 1);
      return _bus->onTransfer ? _bus->onTransfer(_bus->writes.back().command, int(_bus->writes.back().bytes.size()) - 1)
                              : 0;
    }
    void writeBytes(const uint8_t* p, uint16_t n) {
      assert(_bus && _bus->transaction && !_bus->writes.empty());
      _bus->writes.back().bytes.insert(_bus->writes.back().bytes.end(), p, p + n);
    }

   private:
    EpdBus* _bus = nullptr;
  };
  std::vector<Write> writes;
  bool transaction = false;
  uint32_t spiHz = 0;
  unsigned waitsInTransaction = 0;  // a wait while a transaction was open: the BUSY poll stalls the bus
  unsigned waits = 0;
  std::vector<size_t> busyWaitWriteCounts;
  std::vector<size_t> refreshWaitWriteCounts;
  std::function<void()> onWait;
  // What a full-duplex read answers: (command, index of the byte clocked). A model installs it.
  std::function<uint8_t(uint8_t, int)> onTransfer;
  unsigned noWaits = 0;
  void clear() {
    assert(!transaction);
    writes.clear();
    waits = 0;
    noWaits = 0;
    busyWaitWriteCounts.clear();
    refreshWaitWriteCounts.clear();
    resetSettles.clear();
  }
  void begin(const EpdPins& p, uint32_t hz, BusyPolarity, int8_t = -1, int8_t = -1) {
    _pins = p;
    spiHz = hz;
  }
  // The real bus waits out a command cmdNoWait() left running before any write (transaction() calls settle()).
  void settleNow() {
    if (!settlePending) return;
    settlePending = false;
    busyPolls = 0;
    ++pendingChecks;
  }
  void push(uint8_t c) {
    settleNow();
    Write w{c, {}};
    w.checksBefore = uint8_t(pendingChecks > 255 ? 255 : pendingChecks);
    w.resetsBefore = uint8_t(pendingResets > 255 ? 255 : pendingResets);
    pendingChecks = pendingResets = 0;
    writes.push_back(std::move(w));
    if (busyAfter.test(c)) busyPolls = kBusyPolls;
  }
  void cmd(uint8_t c) {
    push(c);
    writes.back().duringTransaction = transaction;
  }
  void data(uint8_t b) { data(&b, 1); }
  void data(const uint8_t* p, uint16_t n) {
    settleNow();
    if (transaction) writes.back().duringTransaction = true;
    ++writes.back().transactions;
    writes.back().bytes.insert(writes.back().bytes.end(), p, p + n);
  }
  Transaction beginTxn() {
    settleNow();
    return Transaction(*this);
  }
  void sendPlaneFlipped(uint8_t c, const uint8_t* plane, uint16_t h, uint16_t wb) {
    cmd(c);
    auto txn = beginTxn();
    for (int y = int(h) - 1; y >= 0; --y) txn.writeBytes(plane + size_t(y) * wb, wb);
  }
  void sendPlaneFlippedInverted(uint8_t c, const uint8_t* plane, uint16_t h, uint16_t wb) {
    cmd(c);
    auto txn = beginTxn();
    std::vector<uint8_t> row(wb);
    for (int y = int(h) - 1; y >= 0; --y) {
      for (uint16_t i = 0; i < wb; ++i) row[i] = uint8_t(~plane[size_t(y) * wb + i]);
      txn.writeBytes(row.data(), wb);
    }
  }
  void fillPlane(uint8_t c, uint8_t v, uint16_t h, uint16_t wb) {
    cmd(c);
    auto txn = beginTxn();
    writes.back().bytes.assign(size_t(h) * wb, v);
  }
  void cmdData2(uint8_t c, uint8_t a, uint8_t b) {
    cmd(c);
    data(a);
    data(b);
  }
  void cmdData(uint8_t c, const uint8_t* p, uint16_t n) {
    cmd(c);
    data(p, n);
  }
  void cmdNoWait(uint8_t c, const char* = nullptr, uint16_t = 0) {
    cmd(c);
    ++noWaits;
    settlePending = true;
  }
  void settle() { settleNow(); }
  bool settlePending = false;
  std::vector<uint16_t> resetSettles;
  void reset(uint16_t extraSettleMs = 0) {
    resetSettles.push_back(extraSettleMs);
    // A hardware reset is not a command; models that care see this marker (no real command uses 0x100).
    ++resets;
    noteReset();
    if (onReset) onReset();
  }
  // A reset the bus did not make: a driver's own toggle of the reset pin (Sim.h sees it through digitalWrite()).
  void noteReset() {
    ++pendingResets;
    settlePending = false;  // the reset ends whatever the controller was busy with
    busyPolls = 0;
  }
  unsigned resets = 0;
  std::function<void()> onReset;
  void waitBusy(const char* = nullptr) {
    busyPolls = 0;
    waitsInTransaction += transaction;
    ++waits;
    ++pendingChecks;
    busyWaitWriteCounts.push_back(writes.size());
    if (onWait) onWait();
  }
  void waitBusy(BusyPolarity, const char* tag = nullptr) { waitBusy(tag); }
  void waitRefreshComplete(const char* = nullptr) {
    busyPolls = 0;
    waitsInTransaction += transaction;
    ++waits;
    ++pendingChecks;
    refreshWaitWriteCounts.push_back(writes.size());
    if (onWait) onWait();
  }
  bool isBusy() const {
    if (busyPolls) {
      --busyPolls;
      return true;
    }
    ++pendingChecks;  // the driver looked, and the panel was idle
    return false;
  }
  static constexpr unsigned kBusyPolls = 2;
  std::bitset<256> busyAfter;
  mutable unsigned busyPolls = 0;
  mutable unsigned pendingChecks = 0;
  unsigned pendingResets = 0;
  void readHalfDuplex(uint8_t, uint8_t* out, uint8_t len) {
    for (uint8_t i = 0; i < len; ++i) out[i] = 0;
  }
  EpdPins pins() const { return _pins; }
  EpdPins _pins{};
  void setBusyWaitHooks(void (*)(), void (*)()) {}
  void setBusyWaitSliceHook(bool (*)(int8_t, uint8_t)) {}
};
}  // namespace freeink
