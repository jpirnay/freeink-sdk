// LilyGo T5S3 (env lilygo_t5s3, flavour lilygo): Board::LilyGoT5S3, DisplayController::Squid, 960x540 (BoardConfig.h,
// LILYGO_T5S3), SquidDriver over squid's real display object (stubs/lilygo/SquidStandIn.h says what is stood in for).
// ESP32-S3 with PSRAM: the app's lends take the arena, the secondary is never lent. T5S3.h is the same board with
// LovyanGFX.
//
// Cases share a process. SquidDriver.cpp keeps its state in variables of its file, and its task goes on after a case is
// over, so prepare(), a restart and the end of a board all stop the task and put the driver back (coldDriver()).
#pragma once
#include "Sim.h"
#include "models/SquidModel.h"

namespace sim {

class T5S3SquidBoard : public Board {
 public:
  T5S3SquidBoard() {
    id = "t5s3-squid";
    title = "LilyGo T5S3, SQUID, ED047TC1";
    env = "lilygo_t5s3";
    keepsSecondaryBuffer = true;  // BOARD_HAS_PSRAM
  }
  ~T5S3SquidBoard() override {
    simsquid::failingScans = simsquid::failingPowerOffs = simsquid::failingStarts = 0;
    simsquid::coldDriver();
    _model.detach();
  }

  void prepare() override {
    BoardConfig::ACTIVE = BoardConfig::ActiveProfile{};
    BoardConfig::ACTIVE.board = BoardConfig::Board::LilyGoT5S3;
    BoardConfig::ACTIVE.displayController = BoardConfig::DisplayController::Squid;
    BoardConfig::ACTIVE.displayWidth = simsquid::kWidth;
    BoardConfig::ACTIVE.displayHeight = simsquid::kHeight;
    BoardConfig::ACTIVE.displaySpiHz = 0;  // external bus

    simsquid::coldDriver();
    simsquid::power = {};
    simsquid::savedVcomMv = simsquid::panelVcomMv;  // measured once, at the device's first start
    simsquid::breaches.clear();
    simrtos::breaches.clear();
    _model.attach();
  }
  void restart() override { simsquid::coldDriver(); }
  PanelModel& model() override { return _model; }
  SquidModel _model;
};

#if SIM_FLAVOUR_LILYGO
inline const RegisterBoard kT5S3Squid([] { return std::make_unique<T5S3SquidBoard>(); });
#endif

}  // namespace sim
