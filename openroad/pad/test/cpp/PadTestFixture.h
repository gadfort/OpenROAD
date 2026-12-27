// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The OpenROAD Authors

#pragma once

#include <functional>
#include <string>

#include "odb/db.h"
#include "odb/dbTypes.h"
#include "odb/geom.h"
#include "tst/db_fixture.h"
#include "tst/physical_builder.h"
#include "utl/Logger.h"

namespace pad {

// Shared odb-only test fixture for pad C++ unit tests. Builds a compact
// synthetic technology (M1..M3, OVERLAP, VIA12/VIA23), library, and die block
// in memory with helpers for creating bump/pad/bondpad/corner/filler masters
// and placing instances.
class PadTestFixture : public tst::DbFixture
{
 protected:
  void SetUp() override
  {
    tech_ = tst::makeTech(getDb(), "pad_tech", kDbuPerMicron);
    stack_ = tst::makeLayerStack(
        tech_, /*num_metals=*/3, {.width = 1000, .pitch = 2000});
    for (odb::dbTechLayer* metal : stack_.metals) {
      metal->setSpacing(1000);
    }
    overlap_layer_ = odb::dbTechLayer::create(
        tech_, "OVERLAP", odb::dbTechLayerType::OVERLAP);
    lib_ = tst::makeLib(getDb(), tech_, "pad_lib");
    block_ = tst::makeBlock(
        getDb(), tech_, {0, 0, kDieSize, kDieSize}, "pad_test");
  }

  odb::dbTechLayer* metal(int level) const { return stack_.metal(level); }
  odb::dbTechVia* via(int level) const { return stack_.via(level); }

  odb::dbTrackGrid* addTrackGrid(odb::dbTechLayer* layer,
                                 int x_origin,
                                 int x_count,
                                 int x_step,
                                 int y_origin,
                                 int y_count,
                                 int y_step)
  {
    odb::dbTrackGrid* grid = block_->findTrackGrid(layer);
    if (grid == nullptr) {
      grid = odb::dbTrackGrid::create(block_, layer);
    }
    grid->addGridPatternX(x_origin, x_count, x_step);
    grid->addGridPatternY(y_origin, y_count, y_step);
    return grid;
  }

  odb::dbSite* makeSite(const char* name,
                        int width,
                        int height,
                        odb::dbSiteClass site_class = odb::dbSiteClass::PAD)
  {
    odb::dbSite* site = odb::dbSite::create(lib_, name);
    site->setWidth(width);
    site->setHeight(height);
    site->setClass(site_class);
    return site;
  }

  odb::dbRow* makeRow(const char* name,
                      odb::dbSite* site,
                      const odb::Point& origin,
                      odb::dbOrientType orient,
                      odb::dbRowDir dir,
                      int num_sites,
                      int spacing)
  {
    return odb::dbRow::create(block_,
                              name,
                              site,
                              origin.x(),
                              origin.y(),
                              orient,
                              dir,
                              num_sites,
                              spacing);
  }

  odb::dbMaster* makeBumpMaster(const char* name,
                                odb::dbTechLayer* pin_layer,
                                const odb::Rect& pin_rect = {0, 0, 2000, 2000},
                                int width = 2000,
                                int height = 2000,
                                const char* pin_name = "PAD")
  {
    return tst::makeMaster(lib_,
                           name,
                           width,
                           height,
                           {
                               {
                                   .name = pin_name,
                                   .io_type = odb::dbIoType::INOUT,
                                   .layer = pin_layer,
                                   .rect = pin_rect,
                               },
                           },
                           odb::dbMasterType::COVER_BUMP);
  }

  odb::dbMaster* makePadMaster(const char* name,
                               odb::dbTechLayer* pin_layer,
                               const odb::Rect& pin_rect = {0, 0, 2000, 2000},
                               int width = 4000,
                               int height = 8000,
                               const char* pin_name = "PAD",
                               odb::dbMasterType type
                               = odb::dbMasterType::PAD_INOUT)
  {
    return tst::makeMaster(lib_,
                           name,
                           width,
                           height,
                           {
                               {
                                   .name = pin_name,
                                   .io_type = odb::dbIoType::INOUT,
                                   .layer = pin_layer,
                                   .rect = pin_rect,
                               },
                           },
                           type);
  }

  std::string captureLog(const std::function<void()>& fn)
  {
    struct RedirectGuard
    {
      utl::Logger* logger;
      bool active{true};
      ~RedirectGuard()
      {
        if (active) {
          logger->redirectStringEnd();
        }
      }
    };
    getLogger()->redirectStringBegin();
    RedirectGuard guard{.logger = getLogger()};
    fn();
    guard.active = false;
    return getLogger()->redirectStringEnd();
  }

  odb::dbInst* placeInst(odb::dbMaster* master,
                         const char* name,
                         const odb::Point& origin,
                         odb::dbOrientType orient = odb::dbOrientType::R0,
                         odb::dbPlacementStatus status
                         = odb::dbPlacementStatus::FIRM)
  {
    odb::dbInst* inst = odb::dbInst::create(block_, master, name);
    inst->setOrient(orient);
    inst->setOrigin(origin.x(), origin.y());
    inst->setPlacementStatus(status);
    return inst;
  }

  static constexpr int kDbuPerMicron = 1000;
  static constexpr int kDieSize = 100000;

  odb::dbTech* tech_{nullptr};
  tst::LayerStack stack_;
  odb::dbTechLayer* overlap_layer_{nullptr};
  odb::dbLib* lib_{nullptr};
  odb::dbBlock* block_{nullptr};
};

}  // namespace pad
