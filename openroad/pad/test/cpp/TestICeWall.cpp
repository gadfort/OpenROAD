// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The OpenROAD Authors

// Unit tests for ICeWall: bump arrays, bump assignment and BTerm creation,
// IO sites and rings, corner/pad/filler/bondpad/terminal placement, abutment
// connectivity, non-zero die/master origins, and RDL routing entry points.

#include <algorithm>
#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "PadTestFixture.h"
#include "gtest/gtest.h"
#include "odb/db.h"
#include "odb/dbTransform.h"
#include "odb/dbTypes.h"
#include "odb/geom.h"
#include "pad/ICeWall.h"
#include "tst/logger_checks.h"
#include "tst/physical_builder.h"

namespace pad {
namespace {

class ICeWallTest : public PadTestFixture
{
 protected:
  void SetUp() override
  {
    PadTestFixture::SetUp();
    icewall_ = std::make_unique<ICeWall>(getDb(), getLogger());
    m1_ = metal(1);
    m2_ = metal(2);
    m3_ = metal(3);
    bump_master_ = makeBumpMaster("BUMP", m3_, {0, 0, 2000, 2000}, 2000, 2000);
    pad_master_
        = makePadMaster("IO_PAD", m3_, {1000, 4000, 3000, 6000}, 4000, 10000);
    corner_master_ = tst::makeMaster(
        lib_, "IO_CORNER", 10000, 10000, {}, odb::dbMasterType::ENDCAP_TOPLEFT);
    h_site_ = makeSite("IO_SITE_H", 1000, 10000);
    v_site_ = makeSite("IO_SITE_V", 1000, 10000);
    c_site_ = makeSite("IO_SITE_C", 10000, 10000);
  }

  void makeDefaultRing(int ring_index = -1)
  {
    icewall_->makeIORow(h_site_,
                        h_site_,
                        c_site_,
                        0,
                        0,
                        0,
                        0,
                        odb::dbOrientType::R0,
                        odb::dbOrientType::R0,
                        odb::dbOrientType::R0,
                        ring_index);
  }

  std::unique_ptr<ICeWall> icewall_;
  odb::dbTechLayer* m1_{nullptr};
  odb::dbTechLayer* m2_{nullptr};
  odb::dbTechLayer* m3_{nullptr};
  odb::dbMaster* bump_master_{nullptr};
  odb::dbMaster* pad_master_{nullptr};
  odb::dbMaster* corner_master_{nullptr};
  odb::dbSite* h_site_{nullptr};
  odb::dbSite* v_site_{nullptr};
  odb::dbSite* c_site_{nullptr};
};

TEST_F(ICeWallTest, NoBlockOperationsAreSafeNoOps)
{
  auto empty_db = utl::UniquePtrWithDeleter<odb::dbDatabase>(
      odb::dbDatabase::create(), &odb::dbDatabase::destroy);
  ICeWall wall(empty_db.get(), getLogger());

  EXPECT_NO_THROW(wall.makeBumpArray(bump_master_, {0, 0}, 2, 2, 1000, 1000));
  EXPECT_NO_THROW(wall.removeBump(nullptr));
  EXPECT_NO_THROW(wall.removeBumpArray(bump_master_));
  EXPECT_NO_THROW(wall.makeIORow(h_site_,
                                 v_site_,
                                 c_site_,
                                 0,
                                 0,
                                 0,
                                 0,
                                 odb::dbOrientType::R0,
                                 odb::dbOrientType::R0,
                                 odb::dbOrientType::R0,
                                 -1));
  EXPECT_NO_THROW(wall.removeIORows());
  EXPECT_NO_THROW(wall.placeCorner(corner_master_, -1));
  EXPECT_NO_THROW(wall.placePad(pad_master_, "p", nullptr, 0, false));
  EXPECT_NO_THROW(wall.placePads({}, nullptr, PlacementStrategy::DEFAULT));
  EXPECT_NO_THROW(wall.placeFiller({}, nullptr));
  EXPECT_NO_THROW(wall.removeFiller(nullptr));
  EXPECT_NO_THROW(wall.placeBondPads(nullptr, {}));
  EXPECT_NO_THROW(wall.placeTerminals({}, false));
  EXPECT_NO_THROW(wall.routeRDLDebugNet("n"));
  EXPECT_NO_THROW(wall.routeRDLDebugPin("p"));
}

TEST_F(ICeWallTest, BumpArrayMakeRemoveSingleAndRemoveArrayAndTypeErrors)
{
  // Null or wrong master type raises PAD-0023 / PAD-0011.
  EXPECT_LOGGER_ERROR(
      icewall_->makeBumpArray(nullptr, {0, 0}, 1, 1, 1000, 1000), "PAD-0023");
  EXPECT_LOGGER_ERROR(icewall_->removeBumpArray(nullptr), "PAD-0023");
  EXPECT_LOGGER_ERROR(
      icewall_->makeBumpArray(pad_master_, {0, 0}, 1, 1, 1000, 1000),
      "PAD-0011");
  EXPECT_LOGGER_ERROR(icewall_->removeBumpArray(pad_master_), "PAD-0011");

  // Zero rows or columns creates no bump instances.
  icewall_->makeBumpArray(bump_master_, {0, 0}, 0, 3, 4000, 4000, "Z0_");
  icewall_->makeBumpArray(bump_master_, {0, 0}, 2, 0, 4000, 4000, "Z1_");
  EXPECT_EQ(block_->findInst("Z0_0_0"), nullptr);
  EXPECT_EQ(block_->findInst("Z1_0_0"), nullptr);

  // Non-bump instance passed to removeBump raises PAD-0012.
  odb::dbInst* non_bump = placeInst(pad_master_, "not_a_bump", {0, 0});
  EXPECT_LOGGER_ERROR(icewall_->removeBump(non_bump), "PAD-0012");

  // Create a 2x3 bump array (2 rows, 3 cols -> 6 instances) with custom
  // prefix and a second bump master.
  icewall_->makeBumpArray(bump_master_, {5000, 10000}, 2, 3, 4000, 6000, "B_");
  odb::dbMaster* other_bump
      = makeBumpMaster("BUMP_OTHER", m3_, {0, 0, 1000, 1000}, 1000, 1000);
  icewall_->makeBumpArray(other_bump, {80000, 80000}, 1, 1, 1000, 1000, "OB_");

  auto count_master_insts = [this](odb::dbMaster* master) {
    int count = 0;
    for (odb::dbInst* inst : block_->getInsts()) {
      if (inst->getMaster() == master) {
        count++;
      }
    }
    return count;
  };

  // Verify every single bump in the 2x3 array exists at its exact coordinate,
  // with the right master, bbox, orient, and FIRM status.
  EXPECT_EQ(count_master_insts(bump_master_), 6);
  EXPECT_EQ(count_master_insts(other_bump), 1);
  for (int xn = 0; xn < 3; ++xn) {
    for (int yn = 0; yn < 2; ++yn) {
      const std::string name
          = "B_" + std::to_string(xn) + "_" + std::to_string(yn);
      SCOPED_TRACE(name);
      odb::dbInst* inst = block_->findInst(name.c_str());
      ASSERT_NE(inst, nullptr) << "Missing bump " << name;
      const int exp_x = 5000 + xn * 4000;
      const int exp_y = 10000 + yn * 6000;
      EXPECT_EQ(inst->getMaster(), bump_master_);
      EXPECT_EQ(inst->getOrigin(), odb::Point(exp_x, exp_y));
      EXPECT_EQ(inst->getBBox()->getBox(),
                odb::Rect(exp_x, exp_y, exp_x + 2000, exp_y + 2000));
      EXPECT_EQ(inst->getOrient(), odb::dbOrientType::R0);
      EXPECT_EQ(inst->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
    }
  }
  odb::dbInst* ob_0_0 = block_->findInst("OB_0_0");
  ASSERT_NE(ob_0_0, nullptr);
  EXPECT_EQ(ob_0_0->getOrigin(), odb::Point(80000, 80000));
  EXPECT_EQ(ob_0_0->getMaster(), other_bump);

  // Remove single bump: only B_2_1 is gone, all other 5 remain intact.
  icewall_->removeBump(block_->findInst("B_2_1"));
  EXPECT_EQ(block_->findInst("B_2_1"), nullptr);
  EXPECT_EQ(count_master_insts(bump_master_), 5);
  for (int xn = 0; xn < 3; ++xn) {
    for (int yn = 0; yn < 2; ++yn) {
      if (xn == 2 && yn == 1) {
        continue;
      }
      const std::string name
          = "B_" + std::to_string(xn) + "_" + std::to_string(yn);
      EXPECT_NE(block_->findInst(name.c_str()), nullptr);
    }
  }

  // Remove bump array for bump_master_: all 6 B_* are gone, other_bump and
  // non_bump remain intact.
  icewall_->removeBumpArray(bump_master_);
  EXPECT_EQ(count_master_insts(bump_master_), 0);
  for (int xn = 0; xn < 3; ++xn) {
    for (int yn = 0; yn < 2; ++yn) {
      const std::string name
          = "B_" + std::to_string(xn) + "_" + std::to_string(yn);
      EXPECT_EQ(block_->findInst(name.c_str()), nullptr);
    }
  }
  EXPECT_EQ(count_master_insts(other_bump), 1);
  EXPECT_NE(block_->findInst("OB_0_0"), nullptr);
  EXPECT_NE(block_->findInst("not_a_bump"), nullptr);
}

TEST_F(ICeWallTest, AssignBumpErrorsTerminalMappingAndTopPinSelection)
{
  odb::dbNet* net_a = odb::dbNet::create(block_, "net_a");
  odb::dbNet* net_b = odb::dbNet::create(block_, "net_b");
  net_a->setSigType(odb::dbSigType::POWER);

  odb::dbInst* non_bump = placeInst(pad_master_, "pad0", {0, 0});
  odb::dbInst* bump0 = placeInst(bump_master_, "bump0", {10000, 10000});
  odb::dbInst* bump1 = placeInst(bump_master_, "bump1", {20000, 10000});
  odb::dbInst* bump2 = placeInst(bump_master_, "bump2", {30000, 10000});

  // Error guards: null inst, null net, wrong inst type.
  EXPECT_LOGGER_ERROR(icewall_->assignBump(nullptr, net_a), "PAD-0024");
  EXPECT_LOGGER_ERROR(icewall_->assignBump(bump0, nullptr), "PAD-0025");
  EXPECT_LOGGER_ERROR(icewall_->assignBump(non_bump, net_a), "PAD-0012");

  // Assign bump0 with unconnected terminal -> auto-connects terminal, warns
  // PAD-0033 creating missing BTerm, syncs POWER sigType, marks net special.
  odb::dbITerm* pad_term = non_bump->findITerm("PAD");
  icewall_->assignBump(bump0, net_a, pad_term, /*dont_route=*/false);
  EXPECT_EQ(bump0->findITerm("PAD")->getNet(), net_a);
  EXPECT_EQ(pad_term->getNet(), net_a);
  EXPECT_TRUE(net_a->isSpecial());
  odb::dbBTerm* bterm_a = block_->findBTerm("net_a");
  ASSERT_NE(bterm_a, nullptr);
  EXPECT_EQ(bterm_a->getSigType(), odb::dbSigType::POWER);
  ASSERT_EQ(bterm_a->getBPins().size(), 1);
  EXPECT_EQ(bterm_a->getBPins().begin()->getBBox(),
            odb::Rect(10000, 10000, 12000, 12000));

  // Assigning the same terminal to another bump fails with PAD-0035.
  EXPECT_LOGGER_ERROR(icewall_->assignBump(bump1, net_a, pad_term), "PAD-0035");

  // Assigning a terminal connected to a different net fails with PAD-0036.
  odb::dbInst* pad_b = placeInst(pad_master_, "pad_b", {4000, 0});
  pad_b->findITerm("PAD")->connect(net_b);
  EXPECT_LOGGER_ERROR(
      icewall_->assignBump(bump1, net_a, pad_b->findITerm("PAD")), "PAD-0036");

  // dont_route = true with existing BTerm of different sigType syncs it.
  odb::dbBTerm* bterm_b = odb::dbBTerm::create(net_b, "net_b");
  bterm_b->setSigType(odb::dbSigType::GROUND);
  icewall_->assignBump(bump2, net_b, nullptr, /*dont_route=*/true);
  EXPECT_EQ(bterm_b->getSigType(), odb::dbSigType::SIGNAL);

  // findTopPin: multi-layer bump with via box (null layer) + M1 + two M3 shapes
  // where M3 is added before M1 so reversed box iteration visits M1 first and
  // clears top_shapes when upgrading to M3, then selects center-intersecting
  // M3.
  odb::dbMaster* multi_bump = odb::dbMaster::create(lib_, "MULTI_BUMP");
  multi_bump->setType(odb::dbMasterType::COVER_BUMP);
  multi_bump->setWidth(4000);
  multi_bump->setHeight(4000);
  odb::dbMTerm* multi_mterm = odb::dbMTerm::create(
      multi_bump, "PAD", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
  odb::dbMPin* multi_mpin = odb::dbMPin::create(multi_mterm);
  odb::dbBox::create(multi_mpin, m3_, 1500, 1500, 2500, 2500);  // center
  odb::dbBox::create(multi_mpin, m3_, 0, 0, 1000, 1000);        // off-center
  odb::dbBox::create(multi_mpin, via(1), 2000, 2000);           // null layer
  odb::dbBox::create(multi_mpin, m1_, 0, 0, 4000, 4000);        // visited first
  multi_bump->setFrozen();

  odb::dbNet* net_c = odb::dbNet::create(block_, "net_c");
  odb::dbInst* multi_inst = placeInst(multi_bump, "mb0", {50000, 50000});
  icewall_->assignBump(multi_inst, net_c);
  odb::dbBTerm* bt_c = block_->findBTerm("net_c");
  ASSERT_NE(bt_c, nullptr);
  EXPECT_EQ(bt_c->getBPins().begin()->getBBox(),
            odb::Rect(51500, 51500, 52500, 52500));

  // findTopPin fallback: top shapes do NOT intersect master center -> picks
  // first shape in top_shapes; also empty-pin bump creates no BTerm.
  odb::dbMaster* off_center_bump
      = makeBumpMaster("OFF_CENTER_BUMP", m3_, {0, 0, 500, 500}, 4000, 4000);
  odb::dbNet* net_d = odb::dbNet::create(block_, "net_d");
  odb::dbInst* off_center_inst
      = placeInst(off_center_bump, "ocb0", {60000, 60000});
  icewall_->assignBump(off_center_inst, net_d);
  EXPECT_EQ(block_->findBTerm("net_d")->getBPins().begin()->getBBox(),
            odb::Rect(60000, 60000, 60500, 60500));

  odb::dbMaster* bare_bump = tst::makeMaster(
      lib_, "BARE_BUMP", 2000, 2000, {}, odb::dbMasterType::COVER_BUMP);
  odb::dbNet* net_e = odb::dbNet::create(block_, "net_e");
  odb::dbInst* bare_inst = placeInst(bare_bump, "bb0", {70000, 70000});
  icewall_->assignBump(bare_inst, net_e);
  EXPECT_EQ(block_->findBTerm("net_e"), nullptr);

  // PAD-0034: BTerm creation fails when another net already owns a BTerm with
  // the same name as net_dup.
  odb::dbNet* net_owner = odb::dbNet::create(block_, "net_owner");
  odb::dbBTerm::create(net_owner, "net_dup");
  odb::dbNet* net_dup = odb::dbNet::create(block_, "net_dup");
  odb::dbInst* bump_dup = placeInst(bump_master_, "bump_dup", {80000, 10000});
  EXPECT_LOGGER_ERROR(icewall_->assignBump(bump_dup, net_dup), "PAD-0034");
}

TEST_F(ICeWallTest, MakeBTermPinsFromBumpsHappyPathAndAllSkipWarnings)
{
  // Null block -> PAD-0123.
  EXPECT_LOGGER_ERROR(icewall_->makeBTermPinsFromBumps(nullptr), "PAD-0123");

  // 1) Happy path: single bump on signal net -> gets BPin copied from bump.
  odb::dbNet* n_ok = odb::dbNet::create(block_, "n_ok");
  odb::dbBTerm* bt_ok = odb::dbBTerm::create(n_ok, "bt_ok");
  odb::dbInst* b_ok = placeInst(bump_master_, "b_ok", {10000, 20000});
  b_ok->findITerm("PAD")->connect(n_ok);

  // 2) Already has a BPin -> skipped.
  odb::dbNet* n_existing = odb::dbNet::create(block_, "n_existing");
  odb::dbBTerm* bt_existing = odb::dbBTerm::create(n_existing, "bt_existing");
  odb::dbBPin* pre_pin = odb::dbBPin::create(bt_existing);
  odb::dbBox::create(pre_pin, m3_, 0, 0, 500, 500);

  // 3) Supply net -> skipped silently.
  odb::dbNet* n_vdd = odb::dbNet::create(block_, "VDD");
  n_vdd->setSigType(odb::dbSigType::POWER);
  odb::dbBTerm* bt_vdd = odb::dbBTerm::create(n_vdd, "VDD");

  // 4) Disconnected BTerm (no net) -> warns PAD-0124.
  odb::dbNet* n_tmp = odb::dbNet::create(block_, "n_tmp");
  odb::dbBTerm* bt_nonet = odb::dbBTerm::create(n_tmp, "bt_nonet");
  bt_nonet->disconnect();

  // 5) Multiple bumps on same net -> warns PAD-0125.
  odb::dbNet* n_multi = odb::dbNet::create(block_, "n_multi");
  odb::dbBTerm* bt_multi = odb::dbBTerm::create(n_multi, "bt_multi");
  placeInst(bump_master_, "b_m0", {20000, 20000})
      ->findITerm("PAD")
      ->connect(n_multi);
  placeInst(bump_master_, "b_m1", {30000, 20000})
      ->findITerm("PAD")
      ->connect(n_multi);

  // 6) No bump on net (only a pad) -> warns PAD-0121.
  odb::dbNet* n_nobump = odb::dbNet::create(block_, "n_nobump");
  odb::dbBTerm* bt_nobump = odb::dbBTerm::create(n_nobump, "bt_nobump");
  placeInst(pad_master_, "p_nb", {40000, 0})
      ->findITerm("PAD")
      ->connect(n_nobump);

  // 7) Single bump with no pin geometry -> warns PAD-0122.
  odb::dbMaster* no_geom_bump = tst::makeMaster(
      lib_,
      "NO_GEOM_BUMP",
      2000,
      2000,
      {{.name = "PAD", .io_type = odb::dbIoType::INOUT, .layer = nullptr}},
      odb::dbMasterType::COVER_BUMP);
  odb::dbNet* n_nogeom = odb::dbNet::create(block_, "n_nogeom");
  odb::dbBTerm* bt_nogeom = odb::dbBTerm::create(n_nogeom, "bt_nogeom");
  placeInst(no_geom_bump, "b_ng", {50000, 20000})
      ->findITerm("PAD")
      ->connect(n_nogeom);

  // 8) Single bump connected twice via 2 ITerms on the same net must NOT be
  //    flagged as multiple bumps (PAD-0125) and receives a BPin cleanly.
  odb::dbMaster* two_iterm_bump
      = tst::makeMaster(lib_,
                        "BUMP_2ITERM",
                        2000,
                        2000,
                        {
                            {
                                .name = "P0",
                                .io_type = odb::dbIoType::INOUT,
                                .layer = m3_,
                                .rect = {0, 0, 2000, 2000},
                            },
                            {
                                .name = "P1",
                                .io_type = odb::dbIoType::INOUT,
                                .layer = m3_,
                                .rect = {0, 0, 2000, 2000},
                            },
                        },
                        odb::dbMasterType::COVER_BUMP);
  odb::dbNet* n_2it = odb::dbNet::create(block_, "n_2it");
  odb::dbBTerm* bt_2it = odb::dbBTerm::create(n_2it, "bt_2it");
  odb::dbInst* b_2it = placeInst(two_iterm_bump, "b_2it", {60000, 20000});
  b_2it->findITerm("P0")->connect(n_2it);
  b_2it->findITerm("P1")->connect(n_2it);

  const std::string log
      = captureLog([&] { icewall_->makeBTermPinsFromBumps(block_); });

  ASSERT_EQ(bt_ok->getBPins().size(), 1);
  EXPECT_EQ(bt_ok->getBPins().begin()->getBBox(),
            odb::Rect(10000, 20000, 12000, 22000));
  ASSERT_EQ(bt_2it->getBPins().size(), 1);
  EXPECT_EQ(bt_2it->getBPins().begin()->getBBox(),
            odb::Rect(60000, 20000, 62000, 22000));
  EXPECT_EQ(bt_existing->getBPins().size(), 1);
  EXPECT_TRUE(bt_vdd->getBPins().empty());
  EXPECT_TRUE(bt_nonet->getBPins().empty());
  EXPECT_TRUE(bt_multi->getBPins().empty());
  EXPECT_TRUE(bt_nobump->getBPins().empty());
  EXPECT_TRUE(bt_nogeom->getBPins().empty());

  EXPECT_NE(log.find("PAD-0124"), std::string::npos);
  EXPECT_NE(log.find("PAD-0125"), std::string::npos);
  EXPECT_NE(log.find("PAD-0121"), std::string::npos);
  EXPECT_NE(log.find("PAD-0122"), std::string::npos);
}

TEST_F(ICeWallTest, FakeSiteIORowsDifferentSitesRotationsRingIndexAndRemove)
{
  // makeFakeSite creates FAKE_IO lib once and reuses it.
  icewall_->makeFakeSite("FAKE_A", 2000, 8000);
  icewall_->makeFakeSite("FAKE_B", 3000, 8000);
  odb::dbLib* fake_lib = getDb()->findLib("FAKE_IO");
  ASSERT_NE(fake_lib, nullptr);
  odb::dbSite* fake_a = fake_lib->findSite("FAKE_A");
  ASSERT_NE(fake_a, nullptr);
  EXPECT_EQ(fake_a->getWidth(), 2000);
  EXPECT_EQ(fake_a->getHeight(), 8000);
  EXPECT_EQ(fake_a->getClass(), odb::dbSiteClass::PAD);
  EXPECT_NE(fake_lib->findSite("FAKE_B"), nullptr);

  // Null site guards: PAD-0014, PAD-0015, PAD-0016.
  EXPECT_LOGGER_ERROR(icewall_->makeIORow(nullptr,
                                          v_site_,
                                          c_site_,
                                          0,
                                          0,
                                          0,
                                          0,
                                          odb::dbOrientType::R0,
                                          odb::dbOrientType::R0,
                                          odb::dbOrientType::R0,
                                          -1),
                      "PAD-0014");
  EXPECT_LOGGER_ERROR(icewall_->makeIORow(h_site_,
                                          nullptr,
                                          c_site_,
                                          0,
                                          0,
                                          0,
                                          0,
                                          odb::dbOrientType::R0,
                                          odb::dbOrientType::R0,
                                          odb::dbOrientType::R0,
                                          -1),
                      "PAD-0015");
  EXPECT_LOGGER_ERROR(icewall_->makeIORow(h_site_,
                                          v_site_,
                                          nullptr,
                                          0,
                                          0,
                                          0,
                                          0,
                                          odb::dbOrientType::R0,
                                          odb::dbOrientType::R0,
                                          odb::dbOrientType::R0,
                                          -1),
                      "PAD-0016");

  // Same H/V site (ring_index = -1): West gets MXR90, East gets R90.
  makeDefaultRing(-1);
  ASSERT_NE(icewall_->findRow("IO_NORTH"), nullptr);
  ASSERT_NE(icewall_->findRow("IO_SOUTH"), nullptr);
  ASSERT_NE(icewall_->findRow("IO_EAST"), nullptr);
  ASSERT_NE(icewall_->findRow("IO_WEST"), nullptr);
  EXPECT_EQ(icewall_->findRow("IO_WEST")->getOrient(),
            odb::dbOrientType::MXR90);
  EXPECT_EQ(icewall_->findRow("IO_EAST")->getOrient(), odb::dbOrientType::R90);
  EXPECT_EQ(icewall_->findRow("IO_NORTH")->getOrient(), odb::dbOrientType::MX);
  EXPECT_EQ(icewall_->findRow("IO_SOUTH")->getOrient(), odb::dbOrientType::R0);
  EXPECT_EQ(icewall_->findRow("NON_EXISTENT"), nullptr);

  // Distinct H/V sites (H is 10000x1000 for East/West without R90, V is
  // 1000x10000 for North/South) with custom rotations and ring_index = 1:
  // West base is R0 (concat R180 -> R180), East base is MY (concat R180 -> MX).
  odb::dbSite* wide_h_site = makeSite("IO_SITE_H_WIDE", 10000, 1000);
  icewall_->makeIORow(wide_h_site,
                      v_site_,
                      c_site_,
                      2000,
                      2000,
                      2000,
                      2000,
                      odb::dbOrientType::R180,
                      odb::dbOrientType::R0,
                      odb::dbOrientType::R90,
                      1);
  ASSERT_NE(icewall_->findRow("IO_WEST_1"), nullptr);
  ASSERT_NE(icewall_->findRow("IO_EAST_1"), nullptr);
  ASSERT_NE(icewall_->findRow("IO_CORNER_NORTH_WEST_1"), nullptr);
  EXPECT_EQ(icewall_->findRow("IO_WEST_1")->getOrient(),
            odb::dbOrientType::R180);
  EXPECT_EQ(icewall_->findRow("IO_EAST_1")->getOrient(), odb::dbOrientType::MX);

  // ring_index = 0 must append "_0" suffix (ring_index < 0 omits suffix).
  makeDefaultRing(0);
  EXPECT_NE(icewall_->findRow("IO_NORTH_0"), nullptr);
  EXPECT_NE(icewall_->findRow("IO_SOUTH_0"), nullptr);

  // Non-IO row is preserved when removeIORows() runs.
  odb::dbSite* core_site
      = makeSite("CORE_SITE", 1000, 2000, odb::dbSiteClass::CORE);
  makeRow("CORE_ROW_0",
          core_site,
          {20000, 20000},
          odb::dbOrientType::R0,
          odb::dbRowDir::HORIZONTAL,
          10,
          1000);
  icewall_->removeIORows();
  EXPECT_EQ(icewall_->findRow("IO_NORTH"), nullptr);
  EXPECT_EQ(icewall_->findRow("IO_WEST_1"), nullptr);
  EXPECT_NE(icewall_->findRow("CORE_ROW_0"), nullptr);
}

TEST_F(ICeWallTest, PlaceCornerCreatesReusesAndSkipsOverlaps)
{
  EXPECT_LOGGER_ERROR(icewall_->placeCorner(nullptr, -1), "PAD-0028");
  EXPECT_LOGGER_ERROR(icewall_->placeCorner(corner_master_, -1), "PAD-0013");

  makeDefaultRing(-1);

  // Place a blockage in SW corner [0, 0]-[10000, 10000] to test PAD-0045
  // (destroying newly created corner inst), and a pre-existing corner inst in
  // SE corner [90000, 0]-[100000, 10000] with a blockage to test PAD-0046
  // (leaving pre-existing inst UNPLACED).
  odb::dbBlockage::create(block_, 0, 0, 5000, 5000);
  odb::dbBlockage::create(block_, 92000, 0, 98000, 5000);
  odb::dbInst* pre_se = odb::dbInst::create(
      block_, corner_master_, "IO_CORNER_SOUTH_EAST_INST");

  const std::string log
      = captureLog([&] { icewall_->placeCorner(corner_master_, -1); });

  odb::dbInst* nw = block_->findInst("IO_CORNER_NORTH_WEST_INST");
  odb::dbInst* ne = block_->findInst("IO_CORNER_NORTH_EAST_INST");
  ASSERT_NE(nw, nullptr);
  ASSERT_NE(ne, nullptr);
  EXPECT_EQ(nw->getMaster(), corner_master_);
  EXPECT_EQ(nw->getOrient(),
            icewall_->findRow("IO_CORNER_NORTH_WEST")->getOrient());
  EXPECT_EQ(nw->getBBox()->getBox(),
            icewall_->findRow("IO_CORNER_NORTH_WEST")->getBBox());
  EXPECT_EQ(nw->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
  EXPECT_EQ(ne->getMaster(), corner_master_);
  EXPECT_EQ(ne->getOrient(),
            icewall_->findRow("IO_CORNER_NORTH_EAST")->getOrient());
  EXPECT_EQ(ne->getBBox()->getBox(),
            icewall_->findRow("IO_CORNER_NORTH_EAST")->getBBox());
  EXPECT_EQ(ne->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
  EXPECT_EQ(block_->findInst("IO_CORNER_SOUTH_WEST_INST"),
            nullptr);  // destroyed
  EXPECT_EQ(pre_se->getPlacementStatus(), odb::dbPlacementStatus::UNPLACED);
  EXPECT_NE(log.find("PAD-0045"), std::string::npos);
  EXPECT_NE(log.find("PAD-0046"), std::string::npos);

  // Calling again reuses existing NW/NE instances cleanly (no duplicates).
  const size_t inst_count_before = block_->getInsts().size();
  icewall_->placeCorner(corner_master_, -1);
  EXPECT_EQ(block_->getInsts().size(), inst_count_before);
  EXPECT_EQ(nw->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
  EXPECT_EQ(ne->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
}

TEST_F(ICeWallTest, PlacePadGuardsCreationReuseAndMirrorOnAllSiteShapes)
{
  makeDefaultRing(-1);
  odb::dbRow* south = icewall_->findRow("IO_SOUTH");
  odb::dbRow* west = icewall_->findRow("IO_WEST");

  // Missing inst with null master -> PAD-0018.
  EXPECT_LOGGER_ERROR(
      icewall_->placePad(nullptr, "missing", south, 20000, false), "PAD-0018");
  // Null row -> PAD-0019.
  EXPECT_LOGGER_ERROR(
      icewall_->placePad(pad_master_, "p_norow", nullptr, 0, false),
      "PAD-0019");
  // Unrecognized row name -> PAD-0029.
  odb::dbRow* bad_row = makeRow("BAD_ROW",
                                h_site_,
                                {10000, 0},
                                odb::dbOrientType::R0,
                                odb::dbRowDir::HORIZONTAL,
                                10,
                                1000);
  EXPECT_LOGGER_ERROR(
      icewall_->placePad(pad_master_, "p_bad", bad_row, 10000, false),
      "PAD-0029");

  // Create new pad with mirror on South (MY) and North (MY concat MX == R180).
  icewall_->placePad(pad_master_, "ps0", south, 20000, /*mirror=*/true);
  odb::dbInst* ps0 = block_->findInst("ps0");
  ASSERT_NE(ps0, nullptr);
  EXPECT_EQ(ps0->getOrient(), odb::dbOrientType::MY);

  odb::dbRow* north = icewall_->findRow("IO_NORTH");
  icewall_->placePad(pad_master_, "pn0", north, 20000, /*mirror=*/true);
  EXPECT_EQ(block_->findInst("pn0")->getOrient(), odb::dbOrientType::R180);

  // Reuse pre-existing unplaced instance with null master, and verify
  // mismatched master triggers PAD-0118.
  odb::dbInst* ps_pre = odb::dbInst::create(block_, pad_master_, "ps_pre");
  icewall_->placePad(nullptr, "ps_pre", south, 30000, /*mirror=*/false);
  EXPECT_EQ(ps_pre->getOrient(), odb::dbOrientType::R0);
  EXPECT_EQ(ps_pre->getBBox()->xMin(), 30000);

  odb::dbMaster* other_pad
      = makePadMaster("OTHER_PAD", m3_, {0, 0, 1000, 1000}, 4000, 10000);
  EXPECT_LOGGER_ERROR(icewall_->placePad(other_pad, "ps0", south, 40000, false),
                      "PAD-0118");

  // Mirror on West when site height >= width (h_site_ is 1000x10000) -> MY
  // concatenated with MXR90.
  icewall_->placePad(pad_master_, "pw_tall", west, 20000, /*mirror=*/true);
  odb::dbTransform exp_tall(odb::dbOrientType::MY);
  exp_tall.concat(west->getOrient());
  EXPECT_EQ(block_->findInst("pw_tall")->getOrient(), exp_tall.getOrient());

  // Mirror on West when site height < width (wide horizontal site 10000x1000)
  // -> MX concatenated with row orient.
  odb::dbSite* wide_site = makeSite("WIDE_H", 10000, 1000);
  odb::dbRow* west_wide = makeRow("IO_WEST_2",
                                  wide_site,
                                  {0, 10000},
                                  odb::dbOrientType::R0,
                                  odb::dbRowDir::VERTICAL,
                                  80,
                                  1000);
  odb::dbMaster* wide_pad
      = makePadMaster("WIDE_PAD", m3_, {0, 0, 1000, 1000}, 10000, 4000);
  icewall_->placePad(wide_pad, "pw_wide", west_wide, 30000, /*mirror=*/true);
  EXPECT_EQ(block_->findInst("pw_wide")->getOrient(), odb::dbOrientType::MX);

  // Mirror on West when site height == width (square 4000x4000) takes the
  // non-strictly-shorter branch (MY concatenated with row orient R0 -> MY).
  odb::dbSite* sq_site = makeSite("SQ_SITE", 4000, 4000);
  odb::dbRow* west_sq = makeRow("IO_WEST_3",
                                sq_site,
                                {0, 10000},
                                odb::dbOrientType::R0,
                                odb::dbRowDir::VERTICAL,
                                20,
                                4000);
  odb::dbMaster* sq_pad
      = makePadMaster("SQ_PAD", m3_, {0, 0, 1000, 1000}, 4000, 4000);
  icewall_->placePad(sq_pad, "pw_sq", west_sq, 50000, /*mirror=*/true);
  EXPECT_EQ(block_->findInst("pw_sq")->getOrient(), odb::dbOrientType::MY);
}

TEST_F(ICeWallTest, PlacePadsWidthOverflowStrategiesAndFallbacks)
{
  makeDefaultRing(-1);
  odb::dbRow* south = icewall_->findRow("IO_SOUTH");  // width 80000
  odb::dbRow* west = icewall_->findRow("IO_WEST");    // height 80000

  // Too wide for row -> PAD-0040 (horizontal and vertical).
  odb::dbMaster* giant
      = makePadMaster("GIANT", m3_, {0, 0, 1000, 1000}, 50000, 10000);
  odb::dbInst* g0 = odb::dbInst::create(block_, giant, "g0");
  odb::dbInst* g1 = odb::dbInst::create(block_, giant, "g1");
  EXPECT_LOGGER_ERROR(
      icewall_->placePads({g0, g1}, south, PlacementStrategy::UNIFORM),
      "PAD-0040");
  EXPECT_LOGGER_ERROR(
      icewall_->placePads({g0, g1}, west, PlacementStrategy::UNIFORM),
      "PAD-0040");

  // BUMP_ALIGNED with only supply-net bump connections (ignored) warns PAD-0009
  // and falls back to UNIFORM.
  odb::dbNet* vdd = odb::dbNet::create(block_, "VDD");
  vdd->setSigType(odb::dbSigType::POWER);
  odb::dbInst* p0 = odb::dbInst::create(block_, pad_master_, "p0");
  odb::dbInst* p1 = odb::dbInst::create(block_, pad_master_, "p1");
  p0->findITerm("PAD")->connect(vdd);
  placeInst(bump_master_, "b_vdd", {20000, 30000})
      ->findITerm("PAD")
      ->connect(vdd);

  const std::string warn_log = captureLog([&] {
    icewall_->placePads({p0, p1}, south, PlacementStrategy::BUMP_ALIGNED);
  });
  EXPECT_NE(warn_log.find("PAD-0009"), std::string::npos);
  EXPECT_EQ(p0->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
  EXPECT_EQ(p1->getPlacementStatus(), odb::dbPlacementStatus::FIRM);

  // Clean up p0, p1 and test DEFAULT -> BUMP_ALIGNED (signal bump), LINEAR,
  // and PLACER modes.
  odb::dbInst::destroy(p0);
  odb::dbInst::destroy(p1);

  odb::dbNet* sig = odb::dbNet::create(block_, "sig_bump");
  placeInst(bump_master_, "b_sig", {39000, 30000})
      ->findITerm("PAD")
      ->connect(sig);
  odb::dbInst* s0 = odb::dbInst::create(block_, pad_master_, "s0");
  s0->findITerm("PAD")->connect(sig);
  icewall_->placePads({s0}, south, PlacementStrategy::DEFAULT);
  // Centered on bump at xCenter=40000 -> [38000, 42000].
  EXPECT_EQ(s0->getBBox()->xMin(), 38000);

  // LINEAR on West row.
  odb::dbInst* w0 = odb::dbInst::create(block_, pad_master_, "w0");
  odb::dbInst* w1 = odb::dbInst::create(block_, pad_master_, "w1");
  icewall_->placePads({w0, w1}, west, PlacementStrategy::LINEAR);
  EXPECT_EQ(w0->getBBox()->yMin(), 10000);
  EXPECT_EQ(w1->getBBox()->yMin(), 14000);

  // PLACER on North row.
  odb::dbRow* north = icewall_->findRow("IO_NORTH");
  odb::dbInst* n0 = odb::dbInst::create(block_, pad_master_, "n0");
  odb::dbInst* n1 = odb::dbInst::create(block_, pad_master_, "n1");
  icewall_->placePads({n0, n1}, north, PlacementStrategy::PLACER);
  EXPECT_EQ(n0->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
  EXPECT_EQ(n1->getPlacementStatus(), odb::dbPlacementStatus::FIRM);

  // Empty instance list is a clean no-op across strategies.
  odb::dbRow* east = icewall_->findRow("IO_EAST");
  const size_t inst_count_before = block_->getInsts().size();
  icewall_->placePads({}, east, PlacementStrategy::UNIFORM);
  icewall_->placePads({}, east, PlacementStrategy::LINEAR);
  icewall_->placePads({}, east, PlacementStrategy::PLACER);
  EXPECT_EQ(block_->getInsts().size(), inst_count_before);

  // Exact-fit boundary: total_width == row_width (2 * 40000 == 80000) succeeds.
  odb::dbMaster* half_row
      = makePadMaster("HALF_ROW", m3_, {0, 0, 1000, 1000}, 40000, 10000);
  odb::dbInst* e0 = odb::dbInst::create(block_, half_row, "e_fit0");
  odb::dbInst* e1 = odb::dbInst::create(block_, half_row, "e_fit1");
  icewall_->placePads({e0, e1}, east, PlacementStrategy::UNIFORM);
  EXPECT_EQ(e0->getBBox()->getBox(), odb::Rect(90000, 10000, 100000, 50000));
  EXPECT_EQ(e1->getBBox()->getBox(), odb::Rect(90000, 50000, 100000, 90000));
}

TEST_F(ICeWallTest, PlaceAndRemoveFillerGreedyOverlappingAndErrorPaths)
{
  makeDefaultRing(-1);
  odb::dbRow* south = icewall_->findRow("IO_SOUTH");
  odb::dbRow* west = icewall_->findRow("IO_WEST");

  EXPECT_LOGGER_ERROR(icewall_->placeFiller({}, nullptr), "PAD-0020");
  EXPECT_LOGGER_ERROR(icewall_->removeFiller(nullptr), "PAD-0021");

  odb::dbMaster* fill_1 = tst::makeMaster(
      lib_, "FILL_1", 1000, 10000, {}, odb::dbMasterType::PAD_SPACER);
  odb::dbMaster* fill_2 = tst::makeMaster(
      lib_, "FILL_2", 2000, 10000, {}, odb::dbMasterType::PAD_SPACER);
  odb::dbMaster* fill_5 = tst::makeMaster(
      lib_, "FILL_5", 5000, 10000, {}, odb::dbMasterType::PAD_SPACER);

  // Place a pad at x=23000 (gap of 13000 on left, 63000 on right) plus a
  // cover bump over the row (must be ignored by getPadInstsInRow).
  icewall_->placePad(pad_master_, "p_mid", south, 23000, false);
  placeInst(bump_master_, "b_over_row", {30000, 2000});

  auto count_fillers = [this](odb::dbRow* row) {
    const std::string prefix = "IO_FILL_" + row->getName() + "_";
    int count = 0;
    for (odb::dbInst* inst : block_->getInsts()) {
      if (inst->getName().starts_with(prefix)) {
        count++;
      }
    }
    return count;
  };

  auto verify_row_filled = [this](odb::dbRow* row, bool allow_overlap) {
    const bool horiz = row->getDirection() == odb::dbRowDir::HORIZONTAL;
    const odb::Rect row_box = row->getBBox();
    const std::string prefix = "IO_FILL_" + row->getName() + "_";
    std::vector<std::pair<int, int>> spans;
    int filler_count = 0;
    for (odb::dbInst* inst : block_->getInsts()) {
      if (!inst->isFixed() || inst->getMaster()->isCover()) {
        continue;
      }
      const odb::Rect box = inst->getBBox()->getBox();
      if (!row_box.overlaps(box)) {
        continue;
      }
      if (inst->getName().starts_with(prefix)) {
        filler_count++;
        EXPECT_EQ(inst->getOrient(), row->getOrient());
      }
      spans.emplace_back(horiz ? box.xMin() : box.yMin(),
                         horiz ? box.xMax() : box.yMax());
    }
    ASSERT_GT(filler_count, 0);
    std::ranges::sort(spans);
    const int row_lo = horiz ? row_box.xMin() : row_box.yMin();
    const int row_hi = horiz ? row_box.xMax() : row_box.yMax();
    EXPECT_EQ(spans.front().first, row_lo);
    int covered = spans.front().second;
    for (size_t i = 1; i < spans.size(); ++i) {
      EXPECT_LE(spans[i].first, covered) << "Gap in row " << row->getName();
      if (!allow_overlap) {
        EXPECT_EQ(spans[i].first, covered)
            << "Unexpected overlap in row " << row->getName();
      }
      covered = std::max(covered, spans[i].second);
    }
    EXPECT_GE(covered, row_hi);
    if (!allow_overlap) {
      EXPECT_EQ(covered, row_hi);
    }
  };

  // 1) Empty filler list and gap of 13 sites with only fill_2 -> PAD-0030.
  EXPECT_LOGGER_ERROR(icewall_->placeFiller({}, south), "PAD-0030");
  EXPECT_LOGGER_ERROR(icewall_->placeFiller({fill_2}, south), "PAD-0030");
  icewall_->removeFiller(south);
  EXPECT_EQ(count_fillers(south), 0);

  // 2) Allowing fill_2 in overlapping_masters fills the odd 13-site gap and
  //    63-site right gap completely (7 + 32 = 39 fill_2 instances).
  icewall_->placeFiller({fill_2, nullptr}, south, {fill_2});
  EXPECT_EQ(count_fillers(south), 39);
  verify_row_filled(south, /*allow_overlap=*/true);
  icewall_->removeFiller(south);
  EXPECT_EQ(count_fillers(south), 0);
  EXPECT_NE(block_->findInst("p_mid"), nullptr);

  // 3) Greedy multi-width fill on horizontal South row (13 = 5+5+2+1 -> 4,
  //    63 = 12*5 + 2 + 1 -> 14 => 18 fillers) and vertical West row (10 = 2*5,
  //    66 = 13*5 + 1 => 16 fillers), with zero gaps and zero overlaps.
  icewall_->placeFiller({fill_1, fill_5, fill_2}, south);
  EXPECT_EQ(count_fillers(south), 18);
  verify_row_filled(south, /*allow_overlap=*/false);

  icewall_->placePad(pad_master_, "p_west", west, 20000, false);
  icewall_->placeFiller({fill_5, fill_2, fill_1}, west);
  EXPECT_EQ(count_fillers(west), 16);
  verify_row_filled(west, /*allow_overlap=*/false);

  // Removing South fillers deletes all 18 South fillers while preserving all
  // 16 West fillers.
  icewall_->removeFiller(south);
  EXPECT_EQ(count_fillers(south), 0);
  EXPECT_EQ(count_fillers(west), 16);

  // 4) Non-site-aligned pad creating a gap not divisible by site_width (1000)
  //    triggers PAD-0026.
  odb::dbRow* east = icewall_->findRow("IO_EAST");
  odb::dbInst* misaligned
      = odb::dbInst::create(block_, pad_master_, "misaligned");
  misaligned->setOrient(odb::dbOrientType::R90);
  misaligned->setLocation(90000, 10500);
  misaligned->setPlacementStatus(odb::dbPlacementStatus::FIRM);
  ASSERT_EQ(misaligned->getBBox()->yMin(), 10500);
  EXPECT_LOGGER_ERROR(icewall_->placeFiller({fill_1}, east), "PAD-0026");
}

TEST_F(ICeWallTest, PlaceBondPadsErrorsTransformAndConnection)
{
  EXPECT_LOGGER_ERROR(icewall_->placeBondPads(nullptr, {}), "PAD-0027");
  EXPECT_LOGGER_ERROR(icewall_->placeBondPads(pad_master_, {}), "PAD-0011");

  // Bond master with no routing layer (only cut layer) -> PAD-0032.
  odb::dbMaster* no_route_bond
      = tst::makeMaster(lib_,
                        "BOND_CUT_ONLY",
                        2000,
                        2000,
                        {
                            {
                                .name = "BP",
                                .io_type = odb::dbIoType::INOUT,
                                .layer = stack_.cut(1),
                                .rect = {0, 0, 1000, 1000},
                            },
                        },
                        odb::dbMasterType::COVER);
  EXPECT_LOGGER_ERROR(icewall_->placeBondPads(no_route_bond, {}), "PAD-0032");

  // Valid COVER bondpad with M3 and M2 pins (M3 added before M2 so reverse box
  // iteration visits M2 first and upgrades bond_layer to M3) plus a via box.
  odb::dbMaster* bond = odb::dbMaster::create(lib_, "BONDPAD");
  bond->setType(odb::dbMasterType::COVER);
  bond->setWidth(2000);
  bond->setHeight(2000);
  odb::dbMTerm* bond_mterm = odb::dbMTerm::create(
      bond, "BP", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
  odb::dbMPin* bond_mpin = odb::dbMPin::create(bond_mterm);
  odb::dbBox::create(bond_mpin, m3_, 0, 0, 2000, 2000);
  odb::dbBox::create(bond_mpin, via(2), 1000, 1000);
  odb::dbBox::create(bond_mpin, m2_, 200, 200, 1800, 1800);
  bond->setFrozen();

  odb::dbNet* sig = odb::dbNet::create(block_, "bond_sig");
  odb::dbInst* fixed_pad = placeInst(pad_master_, "p_fix", {20000, 0});
  fixed_pad->findITerm("PAD")->connect(sig);
  odb::dbInst* unconn_pad = placeInst(pad_master_, "p_unconn", {30000, 0});
  odb::dbInst* unfixed_pad = placeInst(pad_master_,
                                       "p_unfix",
                                       {40000, 0},
                                       odb::dbOrientType::R0,
                                       odb::dbPlacementStatus::PLACED);

  // Offset (1000, 4000) aligns BONDPAD [0,0]-[2000,2000] directly onto
  // IO_PAD's M3 pin [1000,4000]-[3000,6000].
  icewall_->placeBondPads(bond,
                          {nullptr, unfixed_pad, unconn_pad, fixed_pad},
                          odb::dbOrientType::R0,
                          {1000, 4000},
                          "BP_");

  EXPECT_EQ(block_->findInst("BP_p_unfix"), nullptr);  // unfixed skipped
  ASSERT_NE(block_->findInst("BP_p_unconn"), nullptr);
  odb::dbInst* bp_fix = block_->findInst("BP_p_fix");
  ASSERT_NE(bp_fix, nullptr);
  EXPECT_EQ(bp_fix->getOrigin(), odb::Point(21000, 4000));
  EXPECT_EQ(bp_fix->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
  EXPECT_EQ(bp_fix->findITerm("BP")->getNet(), sig);
  odb::dbBTerm* bt = block_->findBTerm("bond_sig");
  ASSERT_NE(bt, nullptr);
  EXPECT_EQ(bt->getBPins().begin()->getBBox(),
            odb::Rect(21000, 4000, 23000, 6000));
}

TEST_F(ICeWallTest, PlaceTerminalsFiltersNonTopLayerErrorAndAllowFlag)
{
  odb::dbMaster* core_cell
      = tst::makeMaster(lib_,
                        "CORE_BUF",
                        2000,
                        2000,
                        {
                            {
                                .name = "A",
                                .io_type = odb::dbIoType::INPUT,
                                .layer = m3_,
                                .rect = {0, 0, 1000, 1000},
                            },
                        },
                        odb::dbMasterType::CORE);
  odb::dbMaster* m2_pad
      = makePadMaster("PAD_M2", m2_, {0, 0, 2000, 2000}, 4000, 10000);
  odb::dbMaster* nogeom_pad = tst::makeMaster(
      lib_,
      "PAD_NOGEOM",
      4000,
      10000,
      {{.name = "PAD", .io_type = odb::dbIoType::INOUT, .layer = nullptr}},
      odb::dbMasterType::PAD);

  auto [n_core, n_unfix, n_m3, n_m2, n_ng]
      = makeNets(block_, "n_core", "n_unfix", "n_m3", "n_m2", "n_ng");

  odb::dbInst* i_core = placeInst(core_cell, "i_core", {0, 0});
  i_core->findITerm("A")->connect(n_core);
  odb::dbInst* i_unfix = placeInst(pad_master_,
                                   "i_unfix",
                                   {10000, 0},
                                   odb::dbOrientType::R0,
                                   odb::dbPlacementStatus::PLACED);
  i_unfix->findITerm("PAD")->connect(n_unfix);
  odb::dbInst* i_unconn = placeInst(pad_master_, "i_unconn", {20000, 0});
  odb::dbInst* i_m3 = placeInst(pad_master_, "i_m3", {30000, 0});
  i_m3->findITerm("PAD")->connect(n_m3);
  odb::dbInst* i_m2 = placeInst(m2_pad, "i_m2", {40000, 0});
  i_m2->findITerm("PAD")->connect(n_m2);
  odb::dbInst* i_ng = placeInst(nogeom_pad, "i_ng", {50000, 0});
  i_ng->findITerm("PAD")->connect(n_ng);

  // Skips nullptr, core, unfixed, unconnected; creates BTerm on M3 for i_m3.
  icewall_->placeTerminals(
      {
          nullptr,
          i_core->findITerm("A"),
          i_unfix->findITerm("PAD"),
          i_unconn->findITerm("PAD"),
          i_m3->findITerm("PAD"),
      },
      /*allow_non_top_layer=*/false);
  EXPECT_EQ(block_->findBTerm("n_core"), nullptr);
  EXPECT_EQ(block_->findBTerm("n_unfix"), nullptr);
  ASSERT_NE(block_->findBTerm("n_m3"), nullptr);
  EXPECT_EQ(block_->findBTerm("n_m3")->getBPins().begin()->getBBox(),
            odb::Rect(31000, 4000, 33000, 6000));

  // No pin shape -> PAD-0115.
  EXPECT_LOGGER_ERROR(icewall_->placeTerminals({i_ng->findITerm("PAD")}, true),
                      "PAD-0115");

  // Non-top layer (M2 when M3 is top): rejected when allow_non_top_layer=false
  // (PAD-0120), accepted when allow_non_top_layer=true.
  EXPECT_LOGGER_ERROR(icewall_->placeTerminals({i_m2->findITerm("PAD")}, false),
                      "PAD-0120");
  icewall_->placeTerminals({i_m2->findITerm("PAD")}, true);
  odb::dbBTerm* bt_m2 = block_->findBTerm("n_m2");
  ASSERT_NE(bt_m2, nullptr);
  EXPECT_EQ((*bt_m2->getBPins().begin()->getBoxes().begin())->getTechLayer(),
            m2_);

  // Multi-layer pad pin with via box (null layer), M3, and M1 to verify
  // placeTerminals ignores null-layer and lower-level boxes.
  odb::dbMaster* ml_pad = odb::dbMaster::create(lib_, "PAD_ML");
  ml_pad->setType(odb::dbMasterType::PAD);
  ml_pad->setWidth(4000);
  ml_pad->setHeight(10000);
  odb::dbMTerm* multilayer_mterm = odb::dbMTerm::create(
      ml_pad, "PAD", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
  odb::dbMPin* multilayer_mpin = odb::dbMPin::create(multilayer_mterm);
  odb::dbBox::create(multilayer_mpin, m1_, 0, 0, 1000, 1000);
  odb::dbBox::create(multilayer_mpin, via(1), 1000, 1000);
  odb::dbBox::create(multilayer_mpin, m3_, 1000, 4000, 3000, 6000);
  ml_pad->setFrozen();
  odb::dbNet* n_ml = odb::dbNet::create(block_, "n_ml");
  odb::dbInst* i_ml = placeInst(ml_pad, "i_ml", {60000, 0});
  i_ml->findITerm("PAD")->connect(n_ml);
  icewall_->placeTerminals({i_ml->findITerm("PAD")}, false);
  ASSERT_NE(block_->findBTerm("n_ml"), nullptr);
  EXPECT_EQ(block_->findBTerm("n_ml")->getBPins().begin()->getBBox(),
            odb::Rect(61000, 4000, 63000, 6000));

  // Empty iterms list and connectByAbutment with no IO rows leave DB unchanged.
  const size_t bterm_count_before = block_->getBTerms().size();
  const size_t net_count_before = block_->getNets().size();
  icewall_->placeTerminals({}, false);
  icewall_->connectByAbutment();
  EXPECT_EQ(block_->getBTerms().size(), bterm_count_before);
  EXPECT_EQ(block_->getNets().size(), net_count_before);
}

TEST_F(ICeWallTest,
       ConnectByAbutmentPropagatesCreatesRingDestroysSingleAndDetectsShorts)
{
  makeDefaultRing(-1);
  odb::dbRow* south = icewall_->findRow("IO_SOUTH");

  // Pad with full-width horizontal rail pins: VDD on M2 [0,2000]-[4000,3000]
  // and RING on M1 [0,5000]-[4000,6000].
  odb::dbMaster* abut_pad
      = tst::makeMaster(lib_,
                        "ABUT_PAD",
                        4000,
                        10000,
                        {
                            {
                                .name = "VDD",
                                .io_type = odb::dbIoType::INOUT,
                                .layer = m2_,
                                .rect = {0, 2000, 4000, 3000},
                                .sig_type = odb::dbSigType::POWER,
                            },
                            {
                                .name = "RING",
                                .io_type = odb::dbIoType::INOUT,
                                .layer = m1_,
                                .rect = {0, 5000, 4000, 6000},
                            },
                        },
                        odb::dbMasterType::PAD);

  // Place in non-adjacent creation order (a0 at 10000, far at 40000, a1 at
  // 14000, a2 at 18000) so non-consecutive index pairs (i=0, j=2) must be
  // checked during abutment discovery.
  icewall_->placePad(abut_pad, "a0", south, 10000, false);
  icewall_->placePad(abut_pad, "far", south, 40000, false);
  icewall_->placePad(abut_pad, "a1", south, 14000, false);
  icewall_->placePad(abut_pad, "a2", south, 18000, false);

  odb::dbInst* a0 = block_->findInst("a0");
  odb::dbInst* a1 = block_->findInst("a1");
  odb::dbInst* a2 = block_->findInst("a2");
  odb::dbInst* far = block_->findInst("far");

  // getTouchingIterms: non-intersecting -> empty; abutting -> 2 pairs.
  EXPECT_TRUE(ICeWall::getTouchingIterms(a0, far).empty());
  EXPECT_EQ(ICeWall::getTouchingIterms(a0, a1).size(), 2);

  // Connect VDD on a2 (plus far/VDD and a BTerm so it has 2 ITerms + 1 BTerm =
  // 3 connections; mutating + to - would yield 2 - 1 = 1 and destroy it!) and
  // attach floating 1-pin nets to both a0/VDD and a1/VDD so both net0 and net1
  // single-pin cleanup and reverse propagation are exercised.
  odb::dbNet* vdd = odb::dbNet::create(block_, "VDD");
  vdd->setSigType(odb::dbSigType::POWER);
  odb::dbBTerm::create(vdd, "VDD");
  a2->findITerm("VDD")->connect(vdd);
  far->findITerm("VDD")->connect(vdd);

  // Also test 2 ITerms + 1 BTerm on BOTH sides (net0 and net1) of separate
  // abutting pairs so both net0 and net1 connection-count checks are verified.
  icewall_->placePad(abut_pad, "k0", south, 48000, false);
  icewall_->placePad(abut_pad, "k1", south, 52000, false);
  odb::dbNet* vss = odb::dbNet::create(block_, "VSS");
  vss->setSigType(odb::dbSigType::GROUND);
  odb::dbBTerm::create(vss, "VSS");
  block_->findInst("k0")->findITerm("VDD")->connect(vss);
  placeInst(pad_master_, "vss_anchor", {80000, 80000})
      ->findITerm("PAD")
      ->connect(vss);

  icewall_->placePad(abut_pad, "k2", south, 72000, false);
  icewall_->placePad(abut_pad, "k3", south, 76000, false);
  odb::dbNet* vss2 = odb::dbNet::create(block_, "VSS2");
  vss2->setSigType(odb::dbSigType::GROUND);
  odb::dbBTerm::create(vss2, "VSS2");
  block_->findInst("k3")->findITerm("VDD")->connect(vss2);
  placeInst(pad_master_, "vss2_anchor", {86000, 80000})
      ->findITerm("PAD")
      ->connect(vss2);

  odb::dbNet* single_pin0 = odb::dbNet::create(block_, "floating_single0");
  a0->findITerm("VDD")->connect(single_pin0);
  odb::dbNet* single_pin1 = odb::dbNet::create(block_, "floating_single1");
  a1->findITerm("VDD")->connect(single_pin1);

  // Leave RING unconnected on all 3 pads -> must synthesize a *_RING net!
  icewall_->connectByAbutment();

  EXPECT_EQ(block_->findNet("floating_single0"), nullptr);
  EXPECT_EQ(block_->findNet("floating_single1"), nullptr);
  EXPECT_EQ(a0->findITerm("VDD")->getNet(), vdd);
  EXPECT_EQ(a1->findITerm("VDD")->getNet(), vdd);
  EXPECT_EQ(a2->findITerm("VDD")->getNet(), vdd);
  EXPECT_TRUE(vdd->isSpecial());
  EXPECT_EQ(block_->findInst("k0")->findITerm("VDD")->getNet(), vss);
  EXPECT_EQ(block_->findInst("k1")->findITerm("VDD")->getNet(), vss);
  EXPECT_EQ(block_->findInst("k2")->findITerm("VDD")->getNet(), vss2);
  EXPECT_EQ(block_->findInst("k3")->findITerm("VDD")->getNet(), vss2);

  odb::dbNet* ring_net = a0->findITerm("RING")->getNet();
  ASSERT_NE(ring_net, nullptr);
  EXPECT_EQ(a1->findITerm("RING")->getNet(), ring_net);
  EXPECT_EQ(a2->findITerm("RING")->getNet(), ring_net);
  EXPECT_TRUE(ring_net->isSpecial());

  // Short between two different nets on abutting pads -> PAD-0002.
  icewall_->placePad(abut_pad, "s0", south, 60000, false);
  icewall_->placePad(abut_pad, "s1", south, 64000, false);
  odb::dbNet* n_left = odb::dbNet::create(block_, "n_left");
  odb::dbNet* n_right = odb::dbNet::create(block_, "n_right");
  odb::dbBTerm::create(n_left, "n_left");
  odb::dbBTerm::create(n_right, "n_right");
  block_->findInst("s0")->findITerm("RING")->connect(n_left);
  block_->findInst("s1")->findITerm("RING")->connect(n_right);
  EXPECT_LOGGER_ERROR(icewall_->connectByAbutment(), "PAD-0002");
}

TEST_F(ICeWallTest, RouteRDLNullLayerErrorAndLiveRouterDebugSetters)
{
  EXPECT_LOGGER_ERROR(icewall_->routeRDL(nullptr, nullptr, nullptr, {}),
                      "PAD-0022");
  addTrackGrid(m3_, 2000, 48, 2000, 2000, 48, 2000);
  odb::dbNet* n = odb::dbNet::create(block_, "dbg_net");
  odb::dbInst* b = placeInst(bump_master_, "dbg_bump", {10000, 10000});
  odb::dbInst* p = placeInst(pad_master_, "dbg_pad", {30000, 10000});
  b->findITerm("PAD")->connect(n);
  p->findITerm("PAD")->connect(n);

  // Call debug setters before and after routeRDL() (when router_ != nullptr).
  EXPECT_NO_THROW(icewall_->routeRDLDebugNet("dbg_net"));
  EXPECT_NO_THROW(icewall_->routeRDLDebugPin("dbg_pad/PAD"));
  icewall_->routeRDL(m3_, nullptr, nullptr, {n});
  EXPECT_FALSE(n->getSWires().empty());
  EXPECT_NO_THROW(icewall_->routeRDLDebugNet("dbg_net"));
  EXPECT_NO_THROW(icewall_->routeRDLDebugPin("dbg_pad/PAD"));
}

TEST_F(ICeWallTest, NonZeroDieOriginAsymmetricOffsetsAndNonZeroMasterOrigin)
{
  // Block with negative die origin and asymmetric per-edge offsets.
  auto asym_db = utl::UniquePtrWithDeleter<odb::dbDatabase>(
      odb::dbDatabase::create(), &odb::dbDatabase::destroy);
  odb::dbTech* tech = tst::makeTech(asym_db.get(), "t_asym", kDbuPerMicron);
  odb::dbTechLayer* rdl
      = tst::addRoutingLayer(tech, "M3", {.width = 1000, .pitch = 2000});
  rdl->setSpacing(1000);
  odb::dbLib* lib = tst::makeLib(asym_db.get(), tech, "l_asym");
  odb::dbBlock* blk
      = tst::makeBlock(asym_db.get(), tech, {-10000, -5000, 90000, 95000});

  odb::dbSite* io_s = odb::dbSite::create(lib, "IO_S");
  io_s->setWidth(1000);
  io_s->setHeight(10000);
  io_s->setClass(odb::dbSiteClass::PAD);
  odb::dbSite* cor_s = odb::dbSite::create(lib, "COR_S");
  cor_s->setWidth(10000);
  cor_s->setHeight(10000);
  cor_s->setClass(odb::dbSiteClass::PAD);

  ICeWall wall(asym_db.get(), getLogger());
  wall.makeIORow(io_s,
                 io_s,
                 cor_s,
                 /*west_offset=*/2000,
                 /*north_offset=*/3000,
                 /*east_offset=*/4000,
                 /*south_offset=*/1000,
                 odb::dbOrientType::R0,
                 odb::dbOrientType::R0,
                 odb::dbOrientType::R0,
                 -1);

  // Outer IO bounds: xMin = -10000 + 2000 = -8000, yMin = -5000 + 1000 = -4000,
  // xMax = 90000 - 4000 = 86000, yMax = 95000 - 3000 = 92000.
  EXPECT_EQ(wall.findRow("IO_CORNER_SOUTH_WEST")->getBBox(),
            odb::Rect(-8000, -4000, 2000, 6000));
  EXPECT_EQ(wall.findRow("IO_CORNER_NORTH_WEST")->getBBox(),
            odb::Rect(-8000, 82000, 2000, 92000));
  EXPECT_EQ(wall.findRow("IO_CORNER_NORTH_EAST")->getBBox(),
            odb::Rect(76000, 82000, 86000, 92000));
  EXPECT_EQ(wall.findRow("IO_CORNER_SOUTH_EAST")->getBBox(),
            odb::Rect(76000, -4000, 86000, 6000));
  EXPECT_EQ(wall.findRow("IO_SOUTH")->getBBox(),
            odb::Rect(2000, -4000, 76000, 6000));
  EXPECT_EQ(wall.findRow("IO_NORTH")->getBBox(),
            odb::Rect(2000, 82000, 76000, 92000));
  EXPECT_EQ(wall.findRow("IO_WEST")->getBBox(),
            odb::Rect(-8000, 6000, 2000, 82000));
  EXPECT_EQ(wall.findRow("IO_EAST")->getBBox(),
            odb::Rect(76000, 6000, 86000, 82000));

  // Bump master with non-zero LEF ORIGIN (-1000, -1000) -> placement boundary
  // [1000, 1000]-[5000, 5000] (center (3000, 3000)): verify findTopPin picks
  // the shape covering the shifted boundary center.
  odb::dbMaster* orig_bump = odb::dbMaster::create(lib, "ORIG_BUMP");
  orig_bump->setType(odb::dbMasterType::COVER_BUMP);
  orig_bump->setWidth(4000);
  orig_bump->setHeight(4000);
  orig_bump->setOrigin(-1000, -1000);
  odb::dbMTerm* bmt = odb::dbMTerm::create(
      orig_bump, "PAD", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
  odb::dbMPin* bmp = odb::dbMPin::create(bmt);
  odb::dbBox::create(bmp, rdl, 1000, 1000, 1500, 1500);  // off-center
  odb::dbBox::create(bmp, rdl, 2500, 2500, 3500, 3500);  // covers (3000, 3000)
  orig_bump->setFrozen();

  odb::dbNet* bn = odb::dbNet::create(blk, "orig_net");
  odb::dbInst* bi = odb::dbInst::create(blk, orig_bump, "bi_orig");
  bi->setOrigin(10000, 10000);
  bi->setPlacementStatus(odb::dbPlacementStatus::FIRM);
  wall.assignBump(bi, bn);
  odb::dbBTerm* bt = blk->findBTerm("orig_net");
  ASSERT_NE(bt, nullptr);
  EXPECT_EQ(bt->getBPins().begin()->getBBox(),
            odb::Rect(12500, 12500, 13500, 13500));
}

TEST_F(ICeWallTest, MasterTypeSubtypesCoverCrossRejectionMultiPortAndSigTypes)
{
  // 1) Cross-rejection between COVER and COVER_BUMP:
  odb::dbMaster* plain_cover
      = tst::makeMaster(lib_,
                        "PLAIN_COVER",
                        2000,
                        2000,
                        {
                            {
                                .name = "BP",
                                .io_type = odb::dbIoType::INOUT,
                                .layer = m3_,
                                .rect = {0, 0, 2000, 2000},
                            },
                        },
                        odb::dbMasterType::COVER);
  EXPECT_LOGGER_ERROR(
      icewall_->makeBumpArray(plain_cover, {0, 0}, 1, 1, 1000, 1000),
      "PAD-0011");
  EXPECT_LOGGER_ERROR(icewall_->placeBondPads(bump_master_, {}), "PAD-0011");

  // 2) placeTerminals across all PAD* subtypes (PAD_INPUT, PAD_OUTPUT,
  //    PAD_POWER, PAD_AREAIO), LOCKED placement status, rotated pad (R90),
  //    and rejection of COVER / BLOCK masters.
  const std::vector<std::pair<const char*, odb::dbMasterType>> pad_subtypes = {
      {"P_IN", odb::dbMasterType::PAD_INPUT},
      {"P_OUT", odb::dbMasterType::PAD_OUTPUT},
      {"P_PWR", odb::dbMasterType::PAD_POWER},
      {"P_AIO", odb::dbMasterType::PAD_AREAIO},
  };
  std::vector<odb::dbITerm*> term_list;
  int x = 10000;
  for (const auto& [mname, mtype] : pad_subtypes) {
    odb::dbMaster* m = makePadMaster(
        mname, m3_, {500, 1000, 1500, 3000}, 4000, 10000, "PAD", mtype);
    odb::dbNet* net
        = odb::dbNet::create(block_, (std::string("n_") + mname).c_str());
    odb::dbInst* inst = placeInst(m,
                                  (std::string("i_") + mname).c_str(),
                                  {x, 0},
                                  odb::dbOrientType::R90,
                                  odb::dbPlacementStatus::LOCKED);
    odb::dbITerm* it = inst->findITerm("PAD");
    it->connect(net);
    term_list.push_back(it);
    x += 12000;
  }
  odb::dbMaster* blk_master = makePadMaster("BLK_M",
                                            m3_,
                                            {0, 0, 1000, 1000},
                                            4000,
                                            4000,
                                            "PAD",
                                            odb::dbMasterType::BLOCK);
  odb::dbNet* n_blk = odb::dbNet::create(block_, "n_blk");
  odb::dbInst* i_blk = placeInst(blk_master, "i_blk", {80000, 80000});
  i_blk->findITerm("PAD")->connect(n_blk);
  term_list.push_back(i_blk->findITerm("PAD"));

  icewall_->placeTerminals(term_list, /*allow_non_top_layer=*/false);
  int exp_x = 10000;
  for (const auto& [mname, mtype] : pad_subtypes) {
    SCOPED_TRACE(mname);
    odb::dbBTerm* bt = block_->findBTerm((std::string("n_") + mname).c_str());
    ASSERT_NE(bt, nullptr) << "Expected BTerm for " << mname;
    ASSERT_EQ(bt->getBPins().size(), 1);
    odb::dbBPin* bpin = *bt->getBPins().begin();
    // Under R90 at origin (exp_x, 0), local [500,1000]-[1500,3000] maps to
    // [exp_x - 3000, 500] - [exp_x - 1000, 1500] on M3.
    EXPECT_EQ(bpin->getBBox(),
              odb::Rect(exp_x - 3000, 500, exp_x - 1000, 1500));
    EXPECT_EQ((*bpin->getBoxes().begin())->getTechLayer(), m3_);
    exp_x += 12000;
  }
  EXPECT_EQ(block_->findBTerm("n_blk"), nullptr);  // BLOCK is not a PAD

  // 3) Multi-dbMPin (2 PORTs on 1 dbMTerm) for bump findTopPin & abutment:
  odb::dbMaster* two_port_bump = odb::dbMaster::create(lib_, "BUMP_2PORT");
  two_port_bump->setType(odb::dbMasterType::COVER_BUMP);
  two_port_bump->setWidth(2000);
  two_port_bump->setHeight(2000);
  odb::dbMTerm* two_port_mterm = odb::dbMTerm::create(
      two_port_bump, "PAD", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
  odb::dbMPin* port_m1 = odb::dbMPin::create(two_port_mterm);
  odb::dbBox::create(port_m1, m1_, 0, 0, 2000, 2000);
  odb::dbMPin* port_m3 = odb::dbMPin::create(two_port_mterm);
  odb::dbBox::create(port_m3, m3_, 400, 400, 1600, 1600);
  two_port_bump->setFrozen();

  // CLOCK net gets a BPin from the 2-port bump's M3 port; GROUND net is
  // skipped.
  odb::dbNet* n_clk = odb::dbNet::create(block_, "clk_net");
  n_clk->setSigType(odb::dbSigType::CLOCK);
  odb::dbBTerm* bt_clk = odb::dbBTerm::create(n_clk, "clk_net");
  placeInst(two_port_bump, "b_clk", {20000, 50000})
      ->findITerm("PAD")
      ->connect(n_clk);

  odb::dbNet* n_gnd = odb::dbNet::create(block_, "VSS");
  n_gnd->setSigType(odb::dbSigType::GROUND);
  odb::dbBTerm* bt_gnd = odb::dbBTerm::create(n_gnd, "VSS");
  placeInst(two_port_bump, "b_gnd", {30000, 50000})
      ->findITerm("PAD")
      ->connect(n_gnd);

  icewall_->makeBTermPinsFromBumps(block_);
  ASSERT_EQ(bt_clk->getBPins().size(), 1);
  EXPECT_EQ(bt_clk->getBPins().begin()->getBBox(),
            odb::Rect(20400, 50400, 21600, 51600));
  EXPECT_TRUE(bt_gnd->getBPins().empty());

  // 4) placeBondPads on a rotated (MX) pad with non-zero offset and rotated
  //    bondpad (R90), verifying transform composition and touching connection.
  makeDefaultRing(-1);
  odb::dbRow* north = icewall_->findRow("IO_NORTH");
  icewall_->placePad(pad_master_, "p_north_bp", north, 20000, false);
  odb::dbInst* pn = block_->findInst("p_north_bp");
  ASSERT_EQ(pn->getOrient(), odb::dbOrientType::MX);
  odb::dbNet* n_nbp = odb::dbNet::create(block_, "n_nbp");
  pn->findITerm("PAD")->connect(n_nbp);

  // Under MX on North row, origin is (20000, 100000) and local pin
  // [1000,4000]-[3000,6000] maps to [21000,94000]-[23000,96000].
  // With offset (1000, 6000) under MX -> (21000, 94000); MX.concat(R90) yields
  // MXR90 ((x,y)->(y,x)), mapping local [0,0]-[2000,2000] directly onto
  // [21000,94000]-[23000,96000].
  icewall_->placeBondPads(
      plain_cover, {pn}, odb::dbOrientType::R90, {1000, 6000}, "ROT_BP_");
  odb::dbInst* rot_bp = block_->findInst("ROT_BP_p_north_bp");
  ASSERT_NE(rot_bp, nullptr);
  EXPECT_EQ(rot_bp->getOrient(), odb::dbOrientType::MXR90);
  EXPECT_EQ(rot_bp->findITerm("BP")->getNet(), n_nbp);
  odb::dbBTerm* bt_nbp = block_->findBTerm("n_nbp");
  ASSERT_NE(bt_nbp, nullptr);
  EXPECT_EQ(bt_nbp->getBPins().begin()->getBBox(),
            odb::Rect(21000, 94000, 23000, 96000));

  // 5) Multi-dbMPin abutment: pad with separate left & right dbMPin ports on
  //    the same dbMTerm connects across neighbors.
  odb::dbMaster* mp_abut = odb::dbMaster::create(lib_, "MP_ABUT");
  mp_abut->setType(odb::dbMasterType::PAD);
  mp_abut->setWidth(4000);
  mp_abut->setHeight(10000);
  odb::dbMTerm* abut_mterm = odb::dbMTerm::create(
      mp_abut, "BUS", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
  odb::dbBox::create(odb::dbMPin::create(abut_mterm), m2_, 0, 1000, 500, 2000);
  odb::dbBox::create(
      odb::dbMPin::create(abut_mterm), m2_, 3500, 1000, 4000, 2000);
  mp_abut->setFrozen();

  odb::dbRow* south = icewall_->findRow("IO_SOUTH");
  icewall_->placePad(mp_abut, "ma0", south, 60000, false);
  icewall_->placePad(mp_abut, "ma1", south, 64000, false);
  EXPECT_EQ(ICeWall::getTouchingIterms(block_->findInst("ma0"),
                                       block_->findInst("ma1"))
                .size(),
            1);
}

}  // namespace
}  // namespace pad
