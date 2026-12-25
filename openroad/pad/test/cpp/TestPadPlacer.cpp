// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The OpenROAD Authors

#include <string>
#include <utility>
#include <vector>

#include "PadPlacer.h"
#include "PadTestFixture.h"
#include "gtest/gtest.h"
#include "odb/PtrSetMap.h"
#include "odb/db.h"
#include "odb/dbTypes.h"
#include "odb/geom.h"
#include "odb/isotropy.h"
#include "tst/logger_checks.h"
#include "tst/physical_builder.h"
#include "utl/Logger.h"

namespace pad {
namespace {

class PadPlacerTest : public PadTestFixture
{
 protected:
  void SetUp() override
  {
    PadTestFixture::SetUp();
    m3_ = metal(3);
    io_site_ = makeSite("IO_SITE", 1000, 10000);
    // 4 IO rows matching ICeWall orientations around a 100um x 100um die:
    // South: [10000, 0] -> [90000, 10000], 80 sites of width 1000, R0
    row_south_ = makeRow("IO_SOUTH",
                         io_site_,
                         {10000, 0},
                         odb::dbOrientType::R0,
                         odb::dbRowDir::HORIZONTAL,
                         80,
                         1000);
    // North: [10000, 90000] -> [90000, 100000], 80 sites of width 1000, MX
    row_north_ = makeRow("IO_NORTH",
                         io_site_,
                         {10000, 90000},
                         odb::dbOrientType::MX,
                         odb::dbRowDir::HORIZONTAL,
                         80,
                         1000);
    // West: [0, 10000] -> [10000, 90000], 80 sites of width 1000, MXR90
    row_west_ = makeRow("IO_WEST",
                        io_site_,
                        {0, 10000},
                        odb::dbOrientType::MXR90,
                        odb::dbRowDir::VERTICAL,
                        80,
                        1000);
    // East: [90000, 10000] -> [100000, 90000], 80 sites of width 1000, R90
    row_east_ = makeRow("IO_EAST",
                        io_site_,
                        {90000, 10000},
                        odb::dbOrientType::R90,
                        odb::dbRowDir::VERTICAL,
                        80,
                        1000);

    pad_master_ = makePadMaster(
        "PAD_4x10", m3_, {1000, 4000, 3000, 6000}, 4000, 10000);
    bump_master_
        = makeBumpMaster("BUMP_2x2", m3_, {0, 0, 2000, 2000}, 2000, 2000);
  }

  odb::dbMaster* makeMasterWithOverlap(
      const char* name,
      int width,
      int height,
      const std::vector<odb::Rect>& overlap_rects,
      const std::vector<odb::Rect>& metal_obs = {},
      odb::dbMasterType type = odb::dbMasterType::PAD)
  {
    odb::dbMaster* master = odb::dbMaster::create(lib_, name);
    master->setType(type);
    master->setWidth(width);
    master->setHeight(height);
    odb::dbMTerm* mterm = odb::dbMTerm::create(
        master, "PAD", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
    odb::dbMPin* mpin = odb::dbMPin::create(mterm);
    odb::dbBox::create(mpin, m3_, 500, 500, 1500, 1500);
    for (const odb::Rect& r : overlap_rects) {
      odb::dbBox::create(master, overlap_layer_, r);
    }
    for (const odb::Rect& r : metal_obs) {
      odb::dbBox::create(master, m3_, r);
    }
    master->setFrozen();
    return master;
  }

  odb::dbInst* createUnplacedPad(odb::dbMaster* master, const char* name)
  {
    return odb::dbInst::create(block_, master, name);
  }

  odb::dbITerm* placeBumpOnNet(const char* bump_name,
                               const odb::Point& origin,
                               odb::dbNet* net)
  {
    odb::dbInst* bump = placeInst(bump_master_, bump_name, origin);
    odb::dbITerm* iterm = bump->findITerm("PAD");
    if (net != nullptr) {
      iterm->connect(net);
    }
    return iterm;
  }

  odb::dbTechLayer* m3_{nullptr};
  odb::dbSite* io_site_{nullptr};
  odb::dbRow* row_south_{nullptr};
  odb::dbRow* row_north_{nullptr};
  odb::dbRow* row_west_{nullptr};
  odb::dbRow* row_east_{nullptr};
  odb::dbMaster* pad_master_{nullptr};
  odb::dbMaster* bump_master_{nullptr};
};

TEST_F(PadPlacerTest, RowGeometryAccessorsAndSiteSnappingAllFourEdges)
{
  odb::dbInst* p0 = createUnplacedPad(pad_master_, "p0");
  odb::dbInst* p1 = createUnplacedPad(pad_master_, "p1");

  // South (horizontal)
  UniformPadPlacer south(
      getLogger(), block_, {p0, p1}, odb::Direction2D::South, row_south_);
  EXPECT_EQ(south.getLogger(), getLogger());
  EXPECT_EQ(south.getBlock(), block_);
  EXPECT_EQ(south.getRow(), row_south_);
  EXPECT_EQ(south.getRowEdge(), odb::Direction2D::South);
  EXPECT_TRUE(south.isRowHorizontal());
  EXPECT_EQ(south.getInsts().size(), 2);
  EXPECT_EQ(south.getRowStart(), 10000);
  EXPECT_EQ(south.getRowEnd(), 90000);
  EXPECT_EQ(south.getRowWidth(), 80000);
  EXPECT_EQ(south.getTotalInstWidths(), 8000);

  // North (horizontal)
  UniformPadPlacer north(
      getLogger(), block_, {p0}, odb::Direction2D::North, row_north_);
  EXPECT_TRUE(north.isRowHorizontal());
  EXPECT_EQ(north.getRowStart(), 10000);
  EXPECT_EQ(north.getRowEnd(), 90000);
  EXPECT_EQ(north.getRowWidth(), 80000);
  EXPECT_EQ(north.getTotalInstWidths(), 4000);

  // West (vertical)
  UniformPadPlacer west(
      getLogger(), block_, {p0, p1}, odb::Direction2D::West, row_west_);
  EXPECT_FALSE(west.isRowHorizontal());
  EXPECT_EQ(west.getRowStart(), 10000);
  EXPECT_EQ(west.getRowEnd(), 90000);
  EXPECT_EQ(west.getRowWidth(), 80000);
  EXPECT_EQ(west.getTotalInstWidths(), 8000);

  // East (vertical)
  UniformPadPlacer east(
      getLogger(), block_, {p0}, odb::Direction2D::East, row_east_);
  EXPECT_FALSE(east.isRowHorizontal());
  EXPECT_EQ(east.getRowStart(), 10000);
  EXPECT_EQ(east.getRowEnd(), 90000);
  EXPECT_EQ(east.getRowWidth(), 80000);
  EXPECT_EQ(east.getTotalInstWidths(), 4000);

  // SingleInstPadPlacer::snapToRowSite rounds and clamps [0, siteCount] on
  // both horizontal and vertical rows.
  SingleInstPadPlacer single_h(
      getLogger(), block_, odb::Direction2D::South, row_south_);
  EXPECT_EQ(single_h.snapToRowSite(0), 0);          // clamped below start
  EXPECT_EQ(single_h.snapToRowSite(10400), 0);      // rounds down
  EXPECT_EQ(single_h.snapToRowSite(10600), 1);      // rounds up
  EXPECT_EQ(single_h.snapToRowSite(25000), 15);     // exact site
  EXPECT_EQ(single_h.snapToRowSite(200000), 80);    // clamped to siteCount

  SingleInstPadPlacer single_v(
      getLogger(), block_, odb::Direction2D::West, row_west_);
  EXPECT_EQ(single_v.snapToRowSite(0), 0);
  EXPECT_EQ(single_v.snapToRowSite(15400), 5);
  EXPECT_EQ(single_v.snapToRowSite(15600), 6);
  EXPECT_EQ(single_v.snapToRowSite(200000), 80);
}

TEST_F(PadPlacerTest, SingleInstPlaceAllFourEdgesAndOutOfRowGuards)
{
  odb::dbInst* ps = createUnplacedPad(pad_master_, "ps");
  odb::dbInst* pn = createUnplacedPad(pad_master_, "pn");
  odb::dbInst* pw = createUnplacedPad(pad_master_, "pw");
  odb::dbInst* pe = createUnplacedPad(pad_master_, "pe");

  SingleInstPadPlacer south(
      getLogger(), block_, odb::Direction2D::South, row_south_);
  south.place();  // virtual no-op
  south.place(ps, 20000, odb::dbOrientType::R0);
  EXPECT_EQ(ps->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
  EXPECT_EQ(ps->getOrient(), odb::dbOrientType::R0);
  EXPECT_EQ(ps->getBBox()->getBox(), odb::Rect(20000, 0, 24000, 10000));

  SingleInstPadPlacer north(
      getLogger(), block_, odb::Direction2D::North, row_north_);
  north.place(pn, 20000, odb::dbOrientType::R0);
  EXPECT_EQ(pn->getOrient(), odb::dbOrientType::MX);
  EXPECT_EQ(pn->getBBox()->getBox(), odb::Rect(20000, 90000, 24000, 100000));

  SingleInstPadPlacer west(
      getLogger(), block_, odb::Direction2D::West, row_west_);
  west.place(pw, 20000, odb::dbOrientType::R0);
  EXPECT_EQ(pw->getOrient(), odb::dbOrientType::MXR90);
  EXPECT_EQ(pw->getBBox()->getBox(), odb::Rect(0, 20000, 10000, 24000));

  SingleInstPadPlacer east(
      getLogger(), block_, odb::Direction2D::East, row_east_);
  east.place(pe, 20000, odb::dbOrientType::R0);
  EXPECT_EQ(pe->getOrient(), odb::dbOrientType::R90);
  EXPECT_EQ(pe->getBBox()->getBox(), odb::Rect(90000, 20000, 100000, 24000));

  // Placing past the row end fails with PAD-0119 on both horizontal and
  // vertical rows when allow_overlap is false.
  odb::dbInst* p_out_h = createUnplacedPad(pad_master_, "p_out_h");
  EXPECT_LOGGER_ERROR(south.place(p_out_h, 88000, odb::dbOrientType::R0, false),
                      "PAD-0119");
  // allow_overlap = true permits extending past row end.
  south.place(p_out_h, 88000, odb::dbOrientType::R0, true);
  EXPECT_EQ(p_out_h->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
  EXPECT_EQ(p_out_h->getBBox()->xMax(), 92000);

  odb::dbInst* p_out_v = createUnplacedPad(pad_master_, "p_out_v");
  EXPECT_LOGGER_ERROR(west.place(p_out_v, 88000, odb::dbOrientType::R0, false),
                      "PAD-0119");
}

TEST_F(PadPlacerTest, OverlapDetectionBlockageInstObsAndCoverSameNetExemption)
{
  // Placement blockage at [20000, 0] - [25000, 10000].
  odb::dbBlockage::create(block_, 20000, 0, 25000, 10000);
  // Routing obstruction on M3 at [35000, 3000] - [37000, 7000].
  odb::dbObstruction::create(block_, m3_, 35000, 3000, 37000, 7000);
  // Existing fixed pad at [45000, 0] - [49000, 10000].
  placeInst(pad_master_, "fixed_pad", {45000, 0});

  // Three fixed cover bumps over the south row: two on net_a, one on net_b.
  odb::dbNet* net_a = odb::dbNet::create(block_, "net_a");
  odb::dbNet* net_b = odb::dbNet::create(block_, "net_b");
  placeBumpOnNet("bump_a", {61000, 4000}, net_a);
  placeBumpOnNet("bump_b", {71000, 4000}, net_b);
  placeBumpOnNet("bump_c", {81000, 4000}, net_a);

  SingleInstPadPlacer placer(
      getLogger(), block_, odb::Direction2D::South, row_south_);

  // 1) Overlaps placement blockage -> PAD-0001.
  odb::dbInst* p_blk = createUnplacedPad(pad_master_, "p_blk");
  EXPECT_LOGGER_ERROR(placer.place(p_blk, 21000, odb::dbOrientType::R0, false),
                      "PAD-0001");

  // 2) Overlaps routing obstruction on M3 -> PAD-0001.
  odb::dbInst* p_obs = createUnplacedPad(pad_master_, "p_obs");
  EXPECT_LOGGER_ERROR(placer.place(p_obs, 34000, odb::dbOrientType::R0, false),
                      "PAD-0001");

  // 3) Overlaps fixed pad -> PAD-0001, unless allow_overlap = true.
  odb::dbInst* p_inst = createUnplacedPad(pad_master_, "p_inst");
  EXPECT_LOGGER_ERROR(placer.place(p_inst, 46000, odb::dbOrientType::R0, false),
                      "PAD-0001");
  placer.place(p_inst, 46000, odb::dbOrientType::R0, true);
  EXPECT_EQ(p_inst->getPlacementStatus(), odb::dbPlacementStatus::FIRM);

  // 4) Overlaps cover bump pin:
  //    - Same non-null net (net_a) -> allowed!
  odb::dbInst* p_same_net = createUnplacedPad(pad_master_, "p_same_net");
  p_same_net->findITerm("PAD")->connect(net_a);
  placer.place(p_same_net, 60000, odb::dbOrientType::R0, false);
  EXPECT_EQ(p_same_net->getPlacementStatus(), odb::dbPlacementStatus::FIRM);

  //    - Different net (net_a vs net_b) -> blocked (PAD-0001)!
  odb::dbInst* p_diff_net = createUnplacedPad(pad_master_, "p_diff_net");
  p_diff_net->findITerm("PAD")->connect(net_a);
  EXPECT_LOGGER_ERROR(
      placer.place(p_diff_net, 70000, odb::dbOrientType::R0, false),
      "PAD-0001");

  //    - Unconnected pad over cover bump -> blocked (PAD-0001)!
  odb::dbInst* p_unconn = createUnplacedPad(pad_master_, "p_unconn");
  EXPECT_LOGGER_ERROR(
      placer.place(p_unconn, 70000, odb::dbOrientType::R0, false), "PAD-0001");

  //    - Pad with master M3 OBS over same-net bump_c -> blocked (OBS has null
  //      net, so it conflicts with bump_c's terminal obstruction).
  odb::dbMaster* obs_pad = makeMasterWithOverlap(
      "OBS_PAD", 4000, 10000, {}, {{500, 3500, 3500, 6500}});
  odb::dbInst* p_mobs = createUnplacedPad(obs_pad, "p_mobs");
  p_mobs->findITerm("PAD")->connect(net_a);
  EXPECT_LOGGER_ERROR(placer.place(p_mobs, 80000, odb::dbOrientType::R0, false),
                      "PAD-0001");
}

TEST_F(PadPlacerTest, CheckerOnlyOverlapOutlinePolygonsAllFourCombinations)
{
  // L-shaped master (2 merged OVERLAP rects): notch at [5000, 0] - [10000, 5000].
  odb::dbMaster* l_master = makeMasterWithOverlap(
      "L_PAD",
      10000,
      10000,
      {{0, 0, 5000, 10000}, {0, 5000, 10000, 10000}});
  // Single OVERLAP rect occupying bottom-right [5000, 0] - [10000, 4000]
  // (strictly clears y=5000 boundary of L_PAD's upper bar).
  odb::dbMaster* single_ov_master = makeMasterWithOverlap(
      "SINGLE_OV", 10000, 10000, {{5000, 0, 10000, 4000}});
  // Disjoint OVERLAP rects (cannot merge into 1 polygon -> falls back to bbox).
  odb::dbMaster* disjoint_ov_master = makeMasterWithOverlap(
      "DISJOINT_OV",
      10000,
      10000,
      {{0, 0, 2000, 2000}, {8000, 8000, 10000, 10000}});
  // Plain rectangular master with NO OVERLAP layer (4000 x 4000).
  odb::dbMaster* plain_small
      = makePadMaster("PLAIN_4x4", m3_, {0, 0, 1000, 1000}, 4000, 4000);

  // Place L-shaped fixed instance at (20000, 0): bbox [20000,0]-[30000,10000],
  // notch is [25000, 0] - [30000, 5000].
  odb::dbInst* fixed_l = placeInst(l_master, "fixed_l", {20000, 0});
  // Place plain fixed instance at (50000, 0): bbox [50000,0]-[54000,4000].
  odb::dbInst* fixed_plain = placeInst(plain_small, "fixed_plain", {50000, 0});
  // Place disjoint-OVERLAP fixed instance at (70000, 0).
  placeInst(disjoint_ov_master, "fixed_disjoint", {70000, 0});

  // 1) check_poly && !inst_poly: plain_small inside L's notch -> LEGAL!
  odb::dbInst* cand_in_notch = placeInst(plain_small, "in_notch", {26000, 0});
  //    plain_small touching L's solid stem -> ILLEGAL!
  odb::dbInst* cand_hit_l = placeInst(plain_small, "hit_l", {22000, 0});

  // 2) check_poly && inst_poly: single_ov_master at (20000, 0) fills ONLY L's
  //    notch ([25000,0]-[30000,5000]) -> Wait: polygons touch along edge x=25000
  //    so shift to (21000, 0) so its OVERLAP is [26000,0]-[31000,5000] (strictly
  //    disjoint from L's polygon while bboxes overlap!) -> LEGAL!
  odb::dbInst* cand_interlock
      = placeInst(single_ov_master, "interlock", {21000, 0});
  //    single_ov_master at (16000, 0) has OVERLAP [21000,0]-[26000,5000] which
  //    intersects L's stem [20000,0]-[25000,10000] -> ILLEGAL!
  odb::dbInst* cand_both_hit
      = placeInst(single_ov_master, "both_hit", {16000, 0});

  // 3) !check_poly && inst_poly: L-shaped candidate at (45000, 0) has notch
  //    [50000,0]-[55000,5000] which clears fixed_plain [50000,0]-[54000,4000]
  //    (shift to (44500, 0) so notch starts at 49500 > no, shift to (44000, 0):
  //    stem [44000,0]-[49000,10000], top [44000,5000]-[54000,10000], completely
  //    disjoint from fixed_plain [50000,0]-[54000,4000] while bboxes overlap!)
  odb::dbInst* cand_inst_poly_clear
      = placeInst(l_master, "inst_poly_clear", {44000, 0});
  odb::dbInst* cand_inst_poly_hit
      = placeInst(l_master, "inst_poly_hit", {47000, 0});

  // 4) Disjoint OVERLAP master falls back to bbox check -> overlaps in middle
  //    empty space [73000, 3000] is still ILLEGAL.
  odb::dbInst* cand_disjoint_hit
      = placeInst(plain_small, "disjoint_hit", {73000, 3000});

  // Unplace candidates before constructing CheckerOnlyPadPlacer so they aren't
  // populated as fixed obstructions themselves.
  for (odb::dbInst* c : {cand_in_notch,
                         cand_hit_l,
                         cand_interlock,
                         cand_both_hit,
                         cand_inst_poly_clear,
                         cand_inst_poly_hit,
                         cand_disjoint_hit}) {
    c->setPlacementStatus(odb::dbPlacementStatus::PLACED);
  }

  // Pass subset in ctor (cached) and leave others uncached to test both cache
  // hit and cache miss paths in getInstanceOutline().
  CheckerOnlyPadPlacer checker(
      getLogger(), block_, row_south_, {cand_in_notch, cand_interlock});
  checker.place();  // virtual no-op

  // Self-check on already-fixed inst ignores itself.
  EXPECT_TRUE(checker.check(fixed_l));
  EXPECT_TRUE(checker.check(fixed_plain));

  EXPECT_TRUE(checker.check(cand_in_notch));
  EXPECT_FALSE(checker.check(cand_hit_l));
  EXPECT_TRUE(checker.check(cand_interlock));
  EXPECT_FALSE(checker.check(cand_both_hit));
  EXPECT_TRUE(checker.check(cand_inst_poly_clear));
  EXPECT_FALSE(checker.check(cand_inst_poly_hit));
  EXPECT_FALSE(checker.check(cand_disjoint_hit));
}

TEST_F(PadPlacerTest, UniformAndLinearPlacementWithBlockageShifting)
{
  // Horizontal row: 3 pads of width 4000 in 80000 row -> Uniform spacing =
  // floor((80000 - 12000) / 4 / 1000) * 1000 = 17000.
  odb::dbInst* u0 = createUnplacedPad(pad_master_, "u0");
  odb::dbInst* u1 = createUnplacedPad(pad_master_, "u1");
  odb::dbInst* u2 = createUnplacedPad(pad_master_, "u2");

  // Place a blockage right where u1 would land (10000 + 17000 + 4000 + 17000 =
  // 48000 -> [48000, 52000]) so allow_shift must shift u1 past the blockage!
  odb::dbBlockage::create(block_, 48000, 0, 54000, 10000);

  UniformPadPlacer uniform(
      getLogger(), block_, {u0, u1, u2}, odb::Direction2D::South, row_south_);
  uniform.place();

  EXPECT_EQ(u0->getBBox()->xMin(), 27000);
  EXPECT_GE(u1->getBBox()->xMin(), 54000);  // shifted past blockage
  EXPECT_GT(u2->getBBox()->xMin(), u1->getBBox()->xMax());
  for (odb::dbInst* inst : {u0, u1, u2}) {
    EXPECT_EQ(inst->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
  }

  // Vertical row (West) in LINEAR mode (max_spacing = 0) with a blockage at
  // y = [14000, 18000] forcing the 2nd pad to shift vertically.
  odb::dbBlockage::create(block_, 0, 14000, 10000, 18000);
  odb::dbInst* w0 = createUnplacedPad(pad_master_, "w0");
  odb::dbInst* w1 = createUnplacedPad(pad_master_, "w1");
  UniformPadPlacer linear_w(
      getLogger(), block_, {w0, w1}, odb::Direction2D::West, row_west_, 0);
  linear_w.place();

  EXPECT_EQ(w0->getBBox()->yMin(), 10000);
  EXPECT_EQ(w0->getBBox()->yMax(), 14000);
  EXPECT_GE(w1->getBBox()->yMin(), 18000);  // shifted past vertical blockage
}

TEST_F(PadPlacerTest, BumpAlignedGroupingMultiBumpSlackUnbumpedAndPadFlip)
{
  // Two-pin asymmetric pad master (pins at left x=500 and right x=3500) to
  // exercise performPadFlip() both keeping a flip and undoing a flip.
  odb::dbMaster* two_pin_pad = tst::makeMaster(
      lib_,
      "PAD_2PIN",
      4000,
      10000,
      {{.name = "P_LEFT",
        .io_type = odb::dbIoType::INOUT,
        .layer = m3_,
        .rect = {200, 4000, 800, 6000}},
       {.name = "P_RIGHT",
        .io_type = odb::dbIoType::INOUT,
        .layer = m3_,
        .rect = {3200, 4000, 3800, 6000}}},
      odb::dbMasterType::PAD_INOUT);

  auto [n_grp0, n_grp1, n_multi, n_flip_a, n_flip_b, n_keep_a, n_keep_b]
      = makeNets(block_,
                 "n_grp0",
                 "n_grp1",
                 "n_multi",
                 "n_flip_a",
                 "n_flip_b",
                 "n_keep_a",
                 "n_keep_b");

  // Group of 2 pads sharing bumps in the same X column (xCenter = 25000).
  odb::dbITerm* b_col0 = placeBumpOnNet("b_col0", {24000, 30000}, n_grp0);
  odb::dbITerm* b_col1 = placeBumpOnNet("b_col1", {24000, 40000}, n_grp1);
  // Multi-bump pad: two bumps at x=40000 and x=60000 (closest should be chosen).
  odb::dbITerm* b_near = placeBumpOnNet("b_near", {39000, 30000}, n_multi);
  odb::dbITerm* b_far = placeBumpOnNet("b_far", {59000, 30000}, n_multi);
  // Pad that SHOULD flip (P_LEFT connected to bump on the right, P_RIGHT on left).
  odb::dbITerm* b_fl_r = placeBumpOnNet("b_fl_r", {57000, 30000}, n_flip_a);
  odb::dbITerm* b_fl_l = placeBumpOnNet("b_fl_l", {47000, 30000}, n_flip_b);
  // Pad that should NOT flip (P_LEFT connected to bump on the left, P_RIGHT right).
  odb::dbITerm* b_kp_l = placeBumpOnNet("b_kp_l", {65000, 30000}, n_keep_a);
  odb::dbITerm* b_kp_r = placeBumpOnNet("b_kp_r", {75000, 30000}, n_keep_b);

  odb::dbInst* p_unbumped = createUnplacedPad(pad_master_, "p_unbumped");
  odb::dbInst* p_grp0 = createUnplacedPad(pad_master_, "p_grp0");
  odb::dbInst* p_grp1 = createUnplacedPad(pad_master_, "p_grp1");
  odb::dbInst* p_multi = createUnplacedPad(pad_master_, "p_multi");
  odb::dbInst* p_flip = createUnplacedPad(two_pin_pad, "p_flip");
  odb::dbInst* p_keep = createUnplacedPad(two_pin_pad, "p_keep");

  p_grp0->findITerm("PAD")->connect(n_grp0);
  p_grp1->findITerm("PAD")->connect(n_grp1);
  p_multi->findITerm("PAD")->connect(n_multi);
  p_flip->findITerm("P_LEFT")->connect(n_flip_a);
  p_flip->findITerm("P_RIGHT")->connect(n_flip_b);
  p_keep->findITerm("P_LEFT")->connect(n_keep_a);
  p_keep->findITerm("P_RIGHT")->connect(n_keep_b);

  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> conns;
  conns[p_grp0].insert(b_col0);
  conns[p_grp1].insert(b_col1);
  conns[p_multi].insert(b_near);
  conns[p_multi].insert(b_far);
  conns[p_flip].insert(b_fl_r);
  conns[p_flip].insert(b_fl_l);
  conns[p_keep].insert(b_kp_l);
  conns[p_keep].insert(b_kp_r);

  BumpAlignedPadPlacer placer(
      getLogger(),
      block_,
      {p_unbumped, p_grp0, p_grp1, p_multi, p_flip, p_keep},
      odb::Direction2D::South,
      row_south_);
  placer.setConnections(conns);
  placer.place();

  // Unbumped pad sits at row start.
  EXPECT_EQ(p_unbumped->getBBox()->xMin(), 10000);
  // Group {p_grp0, p_grp1} (total width 8000) is centered at x = 25000 ->
  // [21000, 25000] and [25000, 29000].
  EXPECT_EQ(p_grp0->getBBox()->xMin(), 21000);
  EXPECT_EQ(p_grp1->getBBox()->xMin(), 25000);
  // p_multi aligns to closer bump at xCenter=40000 -> [38000, 42000].
  EXPECT_EQ(p_multi->getBBox()->xMin(), 38000);
  // p_flip was flipped via MY (R0.flipY() == MY); p_keep restored R0.
  EXPECT_EQ(p_flip->getOrient(), odb::dbOrientType::MY);
  EXPECT_EQ(p_keep->getOrient(), odb::dbOrientType::R0);

  // Also test vertical edge (West) with same-Y group and vertical flip (flipX).
  auto [nv0, nv1, nvf_a, nvf_b]
      = makeNets(block_, "nv0", "nv1", "nvf_a", "nvf_b");
  odb::dbITerm* bv0 = placeBumpOnNet("bv0", {30000, 24000}, nv0);
  odb::dbITerm* bv1 = placeBumpOnNet("bv1", {40000, 24000}, nv1);
  // Under MXR90 (West): local x maps to +y, so P_LEFT is at lower y and
  // P_RIGHT is at higher y. Connect P_LEFT to higher-y bump to trigger flipX.
  odb::dbITerm* bvf_hi = placeBumpOnNet("bvf_hi", {30000, 65000}, nvf_a);
  odb::dbITerm* bvf_lo = placeBumpOnNet("bvf_lo", {30000, 50000}, nvf_b);

  odb::dbInst* pw0 = createUnplacedPad(pad_master_, "pw0");
  odb::dbInst* pw1 = createUnplacedPad(pad_master_, "pw1");
  odb::dbInst* pw_flip = createUnplacedPad(two_pin_pad, "pw_flip");
  pw0->findITerm("PAD")->connect(nv0);
  pw1->findITerm("PAD")->connect(nv1);
  pw_flip->findITerm("P_LEFT")->connect(nvf_a);
  pw_flip->findITerm("P_RIGHT")->connect(nvf_b);

  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> vconns;
  vconns[pw0].insert(bv0);
  vconns[pw1].insert(bv1);
  vconns[pw_flip].insert(bvf_hi);
  vconns[pw_flip].insert(bvf_lo);

  BumpAlignedPadPlacer vplacer(
      getLogger(), block_, {pw0, pw1, pw_flip}, odb::Direction2D::West, row_west_);
  vplacer.setConnections(vconns);
  vplacer.place();

  EXPECT_EQ(pw0->getBBox()->yMin(), 21000);
  EXPECT_EQ(pw1->getBBox()->yMin(), 25000);
  EXPECT_EQ(pw_flip->getOrient(), odb::dbOrientType(odb::dbOrientType::MXR90).flipX());
}

TEST_F(PadPlacerTest, PlacerPadPlacerPavaSpreadingUnbumpedAndMultiBump)
{
  // Exercise PlacerPadPlacer on horizontal (South) row with:
  // - unbumped first, middle, and last pads (anchors + interpolation)
  // - out-of-order bump targets (triggers PAVA monotonic pooling)
  // - multi-bump pad (averages bump centers)
  // - overlapping ideal targets (triggers iterative padSpreading)
  auto [n1, n2, n4] = makeNets(block_, "n1", "n2", "n4");
  // Out-of-order: p1 wants x=55000, p2 wants x=35000 -> PAVA pools them.
  odb::dbITerm* b1 = placeBumpOnNet("b1", {54000, 30000}, n1);
  odb::dbITerm* b2 = placeBumpOnNet("b2", {34000, 30000}, n2);
  // Multi-bump for p4: x=60000 and x=70000 -> average ideal x=65000.
  odb::dbITerm* b4a = placeBumpOnNet("b4a", {59000, 30000}, n4);
  odb::dbITerm* b4b = placeBumpOnNet("b4b", {69000, 30000}, n4);

  odb::dbInst* p0 = createUnplacedPad(pad_master_, "p0");  // unbumped start
  odb::dbInst* p1 = createUnplacedPad(pad_master_, "p1");
  odb::dbInst* p2 = createUnplacedPad(pad_master_, "p2");
  odb::dbInst* p3 = createUnplacedPad(pad_master_, "p3");  // unbumped mid
  odb::dbInst* p4 = createUnplacedPad(pad_master_, "p4");
  odb::dbInst* p5 = createUnplacedPad(pad_master_, "p5");  // unbumped end

  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> conns;
  conns[p1].insert(b1);
  conns[p2].insert(b2);
  conns[p4].insert(b4a);
  conns[p4].insert(b4b);

  // Enable debug groups while capturing output to exercise RDLEstimate and
  // Check debug paths without flooding stdout.
  getLogger()->setDebugLevel(utl::PAD, "RDLEstimate", 1);
  getLogger()->setDebugLevel(utl::PAD, "Check", 1);
  getLogger()->redirectStringBegin();

  std::vector<odb::dbInst*> insts = {p0, p1, p2, p3, p4, p5};
  PlacerPadPlacer placer(
      getLogger(), block_, insts, odb::Direction2D::South, row_south_);
  placer.setConnections(conns);
  placer.place();
  const std::string debug_log = getLogger()->redirectStringEnd();
  EXPECT_NE(debug_log.find("Estimated RDL routing length"), std::string::npos);

  // Verify strict non-overlapping left-to-right order inside row_south_.
  int prev_xmax = row_south_->getBBox().xMin();
  for (odb::dbInst* inst : insts) {
    EXPECT_EQ(inst->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
    EXPECT_GE(inst->getBBox()->xMin(), prev_xmax);
    EXPECT_LE(inst->getBBox()->xMax(), row_south_->getBBox().xMax());
    prev_xmax = inst->getBBox()->xMax();
  }
}

TEST_F(PadPlacerTest, PlacerPadPlacerBlockageNearEndsAndTunnelingUpAndDown)
{
  // Place three blockages along South row:
  // 1) Near row start [10000, 14000] -> getNearestLegalPosition snaps to end
  // 2) Mid-row [44000, 50000] -> forces PAVA legality swap and tunneling up/down
  // 3) Near row end [86000, 90000] -> getNearestLegalPosition snaps to start
  odb::dbBlockage::create(block_, 10000, 0, 14000, 10000);
  odb::dbBlockage::create(block_, 44000, 0, 50000, 10000);
  odb::dbBlockage::create(block_, 86000, 0, 90000, 10000);

  auto [na, nb, nc, nd, ne, nf]
      = makeNets(block_, "na", "nb", "nc", "nd", "ne", "nf");
  // Cluster pads right onto the start, mid, and end blockages to exercise
  // tunneling both upward and downward plus failed-tunnel neighbor pushing.
  odb::dbITerm* ba = placeBumpOnNet("ba", {11000, 30000}, na);
  odb::dbITerm* bb = placeBumpOnNet("bb", {45000, 30000}, nb);
  odb::dbITerm* bc = placeBumpOnNet("bc", {46000, 30000}, nc);
  odb::dbITerm* bd = placeBumpOnNet("bd", {47000, 30000}, nd);
  odb::dbITerm* be = placeBumpOnNet("be", {48000, 30000}, ne);
  odb::dbITerm* bf = placeBumpOnNet("bf", {87000, 30000}, nf);

  std::vector<odb::dbInst*> insts;
  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> conns;
  const std::vector<std::pair<const char*, odb::dbITerm*>> spec = {
      {"pa", ba}, {"pb", bb}, {"pc", bc}, {"pd", bd}, {"pe", be}, {"pf", bf}};
  for (const auto& [name, bump] : spec) {
    odb::dbInst* inst = createUnplacedPad(pad_master_, name);
    insts.push_back(inst);
    conns[inst].insert(bump);
  }

  PlacerPadPlacer placer(
      getLogger(), block_, insts, odb::Direction2D::South, row_south_);
  placer.setConnections(conns);
  placer.place();

  // All pads must be legally placed (FIRM, in order, clear of all blockages).
  int prev_xmax = 14000;
  for (odb::dbInst* inst : insts) {
    const odb::Rect box = inst->getBBox()->getBox();
    EXPECT_EQ(inst->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
    EXPECT_GE(box.xMin(), prev_xmax);
    EXPECT_LE(box.xMax(), 86000);
    EXPECT_FALSE(box.overlaps(odb::Rect(44000, 0, 50000, 10000)));
    prev_xmax = box.xMax();
  }

  // Also test vertical row (West) with a mid-row blockage.
  odb::dbBlockage::create(block_, 0, 44000, 10000, 50000);
  auto [nv0, nv1, nv2] = makeNets(block_, "nv0", "nv1", "nv2");
  odb::dbITerm* bv0 = placeBumpOnNet("bv0", {30000, 45000}, nv0);
  odb::dbITerm* bv1 = placeBumpOnNet("bv1", {30000, 46000}, nv1);
  odb::dbITerm* bv2 = placeBumpOnNet("bv2", {30000, 47000}, nv2);
  odb::dbInst* w0 = createUnplacedPad(pad_master_, "w0");
  odb::dbInst* w1 = createUnplacedPad(pad_master_, "w1");
  odb::dbInst* w2 = createUnplacedPad(pad_master_, "w2");
  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> vconns;
  vconns[w0].insert(bv0);
  vconns[w1].insert(bv1);
  vconns[w2].insert(bv2);

  PlacerPadPlacer vplacer(
      getLogger(), block_, {w0, w1, w2}, odb::Direction2D::West, row_west_);
  vplacer.setConnections(vconns);
  vplacer.place();

  int prev_ymax = 10000;
  for (odb::dbInst* inst : {w0, w1, w2}) {
    const odb::Rect box = inst->getBBox()->getBox();
    EXPECT_EQ(inst->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
    EXPECT_GE(box.yMin(), prev_ymax);
    EXPECT_FALSE(box.overlaps(odb::Rect(0, 44000, 10000, 50000)));
    prev_ymax = box.yMax();
  }
}

TEST_F(PadPlacerTest, PlacerPadPlacerFailsWhenRowFullyBlocked)
{
  // Block almost the entire row, leaving only 4000 width for 3 pads (12000).
  odb::dbBlockage::create(block_, 14000, 0, 90000, 10000);
  auto [n0, n1, n2] = makeNets(block_, "n0", "n1", "n2");
  odb::dbITerm* b0 = placeBumpOnNet("b0", {11000, 30000}, n0);
  odb::dbITerm* b1 = placeBumpOnNet("b1", {12000, 30000}, n1);
  odb::dbITerm* b2 = placeBumpOnNet("b2", {13000, 30000}, n2);

  odb::dbInst* p0 = createUnplacedPad(pad_master_, "p0");
  odb::dbInst* p1 = createUnplacedPad(pad_master_, "p1");
  odb::dbInst* p2 = createUnplacedPad(pad_master_, "p2");
  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> conns;
  conns[p0].insert(b0);
  conns[p1].insert(b1);
  conns[p2].insert(b2);

  PlacerPadPlacer placer(
      getLogger(), block_, {p0, p1, p2}, odb::Direction2D::South, row_south_);
  placer.setConnections(conns);
  EXPECT_LOGGER_ERROR(placer.place(), "PAD-0047");
}

}  // namespace
}  // namespace pad
