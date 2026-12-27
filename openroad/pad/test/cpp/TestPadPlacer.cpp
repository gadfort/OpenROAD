// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The OpenROAD Authors

// Unit tests for PadPlacer hierarchy: SingleInstPadPlacer,
// CheckerOnlyPadPlacer, UniformPadPlacer, BumpAlignedPadPlacer, and
// PlacerPadPlacer (row geometry, site snapping, OVERLAP outlines, blockage
// shifting, bump alignment/flipping, PAVA pooling, spreading, and tunneling).

#include <cstddef>
#include <cstdint>
#include <cstdlib>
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

namespace pad {
namespace {

// Minimal concrete PadPlacer subclass exposing protected helpers for direct
// unit testing (mirroring pdn's TestGrid / TestableRing pattern).
class TestablePadPlacer : public PadPlacer
{
 public:
  using PadPlacer::checkInstancePlacement;
  using PadPlacer::convertRowIndexToPos;
  using PadPlacer::getInstanceObstructions;
  using PadPlacer::getInstanceOutline;
  using PadPlacer::PadPlacer;
  using PadPlacer::snapToRowSite;

  void place() override {}
};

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

    pad_master_
        = makePadMaster("PAD_4x10", m3_, {1000, 4000, 3000, 6000}, 4000, 10000);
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
  EXPECT_EQ(single_h.snapToRowSite(0), 0);        // clamped below start
  EXPECT_EQ(single_h.snapToRowSite(10400), 0);    // rounds down
  EXPECT_EQ(single_h.snapToRowSite(10600), 1);    // rounds up
  EXPECT_EQ(single_h.snapToRowSite(25000), 15);   // exact site
  EXPECT_EQ(single_h.snapToRowSite(200000), 80);  // clamped to siteCount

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
  // L-shaped master (2 merged OVERLAP rects): notch at [5000, 0] - [10000,
  // 5000].
  odb::dbMaster* l_master = makeMasterWithOverlap(
      "L_PAD", 10000, 10000, {{0, 0, 5000, 10000}, {0, 5000, 10000, 10000}});
  // Single OVERLAP rect occupying bottom-right [5000, 0] - [10000, 4000]
  // (strictly clears y=5000 boundary of L_PAD's upper bar).
  odb::dbMaster* single_ov_master = makeMasterWithOverlap(
      "SINGLE_OV", 10000, 10000, {{5000, 0, 10000, 4000}});
  // Disjoint OVERLAP rects (cannot merge into 1 polygon -> falls back to bbox).
  odb::dbMaster* disjoint_ov_master
      = makeMasterWithOverlap("DISJOINT_OV",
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

  // 2) check_poly && inst_poly: single_ov_master at (21000, 0) places its
  //    OVERLAP rect at [26000,0]-[31000,4000], strictly disjoint from L's
  //    polygon while their bboxes overlap -> LEGAL!
  odb::dbInst* cand_interlock
      = placeInst(single_ov_master, "interlock", {21000, 0});
  //    single_ov_master at (16000, 0) places its OVERLAP rect at
  //    [21000,0]-[26000,4000], intersecting L's stem [20000,0]-[25000,10000]
  //    -> ILLEGAL!
  odb::dbInst* cand_both_hit
      = placeInst(single_ov_master, "both_hit", {16000, 0});

  // 3) !check_poly && inst_poly: L-shaped candidate at (44000, 0) has stem
  //    [44000,0]-[49000,10000] and top bar [44000,5000]-[54000,10000],
  //    strictly disjoint from fixed_plain [50000,0]-[54000,4000] while their
  //    bboxes overlap -> LEGAL!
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
  for (odb::dbInst* c : {
           cand_in_notch,
           cand_hit_l,
           cand_interlock,
           cand_both_hit,
           cand_inst_poly_clear,
           cand_inst_poly_hit,
           cand_disjoint_hit,
       }) {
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

  // Verify exact bboxes, orientations, site alignment, and blockage clearance
  // for every pad in South row.
  EXPECT_EQ(u0->getBBox()->getBox(), odb::Rect(27000, 0, 31000, 10000));
  EXPECT_EQ(u1->getBBox()->getBox(), odb::Rect(54000, 0, 58000, 10000));
  EXPECT_EQ(u2->getBBox()->getBox(), odb::Rect(69000, 0, 73000, 10000));
  for (odb::dbInst* inst : {u0, u1, u2}) {
    EXPECT_EQ(inst->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
    EXPECT_EQ(inst->getOrient(), odb::dbOrientType::R0);
    EXPECT_EQ((inst->getBBox()->xMin() - 10000) % 1000, 0);
    EXPECT_FALSE(
        inst->getBBox()->getBox().overlaps(odb::Rect(48000, 0, 54000, 10000)));
  }

  // Vertical row (West) in LINEAR mode (max_spacing = 0) with a blockage at
  // y = [14000, 18000] forcing the 2nd pad to shift vertically.
  odb::dbBlockage::create(block_, 0, 14000, 10000, 18000);
  odb::dbInst* w0 = createUnplacedPad(pad_master_, "w0");
  odb::dbInst* w1 = createUnplacedPad(pad_master_, "w1");
  UniformPadPlacer linear_w(
      getLogger(), block_, {w0, w1}, odb::Direction2D::West, row_west_, 0);
  linear_w.place();

  EXPECT_EQ(w0->getBBox()->getBox(), odb::Rect(0, 10000, 10000, 14000));
  EXPECT_EQ(w1->getBBox()->getBox(), odb::Rect(0, 18000, 10000, 22000));
  for (odb::dbInst* inst : {w0, w1}) {
    EXPECT_EQ(inst->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
    EXPECT_EQ(inst->getOrient(), odb::dbOrientType::MXR90);
  }

  // Also test North row (horizontal) with blockage shift: 2 pads of width
  // 4000 in 80000 -> spacing = floor(72000/3/1000)*1000 = 24000 -> un0 wants
  // x=34000 ([34000,38000]), overlaps blockage [35000,39000], shifts to 39000;
  // un1 lands at 34000 + 4000 + 24000 = 62000 ([62000,66000]).
  odb::dbBlockage::create(block_, 35000, 90000, 39000, 100000);
  odb::dbInst* un0 = createUnplacedPad(pad_master_, "un0");
  odb::dbInst* un1 = createUnplacedPad(pad_master_, "un1");
  UniformPadPlacer uniform_n(
      getLogger(), block_, {un0, un1}, odb::Direction2D::North, row_north_);
  uniform_n.place();
  EXPECT_EQ(un0->getBBox()->getBox(), odb::Rect(39000, 90000, 43000, 100000));
  EXPECT_EQ(un1->getBBox()->getBox(), odb::Rect(62000, 90000, 66000, 100000));
  for (odb::dbInst* inst : {un0, un1}) {
    EXPECT_EQ(inst->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
    EXPECT_EQ(inst->getOrient(), odb::dbOrientType::MX);
  }
}

TEST_F(PadPlacerTest, BumpAlignedGroupingMultiBumpSlackUnbumpedAndPadFlip)
{
  // Two-pin asymmetric pad master (pins at left x=500 and right x=3500) to
  // exercise performPadFlip() both keeping a flip and undoing a flip.
  odb::dbMaster* two_pin_pad
      = tst::makeMaster(lib_,
                        "PAD_2PIN",
                        4000,
                        10000,
                        {
                            {
                                .name = "P_LEFT",
                                .io_type = odb::dbIoType::INOUT,
                                .layer = m3_,
                                .rect = {200, 4000, 800, 6000},
                            },
                            {
                                .name = "P_RIGHT",
                                .io_type = odb::dbIoType::INOUT,
                                .layer = m3_,
                                .rect = {3200, 4000, 3800, 6000},
                            },
                        },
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
  // Multi-bump pad: two bumps at x=40000 and x=60000 (closest should be
  // chosen).
  odb::dbITerm* b_near = placeBumpOnNet("b_near", {39000, 30000}, n_multi);
  odb::dbITerm* b_far = placeBumpOnNet("b_far", {59000, 30000}, n_multi);
  // Pad that SHOULD flip (P_LEFT connected to bump on the right, P_RIGHT on
  // left).
  odb::dbITerm* b_fl_r = placeBumpOnNet("b_fl_r", {57000, 30000}, n_flip_a);
  odb::dbITerm* b_fl_l = placeBumpOnNet("b_fl_l", {47000, 30000}, n_flip_b);
  // Pad that should NOT flip (P_LEFT connected to bump on the left, P_RIGHT
  // right).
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

  // Verify exact bboxes, orientations, and FIRM status for ALL 6 South pads:
  // Unbumped pad sits at row start.
  EXPECT_EQ(p_unbumped->getBBox()->getBox(), odb::Rect(10000, 0, 14000, 10000));
  // Group {p_grp0, p_grp1} (total width 8000) is centered at x = 25000.
  EXPECT_EQ(p_grp0->getBBox()->getBox(), odb::Rect(21000, 0, 25000, 10000));
  EXPECT_EQ(p_grp1->getBBox()->getBox(), odb::Rect(25000, 0, 29000, 10000));
  // p_multi aligns to closer bump at xCenter=40000.
  EXPECT_EQ(p_multi->getBBox()->getBox(), odb::Rect(38000, 0, 42000, 10000));
  // p_flip aligns to closer bump b_fl_l (xCenter=48000) and flips via MY.
  EXPECT_EQ(p_flip->getBBox()->getBox(), odb::Rect(46000, 0, 50000, 10000));
  EXPECT_EQ(p_flip->getOrient(), odb::dbOrientType::MY);
  // p_keep aligns to closer bump b_kp_l (xCenter=66000) and restores R0.
  EXPECT_EQ(p_keep->getBBox()->getBox(), odb::Rect(64000, 0, 68000, 10000));
  EXPECT_EQ(p_keep->getOrient(), odb::dbOrientType::R0);
  for (odb::dbInst* inst :
       {p_unbumped, p_grp0, p_grp1, p_multi, p_flip, p_keep}) {
    EXPECT_EQ(inst->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
  }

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

  BumpAlignedPadPlacer vplacer(getLogger(),
                               block_,
                               {pw0, pw1, pw_flip},
                               odb::Direction2D::West,
                               row_west_);
  vplacer.setConnections(vconns);
  vplacer.place();

  EXPECT_EQ(pw0->getBBox()->getBox(), odb::Rect(0, 21000, 10000, 25000));
  EXPECT_EQ(pw1->getBBox()->getBox(), odb::Rect(0, 25000, 10000, 29000));
  EXPECT_EQ(pw_flip->getBBox()->getBox(), odb::Rect(0, 49000, 10000, 53000));
  EXPECT_EQ(pw0->getOrient(), odb::dbOrientType::MXR90);
  EXPECT_EQ(pw1->getOrient(), odb::dbOrientType::MXR90);
  EXPECT_EQ(pw_flip->getOrient(),
            odb::dbOrientType(odb::dbOrientType::MXR90).flipX());
  for (odb::dbInst* inst : {pw0, pw1, pw_flip}) {
    EXPECT_EQ(inst->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
  }

  // Also exercise North row in BumpAlignedPadPlacer (group + multi-bump +
  // flip).
  auto [nn0, nn1, nnf_a, nnf_b]
      = makeNets(block_, "nn0", "nn1", "nnf_a", "nnf_b");
  odb::dbITerm* bn0 = placeBumpOnNet("bn0", {24000, 70000}, nn0);
  odb::dbITerm* bn1 = placeBumpOnNet("bn1", {24000, 60000}, nn1);
  odb::dbITerm* bnf_r = placeBumpOnNet("bnf_r", {65000, 70000}, nnf_a);
  odb::dbITerm* bnf_l = placeBumpOnNet("bnf_l", {50000, 70000}, nnf_b);
  odb::dbInst* pn0 = createUnplacedPad(pad_master_, "pn0");
  odb::dbInst* pn1 = createUnplacedPad(pad_master_, "pn1");
  odb::dbInst* pn_flip = createUnplacedPad(two_pin_pad, "pn_flip");
  pn0->findITerm("PAD")->connect(nn0);
  pn1->findITerm("PAD")->connect(nn1);
  pn_flip->findITerm("P_LEFT")->connect(nnf_a);
  pn_flip->findITerm("P_RIGHT")->connect(nnf_b);
  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> nconns;
  nconns[pn0].insert(bn0);
  nconns[pn1].insert(bn1);
  nconns[pn_flip].insert(bnf_r);
  nconns[pn_flip].insert(bnf_l);

  BumpAlignedPadPlacer nplacer(getLogger(),
                               block_,
                               {pn0, pn1, pn_flip},
                               odb::Direction2D::North,
                               row_north_);
  nplacer.setConnections(nconns);
  nplacer.place();
  EXPECT_EQ(pn0->getBBox()->getBox(), odb::Rect(21000, 90000, 25000, 100000));
  EXPECT_EQ(pn1->getBBox()->getBox(), odb::Rect(25000, 90000, 29000, 100000));
  EXPECT_EQ(pn_flip->getBBox()->getBox(),
            odb::Rect(49000, 90000, 53000, 100000));
  EXPECT_EQ(pn_flip->getOrient(),
            odb::dbOrientType(odb::dbOrientType::MX).flipY());

  // Slack (max_travel) clamping on East row: 2 pads (total width 8000) in
  // 80000 row -> max_travel = 72000. First pad wants bump at yCenter=89000,
  // so it must clamp to 10000 + 72000 = 82000, leaving [86000, 90000] for
  // the second pad strictly inside the row.
  auto [ne0, ne1] = makeNets(block_, "ne0", "ne1");
  odb::dbITerm* be0 = placeBumpOnNet("be0", {70000, 88000}, ne0);
  odb::dbInst* pe0 = createUnplacedPad(pad_master_, "pe0");
  odb::dbInst* pe1 = createUnplacedPad(pad_master_, "pe1");
  pe0->findITerm("PAD")->connect(ne0);
  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> econns;
  econns[pe0].insert(be0);
  BumpAlignedPadPlacer eplacer(
      getLogger(), block_, {pe0, pe1}, odb::Direction2D::East, row_east_);
  eplacer.setConnections(econns);
  eplacer.place();
  EXPECT_EQ(pe0->getBBox()->getBox(), odb::Rect(90000, 82000, 100000, 86000));
  EXPECT_EQ(pe1->getBBox()->getBox(), odb::Rect(90000, 86000, 100000, 90000));
  EXPECT_EQ(pe0->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
  EXPECT_EQ(pe1->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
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

  std::vector<odb::dbInst*> insts = {p0, p1, p2, p3, p4, p5};
  PlacerPadPlacer placer(
      getLogger(), block_, insts, odb::Direction2D::South, row_south_);
  placer.setConnections(conns);
  placer.place();

  // Verify strict non-overlapping left-to-right order, site alignment, row
  // bounds, AND bump-proximity/PAVA semantics:
  int prev_xmax = row_south_->getBBox().xMin();
  for (odb::dbInst* inst : insts) {
    const odb::Rect box = inst->getBBox()->getBox();
    EXPECT_EQ(inst->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
    EXPECT_EQ(inst->getOrient(), odb::dbOrientType::R0);
    EXPECT_EQ(box.yMin(), 0);
    EXPECT_EQ(box.yMax(), 10000);
    EXPECT_EQ(box.dx(), 4000);
    EXPECT_EQ((box.xMin() - 10000) % 1000, 0);
    EXPECT_GE(box.xMin(), prev_xmax);
    EXPECT_LE(box.xMax(), row_south_->getBBox().xMax());
    prev_xmax = box.xMax();
  }
  // p1 and p2 (bumps at 55000 and 35000) pool near 45000; p4 (bumps at 60000
  // and 70000) settles near 65000; unbumped p0/p3/p5 interpolate cleanly.
  EXPECT_LE(p0->getBBox()->xMin(), 14000);
  EXPECT_NEAR(p1->getBBox()->getBox().xCenter(), 43000, 4000);
  EXPECT_NEAR(p2->getBBox()->getBox().xCenter(), 47000, 4000);
  EXPECT_GT(p3->getBBox()->xMin(), p2->getBBox()->xMax());
  EXPECT_LT(p3->getBBox()->xMax(), p4->getBBox()->xMin());
  EXPECT_NEAR(p4->getBBox()->getBox().xCenter(), 65000, 3000);
  EXPECT_GE(p5->getBBox()->xMax(), 86000);
}

TEST_F(PadPlacerTest, PlacerPadPlacerBlockageNearEndsAndTunnelingUpAndDown)
{
  // Place three blockages along South row:
  // 1) Near row start [10000, 14000] -> getNearestLegalPosition snaps to end
  // 2) Mid-row [44000, 50000] -> forces PAVA legality swap and tunneling
  // up/down 3) Near row end [86000, 90000] -> getNearestLegalPosition snaps to
  // start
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
      {"pa", ba},
      {"pb", bb},
      {"pc", bc},
      {"pd", bd},
      {"pe", be},
      {"pf", bf},
  };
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

  // Exercise PAVA legal-position swap and failed-tunneling neighbor pushing
  // (move-up and move-down across a wide mid-row blockage on North row).
  odb::dbBlockage::create(block_, 42000, 90000, 58000, 100000);
  std::vector<odb::dbInst*> ninsts;
  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> nconns;
  const std::vector<int> bump_xs = {
      59000,
      39000,
      40000,
      41000,
      41500,
      41500,
      58500,
      58500,
      59000,
      60000,
      61000,
      35000,
  };
  for (size_t i = 0; i < bump_xs.size(); ++i) {
    odb::dbNet* net
        = odb::dbNet::create(block_, ("nt_" + std::to_string(i)).c_str());
    odb::dbITerm* b = placeBumpOnNet(
        ("bt_" + std::to_string(i)).c_str(), {bump_xs[i], 70000}, net);
    odb::dbInst* p
        = createUnplacedPad(pad_master_, ("pt_" + std::to_string(i)).c_str());
    ninsts.push_back(p);
    nconns[p].insert(b);
  }

  PlacerPadPlacer nplacer(
      getLogger(), block_, ninsts, odb::Direction2D::North, row_north_);
  nplacer.setConnections(nconns);
  nplacer.place();

  int prev_nxmax = 10000;
  for (odb::dbInst* inst : ninsts) {
    const odb::Rect box = inst->getBBox()->getBox();
    EXPECT_EQ(inst->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
    EXPECT_GE(box.xMin(), prev_nxmax);
    EXPECT_FALSE(box.overlaps(odb::Rect(42000, 90000, 58000, 100000)));
    prev_nxmax = box.xMax();
  }
}

TEST_F(PadPlacerTest, PlacerPadPlacerMixedWidthFailedTunnelingPushesNeighbors)
{
  // Wide pads (8000) tunneling up and down across a mid-row blockage when
  // adjacent narrow pads (2000) sit flush against the opposite blockage edge
  // (making high_bound/low_bound obstructed for the wide pad) exercises both
  // move-up and move-down failed_tunnel_positions neighbor pushing.
  odb::dbMaster* wide_pad
      = makePadMaster("WIDE_8x10", m3_, {1000, 4000, 3000, 6000}, 8000, 10000);
  odb::dbMaster* narrow_pad
      = makePadMaster("NARROW_2x10", m3_, {500, 4000, 1500, 6000}, 2000, 10000);

  // Move-up case on South row: blockage [42000, 52000].
  // Wide pad p_up wants to cross upward (bump at 50000), while narrow pads
  // n_r0/n_r1 sit right at the upper edge (bump at 53000) blocking its jump.
  odb::dbBlockage::create(block_, 42000, 0, 52000, 10000);
  auto [nu0, nu1, nu2, nu3] = makeNets(block_, "nu0", "nu1", "nu2", "nu3");
  odb::dbITerm* bu0 = placeBumpOnNet("bu0", {36000, 30000}, nu0);
  odb::dbITerm* bu1 = placeBumpOnNet("bu1", {41000, 30000}, nu1);
  odb::dbITerm* bu2 = placeBumpOnNet("bu2", {53000, 30000}, nu2);
  odb::dbITerm* bu3 = placeBumpOnNet("bu3", {55000, 30000}, nu3);

  odb::dbInst* pu0 = createUnplacedPad(wide_pad, "pu0");
  odb::dbInst* pu1 = createUnplacedPad(wide_pad, "pu1");
  odb::dbInst* pu2 = createUnplacedPad(narrow_pad, "pu2");
  odb::dbInst* pu3 = createUnplacedPad(narrow_pad, "pu3");
  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> uconns;
  uconns[pu0].insert(bu0);
  uconns[pu1].insert(bu1);
  uconns[pu2].insert(bu2);
  uconns[pu3].insert(bu3);

  PlacerPadPlacer uplacer(getLogger(),
                          block_,
                          {pu0, pu1, pu2, pu3},
                          odb::Direction2D::South,
                          row_south_);
  uplacer.setConnections(uconns);
  uplacer.place();

  int prev_x = 10000;
  for (odb::dbInst* inst : {pu0, pu1, pu2, pu3}) {
    const odb::Rect box = inst->getBBox()->getBox();
    EXPECT_EQ(inst->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
    EXPECT_GE(box.xMin(), prev_x);
    EXPECT_FALSE(box.overlaps(odb::Rect(42000, 0, 52000, 10000)));
    prev_x = box.xMax();
  }

  // Move-down case on North row: blockage [42000, 52000].
  // Narrow pads sit flush at left edge (x=40000..42000), while wide pads on
  // the right are pushed downward across the blockage.
  odb::dbBlockage::create(block_, 42000, 90000, 52000, 100000);
  auto [nd0, nd1, nd2, nd3] = makeNets(block_, "nd0", "nd1", "nd2", "nd3");
  odb::dbITerm* bd0 = placeBumpOnNet("bd0", {38000, 70000}, nd0);
  odb::dbITerm* bd1 = placeBumpOnNet("bd1", {40500, 70000}, nd1);
  odb::dbITerm* bd2 = placeBumpOnNet("bd2", {53000, 70000}, nd2);
  odb::dbITerm* bd3 = placeBumpOnNet("bd3", {56000, 70000}, nd3);

  odb::dbInst* pd0 = createUnplacedPad(narrow_pad, "pd0");
  odb::dbInst* pd1 = createUnplacedPad(narrow_pad, "pd1");
  odb::dbInst* pd2 = createUnplacedPad(wide_pad, "pd2");
  odb::dbInst* pd3 = createUnplacedPad(wide_pad, "pd3");
  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> dconns;
  dconns[pd0].insert(bd0);
  dconns[pd1].insert(bd1);
  dconns[pd2].insert(bd2);
  dconns[pd3].insert(bd3);

  PlacerPadPlacer dplacer(getLogger(),
                          block_,
                          {pd0, pd1, pd2, pd3},
                          odb::Direction2D::North,
                          row_north_);
  dplacer.setConnections(dconns);
  dplacer.place();

  prev_x = 10000;
  for (odb::dbInst* inst : {pd0, pd1, pd2, pd3}) {
    const odb::Rect box = inst->getBBox()->getBox();
    EXPECT_EQ(inst->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
    EXPECT_GE(box.xMin(), prev_x);
    EXPECT_FALSE(box.overlaps(odb::Rect(42000, 90000, 52000, 100000)));
    prev_x = box.xMax();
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

TEST_F(PadPlacerTest, NonZeroMasterOriginAndPlacementStatusObstructions)
{
  // Master with non-zero LEF ORIGIN (-1000, -2000) has placement boundary
  // [1000, 2000] - [5000, 12000] (still 4000 x 10000).
  odb::dbMaster* origin_pad = odb::dbMaster::create(lib_, "ORIGIN_PAD");
  origin_pad->setType(odb::dbMasterType::PAD);
  origin_pad->setWidth(4000);
  origin_pad->setHeight(10000);
  origin_pad->setOrigin(-1000, -2000);
  odb::dbMTerm* mt = odb::dbMTerm::create(
      origin_pad, "PAD", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
  odb::dbMPin* mp = odb::dbMPin::create(mt);
  odb::dbBox::create(mp, m3_, 2000, 4000, 4000, 6000);
  origin_pad->setFrozen();

  odb::dbInst* p_orig = createUnplacedPad(origin_pad, "p_orig");
  SingleInstPadPlacer south(
      getLogger(), block_, odb::Direction2D::South, row_south_);
  south.place(p_orig, 20000, odb::dbOrientType::R0);
  EXPECT_EQ(p_orig->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
  EXPECT_EQ(p_orig->getBBox()->getBox(), odb::Rect(20000, 0, 24000, 10000));

  // Placement status checks in populateObstructions:
  // - PLACED (not fixed) is ignored as an obstruction.
  // - LOCKED and COVER are fixed and MUST act as obstructions.
  placeInst(pad_master_,
            "placed_only",
            {30000, 0},
            odb::dbOrientType::R0,
            odb::dbPlacementStatus::PLACED);
  placeInst(pad_master_,
            "locked_inst",
            {40000, 0},
            odb::dbOrientType::R0,
            odb::dbPlacementStatus::LOCKED);
  placeInst(pad_master_,
            "cover_status_inst",
            {50000, 0},
            odb::dbOrientType::R0,
            odb::dbPlacementStatus::COVER);

  odb::dbInst* c_over_placed = placeInst(pad_master_,
                                         "c_placed",
                                         {30000, 0},
                                         odb::dbOrientType::R0,
                                         odb::dbPlacementStatus::PLACED);
  odb::dbInst* c_over_locked = placeInst(pad_master_,
                                         "c_locked",
                                         {40000, 0},
                                         odb::dbOrientType::R0,
                                         odb::dbPlacementStatus::PLACED);
  odb::dbInst* c_over_cover = placeInst(pad_master_,
                                        "c_cover",
                                        {50000, 0},
                                        odb::dbOrientType::R0,
                                        odb::dbPlacementStatus::PLACED);

  CheckerOnlyPadPlacer checker(getLogger(),
                               block_,
                               row_south_,
                               {c_over_placed, c_over_locked, c_over_cover});
  EXPECT_TRUE(checker.check(c_over_placed));
  EXPECT_FALSE(checker.check(c_over_locked));
  EXPECT_FALSE(checker.check(c_over_cover));

  // Placing a COVER_BUMP via SingleInstPadPlacer adds its pin to
  // term_obstructions_ (addInstanceObstructions cover branch), blocking a
  // different-net pad at the same location.
  odb::dbNet* n_cov0 = odb::dbNet::create(block_, "n_cov0");
  odb::dbNet* n_cov1 = odb::dbNet::create(block_, "n_cov1");
  odb::dbInst* cov_inst = createUnplacedPad(bump_master_, "cov_via_placer");
  cov_inst->findITerm("PAD")->connect(n_cov0);
  south.place(cov_inst, 60000, odb::dbOrientType::R0);
  EXPECT_EQ(cov_inst->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
  odb::dbInst* pad_conflict = createUnplacedPad(pad_master_, "pad_over_cov");
  pad_conflict->findITerm("PAD")->connect(n_cov1);
  EXPECT_LOGGER_ERROR(south.place(pad_conflict, 60000, odb::dbOrientType::R0),
                      "PAD-0001");
}

TEST_F(PadPlacerTest, RotatedOverlapPolygonsOnNorthWestAndEastRows)
{
  // L-shaped master (10000x10000): solid left stem [0,0]-[5000,10000] and top
  // bar [0,5000]-[10000,10000], leaving notch at [5000,0]-[10000,5000].
  odb::dbMaster* l_master
      = makeMasterWithOverlap("ROT_L_PAD",
                              10000,
                              10000,
                              {{0, 0, 5000, 10000}, {0, 5000, 10000, 10000}});
  odb::dbMaster* probe
      = makePadMaster("PROBE_4x4", m3_, {0, 0, 1000, 1000}, 4000, 4000);

  // North row (MX): local y flips, so notch moves to top-right
  // [25000, 95000]-[30000, 100000] and solid bar sits at y=[90000, 95000].
  odb::dbInst* l_north = odb::dbInst::create(block_, l_master, "l_north");
  l_north->setOrient(odb::dbOrientType::MX);
  l_north->setLocation(20000, 90000);
  l_north->setPlacementStatus(odb::dbPlacementStatus::FIRM);

  odb::dbInst* n_clear = placeInst(probe,
                                   "n_clear",
                                   {26000, 96000},
                                   odb::dbOrientType::R0,
                                   odb::dbPlacementStatus::PLACED);
  odb::dbInst* n_hit = placeInst(probe,
                                 "n_hit",
                                 {26000, 90000},
                                 odb::dbOrientType::R0,
                                 odb::dbPlacementStatus::PLACED);
  CheckerOnlyPadPlacer check_n(
      getLogger(), block_, row_north_, {n_clear, n_hit});
  EXPECT_TRUE(check_n.check(n_clear));
  EXPECT_FALSE(check_n.check(n_hit));

  // West row (MXR90): (x, y) -> (y, x), placed at [0, 20000]-[10000, 30000]:
  // local notch [5000..10000, 0..5000] maps to x=[0..5000], y=[25000..30000]
  // while solid top bar occupies x=[5000..10000], y=[20000..30000].
  odb::dbInst* l_west = odb::dbInst::create(block_, l_master, "l_west");
  l_west->setOrient(odb::dbOrientType::MXR90);
  l_west->setLocation(0, 20000);
  l_west->setPlacementStatus(odb::dbPlacementStatus::FIRM);

  odb::dbInst* w_clear = placeInst(probe,
                                   "w_clear",
                                   {0, 26000},
                                   odb::dbOrientType::R0,
                                   odb::dbPlacementStatus::PLACED);
  odb::dbInst* w_hit = placeInst(probe,
                                 "w_hit",
                                 {6000, 26000},
                                 odb::dbOrientType::R0,
                                 odb::dbPlacementStatus::PLACED);
  CheckerOnlyPadPlacer check_w(
      getLogger(), block_, row_west_, {w_clear, w_hit});
  EXPECT_TRUE(check_w.check(w_clear));
  EXPECT_FALSE(check_w.check(w_hit));

  // East row (R90): (x, y) -> (-y, x), shifted to [90000, 20000]-[100000,
  // 30000]: local notch [5000..10000, 0..5000] maps to x=[95000..100000],
  // y=[25000..30000].
  odb::dbInst* l_east = odb::dbInst::create(block_, l_master, "l_east");
  l_east->setOrient(odb::dbOrientType::R90);
  l_east->setLocation(90000, 20000);
  l_east->setPlacementStatus(odb::dbPlacementStatus::FIRM);

  odb::dbInst* e_clear = placeInst(probe,
                                   "e_clear",
                                   {96000, 26000},
                                   odb::dbOrientType::R0,
                                   odb::dbPlacementStatus::PLACED);
  odb::dbInst* e_hit = placeInst(probe,
                                 "e_hit",
                                 {90000, 26000},
                                 odb::dbOrientType::R0,
                                 odb::dbPlacementStatus::PLACED);
  CheckerOnlyPadPlacer check_e(
      getLogger(), block_, row_east_, {e_clear, e_hit});
  EXPECT_TRUE(check_e.check(e_clear));
  EXPECT_FALSE(check_e.check(e_hit));
}

TEST_F(PadPlacerTest, PlacerPadPlacerTunnelingQualityAndSideOfBlockage)
{
  // South row with a mid-row blockage [44000, 52000]:
  // Pads p0, p1 have bumps left of the blockage; p2, p3, p4 have bumps right
  // of the blockage. Verify every pad lands on the correct side of the
  // blockage near its bump and total X-wirelength is much better than naive
  // left-to-right packing.
  odb::dbBlockage::create(block_, 44000, 0, 52000, 10000);
  const std::vector<int> south_bump_xs = {23000, 37000, 55000, 63000, 75000};
  std::vector<odb::dbInst*> south_insts;
  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> south_conns;
  std::vector<int> bump_centers;
  for (size_t i = 0; i < south_bump_xs.size(); ++i) {
    odb::dbNet* net
        = odb::dbNet::create(block_, ("ns_q_" + std::to_string(i)).c_str());
    odb::dbITerm* bump = placeBumpOnNet(
        ("bs_q_" + std::to_string(i)).c_str(), {south_bump_xs[i], 30000}, net);
    odb::dbInst* pad
        = createUnplacedPad(pad_master_, ("ps_q_" + std::to_string(i)).c_str());
    south_insts.push_back(pad);
    south_conns[pad].insert(bump);
    bump_centers.push_back(bump->getBBox().xCenter());
  }

  PlacerPadPlacer south_placer(
      getLogger(), block_, south_insts, odb::Direction2D::South, row_south_);
  south_placer.setConnections(south_conns);
  south_placer.place();

  int64_t total_x_wl = 0;
  int prev_xmax = 10000;
  for (size_t i = 0; i < south_insts.size(); ++i) {
    const odb::Rect box = south_insts[i]->getBBox()->getBox();
    EXPECT_EQ(south_insts[i]->getPlacementStatus(),
              odb::dbPlacementStatus::FIRM);
    EXPECT_GE(box.xMin(), prev_xmax);
    EXPECT_LE(box.xMax(), 90000);
    EXPECT_FALSE(box.overlaps(odb::Rect(44000, 0, 52000, 10000)));
    prev_xmax = box.xMax();
    total_x_wl += std::abs(box.xCenter() - bump_centers[i]);
  }
  // Pads 0, 1 stay left of blockage; pads 2, 3, 4 settle right of blockage.
  EXPECT_LE(south_insts[0]->getBBox()->xMax(), 44000);
  EXPECT_LE(south_insts[1]->getBBox()->xMax(), 44000);
  EXPECT_GE(south_insts[2]->getBBox()->xMin(), 52000);
  EXPECT_GE(south_insts[3]->getBBox()->xMin(), 52000);
  EXPECT_GE(south_insts[4]->getBBox()->xMin(), 52000);
  // Ideal centers are all legal and non-overlapping, so total X-wirelength
  // should stay tiny (naive left-packing would exceed 160,000 DBU).
  EXPECT_LE(total_x_wl, 6000);

  // North row with blockage [42000, 50000]:
  // q0's bump is at xCenter=44000 (closer to left edge 42000), q1's bump is at
  // xCenter=48000 (closer to right edge 50000), q2's bump is at xCenter=71000.
  // Verify PAVA/legalization splits q0 to the left and q1, q2 to the right.
  odb::dbBlockage::create(block_, 42000, 90000, 50000, 100000);
  auto [nq0, nq1, nq2] = makeNets(block_, "nq0", "nq1", "nq2");
  odb::dbITerm* bq0 = placeBumpOnNet("bq0", {43000, 70000}, nq0);
  odb::dbITerm* bq1 = placeBumpOnNet("bq1", {47000, 70000}, nq1);
  odb::dbITerm* bq2 = placeBumpOnNet("bq2", {70000, 70000}, nq2);

  odb::dbInst* q0 = createUnplacedPad(pad_master_, "q0");
  odb::dbInst* q1 = createUnplacedPad(pad_master_, "q1");
  odb::dbInst* q2 = createUnplacedPad(pad_master_, "q2");
  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> north_conns;
  north_conns[q0].insert(bq0);
  north_conns[q1].insert(bq1);
  north_conns[q2].insert(bq2);

  PlacerPadPlacer north_placer(
      getLogger(), block_, {q0, q1, q2}, odb::Direction2D::North, row_north_);
  north_placer.setConnections(north_conns);
  north_placer.place();

  EXPECT_LE(q0->getBBox()->xMax(), 42000);
  EXPECT_GE(q1->getBBox()->xMin(), 50000);
  EXPECT_GE(q2->getBBox()->xMin(), q1->getBBox()->xMax());
  EXPECT_NEAR(q2->getBBox()->getBox().xCenter(), 71000, 2000);
}

TEST_F(PadPlacerTest, PlacerPadPlacerUnbumpedAllConsecutiveAndOutOfRowBumps)
{
  odb::dbMaster* narrow_pad
      = makePadMaster("U_NARROW", m3_, {0, 0, 1000, 1000}, 2000, 10000);
  odb::dbMaster* wide_pad
      = makePadMaster("U_WIDE", m3_, {0, 0, 1000, 1000}, 6000, 10000);

  // 1) All pads unbumped with mixed widths on South row:
  //    initialPoolMapping anchors first at row start (10000) and last at row
  //    end (90000) and interpolates interior pads proportionally to widths.
  odb::dbInst* a0 = createUnplacedPad(pad_master_, "a0");
  odb::dbInst* a1 = createUnplacedPad(narrow_pad, "a1");
  odb::dbInst* a2 = createUnplacedPad(wide_pad, "a2");
  odb::dbInst* a3 = createUnplacedPad(pad_master_, "a3");
  PlacerPadPlacer all_unbumped(getLogger(),
                               block_,
                               {a0, a1, a2, a3},
                               odb::Direction2D::South,
                               row_south_);
  all_unbumped.place();

  EXPECT_EQ(a0->getBBox()->xMin(), 10000);
  EXPECT_EQ(a3->getBBox()->xMax(), 90000);
  int prev_xmax = 10000;
  for (odb::dbInst* inst : {a0, a1, a2, a3}) {
    const odb::Rect box = inst->getBBox()->getBox();
    EXPECT_EQ(inst->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
    EXPECT_GE(box.xMin(), prev_xmax);
    prev_xmax = box.xMax();
  }
  EXPECT_GT(a1->getBBox()->xMin(), a0->getBBox()->xMax());
  EXPECT_GT(a2->getBBox()->xMin(), a1->getBBox()->xMax());
  EXPECT_GT(a3->getBBox()->xMin(), a2->getBBox()->xMax());

  // 2) Three consecutive unbumped pads between two bumped anchors on North
  //    row: interior pads spread cleanly between x=20000 and x=80000.
  auto [nc0, nc4] = makeNets(block_, "nc0", "nc4");
  odb::dbITerm* bc0 = placeBumpOnNet("bc0", {19000, 70000}, nc0);
  odb::dbITerm* bc4 = placeBumpOnNet("bc4", {79000, 70000}, nc4);
  odb::dbInst* c0 = createUnplacedPad(pad_master_, "c0");
  odb::dbInst* c1 = createUnplacedPad(pad_master_, "c1");
  odb::dbInst* c2 = createUnplacedPad(pad_master_, "c2");
  odb::dbInst* c3 = createUnplacedPad(pad_master_, "c3");
  odb::dbInst* c4 = createUnplacedPad(pad_master_, "c4");
  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> consec_conns;
  consec_conns[c0].insert(bc0);
  consec_conns[c4].insert(bc4);

  PlacerPadPlacer consec_placer(getLogger(),
                                block_,
                                {c0, c1, c2, c3, c4},
                                odb::Direction2D::North,
                                row_north_);
  consec_placer.setConnections(consec_conns);
  consec_placer.place();

  EXPECT_NEAR(c0->getBBox()->getBox().xCenter(), 20000, 2000);
  EXPECT_NEAR(c4->getBBox()->getBox().xCenter(), 80000, 2000);
  EXPECT_GT(c1->getBBox()->xMin(), c0->getBBox()->xMax());
  EXPECT_GT(c2->getBBox()->xMin(), c1->getBBox()->xMax());
  EXPECT_GT(c3->getBBox()->xMin(), c2->getBBox()->xMax());
  EXPECT_LT(c3->getBBox()->xMax(), c4->getBBox()->xMin());

  // 3) Bumps outside West row bounds [10000, 90000] clamp legally to row ends.
  auto [no0, no1] = makeNets(block_, "no0", "no1");
  odb::dbITerm* bo0 = placeBumpOnNet("bo0", {30000, 1000}, no0);
  odb::dbITerm* bo1 = placeBumpOnNet("bo1", {30000, 97000}, no1);
  odb::dbInst* o0 = createUnplacedPad(pad_master_, "o0");
  odb::dbInst* o1 = createUnplacedPad(pad_master_, "o1");
  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> out_conns;
  out_conns[o0].insert(bo0);
  out_conns[o1].insert(bo1);

  PlacerPadPlacer out_placer(
      getLogger(), block_, {o0, o1}, odb::Direction2D::West, row_west_);
  out_placer.setConnections(out_conns);
  out_placer.place();

  EXPECT_EQ(o0->getBBox()->getBox(), odb::Rect(0, 10000, 10000, 14000));
  EXPECT_EQ(o1->getBBox()->getBox(), odb::Rect(0, 86000, 10000, 90000));
}

TEST_F(PadPlacerTest,
       UniformAndBumpAlignedEdgeCasesMaxSpacingMixedWidthAndOutOfOrder)
{
  odb::dbMaster* narrow_pad
      = makePadMaster("M_NARROW", m3_, {0, 0, 1000, 1000}, 2000, 10000);
  odb::dbMaster* wide_pad
      = makePadMaster("M_WIDE", m3_, {0, 0, 1000, 1000}, 8000, 10000);

  // 1) UniformPadPlacer with explicit finite max_spacing (5000) and mixed
  //    widths (4000, 8000, 2000) on South row.
  odb::dbInst* um0 = createUnplacedPad(pad_master_, "um0");
  odb::dbInst* um1 = createUnplacedPad(wide_pad, "um1");
  odb::dbInst* um2 = createUnplacedPad(narrow_pad, "um2");
  UniformPadPlacer capped(getLogger(),
                          block_,
                          {um0, um1, um2},
                          odb::Direction2D::South,
                          row_south_,
                          /*max_spacing=*/5000);
  capped.place();

  EXPECT_EQ(um0->getBBox()->getBox(), odb::Rect(15000, 0, 19000, 10000));
  EXPECT_EQ(um1->getBBox()->getBox(), odb::Rect(24000, 0, 32000, 10000));
  EXPECT_EQ(um2->getBBox()->getBox(), odb::Rect(37000, 0, 39000, 10000));

  // 2) Single-pad UniformPadPlacer centers the pad on East row:
  //    spacing = floor((80000 - 4000) / 2 / 1000) * 1000 = 38000 -> y=48000.
  odb::dbInst* esingle = createUnplacedPad(pad_master_, "esingle");
  UniformPadPlacer single_east(
      getLogger(), block_, {esingle}, odb::Direction2D::East, row_east_);
  single_east.place();
  EXPECT_EQ(esingle->getBBox()->getBox(),
            odb::Rect(90000, 48000, 100000, 52000));

  // 3) UniformPadPlacer multi-hop shift across two consecutive blockages on
  //    West row (gap of 2000 < pad width 4000 forces skipping past both) and
  //    PAD-0119 when a blockage near row end leaves no room.
  odb::dbBlockage::create(block_, 0, 10000, 10000, 16000);
  odb::dbBlockage::create(block_, 0, 18000, 10000, 26000);
  odb::dbInst* wm0 = createUnplacedPad(pad_master_, "wm0");
  UniformPadPlacer linear_hop(getLogger(),
                              block_,
                              {wm0},
                              odb::Direction2D::West,
                              row_west_,
                              /*max_spacing=*/0);
  linear_hop.place();
  EXPECT_EQ(wm0->getBBox()->getBox(), odb::Rect(0, 26000, 10000, 30000));

  odb::dbBlockage::create(block_, 0, 30000, 10000, 90000);
  odb::dbInst* wm_over = createUnplacedPad(pad_master_, "wm_over");
  UniformPadPlacer linear_over(getLogger(),
                               block_,
                               {wm_over},
                               odb::Direction2D::West,
                               row_west_,
                               /*max_spacing=*/0);
  EXPECT_LOGGER_ERROR(linear_over.place(), "PAD-0119");

  // 4) BumpAlignedPadPlacer on North row:
  //    - Out-of-order bumps (bo0 wants x=40000, bo1 wants x=25000) clamps bo1
  //      against bo0 without moving backward.
  //    - Group {bg0, bg1} centered on blockage [58000, 64000] shifts past it.
  odb::dbBlockage::create(block_, 58000, 90000, 64000, 100000);
  auto [nbo0, nbo1, nbg0, nbg1]
      = makeNets(block_, "nbo0", "nbo1", "nbg0", "nbg1");
  odb::dbITerm* b_o0 = placeBumpOnNet("b_o0", {39000, 70000}, nbo0);
  odb::dbITerm* b_o1 = placeBumpOnNet("b_o1", {24000, 70000}, nbo1);
  odb::dbITerm* b_g0 = placeBumpOnNet("b_g0", {59000, 70000}, nbg0);
  odb::dbITerm* b_g1 = placeBumpOnNet("b_g1", {59000, 60000}, nbg1);
  odb::dbInst* bo0 = createUnplacedPad(pad_master_, "bo0");
  odb::dbInst* bo1 = createUnplacedPad(pad_master_, "bo1");
  odb::dbInst* bg0 = createUnplacedPad(pad_master_, "bg0");
  odb::dbInst* bg1 = createUnplacedPad(pad_master_, "bg1");
  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> bconns;
  bconns[bo0].insert(b_o0);
  bconns[bo1].insert(b_o1);
  bconns[bg0].insert(b_g0);
  bconns[bg1].insert(b_g1);

  BumpAlignedPadPlacer bplacer(getLogger(),
                               block_,
                               {bo0, bo1, bg0, bg1},
                               odb::Direction2D::North,
                               row_north_);
  bplacer.setConnections(bconns);
  bplacer.place();

  EXPECT_EQ(bo0->getBBox()->getBox(), odb::Rect(38000, 90000, 42000, 100000));
  EXPECT_EQ(bo1->getBBox()->getBox(), odb::Rect(42000, 90000, 46000, 100000));
  EXPECT_GE(bg0->getBBox()->xMin(), 64000);
  EXPECT_EQ(bg1->getBBox()->xMin(), bg0->getBBox()->xMax());
  EXPECT_FALSE(bg0->getBBox()->getBox().overlaps(
      odb::Rect(58000, 90000, 64000, 100000)));
  EXPECT_FALSE(bg1->getBBox()->getBox().overlaps(
      odb::Rect(58000, 90000, 64000, 100000)));

  // 5) SingleInstPadPlacer uses OVERLAP outline polygons during place():
  //    a 4000x4000 pad fits legally inside L_PAD's notch with
  //    allow_overlap=false, while placing on L_PAD's solid stem triggers
  //    PAD-0001.
  odb::dbMaster* l_master
      = makeMasterWithOverlap("PLACE_L_PAD",
                              10000,
                              10000,
                              {{0, 0, 5000, 10000}, {0, 5000, 10000, 10000}});
  odb::dbMaster* small_pad
      = makePadMaster("SMALL_4x4", m3_, {0, 0, 1000, 1000}, 4000, 4000);
  placeInst(l_master, "fixed_l_place", {60000, 0});

  SingleInstPadPlacer single_s(
      getLogger(), block_, odb::Direction2D::South, row_south_);
  odb::dbInst* in_notch = createUnplacedPad(small_pad, "place_in_notch");
  single_s.place(in_notch, 66000, odb::dbOrientType::R0, false);
  EXPECT_EQ(in_notch->getPlacementStatus(), odb::dbPlacementStatus::FIRM);
  EXPECT_EQ(in_notch->getBBox()->getBox(), odb::Rect(66000, 0, 70000, 4000));

  odb::dbInst* on_stem = createUnplacedPad(small_pad, "place_on_stem");
  EXPECT_LOGGER_ERROR(
      single_s.place(on_stem, 61000, odb::dbOrientType::R0, false), "PAD-0001");
}

TEST_F(PadPlacerTest,
       SpacingBloatCenterDistanceInterpolationAndLegalSnapBoundaries)
{
  // 1) getInstanceObstructions bloating by M3 spacing (1000 DBU):
  //    A different-net cover bump at [20000, 4000]-[22000, 6000] must reject
  //    non-overlapping pad pins and master OBS at a strict 500 DBU gap
  //    ([19000, 19500], inside the +1000 spacing bloat), while accepting a
  //    2500 DBU gap ([17000, 17500]).
  auto [n_sp_a, n_sp_b] = makeNets(block_, "n_sp_a", "n_sp_b");
  placeBumpOnNet("b_sp_a", {20000, 4000}, n_sp_a);
  odb::dbMaster* edge_pin_pad
      = makePadMaster("EDGE_PIN", m3_, {3000, 4000, 3500, 6000}, 4000, 10000);
  odb::dbMaster* edge_obs_pad = makeMasterWithOverlap(
      "EDGE_OBS", 4000, 10000, {}, {{3000, 4000, 3500, 6000}});

  SingleInstPadPlacer sp_placer(
      getLogger(), block_, odb::Direction2D::South, row_south_);
  odb::dbInst* p_pin_near = createUnplacedPad(edge_pin_pad, "p_pin_near");
  p_pin_near->findITerm("PAD")->connect(n_sp_b);
  EXPECT_LOGGER_ERROR(
      sp_placer.place(p_pin_near, 16000, odb::dbOrientType::R0, false),
      "PAD-0001");

  odb::dbInst* p_obs_near = createUnplacedPad(edge_obs_pad, "p_obs_near");
  p_obs_near->findITerm("PAD")->connect(n_sp_a);
  EXPECT_LOGGER_ERROR(
      sp_placer.place(p_obs_near, 16000, odb::dbOrientType::R0, false),
      "PAD-0001");

  odb::dbInst* p_pin_far = createUnplacedPad(edge_pin_pad, "p_pin_far");
  p_pin_far->findITerm("PAD")->connect(n_sp_b);
  sp_placer.place(p_pin_far, 14000, odb::dbOrientType::R0, false);
  EXPECT_EQ(p_pin_far->getPlacementStatus(), odb::dbPlacementStatus::FIRM);

  // Direct protected-helper checks via TestablePadPlacer: verify unbloated vs
  // bloated getInstanceObstructions rects and convertRowIndexToPos round-trip.
  TestablePadPlacer probe_placer(
      getLogger(), block_, {}, odb::Direction2D::South, row_south_);
  EXPECT_EQ(
      probe_placer.convertRowIndexToPos(probe_placer.snapToRowSite(25000)),
      25000);
  const auto unbloated = probe_placer.getInstanceObstructions(p_pin_far, false);
  const auto bloated = probe_placer.getInstanceObstructions(p_pin_far, true);
  ASSERT_TRUE(unbloated.contains(m3_));
  ASSERT_TRUE(bloated.contains(m3_));
  EXPECT_EQ(std::get<0>(*unbloated.at(m3_).begin()),
            odb::Rect(17000, 4000, 17500, 6000));
  EXPECT_EQ(std::get<0>(*bloated.at(m3_).begin()),
            odb::Rect(16000, 3000, 18500, 7000));

  // 2) BumpAlignedPadPlacer::computePadBumpDistance center offset
  //    (center_pos + inst_width / 2) on both horizontal (North) and vertical
  //    (West) rows: wide pad (width 8000, half 4000) starting at offset 10000
  //    has true center 14000 (vs 6000 for -half or 26000 for *2).
  odb::dbMaster* wide8
      = makePadMaster("WIDE8", m3_, {3000, 4000, 5000, 6000}, 8000, 10000);
  auto [nd_h1, nd_h2, nd_v1, nd_v2]
      = makeNets(block_, "nd_h1", "nd_h2", "nd_v1", "nd_v2");
  // Horizontal (North): bumps at xCenter=10000 and xCenter=17000 -> 14000 is
  // closer to 17000 (dist 3000 < 4000), whereas -half(6000) picks 10000!
  odb::dbITerm* bh_lo = placeBumpOnNet("bh_lo", {9000, 70000}, nd_h1);
  odb::dbITerm* bh_hi = placeBumpOnNet("bh_hi", {16000, 70000}, nd_h1);
  // Second pad starts at offset=21000 (true center 25000 vs *2=37000): bumps
  // at xCenter=22000 and xCenter=29000 -> 25000 is closer to 22000 (dist 3000
  // < 4000), whereas *2(37000) picks 29000!
  odb::dbITerm* bh2_lo = placeBumpOnNet("bh2_lo", {21000, 70000}, nd_h2);
  odb::dbITerm* bh2_hi = placeBumpOnNet("bh2_hi", {28000, 70000}, nd_h2);
  odb::dbInst* ph1 = createUnplacedPad(wide8, "ph1");
  odb::dbInst* ph2 = createUnplacedPad(wide8, "ph2");
  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> hconns;
  hconns[ph1].insert(bh_lo);
  hconns[ph1].insert(bh_hi);
  hconns[ph2].insert(bh2_lo);
  hconns[ph2].insert(bh2_hi);
  BumpAlignedPadPlacer ba_h(
      getLogger(), block_, {ph1, ph2}, odb::Direction2D::North, row_north_);
  ba_h.setConnections(hconns);
  ba_h.place();
  EXPECT_EQ(ph1->getBBox()->getBox(), odb::Rect(13000, 90000, 21000, 100000));
  EXPECT_EQ(ph2->getBBox()->getBox(), odb::Rect(21000, 90000, 29000, 100000));

  // Vertical (West): symmetric check for center_pos + inst_width / 2.
  odb::dbITerm* bv_lo = placeBumpOnNet("bv_lo", {30000, 9000}, nd_v1);
  odb::dbITerm* bv_hi = placeBumpOnNet("bv_hi", {30000, 16000}, nd_v1);
  odb::dbITerm* bv2_lo = placeBumpOnNet("bv2_lo", {30000, 21000}, nd_v2);
  odb::dbITerm* bv2_hi = placeBumpOnNet("bv2_hi", {30000, 28000}, nd_v2);
  odb::dbInst* pv1 = createUnplacedPad(wide8, "pv1");
  odb::dbInst* pv2 = createUnplacedPad(wide8, "pv2");
  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> vconns;
  vconns[pv1].insert(bv_lo);
  vconns[pv1].insert(bv_hi);
  vconns[pv2].insert(bv2_lo);
  vconns[pv2].insert(bv2_hi);
  BumpAlignedPadPlacer ba_v(
      getLogger(), block_, {pv1, pv2}, odb::Direction2D::West, row_west_);
  ba_v.setConnections(vconns);
  ba_v.place();
  EXPECT_EQ(pv1->getBBox()->getBox(), odb::Rect(0, 13000, 10000, 21000));
  EXPECT_EQ(pv2->getBBox()->getBox(), odb::Rect(0, 21000, 10000, 29000));

  // 3) PlacerPadPlacer::initialPoolMapping with non-zero low anchor (low > 0):
  //    i0 bumped at 15000, i1 bumped at 30000, i2 unbumped, i3 bumped at 70000.
  //    True interpolation places i2 at midpoint 50000 (whereas mutating span
  //    offset[high] - offset[low] to '+' drags i2 way left toward 36000).
  auto [ni0, ni1, ni3] = makeNets(block_, "ni0", "ni1", "ni3");
  odb::dbITerm* bi0 = placeBumpOnNet("bi0", {70000, 14000}, ni0);
  odb::dbITerm* bi1 = placeBumpOnNet("bi1", {70000, 29000}, ni1);
  odb::dbITerm* bi3 = placeBumpOnNet("bi3", {70000, 69000}, ni3);
  odb::dbInst* pi0 = createUnplacedPad(pad_master_, "pi0");
  odb::dbInst* pi1 = createUnplacedPad(pad_master_, "pi1");
  odb::dbInst* pi2 = createUnplacedPad(pad_master_, "pi2");  // unbumped
  odb::dbInst* pi3 = createUnplacedPad(pad_master_, "pi3");
  odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> iconns;
  iconns[pi0].insert(bi0);
  iconns[pi1].insert(bi1);
  iconns[pi3].insert(bi3);
  PlacerPadPlacer interp_placer(getLogger(),
                                block_,
                                {pi0, pi1, pi2, pi3},
                                odb::Direction2D::East,
                                row_east_);
  interp_placer.setConnections(iconns);
  interp_placer.place();
  EXPECT_NEAR(pi0->getBBox()->getBox().yCenter(), 15000, 1000);
  EXPECT_NEAR(pi1->getBBox()->getBox().yCenter(), 30000, 1000);
  EXPECT_NEAR(pi2->getBBox()->getBox().yCenter(), 50000, 2000);
  EXPECT_NEAR(pi3->getBBox()->getBox().yCenter(), 70000, 1000);

  // 4) PlacerPadPlacer::getNearestLegalPosition exact boundaries on isolated
  //    single-pad calls (clean South sub-block):
  //    - Blockage [42000, 50000], single pad targeting 48000 (closer to right
  //      edge 50000 -> start=40000, end=52000): MUST snap right to [50000,
  //      54000] (kills (target - start) < (end + target)).
  //    - Blockage at exact row_start + pad_width = [14000, 20000] (start ==
  //      getRowStart(inst) == 12000): pad targeting 15000 stays at [10000,
  //      14000] (kills start <= getRowStart).
  //    - Blockage at exact row_end - pad_width = [80000, 86000] (end ==
  //      getRowEnd(inst) == 88000): pad targeting 85000 stays at [86000,
  //      90000] (kills end >= getRowEnd).
  auto iso_db = utl::UniquePtrWithDeleter<odb::dbDatabase>(
      odb::dbDatabase::create(), &odb::dbDatabase::destroy);
  odb::dbTech* itech = tst::makeTech(iso_db.get(), "it", kDbuPerMicron);
  odb::dbTechLayer* im3
      = tst::addRoutingLayer(itech, "M3", {.width = 1000, .pitch = 2000});
  im3->setSpacing(1000);
  odb::dbLib* ilib = tst::makeLib(iso_db.get(), itech, "il");
  odb::dbBlock* iblk
      = tst::makeBlock(iso_db.get(), itech, {0, 0, kDieSize, kDieSize});
  odb::dbSite* isite = odb::dbSite::create(ilib, "ISITE");
  isite->setWidth(1000);
  isite->setHeight(10000);
  isite->setClass(odb::dbSiteClass::PAD);
  odb::dbRow* irow = odb::dbRow::create(iblk,
                                        "ISO_SOUTH",
                                        isite,
                                        10000,
                                        0,
                                        odb::dbOrientType::R0,
                                        odb::dbRowDir::HORIZONTAL,
                                        80,
                                        1000);
  odb::dbMaster* ipad
      = tst::makeMaster(ilib,
                        "IPAD",
                        4000,
                        10000,
                        {
                            {
                                .name = "PAD",
                                .io_type = odb::dbIoType::INOUT,
                                .layer = im3,
                                .rect = {1000, 4000, 3000, 6000},
                            },
                        },
                        odb::dbMasterType::PAD_INOUT);
  odb::dbMaster* ibump
      = tst::makeMaster(ilib,
                        "IBUMP",
                        2000,
                        2000,
                        {
                            {
                                .name = "PAD",
                                .io_type = odb::dbIoType::INOUT,
                                .layer = im3,
                                .rect = {0, 0, 2000, 2000},
                            },
                        },
                        odb::dbMasterType::COVER_BUMP);

  odb::dbBlockage::create(iblk, 14000, 0, 20000, 10000);
  odb::dbBlockage::create(iblk, 42000, 0, 50000, 10000);
  odb::dbBlockage::create(iblk, 80000, 0, 86000, 10000);

  auto place_iso_single = [&](const char* suffix, int bump_x) {
    odb::dbNet* net
        = odb::dbNet::create(iblk, (std::string("in_") + suffix).c_str());
    odb::dbInst* b = odb::dbInst::create(
        iblk, ibump, (std::string("ib_") + suffix).c_str());
    b->setOrigin(bump_x - 1000, 30000);
    b->setPlacementStatus(odb::dbPlacementStatus::FIRM);
    b->findITerm("PAD")->connect(net);
    odb::dbInst* p = odb::dbInst::create(
        iblk, ipad, (std::string("ip_") + suffix).c_str());
    odb::PtrMap<odb::dbInst, odb::PtrSet<odb::dbITerm>> conns;
    conns[p].insert(b->findITerm("PAD"));
    PlacerPadPlacer placer(
        getLogger(), iblk, {p}, odb::Direction2D::South, irow);
    placer.setConnections(conns);
    placer.place();
    return p->getBBox()->getBox();
  };

  EXPECT_EQ(place_iso_single("mid_r", 48000),
            odb::Rect(50000, 0, 54000, 10000));
  EXPECT_EQ(place_iso_single("start_eq", 15000),
            odb::Rect(10000, 0, 14000, 10000));
  EXPECT_EQ(place_iso_single("end_eq", 85000),
            odb::Rect(86000, 0, 90000, 10000));
}

}  // namespace
}  // namespace pad
