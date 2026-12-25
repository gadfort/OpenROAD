// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The OpenROAD Authors

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <queue>
#include <set>
#include <string>
#include <vector>

#include "PadTestFixture.h"
#include "RDLNet.h"
#include "RDLRouter.h"
#include "RDLSegment.h"
#include "gtest/gtest.h"
#include "odb/PtrSetMap.h"
#include "odb/db.h"
#include "odb/dbTypes.h"
#include "odb/geom.h"
#include "odb/lefin.h"
#include "tst/logger_checks.h"
#include "tst/physical_builder.h"

namespace pad {
namespace {

class RDLRouterTest : public PadTestFixture
{
 protected:
  void SetUp() override
  {
    PadTestFixture::SetUp();
    m2_ = metal(2);
    m3_ = metal(3);
    via23_ = via(2);
    // Track grid on M3 and M2: 2000 DBU pitch from 2000 to 98000 (49 tracks).
    addTrackGrid(m3_, 2000, 49, 2000, 2000, 49, 2000);
    addTrackGrid(m2_, 2000, 49, 2000, 2000, 49, 2000);

    bump_m3_ = makeBumpMaster("BUMP_M3", m3_, {0, 0, 2000, 2000}, 2000, 2000);
    pad_m3_ = makePadMaster("PAD_M3", m3_, {0, 0, 2000, 2000}, 2000, 2000);
  }

  odb::dbITerm* connectNewInst(odb::dbMaster* master,
                               const char* name,
                               const odb::Point& origin,
                               odb::dbNet* net,
                               const char* pin = "PAD")
  {
    odb::dbInst* inst = placeInst(master, name, origin);
    odb::dbITerm* iterm = inst->findITerm(pin);
    iterm->connect(net);
    return iterm;
  }

  int countWireBoxes(odb::dbNet* net,
                     odb::dbSBox::Direction dir_filter,
                     bool filter_dir = false) const
  {
    int count = 0;
    for (odb::dbSWire* sw : net->getSWires()) {
      for (odb::dbSBox* box : sw->getWires()) {
        if (!box->isVia()
            && (!filter_dir || box->getDirection() == dir_filter)) {
          count++;
        }
      }
    }
    return count;
  }

  // Verifies physical DB shapes written for a routed net: special-net status,
  // wire layer, IOWIRE shape type, wire width (orthogonal and 45-degree
  // OCTILINEAR), exact tech vias and via XY coordinates, continuous physical
  // connectivity from source pin to destination pin, and zero overlap with
  // forbidden obstruction rects.
  void verifyRoutedNet(odb::dbNet* net,
                       odb::dbTechLayer* expected_layer,
                       int expected_width,
                       odb::dbWireType expected_wire_type,
                       const odb::Rect& src_pin_bbox,
                       const odb::Rect& dst_pin_bbox,
                       odb::dbTechVia* expected_via = nullptr,
                       const std::set<odb::Point>& expected_via_xys = {},
                       const std::vector<odb::Rect>& forbidden_obs = {},
                       odb::dbSWire* ignore_swire = nullptr) const
  {
    EXPECT_TRUE(net->isSpecial());
    std::set<odb::Point> found_via_xys;
    std::vector<odb::Rect> shapes;
    int wire_box_count = 0;

    for (odb::dbSWire* sw : net->getSWires()) {
      if (sw == ignore_swire) {
        continue;
      }
      EXPECT_EQ(sw->getWireType(), expected_wire_type);
      for (odb::dbSBox* box : sw->getWires()) {
        EXPECT_EQ(box->getWireShapeType(), odb::dbWireShapeType::IOWIRE);
        const odb::Rect shape = box->getBox();
        shapes.push_back(shape);
        if (box->isVia()) {
          EXPECT_EQ(box->getTechVia(), expected_via);
          found_via_xys.insert(box->getViaXY());
        } else {
          wire_box_count++;
          EXPECT_EQ(box->getTechLayer(), expected_layer);
          if (box->getDirection() == odb::dbSBox::OCTILINEAR) {
            EXPECT_EQ(box->getOct().getWidth(), expected_width);
          } else {
            EXPECT_GE(std::min(shape.dx(), shape.dy()), expected_width);
          }
          for (const odb::Rect& obs : forbidden_obs) {
            EXPECT_FALSE(shape.overlaps(obs))
                << "Routed box " << shape << " overlaps obstruction " << obs;
          }
        }
      }
    }

    EXPECT_GT(wire_box_count, 0);
    EXPECT_EQ(found_via_xys, expected_via_xys);

    // BFS across all routed wire/via shapes to verify continuous connectivity
    // from source pin to destination pin (not disconnected stubs).
    std::vector<bool> visited(shapes.size(), false);
    std::queue<size_t> queue;
    bool touches_src = false;
    bool reaches_dst = false;
    for (size_t i = 0; i < shapes.size(); ++i) {
      if (shapes[i].intersects(src_pin_bbox)) {
        touches_src = true;
        visited[i] = true;
        queue.push(i);
      }
    }
    while (!queue.empty()) {
      const size_t curr = queue.front();
      queue.pop();
      if (shapes[curr].intersects(dst_pin_bbox)) {
        reaches_dst = true;
        break;
      }
      for (size_t next = 0; next < shapes.size(); ++next) {
        if (!visited[next] && shapes[curr].intersects(shapes[next])) {
          visited[next] = true;
          queue.push(next);
        }
      }
    }
    EXPECT_TRUE(touches_src)
        << "No routed shape on " << net->getName() << " touches source pin";
    EXPECT_TRUE(reaches_dst) << "Routed shapes on " << net->getName()
                             << " do not form a connected path from source to "
                                "dest pin";
  }

  odb::dbTechLayer* m2_{nullptr};
  odb::dbTechLayer* m3_{nullptr};
  odb::dbTechVia* via23_{nullptr};
  odb::dbMaster* bump_m3_{nullptr};
  odb::dbMaster* pad_m3_{nullptr};
};

TEST_F(RDLRouterTest, ClampsBelowMinWidthSpacingAndRejectsEmptyOrSingleTarget)
{
  const odb::PtrMap<odb::dbITerm, odb::dbITerm*> empty_map;

  // Below-minimum width (500 < 1000) and spacing (500 < 1000) emit PAD-0003
  // and PAD-0004 and clamp to layer minimums.
  getLogger()->redirectStringBegin();
  RDLRouter router(getLogger(),
                   block_,
                   m3_,
                   nullptr,
                   nullptr,
                   empty_map,
                   /*width=*/500,
                   /*spacing=*/500,
                   /*allow45=*/false,
                   /*fixed=*/false,
                   /*turn_penalty=*/2.0f,
                   /*max_iterations=*/5);
  const std::string clamp_log = getLogger()->redirectStringEnd();
  EXPECT_NE(clamp_log.find("PAD-0003"), std::string::npos);
  EXPECT_NE(clamp_log.find("PAD-0004"), std::string::npos);

  // Single placed iterm (plus one unplaced inst and one RDL_ROUTE=false iterm
  // and one RDL_ROUTE=false mterm) leaves < 2 targets -> PAD-0010 + PAD-0043.
  odb::dbNet* n_single = odb::dbNet::create(block_, "n_single");
  connectNewInst(bump_m3_, "b0", {10000, 10000}, n_single);

  // Unplaced instance is skipped.
  odb::dbInst* unplaced = odb::dbInst::create(block_, pad_m3_, "p_unplaced");
  unplaced->findITerm("PAD")->connect(n_single);

  // ITerm with RDL_ROUTE=false is skipped.
  odb::dbITerm* skip_it
      = connectNewInst(pad_m3_, "p_skip_it", {20000, 10000}, n_single);
  odb::dbBoolProperty::create(skip_it, "RDL_ROUTE", false);

  // MTerm with RDL_ROUTE=false is skipped.
  odb::dbMaster* skip_master
      = makePadMaster("PAD_SKIP", m3_, {0, 0, 2000, 2000}, 2000, 2000);
  odb::dbBoolProperty::create(
      skip_master->findMTerm("PAD"), "RDL_ROUTE", false);
  connectNewInst(skip_master, "p_skip_mt", {30000, 10000}, n_single);

  router.setRDLDebugNet(n_single);
  router.setRDLDebugPin(skip_it);
  getLogger()->redirectStringBegin();
  EXPECT_LOGGER_ERROR(router.route({n_single}), "PAD-0043");
  const std::string log = getLogger()->redirectStringEnd();
  EXPECT_NE(log.find("PAD-0010"), std::string::npos);
  EXPECT_NE(log.find("debugging net: n_single"), std::string::npos);

  // Static helpers sanity.
  EXPECT_EQ(RDLRouter::distance({0, 0}, {3000, 4000}), 5000);
  EXPECT_TRUE(RDLRouter::isCoverTerm(block_->findInst("b0")->findITerm("PAD")));
  EXPECT_FALSE(RDLRouter::isCoverTerm(skip_it));
}

TEST_F(RDLRouterTest,
       OrthogonalRouteDetoursObstructionsWritesDbAndHandlesSWires)
{
  // Narrow target pins (400 wide) with wider route (1000 wide) exercises
  // correctEndPoint() when route_width > target_width.
  odb::dbMaster* narrow_pad
      = makePadMaster("NARROW_PAD", m3_, {800, 800, 1200, 1200}, 2000, 2000);

  odb::dbNet* net = odb::dbNet::create(block_, "sig_ortho");
  connectNewInst(bump_m3_, "b0", {10000, 10000}, net);
  connectNewInst(narrow_pad, "p0", {30000, 26000}, net);

  // Pre-existing ROUTED SWire on net must be destroyed & replaced; pre-existing
  // FIXED SWire on net must be preserved and avoided!
  odb::dbSWire* old_routed = odb::dbSWire::create(net, odb::dbWireType::ROUTED);
  odb::dbSBox::create(old_routed,
                      m3_,
                      60000,
                      60000,
                      62000,
                      61000,
                      odb::dbWireShapeType::IOWIRE);
  odb::dbSWire* keep_fixed = odb::dbSWire::create(net, odb::dbWireType::FIXED);
  odb::dbSBox::create(
      keep_fixed, m3_, 18000, 6000, 20000, 18000, odb::dbWireShapeType::IOWIRE);

  // Other net with both a rect SWire and an OCTILINEAR SWire as obstructions.
  odb::dbNet* other_net = odb::dbNet::create(block_, "other_net");
  odb::dbSWire* other_sw
      = odb::dbSWire::create(other_net, odb::dbWireType::ROUTED);
  odb::dbSBox::create(
      other_sw, m3_, 22000, 22000, 24000, 34000, odb::dbWireShapeType::IOWIRE);
  odb::dbSBox::create(other_sw,
                      m3_,
                      14000,
                      20000,
                      18000,
                      24000,
                      odb::dbWireShapeType::IOWIRE,
                      odb::dbSBox::OCTILINEAR,
                      1000);

  // Block-level routing obstructions: one on M3 forcing detours, and one on M2
  // (non-RDL layer) to verify layer filtering in populateObstructions.
  odb::dbObstruction::create(block_, m3_, 14000, 12000, 16000, 18000);
  odb::dbObstruction::create(block_, m2_, 14000, 12000, 16000, 18000);

  // Placed master with BOTH rect OBS (M3 + M2) and polygon OBS (M3 + M2),
  // instantiated twice for master-cache hit, plus a second simple rect-OBS-only
  // master with no overlapping pin to exercise poly.isRect() == true.
  odb::dbMaster* obs_master = odb::dbMaster::create(lib_, "OBS_CELL");
  obs_master->setType(odb::dbMasterType::BLOCK);
  obs_master->setWidth(6000);
  obs_master->setHeight(6000);
  odb::dbMTerm* obs_mterm = odb::dbMTerm::create(
      obs_master, "P", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
  odb::dbMPin* obs_mpin = odb::dbMPin::create(obs_mterm);
  odb::dbBox::create(obs_mpin, m3_, 1000, 1000, 2000, 2000);
  odb::dbBox::create(obs_mpin, m2_, 1000, 1000, 2000, 2000);
  odb::dbPolygon::create(
      obs_mpin, m3_, {{3000, 1000}, {4000, 1000}, {4000, 2000}, {3000, 2000}});
  odb::dbPolygon::create(
      obs_mpin, m2_, {{3000, 1000}, {4000, 1000}, {4000, 2000}, {3000, 2000}});
  odb::dbBox::create(obs_master, m3_, 0, 0, 6000, 3000);
  odb::dbBox::create(obs_master, m2_, 0, 0, 6000, 3000);
  odb::dbPolygon::create(
      obs_master, m3_, {{0, 3000}, {6000, 3000}, {5000, 6000}, {1000, 6000}});
  odb::dbPolygon::create(
      obs_master, m2_, {{0, 3000}, {6000, 3000}, {5000, 6000}, {1000, 6000}});
  obs_master->setFrozen();
  placeInst(obs_master, "obs_inst0", {50000, 50000});
  placeInst(obs_master, "obs_inst1", {60000, 50000});

  odb::dbMaster* rect_obs_master = odb::dbMaster::create(lib_, "RECT_OBS");
  rect_obs_master->setType(odb::dbMasterType::BLOCK);
  rect_obs_master->setWidth(4000);
  rect_obs_master->setHeight(4000);
  odb::dbBox::create(rect_obs_master, m3_, 0, 0, 4000, 4000);
  rect_obs_master->setFrozen();
  placeInst(rect_obs_master, "rect_obs_inst", {70000, 50000});

  const odb::PtrMap<odb::dbITerm, odb::dbITerm*> empty_map;
  RDLRouter router(getLogger(),
                   block_,
                   m3_,
                   nullptr,
                   nullptr,
                   empty_map,
                   /*width=*/0,
                   /*spacing=*/0,
                   /*allow45=*/false,
                   /*fixed=*/true,
                   /*turn_penalty=*/2.0f,
                   /*max_iterations=*/5);
  router.route({net});

  EXPECT_TRUE(router.getFailedRoutes().empty());
  EXPECT_GT(boost::num_vertices(router.getGraph()), 0);
  EXPECT_FALSE(router.getVertexMap().empty());
  EXPECT_FALSE(router.getObstructions().empty());
  EXPECT_EQ(router.getRoutingTargets().size(), 1);
  ASSERT_EQ(router.getRoutes().size(), 1);
  EXPECT_TRUE(router.getRoutes()[0]->isRouted());

  // Old ROUTED SWire removed; keep_fixed + new FIXED SWire both present.
  EXPECT_EQ(net->getSWires().size(), 2);
  EXPECT_EQ(keep_fixed->getWireType(), odb::dbWireType::FIXED);
  verifyRoutedNet(net,
                  m3_,
                  /*expected_width=*/1000,
                  odb::dbWireType::FIXED,
                  /*src_pin_bbox=*/{10000, 10000, 12000, 12000},
                  /*dst_pin_bbox=*/{30800, 26800, 31200, 27200},
                  /*expected_via=*/nullptr,
                  /*expected_via_xys=*/{},
                  /*forbidden_obs=*/
                  {{18000, 6000, 20000, 18000},
                   {22000, 22000, 24000, 34000},
                   {14000, 12000, 16000, 18000}},
                  /*ignore_swire=*/keep_fixed);
  EXPECT_EQ(countWireBoxes(net, odb::dbSBox::OCTILINEAR, true), 0);
}

TEST_F(RDLRouterTest, Allow45RoutingWithOctagonalAndDiamondPolygonPins)
{
  // Use a compact 10 DBU/um tech so odb::dbPolygon's 1-DBU staircase
  // decomposition stays tiny while exercising identical 45-degree geometry:
  // - Octagonal bump pin (mix of 90-deg and 45-deg edges): shrunk-polygon
  //   90-deg edge target extraction, non-rect polygon edge crossing filter,
  //   and shared snap-point deduplication.
  // - Pure 45-deg diamond pad pin (zero 90-deg edges): exercises the
  //   !targets_added fallback branch in generateRoutingTargets.
  auto db45 = utl::UniquePtrWithDeleter<odb::dbDatabase>(
      odb::dbDatabase::create(), &odb::dbDatabase::destroy);
  odb::dbTech* tech45 = tst::makeTech(db45.get(), "t45", /*dbu_per_micron=*/10);
  odb::dbTechLayer* rdl45
      = tst::addRoutingLayer(tech45, "M3", {.width = 10, .pitch = 20});
  rdl45->setSpacing(10);
  odb::dbLib* lib45 = tst::makeLib(db45.get(), tech45, "l45");
  odb::dbBlock* blk45 = tst::makeBlock(db45.get(), tech45, {0, 0, 1000, 1000});
  odb::dbTrackGrid* tg45 = odb::dbTrackGrid::create(blk45, rdl45);
  tg45->addGridPatternX(20, 48, 20);
  tg45->addGridPatternY(20, 48, 20);

  odb::dbMaster* oct_bump = odb::dbMaster::create(lib45, "OCT_BUMP");
  oct_bump->setType(odb::dbMasterType::COVER_BUMP);
  oct_bump->setWidth(60);
  oct_bump->setHeight(60);
  odb::dbMTerm* oct_mterm = odb::dbMTerm::create(
      oct_bump, "PAD", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
  odb::dbMPin* oct_mpin = odb::dbMPin::create(oct_mterm);
  odb::dbPolygon::create(oct_mpin,
                         rdl45,
                         {{15, 0},
                          {45, 0},
                          {60, 15},
                          {60, 45},
                          {45, 60},
                          {15, 60},
                          {0, 45},
                          {0, 15}});
  oct_bump->setFrozen();

  // Near-diamond pad pin: 2-DBU flat tips decompose non-emptily in odb, but
  // vanish after shrinking by width_/2 = 5, leaving only 45-degree edges and
  // exercising the !targets_added fallback branch in generateRoutingTargets.
  odb::dbMaster* diamond_pad = odb::dbMaster::create(lib45, "DIAMOND_PAD");
  diamond_pad->setType(odb::dbMasterType::PAD);
  diamond_pad->setWidth(60);
  diamond_pad->setHeight(60);
  odb::dbMTerm* diamond_mterm = odb::dbMTerm::create(
      diamond_pad, "PAD", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
  odb::dbMPin* diamond_mpin = odb::dbMPin::create(diamond_mterm);
  odb::dbPolygon::create(diamond_mpin,
                         rdl45,
                         {{29, 0},
                          {31, 0},
                          {60, 29},
                          {60, 31},
                          {31, 60},
                          {29, 60},
                          {0, 31},
                          {0, 29}});
  diamond_pad->setFrozen();

  // Also add an orthogonal rect pad so the diamond target exercises target
  // generation even if diamond non-rect edge filtering removes all diamond
  // access points.
  odb::dbMaster* rect_pad = tst::makeMaster(lib45,
                                            "RECT_PAD",
                                            40,
                                            40,
                                            {{.name = "PAD",
                                              .io_type = odb::dbIoType::INOUT,
                                              .layer = rdl45,
                                              .rect = {0, 0, 40, 40}}},
                                            odb::dbMasterType::PAD);

  odb::dbNet* net45 = odb::dbNet::create(blk45, "sig_45");
  odb::dbInst* bump_inst = odb::dbInst::create(blk45, oct_bump, "b_oct");
  bump_inst->setOrigin(100, 100);
  bump_inst->setPlacementStatus(odb::dbPlacementStatus::FIRM);
  bump_inst->findITerm("PAD")->connect(net45);

  odb::dbInst* diamond_inst = odb::dbInst::create(blk45, diamond_pad, "p_dia");
  diamond_inst->setOrigin(600, 100);
  diamond_inst->setPlacementStatus(odb::dbPlacementStatus::FIRM);
  diamond_inst->findITerm("PAD")->connect(net45);

  odb::dbInst* rect_inst = odb::dbInst::create(blk45, rect_pad, "p_rect");
  rect_inst->setOrigin(360, 360);
  rect_inst->setPlacementStatus(odb::dbPlacementStatus::FIRM);
  rect_inst->findITerm("PAD")->connect(net45);

  // Add two more 45-degree nets going NE->SW (reverse kAngle45) and NW->SE
  // (kAngle135) with off-grid centers to exercise all diagonal directions in
  // simplifyRoute and vertical acute-edge removal in insertTerminalAccess.
  odb::dbNet* net45_sw = odb::dbNet::create(blk45, "sig_45_sw");
  odb::dbInst* bi_ne = odb::dbInst::create(blk45, oct_bump, "b_ne");
  bi_ne->setOrigin(800, 800);
  bi_ne->setPlacementStatus(odb::dbPlacementStatus::FIRM);
  bi_ne->findITerm("PAD")->connect(net45_sw);
  odb::dbInst* ri_sw = odb::dbInst::create(blk45, rect_pad, "p_sw");
  ri_sw->setOrigin(510, 510);
  ri_sw->setPlacementStatus(odb::dbPlacementStatus::FIRM);
  ri_sw->findITerm("PAD")->connect(net45_sw);

  odb::dbNet* net45_se = odb::dbNet::create(blk45, "sig_45_se");
  odb::dbInst* bi_nw = odb::dbInst::create(blk45, oct_bump, "b_nw");
  bi_nw->setOrigin(100, 800);
  bi_nw->setPlacementStatus(odb::dbPlacementStatus::FIRM);
  bi_nw->findITerm("PAD")->connect(net45_se);
  odb::dbInst* ri_se = odb::dbInst::create(blk45, rect_pad, "p_se");
  ri_se->setOrigin(350, 550);
  ri_se->setPlacementStatus(odb::dbPlacementStatus::FIRM);
  ri_se->findITerm("PAD")->connect(net45_se);

  const odb::PtrMap<odb::dbITerm, odb::dbITerm*> empty_map;
  RDLRouter router(getLogger(),
                   blk45,
                   rdl45,
                   nullptr,
                   nullptr,
                   empty_map,
                   /*width=*/10,
                   /*spacing=*/10,
                   /*allow45=*/true,
                   /*fixed=*/false,
                   /*turn_penalty=*/2.0f,
                   /*max_iterations=*/5);
  router.route({net45, net45_sw, net45_se});

  EXPECT_TRUE(router.getFailedRoutes().empty());
  EXPECT_GT(countWireBoxes(net45, odb::dbSBox::OCTILINEAR, true), 0);
  EXPECT_GT(countWireBoxes(net45_sw, odb::dbSBox::OCTILINEAR, true), 0);
  EXPECT_GT(countWireBoxes(net45_se, odb::dbSBox::OCTILINEAR, true), 0);
  verifyRoutedNet(net45,
                  rdl45,
                  /*expected_width=*/10,
                  odb::dbWireType::ROUTED,
                  bump_inst->getBBox()->getBox(),
                  rect_inst->getBBox()->getBox());
  verifyRoutedNet(net45_sw,
                  rdl45,
                  /*expected_width=*/10,
                  odb::dbWireType::ROUTED,
                  bi_ne->getBBox()->getBox(),
                  ri_sw->getBBox()->getBox());
  verifyRoutedNet(net45_se,
                  rdl45,
                  /*expected_width=*/10,
                  odb::dbWireType::ROUTED,
                  bi_nw->getBBox()->getBox(),
                  ri_se->getBBox()->getBox());
  EXPECT_FALSE(router.is45DegreeEdge({0, 0}, {1000, 0}));
  EXPECT_TRUE(router.is45DegreeEdge({0, 0}, {1000, 1000}));
  EXPECT_EQ(router.getPointObstruction({100, 100}),
            odb::Rect(84, 84, 116, 116));
  EXPECT_EQ(router.getEdgeObstruction({0, 0}, {200, 200}).getPoints().size(),
            9);
}

TEST_F(RDLRouterTest, AccessViasForBothBumpAndPadOnLowerAndUpperLayers)
{
  // Case 1: Route on M3, bump has polygon pin on M2 and pad has rect pin on M2,
  // connected via VIA23 (tests bottomLayer != layer_).
  odb::dbMaster* bump_m2_poly = odb::dbMaster::create(lib_, "BUMP_M2_POLY");
  bump_m2_poly->setType(odb::dbMasterType::COVER_BUMP);
  bump_m2_poly->setWidth(2000);
  bump_m2_poly->setHeight(2000);
  odb::dbMTerm* bump_mterm = odb::dbMTerm::create(
      bump_m2_poly, "PAD", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
  odb::dbMPin* bump_mpin = odb::dbMPin::create(bump_mterm);
  odb::dbPolygon::create(
      bump_mpin, m2_, {{0, 0}, {2000, 0}, {2000, 2000}, {0, 2000}});
  bump_m2_poly->setFrozen();

  odb::dbMaster* pad_m2
      = makePadMaster("PAD_M2", m2_, {0, 0, 2000, 2000}, 2000, 2000);

  odb::dbNet* net_via = odb::dbNet::create(block_, "sig_via");
  connectNewInst(bump_m2_poly, "b_m2", {10000, 10000}, net_via);
  connectNewInst(pad_m2, "p_m2", {30000, 10000}, net_via);

  const odb::PtrMap<odb::dbITerm, odb::dbITerm*> empty_map;
  RDLRouter router_m3(getLogger(),
                      block_,
                      m3_,
                      via23_,
                      via23_,
                      empty_map,
                      1000,
                      1000,
                      false,
                      false,
                      2.0f,
                      5);
  router_m3.route({net_via});

  EXPECT_TRUE(router_m3.getFailedRoutes().empty());
  verifyRoutedNet(net_via,
                  m3_,
                  1000,
                  odb::dbWireType::ROUTED,
                  {10000, 10000, 12000, 12000},
                  {30000, 10000, 32000, 12000},
                  via23_,
                  {{11000, 11000}, {31000, 11000}});

  // Case 2: Route on M2 with pins on M3 using VIA23 (tests topLayer != layer_).
  odb::dbNet* net_up = odb::dbNet::create(block_, "sig_via_up");
  connectNewInst(bump_m3_, "b_m3_up", {10000, 30000}, net_up);
  connectNewInst(pad_m3_, "p_m3_up", {30000, 30000}, net_up);

  RDLRouter router_m2(getLogger(),
                      block_,
                      m2_,
                      via23_,
                      via23_,
                      empty_map,
                      1000,
                      1000,
                      false,
                      false,
                      2.0f,
                      5);
  router_m2.route({net_up});
  EXPECT_TRUE(router_m2.getFailedRoutes().empty());
  verifyRoutedNet(net_up,
                  m2_,
                  1000,
                  odb::dbWireType::ROUTED,
                  {10000, 30000, 12000, 32000},
                  {30000, 30000, 32000, 32000},
                  via23_,
                  {{11000, 31000}, {31000, 31000}});

  // Case 3: Bump-to-bump on M2 using bump_accessvia_ (so target->terminal is
  // also a cover term in writeToDb).
  odb::dbNet* net_b2b = odb::dbNet::create(block_, "sig_via_b2b");
  connectNewInst(bump_m2_poly, "b_b2b_0", {10000, 50000}, net_b2b);
  connectNewInst(bump_m2_poly, "b_b2b_1", {30000, 50000}, net_b2b);
  RDLRouter router_b2b(getLogger(),
                       block_,
                       m3_,
                       via23_,
                       nullptr,
                       empty_map,
                       1000,
                       1000,
                       false,
                       false,
                       2.0f,
                       5);
  router_b2b.route({net_b2b});
  EXPECT_TRUE(router_b2b.getFailedRoutes().empty());
  verifyRoutedNet(net_b2b,
                  m3_,
                  1000,
                  odb::dbWireType::ROUTED,
                  {10000, 50000, 12000, 52000},
                  {30000, 50000, 32000, 52000},
                  via23_,
                  {{11000, 51000}, {31000, 51000}});
}

TEST_F(RDLRouterTest, ExplicitRoutingMapDontRouteDaisyChainAndPreprocessStubs)
{
  // 1) Explicit routing_map_ forces b0 -> p_far (ignoring closer p_near) and
  //    dont_route (nullptr) skips b_skip.
  odb::dbNet* n_map = odb::dbNet::create(block_, "n_map");
  odb::dbITerm* b0 = connectNewInst(bump_m3_, "bm0", {10000, 10000}, n_map);
  odb::dbITerm* b_skip
      = connectNewInst(bump_m3_, "bm_skip", {10000, 20000}, n_map);
  connectNewInst(pad_m3_, "pm_near", {16000, 10000}, n_map);
  odb::dbITerm* p_far
      = connectNewInst(pad_m3_, "pm_far", {34000, 10000}, n_map);

  odb::PtrMap<odb::dbITerm, odb::dbITerm*> rmap;
  rmap[b0] = p_far;
  rmap[b_skip] = nullptr;  // dont_route

  // 2) Bump-to-bump daisy chain (3 cover bumps, no pads -> 2 segments routed).
  odb::dbNet* n_daisy = odb::dbNet::create(block_, "n_daisy");
  connectNewInst(bump_m3_, "bd0", {10000, 40000}, n_daisy);
  connectNewInst(bump_m3_, "bd1", {20000, 40000}, n_daisy);
  connectNewInst(bump_m3_, "bd2", {30000, 40000}, n_daisy);

  // 3) Overlapping pins (preprocessed with empty stubs -> writeToDb early exit)
  //    and close pins within spacing (preprocessed with stubs written to DB).
  odb::dbNet* n_ov = odb::dbNet::create(block_, "n_ov");
  connectNewInst(bump_m3_, "b_ov", {10000, 60000}, n_ov);
  connectNewInst(pad_m3_, "p_ov", {11000, 60000}, n_ov);

  odb::dbNet* n_stub = odb::dbNet::create(block_, "n_stub");
  connectNewInst(bump_m3_, "b_st", {30000, 60000}, n_stub);
  connectNewInst(pad_m3_, "p_st", {32500, 60000}, n_stub);  // gap 500 <= 1000

  RDLRouter router(getLogger(),
                   block_,
                   m3_,
                   nullptr,
                   nullptr,
                   rmap,
                   1000,
                   1000,
                   false,
                   false,
                   2.0f,
                   5);
  router.route({n_map, n_daisy, n_ov, n_stub});

  EXPECT_TRUE(router.getFailedRoutes().empty());
  // n_map routed strictly 1 segment (b0 -> p_far; b_skip excluded by nullptr).
  EXPECT_EQ(n_map->getSWires().size(), 1);
  verifyRoutedNet(n_map,
                  m3_,
                  1000,
                  odb::dbWireType::ROUTED,
                  {10000, 10000, 12000, 12000},
                  {34000, 10000, 36000, 12000},
                  nullptr,
                  {},
                  /*forbidden_obs=*/{{10000, 20000, 12000, 22000}});
  for (const auto& rdl_net : router.getRoutes()) {
    if (rdl_net->getNet() == n_map) {
      ASSERT_EQ(rdl_net->getSegments().size(), 1);
      EXPECT_TRUE(rdl_net->isRouted(b0, p_far));
      EXPECT_FALSE(rdl_net->isRouted(b_skip, p_far));
    }
  }
  // n_daisy routed 2 segments (3 bumps -> N-1 = 2) on M3.
  EXPECT_EQ(n_daisy->getSWires().size(), 2);
  verifyRoutedNet(n_daisy,
                  m3_,
                  1000,
                  odb::dbWireType::ROUTED,
                  {10000, 40000, 12000, 42000},
                  {30000, 40000, 32000, 42000});
  // n_ov needed no wire shapes (overlapping pins).
  EXPECT_TRUE(n_ov->getSWires().empty());
  // n_stub wrote the bridging stub SBox on M3 spanning x=32000..32500.
  ASSERT_EQ(n_stub->getSWires().size(), 1);
  odb::Rect stub_union;
  stub_union.mergeInit();
  for (odb::dbSBox* box : n_stub->getSWires().begin()->getWires()) {
    EXPECT_FALSE(box->isVia());
    EXPECT_EQ(box->getTechLayer(), m3_);
    EXPECT_EQ(box->getWireShapeType(), odb::dbWireShapeType::IOWIRE);
    stub_union.merge(box->getBox());
  }
  EXPECT_LE(stub_union.xMin(), 32000);
  EXPECT_GE(stub_union.xMax(), 32500);
}

TEST_F(RDLRouterTest, RipupAndRerouteResolvesBlockedNetAndReportsFailures)
{
  // Force genuine ripup-and-reroute on iteration 2:
  // - Build an enclosure with a single 1-track doorway at x=20000, y=22000
  //   leading to pad p_blocked at (20000, 26000) (y=[26000, 28000]).
  // - Net n_short (bump at (16000, 21000) -> pad at (24000, 21000), dist=8000)
  //   routes FIRST in the priority queue and runs horizontally right across the
  //   doorway at y=22000, blocking n_long!
  // - Net n_long (bump at (20000, 10000) -> pad at (20000, 26000), dist=16000)
  //   routes SECOND, fails on iteration 1 -> rips up n_short -> gets priority 1
  //   -> routes through y=22000 on iteration 2 -> n_short detours below via
  //   y=18000 (or above around the box) -> BOTH succeed on iteration 2!
  // Enclosure walls around p_blocked [20000,26000]-[22000,28000]:
  // Top wall, left wall, right wall, and bottom-left/bottom-right walls leaving
  // ONLY x=20000 open at y=22000..24000.
  odb::dbObstruction::create(block_, m3_, 14000, 30000, 28000, 32000);  // top
  odb::dbObstruction::create(block_, m3_, 14000, 24000, 16000, 32000);  // left
  odb::dbObstruction::create(block_, m3_, 26000, 24000, 28000, 32000);  // right
  odb::dbObstruction::create(
      block_, m3_, 14000, 24000, 18000, 26000);  // door L
  odb::dbObstruction::create(
      block_, m3_, 24000, 24000, 28000, 26000);  // door R

  odb::dbNet* n_short = odb::dbNet::create(block_, "n_short");
  odb::dbNet* n_long = odb::dbNet::create(block_, "n_long");
  connectNewInst(bump_m3_, "bs", {16000, 20000}, n_short);
  connectNewInst(pad_m3_, "ps", {24000, 20000}, n_short);
  connectNewInst(bump_m3_, "bl", {20000, 8000}, n_long);
  connectNewInst(pad_m3_, "pl", {20000, 26000}, n_long);

  const odb::PtrMap<odb::dbITerm, odb::dbITerm*> empty_map;
  RDLRouter ok_router(getLogger(),
                      block_,
                      m3_,
                      nullptr,
                      nullptr,
                      empty_map,
                      1000,
                      1000,
                      false,
                      false,
                      2.0f,
                      10);
  ok_router.route({n_short, n_long});
  EXPECT_TRUE(ok_router.getFailedRoutes().empty());
  // Verify ripup-and-reroute actually occurred: n_long failed on iteration 1,
  // had its priority incremented, and succeeded after ripping up n_short.
  bool n_long_escalated = false;
  for (const auto& rdl_net : ok_router.getRoutes()) {
    if (rdl_net->getNet() == n_long) {
      ASSERT_EQ(rdl_net->getSegments().size(), 1);
      EXPECT_GE(rdl_net->getSegments()[0]->getPriority(), 1);
      n_long_escalated = true;
    }
  }
  EXPECT_TRUE(n_long_escalated);

  // Unroutable net with 6 destinations (> max_print_length=5) boxed off by a
  // solid obstruction wall -> exercises reportFailedRoutes truncation +
  // PAD-0006
  // + PAD-0007.
  odb::dbObstruction::create(block_, m3_, 66000, 50000, 68000, 96000);
  odb::dbObstruction::create(block_, m3_, 50000, 50000, 96000, 52000);
  odb::dbObstruction::create(block_, m3_, 50000, 94000, 96000, 96000);
  odb::dbObstruction::create(block_, m3_, 50000, 50000, 52000, 96000);

  odb::dbNet* n_fail_many = odb::dbNet::create(block_, "n_fail_many");
  connectNewInst(bump_m3_, "bf_src", {58000, 72000}, n_fail_many);
  for (int i = 0; i < 6; ++i) {
    connectNewInst(pad_m3_,
                   ("pf_" + std::to_string(i)).c_str(),
                   {74000 + i * 4000, 72000},
                   n_fail_many);
  }

  // Also a second unroutable net with 1 destination (< max_print_length).
  odb::dbNet* n_fail_one = odb::dbNet::create(block_, "n_fail_one");
  connectNewInst(bump_m3_, "bf_one_src", {58000, 60000}, n_fail_one);
  connectNewInst(pad_m3_, "pf_one_dst", {74000, 60000}, n_fail_one);

  RDLRouter fail_router(getLogger(),
                        block_,
                        m3_,
                        nullptr,
                        nullptr,
                        empty_map,
                        1000,
                        1000,
                        false,
                        false,
                        2.0f,
                        2);
  getLogger()->redirectStringBegin();
  EXPECT_LOGGER_ERROR(fail_router.route({n_fail_many, n_fail_one}), "PAD-0007");
  const std::string fail_log = getLogger()->redirectStringEnd();
  EXPECT_NE(fail_log.find("PAD-0006"), std::string::npos);
  EXPECT_NE(fail_log.find("6 possible terminals"), std::string::npos);
  EXPECT_EQ(fail_router.getFailedRoutes().size(), 2);
}

TEST_F(RDLRouterTest, MinimalLefRoundTripExercisesPolygonBumpAndViaRules)
{
  // Minimal self-contained LEF verifying lefin -> odb -> RDLRouter wiring for
  // ROUTING/CUT/OVERLAP layers, VIA, COVER BUMP with octagonal POLYGON pin and
  // OBS POLYGON, and PAD with rect pin.
  const std::string lef_path = ::testing::TempDir() + "/pad_lef_roundtrip.lef";
  {
    std::ofstream out(lef_path);
    out << R"(VERSION 5.8 ;
BUSBITCHARS "[]" ;
DIVIDERCHAR "/" ;
UNITS
  DATABASE MICRONS 1000 ;
END UNITS
LAYER M2
  TYPE ROUTING ;
  DIRECTION HORIZONTAL ;
  PITCH 2.0 ;
  WIDTH 1.0 ;
  SPACING 1.0 ;
END M2
LAYER V2
  TYPE CUT ;
END V2
LAYER M3
  TYPE ROUTING ;
  DIRECTION VERTICAL ;
  PITCH 2.0 ;
  WIDTH 1.0 ;
  SPACING 1.0 ;
END M3
LAYER OVERLAP
  TYPE OVERLAP ;
END OVERLAP
VIA VIA23 DEFAULT
  LAYER M2 ; RECT -0.5 -0.5 0.5 0.5 ;
  LAYER V2 ; RECT -0.3 -0.3 0.3 0.3 ;
  LAYER M3 ; RECT -0.5 -0.5 0.5 0.5 ;
END VIA23
MACRO LEF_BUMP
  CLASS COVER BUMP ;
  SIZE 6.0 BY 6.0 ;
  PIN PAD
    DIRECTION INOUT ;
    PORT
      LAYER M3 ;
      POLYGON 1.5 0.0 4.5 0.0 6.0 1.5 6.0 4.5 4.5 6.0 1.5 6.0 0.0 4.5 0.0 1.5 ;
    END
  END PAD
END LEF_BUMP
MACRO LEF_PAD
  CLASS PAD ;
  SIZE 4.0 BY 4.0 ;
  PIN PAD
    DIRECTION INOUT ;
    PORT
      LAYER M2 ;
      RECT 1.0 1.0 3.0 3.0 ;
    END
  END PAD
  OBS
    LAYER OVERLAP ;
      RECT 0.0 0.0 4.0 4.0 ;
  END
END LEF_PAD
END LIBRARY
)";
    ASSERT_TRUE(out.good());
  }

  auto lef_db = utl::UniquePtrWithDeleter<odb::dbDatabase>(
      odb::dbDatabase::create(), &odb::dbDatabase::destroy);
  odb::lefin reader(
      lef_db.get(), getLogger(), /*ignore_non_routing_layers=*/false);
  odb::dbLib* lef_lib = reader.createTechAndLib("t", "l", lef_path.c_str());
  std::remove(lef_path.c_str());
  ASSERT_NE(lef_lib, nullptr);

  odb::dbTech* tech = lef_db->getTech();
  odb::dbTechLayer* rdl = tech->findLayer("M3");
  odb::dbTechVia* pad_via = tech->findVia("VIA23");
  ASSERT_NE(rdl, nullptr);
  ASSERT_NE(pad_via, nullptr);

  odb::dbBlock* blk = tst::makeBlock(lef_db.get(), tech, {0, 0, 60000, 60000});
  odb::dbTrackGrid* tg = odb::dbTrackGrid::create(blk, rdl);
  tg->addGridPatternX(2000, 28, 2000);
  tg->addGridPatternY(2000, 28, 2000);

  odb::dbNet* net = odb::dbNet::create(blk, "lef_net");
  odb::dbInst* bump_inst
      = odb::dbInst::create(blk, lef_lib->findMaster("LEF_BUMP"), "bi");
  bump_inst->setOrigin(10000, 10000);
  bump_inst->setPlacementStatus(odb::dbPlacementStatus::FIRM);
  bump_inst->findITerm("PAD")->connect(net);

  odb::dbInst* pad_inst
      = odb::dbInst::create(blk, lef_lib->findMaster("LEF_PAD"), "pi");
  pad_inst->setOrigin(32000, 32000);
  pad_inst->setPlacementStatus(odb::dbPlacementStatus::FIRM);
  pad_inst->findITerm("PAD")->connect(net);

  const odb::PtrMap<odb::dbITerm, odb::dbITerm*> empty_map;
  RDLRouter router(getLogger(),
                   blk,
                   rdl,
                   nullptr,
                   pad_via,
                   empty_map,
                   0,
                   0,
                   /*allow45=*/true,
                   /*fixed=*/false,
                   2.0f,
                   5);
  router.route({net});

  EXPECT_TRUE(router.getFailedRoutes().empty());
  EXPECT_GT(countWireBoxes(net, odb::dbSBox::OCTILINEAR, true), 0);
  verifyRoutedNet(net,
                  rdl,
                  /*expected_width=*/1000,
                  odb::dbWireType::ROUTED,
                  bump_inst->getBBox()->getBox(),
                  pad_inst->findITerm("PAD")->getBBox(),
                  pad_via,
                  {{34000, 34000}});
}

TEST_F(RDLRouterTest, WidthDependentSpacingRuleDenseTracksAndAffirmativeRdlProp)
{
  // 1) LEF width-dependent V54 spacing rule: flat spacing is 1000, but for
  //    width in [2000, 10000] minimum spacing is 3000.
  odb::dbTechLayerSpacingRule* v54_rule
      = odb::dbTechLayerSpacingRule::create(m3_);
  v54_rule->setSpacing(3000);
  v54_rule->setRange(2000, 10000);
  ASSERT_EQ(m3_->getSpacing(2500), 3000);

  const odb::PtrMap<odb::dbITerm, odb::dbITerm*> empty_map;
  // Requesting spacing=1500 (above flat 1000, but below width-table 3000) must
  // emit PAD-0004 and clamp spacing_ to 3000!
  getLogger()->redirectStringBegin();
  RDLRouter wide_router(getLogger(),
                        block_,
                        m3_,
                        nullptr,
                        nullptr,
                        empty_map,
                        /*width=*/2500,
                        /*spacing=*/1500,
                        false,
                        false,
                        2.0f,
                        5);
  const std::string clamp_log = getLogger()->redirectStringEnd();
  EXPECT_NE(clamp_log.find("PAD-0004"), std::string::npos);
  // getPointObstruction uses width_/2 + spacing_ + 1 = 1250 + 3000 + 1 = 4251.
  EXPECT_EQ(wide_router.getPointObstruction({10000, 10000}),
            odb::Rect(5749, 5749, 14251, 14251));

  // spacing = 0 defaults to width-table spacing (3000).
  RDLRouter default_wide(getLogger(),
                         block_,
                         m3_,
                         nullptr,
                         nullptr,
                         empty_map,
                         /*width=*/2500,
                         /*spacing=*/0,
                         false,
                         false,
                         2.0f,
                         5);
  EXPECT_EQ(default_wide.getPointObstruction({10000, 10000}),
            odb::Rect(5749, 5749, 14251, 14251));

  // 1b) LEF 5.5 SPACINGTABLE PARALLELRUNLENGTH width-dependent spacing on M2:
  //     flat spacing is 1000, PRL table requires 2500 for width > 2000.
  m2_->initV55LengthIndex(1);
  m2_->addV55LengthEntry(0);
  m2_->initV55WidthIndex(2);
  m2_->addV55WidthEntry(0);
  m2_->addV55WidthEntry(2000);
  m2_->initV55SpacingTable(2, 1);
  m2_->addV55SpacingTableEntry(0, 0, 1000);
  m2_->addV55SpacingTableEntry(1, 0, 2500);
  ASSERT_EQ(m2_->getSpacing(2500), 2500);
  RDLRouter prl_router(getLogger(),
                       block_,
                       m2_,
                       nullptr,
                       nullptr,
                       empty_map,
                       /*width=*/2500,
                       /*spacing=*/0,
                       false,
                       false,
                       2.0f,
                       5);
  // width_/2 + spacing_ + 1 = 1250 + 2500 + 1 = 3751.
  EXPECT_EQ(prl_router.getPointObstruction({10000, 10000}),
            odb::Rect(6249, 6249, 13751, 13751));

  // 2) Dense sub-pitch track grid filtering (step=500 from origin=0 when
  //    width=1000, spacing=1000 -> start=501, pitch=1999) + affirmative
  //    RDL_ROUTE=true property + PLACED/LOCKED statuses.
  auto dense_db = utl::UniquePtrWithDeleter<odb::dbDatabase>(
      odb::dbDatabase::create(), &odb::dbDatabase::destroy);
  odb::dbTech* dt = tst::makeTech(dense_db.get(), "dt", kDbuPerMicron);
  odb::dbTechLayer* drdl
      = tst::addRoutingLayer(dt, "M3", {.width = 1000, .pitch = 2000});
  drdl->setSpacing(1000);
  odb::dbLib* dl = tst::makeLib(dense_db.get(), dt, "dl");
  odb::dbBlock* db_blk
      = tst::makeBlock(dense_db.get(), dt, {0, 0, 40000, 40000});
  odb::dbTrackGrid* tg = odb::dbTrackGrid::create(db_blk, drdl);
  tg->addGridPatternX(0, 80, 500);
  tg->addGridPatternY(0, 80, 500);

  odb::dbMaster* bm = tst::makeMaster(dl,
                                      "BM",
                                      2000,
                                      2000,
                                      {{.name = "PAD",
                                        .io_type = odb::dbIoType::INOUT,
                                        .layer = drdl,
                                        .rect = {0, 0, 2000, 2000}}},
                                      odb::dbMasterType::COVER_BUMP);
  odb::dbMaster* pm = tst::makeMaster(dl,
                                      "PM",
                                      2000,
                                      2000,
                                      {{.name = "PAD",
                                        .io_type = odb::dbIoType::INOUT,
                                        .layer = drdl,
                                        .rect = {0, 0, 2000, 2000}}},
                                      odb::dbMasterType::PAD);
  // Affirmative RDL_ROUTE = true on both MTerm and ITerm must NOT skip.
  odb::dbBoolProperty::create(pm->findMTerm("PAD"), "RDL_ROUTE", true);

  odb::dbNet* dn = odb::dbNet::create(db_blk, "dense_net");
  odb::dbInst* bi = odb::dbInst::create(db_blk, bm, "bi");
  bi->setOrigin(6000, 6000);
  bi->setPlacementStatus(odb::dbPlacementStatus::LOCKED);
  bi->findITerm("PAD")->connect(dn);

  odb::dbInst* pi = odb::dbInst::create(db_blk, pm, "pi");
  pi->setOrigin(26000, 6000);
  pi->setPlacementStatus(odb::dbPlacementStatus::PLACED);
  odb::dbITerm* pit = pi->findITerm("PAD");
  pit->connect(dn);
  odb::dbBoolProperty::create(pit, "RDL_ROUTE", true);

  // Also verify iterm=true with mterm=false still skips the terminal.
  odb::dbMaster* pm_skip = tst::makeMaster(dl,
                                           "PM_SKIP",
                                           2000,
                                           2000,
                                           {{.name = "PAD",
                                             .io_type = odb::dbIoType::INOUT,
                                             .layer = drdl,
                                             .rect = {0, 0, 2000, 2000}}},
                                           odb::dbMasterType::PAD);
  odb::dbBoolProperty::create(pm_skip->findMTerm("PAD"), "RDL_ROUTE", false);
  odb::dbInst* pi_skip = odb::dbInst::create(db_blk, pm_skip, "pi_skip");
  pi_skip->setOrigin(16000, 26000);
  pi_skip->setPlacementStatus(odb::dbPlacementStatus::FIRM);
  odb::dbITerm* pit_skip = pi_skip->findITerm("PAD");
  pit_skip->connect(dn);
  odb::dbBoolProperty::create(pit_skip, "RDL_ROUTE", true);

  RDLRouter dense_router(getLogger(),
                         db_blk,
                         drdl,
                         nullptr,
                         nullptr,
                         empty_map,
                         1000,
                         1000,
                         false,
                         false,
                         2.0f,
                         5);
  dense_router.route({dn});
  EXPECT_TRUE(dense_router.getFailedRoutes().empty());
  // Only bi and pi were included as routing targets (pi_skip was excluded).
  EXPECT_EQ(dense_router.getRoutingTargets().at(dn).size(), 2);
  // Every vertex in the filtered grid must be >= start (501).
  for (const auto& [v, pt] : dense_router.getVertexMap()) {
    EXPECT_GE(pt.x(), 501);
    EXPECT_GE(pt.y(), 501);
  }
}

TEST_F(RDLRouterTest, TwoPortBumpRotatedInstancesAndAsymmetricViaEnclosure)
{
  // 1) Two-port bump (2 separate dbMPins on one dbMTerm): port L at x=[0,2000]
  //    and port R at x=[8000,10000]. Router should generate 2 targets for the
  //    single iterm and route from the closer port (port R) to the pad on
  //    right.
  odb::dbMaster* two_port_bump = odb::dbMaster::create(lib_, "BUMP_2PORT");
  two_port_bump->setType(odb::dbMasterType::COVER_BUMP);
  two_port_bump->setWidth(10000);
  two_port_bump->setHeight(2000);
  odb::dbMTerm* bmt = odb::dbMTerm::create(
      two_port_bump, "PAD", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
  odb::dbBox::create(odb::dbMPin::create(bmt), m3_, 0, 0, 2000, 2000);
  odb::dbBox::create(odb::dbMPin::create(bmt), m3_, 8000, 0, 10000, 2000);
  two_port_bump->setFrozen();

  odb::dbNet* n_2p = odb::dbNet::create(block_, "n_2port");
  odb::dbInst* bi_2p = placeInst(two_port_bump, "bi_2p", {10000, 10000});
  odb::dbITerm* bit_2p = bi_2p->findITerm("PAD");
  bit_2p->connect(n_2p);
  connectNewInst(pad_m3_, "pi_2p", {32000, 10000}, n_2p);

  // 2) Rotated instances (R90 bump, MX pad on M2, R180 OBS blocker) with an
  //    asymmetric rectangular via enclosure on M2/M3.
  odb::dbTechVia* asym_via = odb::dbTechVia::create(tech_, "ASYM_VIA23");
  odb::dbBox::create(asym_via, m2_, -800, -400, 800, 400);
  odb::dbBox::create(asym_via, stack_.cut(2), -300, -300, 300, 300);
  odb::dbBox::create(asym_via, m3_, -800, -400, 800, 400);

  odb::dbMaster* pad_m2_off
      = makePadMaster("PAD_M2_OFF", m2_, {500, 1000, 2500, 3000}, 4000, 8000);
  odb::dbNet* n_rot = odb::dbNet::create(block_, "n_rot");
  odb::dbInst* b_rot
      = placeInst(bump_m3_, "b_rot", {14000, 40000}, odb::dbOrientType::R90);
  b_rot->findITerm("PAD")->connect(n_rot);
  odb::dbInst* p_rot
      = placeInst(pad_m2_off, "p_rot", {34000, 48000}, odb::dbOrientType::MX);
  p_rot->findITerm("PAD")->connect(n_rot);

  // Rotated (R180) master with both rect OBS and polygon OBS placed in between
  // to force detour and verify rotated polygon OBS transformation.
  odb::dbMaster* rot_obs = odb::dbMaster::create(lib_, "ROT_OBS");
  rot_obs->setType(odb::dbMasterType::BLOCK);
  rot_obs->setWidth(4000);
  rot_obs->setHeight(4000);
  odb::dbBox::create(rot_obs, m3_, 0, 0, 4000, 2000);
  odb::dbPolygon::create(
      rot_obs, m3_, {{0, 2000}, {4000, 2000}, {3500, 4000}, {500, 4000}});
  rot_obs->setFrozen();
  placeInst(rot_obs, "obs_r180", {26000, 44000}, odb::dbOrientType::R180);

  const odb::PtrMap<odb::dbITerm, odb::dbITerm*> empty_map;
  RDLRouter router(getLogger(),
                   block_,
                   m3_,
                   nullptr,
                   asym_via,
                   empty_map,
                   1000,
                   1000,
                   false,
                   false,
                   2.0f,
                   5);
  router.route({n_2p, n_rot});

  EXPECT_TRUE(router.getFailedRoutes().empty());
  // 2-port bump produced 2 targets and selected the closer right port
  // (x=19000), with wire shapes on M3 connecting right port to pi_2p.
  ASSERT_EQ(router.getRoutingTargets().at(n_2p).at(bit_2p).size(), 2);
  for (const auto& rdl_net : router.getRoutes()) {
    if (rdl_net->getNet() == n_2p) {
      ASSERT_EQ(rdl_net->getSegments().size(), 1);
      EXPECT_EQ(rdl_net->getSegments()[0]->getRouteTargetSource()->center.x(),
                19000);
    }
  }
  verifyRoutedNet(n_2p,
                  m3_,
                  1000,
                  odb::dbWireType::ROUTED,
                  {18000, 10000, 20000, 12000},
                  {32000, 10000, 34000, 12000});

  // Rotated pad on M2 received 1 asym_via at exact MX-transformed pin center
  // (35500, 46000) and wires on M3 avoiding the R180 OBS blocker.
  const odb::Rect p_rot_pin = p_rot->findITerm("PAD")->getBBox();
  verifyRoutedNet(
      n_rot,
      m3_,
      1000,
      odb::dbWireType::ROUTED,
      b_rot->findITerm("PAD")->getBBox(),
      p_rot_pin,
      asym_via,
      {p_rot_pin.center()},
      /*forbidden_obs=*/{block_->findInst("obs_r180")->getBBox()->getBox()});
}

}  // namespace
}  // namespace pad
