// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The OpenROAD Authors

// Unit tests for RDLRouter: width/spacing clamping (flat, V54, V55 PRL),
// track-grid filtering, orthogonal and 45-deg routing, access vias, explicit
// routing maps, daisy chains, preprocess stubs, multi-net DRC (spacing, corner
// notches, acute angles), ripup-and-reroute, fallback, turn penalty, and
// minimal LEF round-trip.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <optional>
#include <queue>
#include <set>
#include <string>
#include <vector>

#include "PadTestFixture.h"
#include "RDLNet.h"
#include "RDLRouter.h"
#include "RDLSegment.h"
#include "boost/geometry/geometry.hpp"
#include "gtest/gtest.h"
#include "odb/PtrSetMap.h"
#include "odb/db.h"
#include "odb/dbTypes.h"
#include "odb/geom.h"
#include "odb/geom_boost.h"  // IWYU pragma: keep (boost::geometry traits)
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

  static odb::dbMaster* makeSimpleMaster(odb::dbLib* lib,
                                         const char* name,
                                         odb::dbTechLayer* layer,
                                         int size,
                                         odb::dbMasterType type)
  {
    return tst::makeMaster(lib,
                           name,
                           size,
                           size,
                           {
                               {
                                   .name = "PAD",
                                   .io_type = odb::dbIoType::INOUT,
                                   .layer = layer,
                                   .rect = {0, 0, size, size},
                               },
                           },
                           type);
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

  // Verifies multi-net physical DRC invariants across a routed design:
  // 1) Cross-net wire-to-wire spacing >= min_spacing (both orthogonal rects
  //    and 45-degree OCTILINEAR polygons).
  // 2) No 90-degree corner notches: every pair of intersecting perpendicular
  //    H/V wire boxes on the same net overlaps by at least width x width.
  // 3) No acute angles (< 90 deg) anywhere along committed route_pts_.
  void verifyDesignRules(const RDLRouter& router,
                         const std::vector<odb::dbNet*>& nets,
                         odb::dbTechLayer* expected_layer,
                         int expected_width,
                         int min_spacing) const
  {
    using BgPolygon = boost::geometry::model::polygon<odb::Point>;
    auto make_bg_poly = [](const std::vector<odb::Point>& pts) {
      BgPolygon poly;
      poly.outer().assign(pts.begin(), pts.end());
      boost::geometry::correct(poly);
      return poly;
    };

    struct WireShape
    {
      odb::dbNet* net;
      BgPolygon poly;
    };
    std::vector<WireShape> all_wires;

    for (odb::dbNet* net : nets) {
      std::vector<odb::Rect> horiz_boxes;
      std::vector<odb::Rect> vert_boxes;
      for (odb::dbSWire* sw : net->getSWires()) {
        for (odb::dbSBox* box : sw->getWires()) {
          if (box->isVia() || box->getTechLayer() != expected_layer) {
            continue;
          }
          if (box->getDirection() == odb::dbSBox::OCTILINEAR) {
            all_wires.push_back(
                {.net = net, .poly = make_bg_poly(box->getOct().getPoints())});
          } else {
            const odb::Rect rect = box->getBox();
            all_wires.push_back(
                {.net = net, .poly = make_bg_poly(rect.getPoints())});
            if (rect.dx() > rect.dy()) {
              horiz_boxes.push_back(rect);
            } else if (rect.dy() > rect.dx()) {
              vert_boxes.push_back(rect);
            }
          }
        }
      }
      // Check every 90-degree H/V corner has full width x width overlap.
      for (const odb::Rect& h : horiz_boxes) {
        for (const odb::Rect& v : vert_boxes) {
          if (h.intersects(v)) {
            const odb::Rect inter = h.intersect(v);
            EXPECT_GE(inter.dx(), expected_width)
                << "Corner notch on " << net->getName() << " between " << h
                << " and " << v;
            EXPECT_GE(inter.dy(), expected_width)
                << "Corner notch on " << net->getName() << " between " << h
                << " and " << v;
          }
        }
      }
    }

    // Check cross-net wire-to-wire spacing (exact Euclidean polygon distance).
    for (size_t i = 0; i < all_wires.size(); ++i) {
      for (size_t j = i + 1; j < all_wires.size(); ++j) {
        if (all_wires[i].net == all_wires[j].net) {
          continue;
        }
        const double dist
            = boost::geometry::distance(all_wires[i].poly, all_wires[j].poly);
        EXPECT_GE(dist, static_cast<double>(min_spacing) - 1e-3)
            << "Spacing violation (" << dist << " < " << min_spacing
            << ") between " << all_wires[i].net->getName() << " and "
            << all_wires[j].net->getName();
      }
    }

    // Check no acute angles (< 90 deg) in any routed segment's point chain.
    for (const auto& rdl_net : router.getRoutes()) {
      for (const auto& seg : rdl_net->getSegments()) {
        const auto& pts = seg->getRoutePoints();
        for (size_t i = 1; i + 1 < pts.size(); ++i) {
          const int64_t dx0 = pts[i].x() - pts[i - 1].x();
          const int64_t dy0 = pts[i].y() - pts[i - 1].y();
          const int64_t dx1 = pts[i + 1].x() - pts[i].x();
          const int64_t dy1 = pts[i + 1].y() - pts[i].y();
          EXPECT_GE(dx0 * dx1 + dy0 * dy1, 0)
              << "Acute angle on " << rdl_net->getNet()->getName() << " at ("
              << pts[i].x() << ", " << pts[i].y() << ")";
        }
      }
    }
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
  std::optional<RDLRouter> router;
  const std::string clamp_log = captureLog([&] {
    router.emplace(getLogger(),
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
  });
  EXPECT_NE(clamp_log.find("PAD-0003"), std::string::npos);
  EXPECT_NE(clamp_log.find("PAD-0004"), std::string::npos);
  ASSERT_TRUE(router.has_value());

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

  router->setRDLDebugNet(n_single);
  router->setRDLDebugPin(skip_it);
  const std::string log = captureLog(
      [&] { EXPECT_LOGGER_ERROR(router->route({n_single}), "PAD-0043"); });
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
                  {
                      {18000, 6000, 20000, 18000},
                      {22000, 22000, 24000, 34000},
                      {14000, 12000, 16000, 18000},
                  },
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
                         {
                             {15, 0},
                             {45, 0},
                             {60, 15},
                             {60, 45},
                             {45, 60},
                             {15, 60},
                             {0, 45},
                             {0, 15},
                         });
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
                         {
                             {29, 0},
                             {31, 0},
                             {60, 29},
                             {60, 31},
                             {31, 60},
                             {29, 60},
                             {0, 31},
                             {0, 29},
                         });
  diamond_pad->setFrozen();

  // Also add an orthogonal rect pad so the diamond target exercises target
  // generation even if diamond non-rect edge filtering removes all diamond
  // access points.
  odb::dbMaster* rect_pad
      = makeSimpleMaster(lib45, "RECT_PAD", rdl45, 40, odb::dbMasterType::PAD);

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
  const odb::Polygon edge_obs = router.getEdgeObstruction({0, 0}, {200, 200});
  EXPECT_EQ(edge_obs.getPoints().size(), 9);
  EXPECT_EQ(edge_obs.getEnclosingRect(), odb::Rect(-16, -16, 216, 216));

  // Verify octagonal pin target generation: 4 targets (one per 90-deg edge),
  // each of size width_/2 x width_/2 (4x4), with exact centers inset by
  // width_/2 = 5 from the [100..160, 100..160] octagon edges.
  const auto& oct_targets
      = router.getRoutingTargets().at(net45).at(bump_inst->findITerm("PAD"));
  EXPECT_EQ(oct_targets.size(), 4);
  std::set<odb::Point> oct_centers;
  for (const RouteTarget& tgt : oct_targets) {
    EXPECT_EQ(tgt.shape.dx(), 4);  // 2 * (10 / 4) = 4
    EXPECT_EQ(tgt.shape.dy(), 4);
    EXPECT_FALSE(tgt.grid_access.empty());
    oct_centers.insert(tgt.center);
  }
  const std::set<odb::Point> expected_oct_centers
      = {{105, 130}, {130, 105}, {130, 155}, {155, 130}};
  EXPECT_EQ(oct_centers, expected_oct_centers);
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

  // Also a second unroutable net with 1 destination (< max_print_length) and
  // a third with exactly 5 destinations (== max_print_length boundary).
  odb::dbNet* n_fail_one = odb::dbNet::create(block_, "n_fail_one");
  connectNewInst(bump_m3_, "bf_one_src", {58000, 60000}, n_fail_one);
  connectNewInst(pad_m3_, "pf_one_dst", {74000, 60000}, n_fail_one);

  odb::dbNet* n_fail_five = odb::dbNet::create(block_, "n_fail_five");
  connectNewInst(bump_m3_, "bf_five_src", {58000, 84000}, n_fail_five);
  for (int i = 0; i < 5; ++i) {
    connectNewInst(pad_m3_,
                   ("pf5_" + std::to_string(i)).c_str(),
                   {74000 + i * 4000, 84000},
                   n_fail_five);
  }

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
  const std::string fail_log = captureLog([&] {
    EXPECT_LOGGER_ERROR(
        fail_router.route({n_fail_many, n_fail_one, n_fail_five}), "PAD-0007");
  });
  EXPECT_NE(fail_log.find("PAD-0006"), std::string::npos);
  EXPECT_NE(fail_log.find("6 possible terminals"), std::string::npos);
  EXPECT_NE(fail_log.find("5 possible terminals"), std::string::npos);
  EXPECT_NE(fail_log.find("pf_0/PAD"), std::string::npos);
  EXPECT_EQ(fail_log.find("pf_5/PAD"), std::string::npos);
  EXPECT_NE(fail_log.find("pf_one_dst/PAD"), std::string::npos);
  EXPECT_EQ(fail_log.find("1 possible terminals"), std::string::npos);
  EXPECT_EQ(fail_router.getFailedRoutes().size(), 3);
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
  std::optional<RDLRouter> wide_router;
  const std::string clamp_log = captureLog([&] {
    wide_router.emplace(getLogger(),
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
  });
  EXPECT_NE(clamp_log.find("PAD-0004"), std::string::npos);
  ASSERT_TRUE(wide_router.has_value());
  // getPointObstruction uses width_/2 + spacing_ + 1 = 1250 + 3000 + 1 = 4251.
  EXPECT_EQ(wide_router->getPointObstruction({10000, 10000}),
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

  odb::dbMaster* bm
      = makeSimpleMaster(dl, "BM", drdl, 2000, odb::dbMasterType::COVER_BUMP);
  odb::dbMaster* pm
      = makeSimpleMaster(dl, "PM", drdl, 2000, odb::dbMasterType::PAD);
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
  odb::dbMaster* pm_skip
      = makeSimpleMaster(dl, "PM_SKIP", drdl, 2000, odb::dbMasterType::PAD);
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

TEST_F(RDLRouterTest, MultiNetSpacingDrcCornerNotchesAndCorrectEndPointCoverage)
{
  // 1) 4 tightly spaced parallel/offset orthogonal nets plus a 5th reverse
  //    quadrant net, forcing bends in all 4 H<->V turn directions.
  std::vector<odb::dbNet*> ortho_nets;
  std::vector<odb::Rect> src_boxes;
  std::vector<odb::Rect> dst_boxes;
  for (int i = 0; i < 4; ++i) {
    odb::dbNet* net
        = odb::dbNet::create(block_, ("n_bus_" + std::to_string(i)).c_str());
    odb::dbITerm* b = connectNewInst(bump_m3_,
                                     ("b_bus_" + std::to_string(i)).c_str(),
                                     {10000 + i * 4000, 10000},
                                     net);
    odb::dbITerm* p = connectNewInst(pad_m3_,
                                     ("p_bus_" + std::to_string(i)).c_str(),
                                     {26000 + i * 4000, 26000},
                                     net);
    ortho_nets.push_back(net);
    src_boxes.push_back(b->getBBox());
    dst_boxes.push_back(p->getBBox());
  }
  // Reverse quadrant net (NE -> SW) exercising opposite corner extension signs.
  odb::dbNet* n_rev = odb::dbNet::create(block_, "n_rev");
  odb::dbITerm* b_rev
      = connectNewInst(bump_m3_, "b_rev", {70000, 70000}, n_rev);
  odb::dbITerm* p_rev = connectNewInst(pad_m3_, "p_rev", {54000, 54000}, n_rev);
  ortho_nets.push_back(n_rev);
  src_boxes.push_back(b_rev->getBBox());
  dst_boxes.push_back(p_rev->getBBox());

  const odb::PtrMap<odb::dbITerm, odb::dbITerm*> empty_map;
  RDLRouter ortho_router(getLogger(),
                         block_,
                         m3_,
                         nullptr,
                         nullptr,
                         empty_map,
                         /*width=*/1000,
                         /*spacing=*/1000,
                         /*allow45=*/false,
                         /*fixed=*/false,
                         2.0f,
                         10);
  ortho_router.route(ortho_nets);

  EXPECT_TRUE(ortho_router.getFailedRoutes().empty());
  for (size_t i = 0; i < ortho_nets.size(); ++i) {
    SCOPED_TRACE(ortho_nets[i]->getName());
    verifyRoutedNet(ortho_nets[i],
                    m3_,
                    1000,
                    odb::dbWireType::ROUTED,
                    src_boxes[i],
                    dst_boxes[i]);
  }
  verifyDesignRules(ortho_router, ortho_nets, m3_, 1000, 1000);

  // 2) 3 tightly spaced parallel 45-degree diagonal nets verifying cross-net
  //    diagonal clearance (commitRoute 45-degree edge obstruction) and zero
  //    acute angles.
  auto db45 = utl::UniquePtrWithDeleter<odb::dbDatabase>(
      odb::dbDatabase::create(), &odb::dbDatabase::destroy);
  odb::dbTech* t45 = tst::makeTech(db45.get(), "t45_drc", kDbuPerMicron);
  odb::dbTechLayer* rdl45
      = tst::addRoutingLayer(t45, "M3", {.width = 1000, .pitch = 2000});
  rdl45->setSpacing(1000);
  odb::dbLib* l45 = tst::makeLib(db45.get(), t45, "l45_drc");
  odb::dbBlock* blk45
      = tst::makeBlock(db45.get(), t45, {0, 0, 80000, 80000}, "b45_drc");
  odb::dbTrackGrid* tg45 = odb::dbTrackGrid::create(blk45, rdl45);
  tg45->addGridPatternX(2000, 38, 2000);
  tg45->addGridPatternY(2000, 38, 2000);

  odb::dbMaster* bm45 = makeSimpleMaster(
      l45, "BM45", rdl45, 2000, odb::dbMasterType::COVER_BUMP);
  odb::dbMaster* pm45
      = makeSimpleMaster(l45, "PM45", rdl45, 2000, odb::dbMasterType::PAD);

  std::vector<odb::dbNet*> diag_nets;
  std::vector<odb::Rect> diag_src;
  std::vector<odb::Rect> diag_dst;
  for (int i = 0; i < 3; ++i) {
    odb::dbNet* net
        = odb::dbNet::create(blk45, ("n_diag_" + std::to_string(i)).c_str());
    odb::dbInst* bi
        = odb::dbInst::create(blk45, bm45, ("bd_" + std::to_string(i)).c_str());
    bi->setOrigin(10000 + i * 6000, 10000);
    bi->setPlacementStatus(odb::dbPlacementStatus::FIRM);
    bi->findITerm("PAD")->connect(net);

    odb::dbInst* pi
        = odb::dbInst::create(blk45, pm45, ("pd_" + std::to_string(i)).c_str());
    pi->setOrigin(34000 + i * 6000, 34000);
    pi->setPlacementStatus(odb::dbPlacementStatus::FIRM);
    pi->findITerm("PAD")->connect(net);

    diag_nets.push_back(net);
    diag_src.push_back(bi->getBBox()->getBox());
    diag_dst.push_back(pi->getBBox()->getBox());
  }

  RDLRouter diag_router(getLogger(),
                        blk45,
                        rdl45,
                        nullptr,
                        nullptr,
                        empty_map,
                        /*width=*/1000,
                        /*spacing=*/1000,
                        /*allow45=*/true,
                        /*fixed=*/false,
                        2.0f,
                        10);
  diag_router.route(diag_nets);

  EXPECT_TRUE(diag_router.getFailedRoutes().empty());
  for (size_t i = 0; i < diag_nets.size(); ++i) {
    EXPECT_GT(countWireBoxes(diag_nets[i], odb::dbSBox::OCTILINEAR, true), 0);
    verifyRoutedNet(diag_nets[i],
                    rdl45,
                    1000,
                    odb::dbWireType::ROUTED,
                    diag_src[i],
                    diag_dst[i]);
  }
  verifyDesignRules(diag_router, diag_nets, rdl45, 1000, 1000);

  // 3) Explicit correctEndPoint() check: routing a 2000-wide wire onto a
  //    narrow 400x400 pin must produce a terminal wire box that completely
  //    covers the narrow pin rect.
  odb::dbMaster* narrow_pin_pad
      = makePadMaster("TINY_PIN_PAD", m3_, {800, 800, 1200, 1200}, 2000, 2000);
  odb::dbNet* n_wide = odb::dbNet::create(block_, "n_wide_endpoint");
  connectNewInst(bump_m3_, "b_wide_ep", {10000, 80000}, n_wide);
  odb::dbITerm* narrow_it
      = connectNewInst(narrow_pin_pad, "p_wide_ep", {30000, 80000}, n_wide);
  const odb::Rect narrow_rect = narrow_it->getBBox();

  RDLRouter wide_router(getLogger(),
                        block_,
                        m3_,
                        nullptr,
                        nullptr,
                        empty_map,
                        /*width=*/2000,
                        /*spacing=*/1000,
                        /*allow45=*/false,
                        /*fixed=*/false,
                        2.0f,
                        5);
  wide_router.route({n_wide});
  EXPECT_TRUE(wide_router.getFailedRoutes().empty());
  bool fully_covers_narrow_pin = false;
  for (odb::dbSWire* sw : n_wide->getSWires()) {
    for (odb::dbSBox* box : sw->getWires()) {
      if (!box->isVia() && box->getBox().contains(narrow_rect)) {
        fully_covers_narrow_pin = true;
      }
    }
  }
  EXPECT_TRUE(fully_covers_narrow_pin);
}

TEST_F(RDLRouterTest, MultiDestinationFallback45RipupAndStagnationEarlyStop)
{
  // 1) Multi-destination fallback (hasNextTerminal re-queueing):
  //    Bump b_fb has closer pad p_blocked (completely boxed in by M3 OBS) and
  //    farther pad p_open (reachable). Router must fail p_blocked, re-queue,
  //    and route to p_open.
  odb::dbObstruction::create(block_, m3_, 17000, 7000, 25000, 9000);
  odb::dbObstruction::create(block_, m3_, 17000, 13000, 25000, 15000);
  odb::dbObstruction::create(block_, m3_, 17000, 7000, 19000, 15000);
  odb::dbObstruction::create(block_, m3_, 23000, 7000, 25000, 15000);

  odb::dbNet* n_fb = odb::dbNet::create(block_, "n_fallback");
  odb::dbITerm* b_fb = connectNewInst(bump_m3_, "b_fb", {10000, 10000}, n_fb);
  odb::dbITerm* p_blocked
      = connectNewInst(pad_m3_, "p_fb_blocked", {20000, 10000}, n_fb);
  odb::dbITerm* p_open
      = connectNewInst(pad_m3_, "p_fb_open", {34000, 10000}, n_fb);

  const odb::PtrMap<odb::dbITerm, odb::dbITerm*> empty_map;
  RDLRouter fb_router(getLogger(),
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
                      5);
  fb_router.route({n_fb});
  EXPECT_TRUE(fb_router.getFailedRoutes().empty());
  ASSERT_EQ(fb_router.getRoutes().size(), 1);
  EXPECT_TRUE(fb_router.getRoutes()[0]->isRouted(b_fb, p_open));
  EXPECT_FALSE(fb_router.getRoutes()[0]->isRouted(b_fb, p_blocked));
  verifyRoutedNet(n_fb,
                  m3_,
                  1000,
                  odb::dbWireType::ROUTED,
                  b_fb->getBBox(),
                  p_open->getBBox());

  // 2) 45-degree ripup-and-reroute (verifies uncommitRoute restores 45-deg
  //    edges and reroutes cleanly with full DRC compliance):
  odb::dbObstruction::create(block_, m3_, 14000, 62000, 28000, 64000);
  odb::dbObstruction::create(block_, m3_, 14000, 56000, 16000, 64000);
  odb::dbObstruction::create(block_, m3_, 26000, 56000, 28000, 64000);
  odb::dbObstruction::create(block_, m3_, 14000, 56000, 18000, 58000);
  odb::dbObstruction::create(block_, m3_, 24000, 56000, 28000, 58000);

  odb::dbNet* n_s45 = odb::dbNet::create(block_, "n_short_45");
  odb::dbNet* n_l45 = odb::dbNet::create(block_, "n_long_45");
  odb::dbITerm* bs45 = connectNewInst(bump_m3_, "bs45", {16000, 52000}, n_s45);
  odb::dbITerm* ps45 = connectNewInst(pad_m3_, "ps45", {24000, 52000}, n_s45);
  odb::dbITerm* bl45 = connectNewInst(bump_m3_, "bl45", {20000, 40000}, n_l45);
  odb::dbITerm* pl45 = connectNewInst(pad_m3_, "pl45", {20000, 58000}, n_l45);

  RDLRouter rip45_router(getLogger(),
                         block_,
                         m3_,
                         nullptr,
                         nullptr,
                         empty_map,
                         1000,
                         1000,
                         /*allow45=*/true,
                         false,
                         2.0f,
                         10);
  rip45_router.route({n_s45, n_l45});
  EXPECT_TRUE(rip45_router.getFailedRoutes().empty());
  bool escalated_45 = false;
  for (const auto& rdl_net : rip45_router.getRoutes()) {
    if (rdl_net->getNet() == n_l45) {
      ASSERT_EQ(rdl_net->getSegments().size(), 1);
      EXPECT_GE(rdl_net->getSegments()[0]->getPriority(), 1);
      escalated_45 = true;
    }
  }
  EXPECT_TRUE(escalated_45);
  verifyRoutedNet(n_s45,
                  m3_,
                  1000,
                  odb::dbWireType::ROUTED,
                  bs45->getBBox(),
                  ps45->getBBox());
  verifyRoutedNet(n_l45,
                  m3_,
                  1000,
                  odb::dbWireType::ROUTED,
                  bl45->getBBox(),
                  pl45->getBBox());
  verifyDesignRules(rip45_router, {n_s45, n_l45}, m3_, 1000, 1000);

  // 3) Stagnation early-stop: when nothing can route on iteration 1
  //    (routed_terms == last_itr_routed == empty), router exits immediately
  //    instead of running all max_iterations=10.
  odb::dbNet* n_stag = odb::dbNet::create(block_, "n_stagnant");
  connectNewInst(bump_m3_, "b_stag", {10000, 80000}, n_stag);
  connectNewInst(pad_m3_, "p_stag", {20000, 10000}, n_stag);  // inside box!

  RDLRouter stag_router(getLogger(),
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
  const std::string stag_log = captureLog(
      [&] { EXPECT_LOGGER_ERROR(stag_router.route({n_stag}), "PAD-0007"); });
  EXPECT_NE(stag_log.find("End of routing iteration 1"), std::string::npos);
  EXPECT_EQ(stag_log.find("End of routing iteration 2"), std::string::npos);
}

TEST_F(RDLRouterTest,
       TurnPenaltyMinimalBendsViaSWireObstructionAndAsymmetricTracks)
{
  // 1) High turn penalty (5.0) on a diagonally offset unobstructed net yields
  //    a clean single-bend L-route (2 wire boxes), and never more bends than
  //    zero turn penalty.
  auto route_with_penalty = [this](float penalty) {
    auto db = utl::UniquePtrWithDeleter<odb::dbDatabase>(
        odb::dbDatabase::create(), &odb::dbDatabase::destroy);
    odb::dbTech* t = tst::makeTech(db.get(), "t_tp", kDbuPerMicron);
    odb::dbTechLayer* rdl
        = tst::addRoutingLayer(t, "M3", {.width = 1000, .pitch = 2000});
    rdl->setSpacing(1000);
    odb::dbLib* l = tst::makeLib(db.get(), t, "l_tp");
    odb::dbBlock* blk = tst::makeBlock(db.get(), t, {0, 0, 50000, 50000});
    odb::dbTrackGrid* tg = odb::dbTrackGrid::create(blk, rdl);
    tg->addGridPatternX(2000, 23, 2000);
    tg->addGridPatternY(2000, 23, 2000);
    odb::dbMaster* bm
        = makeSimpleMaster(l, "BM", rdl, 2000, odb::dbMasterType::COVER_BUMP);
    odb::dbMaster* pm
        = makeSimpleMaster(l, "PM", rdl, 2000, odb::dbMasterType::PAD);
    odb::dbNet* net = odb::dbNet::create(blk, "n_tp");
    odb::dbInst* bi = odb::dbInst::create(blk, bm, "bi");
    bi->setOrigin(8000, 8000);
    bi->setPlacementStatus(odb::dbPlacementStatus::FIRM);
    bi->findITerm("PAD")->connect(net);
    odb::dbInst* pi = odb::dbInst::create(blk, pm, "pi");
    pi->setOrigin(32000, 32000);
    pi->setPlacementStatus(odb::dbPlacementStatus::FIRM);
    pi->findITerm("PAD")->connect(net);

    const odb::PtrMap<odb::dbITerm, odb::dbITerm*> empty_map;
    RDLRouter router(getLogger(),
                     blk,
                     rdl,
                     nullptr,
                     nullptr,
                     empty_map,
                     1000,
                     1000,
                     false,
                     false,
                     penalty,
                     5);
    router.route({net});
    EXPECT_TRUE(router.getFailedRoutes().empty());
    return countWireBoxes(net, odb::dbSBox::UNDEFINED, false);
  };

  // High turn penalty (5.0) strictly reduces the number of staircase bends
  // compared to zero turn penalty on the same diagonal offset.
  const int high_penalty_boxes = route_with_penalty(5.0f);
  const int zero_penalty_boxes = route_with_penalty(0.0f);
  EXPECT_LT(high_penalty_boxes, zero_penalty_boxes);

  // 2) Asymmetric X/Y track grid (X step 2000, Y step 4000) + another net's
  //    dbSWire containing a VIA23 box (null techLayer in getWires()) + another
  //    net's fixed pad pin placed directly along the straight path.
  auto asym_db = utl::UniquePtrWithDeleter<odb::dbDatabase>(
      odb::dbDatabase::create(), &odb::dbDatabase::destroy);
  odb::dbTech* at = tst::makeTech(asym_db.get(), "t_asym_r", kDbuPerMicron);
  const tst::LayerStack astack
      = tst::makeLayerStack(at, 3, {.width = 1000, .pitch = 2000});
  for (odb::dbTechLayer* ml : astack.metals) {
    ml->setSpacing(1000);
  }
  odb::dbTechLayer* ardl = astack.metal(3);
  odb::dbLib* al = tst::makeLib(asym_db.get(), at, "l_asym_r");
  odb::dbBlock* ablk = tst::makeBlock(asym_db.get(), at, {0, 0, 60000, 60000});
  odb::dbTrackGrid* atg = odb::dbTrackGrid::create(ablk, ardl);
  atg->addGridPatternX(2000, 28, 2000);
  atg->addGridPatternY(4000, 14, 4000);

  odb::dbMaster* abm
      = makeSimpleMaster(al, "ABM", ardl, 2000, odb::dbMasterType::COVER_BUMP);
  odb::dbMaster* apm
      = makeSimpleMaster(al, "APM", ardl, 2000, odb::dbMasterType::PAD);

  // Unrelated net with a VIA23 SBox and an M3 wire SBox, plus a blocking pin.
  odb::dbNet* other = odb::dbNet::create(ablk, "other_via_net");
  odb::dbSWire* other_sw = odb::dbSWire::create(other, odb::dbWireType::ROUTED);
  odb::dbSBox::create(
      other_sw, astack.via(2), 20000, 12000, odb::dbWireShapeType::IOWIRE);
  odb::dbSBox::create(
      other_sw, ardl, 20000, 11000, 22000, 13000, odb::dbWireShapeType::IOWIRE);
  odb::dbInst* blocker = odb::dbInst::create(ablk, apm, "other_pad_pin");
  blocker->setOrigin(26000, 11000);
  blocker->setPlacementStatus(odb::dbPlacementStatus::FIRM);
  blocker->findITerm("PAD")->connect(other);

  odb::dbNet* target_net = odb::dbNet::create(ablk, "target_asym");
  odb::dbInst* abi = odb::dbInst::create(ablk, abm, "abi");
  abi->setOrigin(10000, 11000);
  abi->setPlacementStatus(odb::dbPlacementStatus::FIRM);
  abi->findITerm("PAD")->connect(target_net);
  odb::dbInst* api = odb::dbInst::create(ablk, apm, "api");
  api->setOrigin(40000, 11000);
  api->setPlacementStatus(odb::dbPlacementStatus::FIRM);
  api->findITerm("PAD")->connect(target_net);

  const odb::PtrMap<odb::dbITerm, odb::dbITerm*> empty_map;
  RDLRouter asym_router(getLogger(),
                        ablk,
                        ardl,
                        nullptr,
                        nullptr,
                        empty_map,
                        1000,
                        1000,
                        false,
                        false,
                        2.0f,
                        5);
  asym_router.route({target_net});

  EXPECT_TRUE(asym_router.getFailedRoutes().empty());
  verifyRoutedNet(target_net,
                  ardl,
                  1000,
                  odb::dbWireType::ROUTED,
                  abi->getBBox()->getBox(),
                  api->getBBox()->getBox(),
                  nullptr,
                  {},
                  /*forbidden_obs=*/
                  {{20000, 11000, 22000, 13000}, {26000, 11000, 28000, 13000}});
  verifyDesignRules(asym_router, {target_net}, ardl, 1000, 1000);
  // Every vertex in the base routing graph lies on the asymmetric (2000, 4000)
  // grid.
  for (const auto& [v, pt] : asym_router.getVertexMap()) {
    EXPECT_EQ(pt.x() % 2000, 0);
    EXPECT_EQ(pt.y() % 4000, 0);
  }
}

TEST_F(RDLRouterTest, ExactBoundariesTrackFilteringLayerObsViaObsAndAccessDedup)
{
  // 1) Exact minimum width/spacing (1000/1000) must NOT emit PAD-0003/PAD-0004,
  //    and routing a 2-terminal net must NOT emit PAD-0010.
  const odb::PtrMap<odb::dbITerm, odb::dbITerm*> empty_map;
  std::optional<RDLRouter> exact_min;
  odb::dbNet* n_ok2 = odb::dbNet::create(block_, "n_exact_min");
  odb::dbITerm* b_ok2 = connectNewInst(bump_m3_, "b_ok2", {9000, 9000}, n_ok2);
  odb::dbITerm* p_ok2 = connectNewInst(pad_m3_, "p_ok2", {29000, 9000}, n_ok2);
  const std::string exact_log = captureLog([&] {
    exact_min.emplace(getLogger(),
                      block_,
                      m3_,
                      nullptr,
                      nullptr,
                      empty_map,
                      /*width=*/1000,
                      /*spacing=*/1000,
                      false,
                      false,
                      2.0f,
                      5);
    exact_min->route({n_ok2});
  });
  EXPECT_EQ(exact_log.find("PAD-0003"), std::string::npos);
  EXPECT_EQ(exact_log.find("PAD-0004"), std::string::npos);
  EXPECT_EQ(exact_log.find("PAD-0010"), std::string::npos);
  ASSERT_TRUE(exact_min.has_value());

  // On-grid target center (10000, 10000): bloated pin [7500, 12500] removes
  // interior grid edges, so grid_access must exclude center itself and snap to
  // the 4 nearest surrounding tracks at +/-4000.
  const auto& b_targets = exact_min->getRoutingTargets().at(n_ok2).at(b_ok2);
  ASSERT_EQ(b_targets.size(), 1);
  EXPECT_EQ(b_targets[0].center, odb::Point(10000, 10000));
  EXPECT_FALSE(b_targets[0].grid_access.contains(odb::Point(10000, 10000)));
  EXPECT_TRUE(b_targets[0].grid_access.contains(odb::Point(6000, 10000)));
  EXPECT_TRUE(b_targets[0].grid_access.contains(odb::Point(14000, 10000)));
  EXPECT_TRUE(b_targets[0].grid_access.contains(odb::Point(10000, 6000)));
  EXPECT_TRUE(b_targets[0].grid_access.contains(odb::Point(10000, 14000)));
  verifyRoutedNet(n_ok2,
                  m3_,
                  1000,
                  odb::dbWireType::ROUTED,
                  b_ok2->getBBox(),
                  p_ok2->getBBox());

  // 2) Exact makeGraph() track filtering math (start = width/2 + 1 = 501,
  //    pitch = width + spacing - 1 = 1999) and 45-deg checkerboard edges.
  auto grid_db = utl::UniquePtrWithDeleter<odb::dbDatabase>(
      odb::dbDatabase::create(), &odb::dbDatabase::destroy);
  odb::dbTech* gt = tst::makeTech(grid_db.get(), "gt", kDbuPerMicron);
  odb::dbTechLayer* grdl
      = tst::addRoutingLayer(gt, "M3", {.width = 1000, .pitch = 2000});
  grdl->setSpacing(1000);
  odb::dbLib* gl = tst::makeLib(grid_db.get(), gt, "gl");
  odb::dbBlock* gblk = tst::makeBlock(grid_db.get(), gt, {0, 0, 20000, 20000});
  odb::dbTrackGrid* gtg = odb::dbTrackGrid::create(gblk, grdl);
  // Exact boundary coordinates: 500 (< start) dropped, 501 (== start) kept,
  // 2500 (501 + 1999 == 2500, not <) dropped, 2501 kept, 4500 dropped, 4501
  // kept, 6501 kept.
  for (int coord : {500, 501, 2500, 2501, 4500, 4501, 6501}) {
    gtg->addGridPatternX(coord, 1, 1);
    gtg->addGridPatternY(coord, 1, 1);
  }
  odb::dbMaster* gbm
      = makeSimpleMaster(gl, "GBM", grdl, 1000, odb::dbMasterType::COVER_BUMP);
  odb::dbMaster* gpm
      = makeSimpleMaster(gl, "GPM", grdl, 1000, odb::dbMasterType::PAD);
  odb::dbNet* gn = odb::dbNet::create(gblk, "gn");
  odb::dbInst* gb = odb::dbInst::create(gblk, gbm, "gb");
  gb->setOrigin(1000, 1000);
  gb->setPlacementStatus(odb::dbPlacementStatus::FIRM);
  gb->findITerm("PAD")->connect(gn);
  odb::dbInst* gp = odb::dbInst::create(gblk, gpm, "gp");
  gp->setOrigin(5000, 5000);
  gp->setPlacementStatus(odb::dbPlacementStatus::FIRM);
  gp->findITerm("PAD")->connect(gn);

  RDLRouter grid_router(getLogger(),
                        gblk,
                        grdl,
                        nullptr,
                        nullptr,
                        empty_map,
                        /*width=*/1000,
                        /*spacing=*/1000,
                        /*allow45=*/true,
                        false,
                        2.0f,
                        5);
  grid_router.route({gn});
  std::set<int> xs;
  std::set<int> ys;
  for (const auto& [v, pt] : grid_router.getVertexMap()) {
    xs.insert(pt.x());
    ys.insert(pt.y());
  }
  const std::set<int> expected_coords = {501, 2501, 4501, 6501};
  EXPECT_EQ(xs, expected_coords);
  EXPECT_EQ(ys, expected_coords);
  // Checkerboard 45-deg edges: odd-odd grid vertex (2501, 2501) has NO
  // diagonal edges to (4501, 4501), whereas even-even (501, 501) has diagonal
  // edges (or had them before commit).
  const auto& g = grid_router.getGraph();
  const auto& vmap = grid_router.getVertexMap();
  for (auto [ei, eend] = boost::edges(g); ei != eend; ++ei) {
    const odb::Point p0 = vmap.at(boost::source(*ei, g));
    const odb::Point p1 = vmap.at(boost::target(*ei, g));
    if (p0.x() != p1.x() && p0.y() != p1.y()) {
      const bool p0_even = ((p0.x() == 501 || p0.x() == 4501)
                            && (p0.y() == 501 || p0.y() == 4501));
      const bool p1_even = ((p1.x() == 501 || p1.x() == 4501)
                            && (p1.y() == 501 || p1.y() == 4501));
      EXPECT_TRUE(p0_even || p1_even);
    }
  }

  // 3) max_iterations = 0 exact boundary on a 2-net bottleneck fails PAD-0007
  //    without running ripup (whereas max_iterations >= 1 runs ripup and
  //    succeeds; kills iteration_count < max_router_iterations_ -> <=).
  odb::dbObstruction::create(block_, m3_, 44000, 30000, 58000, 32000);
  odb::dbObstruction::create(block_, m3_, 44000, 24000, 46000, 32000);
  odb::dbObstruction::create(block_, m3_, 56000, 24000, 58000, 32000);
  odb::dbObstruction::create(block_, m3_, 44000, 24000, 48000, 26000);
  odb::dbObstruction::create(block_, m3_, 54000, 24000, 58000, 26000);
  odb::dbNet* n_it1_s = odb::dbNet::create(block_, "n_it1_s");
  odb::dbNet* n_it1_l = odb::dbNet::create(block_, "n_it1_l");
  connectNewInst(bump_m3_, "b_it1_s", {46000, 20000}, n_it1_s);
  connectNewInst(pad_m3_, "p_it1_s", {54000, 20000}, n_it1_s);
  connectNewInst(bump_m3_, "b_it1_l", {50000, 8000}, n_it1_l);
  connectNewInst(pad_m3_, "p_it1_l", {50000, 26000}, n_it1_l);
  RDLRouter zero_iter_router(getLogger(),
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
                             /*max_iterations=*/0);
  EXPECT_LOGGER_ERROR(zero_iter_router.route({n_it1_s, n_it1_l}), "PAD-0007");

  // 4) Non-RDL layer (M2) polygon OBS & pin geometry directly in M3 route's
  //    path must NOT block M3 routing, while access-via obstructions on M3 from
  //    another routed net's M2 bump and M2 pad MUST force detouring; plus
  //    distinct via enclosure per layer proves other_layer matching in
  //    generateRoutingTargets.
  odb::dbTechVia* distinct_via = odb::dbTechVia::create(tech_, "DIST_VIA23");
  odb::dbBox::create(distinct_via, m2_, -900, -900, 900, 900);
  odb::dbBox::create(distinct_via, stack_.cut(2), -200, -200, 200, 200);
  odb::dbBox::create(distinct_via, m3_, -500, -500, 500, 500);

  odb::dbMaster* m2_only_obs = odb::dbMaster::create(lib_, "M2_ONLY_OBS");
  m2_only_obs->setType(odb::dbMasterType::BLOCK);
  m2_only_obs->setWidth(4000);
  m2_only_obs->setHeight(4000);
  odb::dbMTerm* m2mt = odb::dbMTerm::create(
      m2_only_obs, "P", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
  odb::dbMPin* m2mp = odb::dbMPin::create(m2mt);
  odb::dbBox::create(m2mp, m2_, 500, 500, 1500, 1500);
  odb::dbPolygon::create(
      m2mp, m2_, {{2000, 500}, {3500, 500}, {3500, 1500}, {2000, 1500}});
  odb::dbPolygon::create(
      m2_only_obs, m2_, {{0, 0}, {4000, 0}, {4000, 4000}, {0, 4000}});
  m2_only_obs->setFrozen();
  placeInst(m2_only_obs, "m2_non_blocker", {20000, 58000});

  odb::dbNet* n_thru = odb::dbNet::create(block_, "n_thru_m2");
  odb::dbITerm* b_thru
      = connectNewInst(bump_m3_, "b_thru", {10000, 59000}, n_thru);
  odb::dbITerm* p_thru
      = connectNewInst(pad_m3_, "p_thru", {34000, 59000}, n_thru);

  // Net A has M2 polygon bump and M2 rect pad right along y=76000; Net B
  // routes horizontally across y=76000 on M3 and must detour around bump via
  // obstruction. Net C has M2 bump offset north at y=95000 (longer net, routes
  // AFTER Net D) and M2 pad at (50000, 75000) directly in Net D's path so
  // ONLY pad_accessvia_ pre-populated obstruction forces Net D to detour!
  odb::dbMaster* bm2_poly = odb::dbMaster::create(lib_, "BM2_POLY_DIST");
  bm2_poly->setType(odb::dbMasterType::COVER_BUMP);
  bm2_poly->setWidth(2000);
  bm2_poly->setHeight(2000);
  odb::dbMTerm* bm2_mt = odb::dbMTerm::create(
      bm2_poly, "PAD", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
  odb::dbPolygon::create(odb::dbMPin::create(bm2_mt),
                         m2_,
                         {{0, 0}, {2000, 0}, {2000, 2000}, {0, 2000}});
  bm2_poly->setFrozen();
  odb::dbMaster* pm2_rect
      = makePadMaster("PM2_RECT_DIST", m2_, {0, 0, 2000, 2000}, 2000, 2000);

  odb::dbNet* n_via_a = odb::dbNet::create(block_, "n_via_a");
  odb::dbITerm* b_va
      = connectNewInst(bm2_poly, "b_va", {20000, 75000}, n_via_a);
  odb::dbITerm* p_va
      = connectNewInst(pm2_rect, "p_va", {28000, 75000}, n_via_a);

  odb::dbNet* n_via_b = odb::dbNet::create(block_, "n_via_b");
  odb::dbITerm* b_vb
      = connectNewInst(bump_m3_, "b_vb", {10000, 75000}, n_via_b);
  odb::dbITerm* p_vb = connectNewInst(pad_m3_, "p_vb", {38000, 75000}, n_via_b);

  odb::dbNet* n_pv_a = odb::dbNet::create(block_, "n_pv_a");
  connectNewInst(bm2_poly, "b_pva", {50000, 95000}, n_pv_a);
  connectNewInst(pm2_rect, "p_pva", {50000, 75000}, n_pv_a);
  odb::dbNet* n_pv_b = odb::dbNet::create(block_, "n_pv_b");
  odb::dbITerm* b_pvb
      = connectNewInst(bump_m3_, "b_pvb", {42000, 75000}, n_pv_b);
  odb::dbITerm* p_pvb
      = connectNewInst(pad_m3_, "p_pvb", {58000, 75000}, n_pv_b);

  // Two masters with M3 OBS [0..4000, 0..4000] plus M2 pins (one rect pin, one
  // non-rect polygon pin) covering the OBS: M2 pins must NOT subtract away the
  // M3 OBS, so n_m3obs must detour around both blockers!
  odb::dbMaster* m3_obs_m2_pin = odb::dbMaster::create(lib_, "M3_OBS_M2_PIN");
  m3_obs_m2_pin->setType(odb::dbMasterType::BLOCK);
  m3_obs_m2_pin->setWidth(4000);
  m3_obs_m2_pin->setHeight(4000);
  odb::dbMTerm* mop_mt = odb::dbMTerm::create(
      m3_obs_m2_pin, "P", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
  odb::dbBox::create(odb::dbMPin::create(mop_mt), m2_, 0, 0, 4000, 4000);
  odb::dbBox::create(m3_obs_m2_pin, m3_, 0, 0, 4000, 4000);
  m3_obs_m2_pin->setFrozen();
  placeInst(m3_obs_m2_pin, "m3_obs_blocker", {20000, 86000});

  odb::dbMaster* m3_obs_m2_poly = odb::dbMaster::create(lib_, "M3_OBS_M2_POLY");
  m3_obs_m2_poly->setType(odb::dbMasterType::BLOCK);
  m3_obs_m2_poly->setWidth(4000);
  m3_obs_m2_poly->setHeight(4000);
  odb::dbMTerm* mopp_mt = odb::dbMTerm::create(
      m3_obs_m2_poly, "P", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
  odb::dbPolygon::create(
      odb::dbMPin::create(mopp_mt),
      m2_,
      {{0, 0}, {4000, 0}, {4000, 3500}, {3500, 4000}, {0, 4000}});
  odb::dbBox::create(m3_obs_m2_poly, m3_, 0, 0, 4000, 4000);
  m3_obs_m2_poly->setFrozen();
  placeInst(m3_obs_m2_poly, "m3_obs_poly_blocker", {28000, 86000});

  odb::dbNet* n_m3obs = odb::dbNet::create(block_, "n_m3obs");
  odb::dbITerm* b_m3o
      = connectNewInst(bump_m3_, "b_m3o", {10000, 87000}, n_m3obs);
  odb::dbITerm* p_m3o
      = connectNewInst(pad_m3_, "p_m3o", {38000, 87000}, n_m3obs);

  // max_iterations = 0 ensures pre-populated access-via obstructions (rather
  // than ripup-and-reroute) prevent n_pv_b from blocking p_pva.
  RDLRouter via_obs_router(getLogger(),
                           block_,
                           m3_,
                           distinct_via,
                           distinct_via,
                           empty_map,
                           1000,
                           1000,
                           false,
                           false,
                           2.0f,
                           /*max_iterations=*/0);
  via_obs_router.route({n_thru, n_via_a, n_via_b, n_pv_a, n_pv_b, n_m3obs});
  EXPECT_TRUE(via_obs_router.getFailedRoutes().empty());
  // n_thru went straight through M2-only OBS with 1 horizontal wire box.
  EXPECT_EQ(countWireBoxes(n_thru, odb::dbSBox::UNDEFINED, false), 1);
  verifyRoutedNet(n_thru,
                  m3_,
                  1000,
                  odb::dbWireType::ROUTED,
                  b_thru->getBBox(),
                  p_thru->getBBox());
  // Target shapes for M2 polygon bump and M2 rect pad match distinct_via's
  // M2 enclosure (1800 x 1800), not cut (400x400) or M3 (1000x1000).
  EXPECT_EQ(via_obs_router.getRoutingTargets().at(n_via_a).at(b_va)[0].shape,
            odb::Rect(20100, 75100, 21900, 76900));
  EXPECT_EQ(via_obs_router.getRoutingTargets().at(n_via_a).at(p_va)[0].shape,
            odb::Rect(28100, 75100, 29900, 76900));
  // n_via_b detoured around n_via_a's access vias; n_pv_b detoured around
  // p_pva's pad access via; n_m3obs detoured around both M3 OBS blockers.
  verifyRoutedNet(n_via_b,
                  m3_,
                  1000,
                  odb::dbWireType::ROUTED,
                  b_vb->getBBox(),
                  p_vb->getBBox(),
                  nullptr,
                  {},
                  /*forbidden_obs=*/
                  {{20100, 75100, 21900, 76900}, {28100, 75100, 29900, 76900}});
  verifyRoutedNet(n_pv_b,
                  m3_,
                  1000,
                  odb::dbWireType::ROUTED,
                  b_pvb->getBBox(),
                  p_pvb->getBBox(),
                  nullptr,
                  {},
                  /*forbidden_obs=*/{{50100, 75100, 51900, 76900}});
  EXPECT_GT(countWireBoxes(n_pv_b, odb::dbSBox::UNDEFINED, false), 1);
  verifyRoutedNet(n_m3obs,
                  m3_,
                  1000,
                  odb::dbWireType::ROUTED,
                  b_m3o->getBBox(),
                  p_m3o->getBBox(),
                  nullptr,
                  {},
                  /*forbidden_obs=*/
                  {{20000, 86000, 24000, 90000}, {28000, 86000, 32000, 90000}});
  EXPECT_GT(countWireBoxes(n_m3obs, odb::dbSBox::UNDEFINED, false), 1);
  verifyDesignRules(via_obs_router,
                    {n_thru, n_via_a, n_via_b, n_pv_a, n_pv_b, n_m3obs},
                    m3_,
                    1000,
                    1000);

  // 5) cleanupTerminalAccessPoints shared snap-point deduplication between 2
  //    close ports of the same ITerm (target_ptrs.size() == 2).
  odb::dbMaster* close_2p = odb::dbMaster::create(lib_, "CLOSE_2P_BUMP");
  close_2p->setType(odb::dbMasterType::COVER_BUMP);
  close_2p->setWidth(4000);
  close_2p->setHeight(2000);
  odb::dbMTerm* c2mt = odb::dbMTerm::create(
      close_2p, "PAD", odb::dbIoType::INOUT, odb::dbSigType::SIGNAL);
  // Port 0 center at x=500, Port 1 center at x=2500; when placed at x=70000,
  // centers are (70500, 41000) and (72500, 41000) — both snap to (72000, 41000)
  // initially, and cleanupTerminalAccessPoints keeps (72000, 41000) ONLY on
  // closer Port 1!
  odb::dbBox::create(odb::dbMPin::create(c2mt), m3_, 0, 0, 1000, 2000);
  odb::dbBox::create(odb::dbMPin::create(c2mt), m3_, 2000, 0, 3000, 2000);
  close_2p->setFrozen();

  odb::dbNet* n_dedup = odb::dbNet::create(block_, "n_dedup");
  odb::dbITerm* b_dd
      = connectNewInst(close_2p, "b_dd", {70000, 40000}, n_dedup);
  connectNewInst(pad_m3_, "p_dd", {86000, 40000}, n_dedup);
  RDLRouter dedup_router(getLogger(),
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
                         5);
  dedup_router.route({n_dedup});
  const auto& dd_targets
      = dedup_router.getRoutingTargets().at(n_dedup).at(b_dd);
  ASSERT_EQ(dd_targets.size(), 2);
  // Shared snap point must appear in AT MOST ONE of the two targets' access
  // sets.
  for (const odb::Point& pt : dd_targets[0].grid_access) {
    EXPECT_FALSE(dd_targets[1].grid_access.contains(pt))
        << "Duplicate snap point (" << pt.x() << ", " << pt.y() << ")";
  }

  // 6) Non-square pin correctEndPoint() orientation check (s.y() == t.y()) on
  //    both source (i == 0) and dest (i + 1 == size):
  //    Pin is 400 wide x 3000 tall; routing horizontally at width=2000 has
  //    route_width (2000) <= target_width (dy=3000), so wire height must stay
  //    2000 (not bloated to 3000 by merging with the pin!).
  odb::dbMaster* tall_pin_bump
      = makeBumpMaster("TALL_BUMP", m3_, {800, 0, 1200, 3000}, 2000, 3000);
  odb::dbMaster* tall_pin_pad
      = makePadMaster("TALL_PAD", m3_, {800, 0, 1200, 3000}, 2000, 3000);
  odb::dbNet* n_tall = odb::dbNet::create(block_, "n_tall_ep");
  connectNewInst(tall_pin_bump, "b_tall_ep", {70000, 60000}, n_tall);
  connectNewInst(tall_pin_pad, "p_tall_ep", {86000, 60000}, n_tall);
  RDLRouter ep_router(getLogger(),
                      block_,
                      m3_,
                      nullptr,
                      nullptr,
                      empty_map,
                      /*width=*/2000,
                      /*spacing=*/1000,
                      false,
                      false,
                      2.0f,
                      5);
  ep_router.route({n_tall});
  EXPECT_TRUE(ep_router.getFailedRoutes().empty());
  for (odb::dbSWire* sw : n_tall->getSWires()) {
    for (odb::dbSBox* box : sw->getWires()) {
      if (!box->isVia() && box->getBox().dx() > box->getBox().dy()) {
        EXPECT_EQ(box->getBox().dy(), 2000);
      }
    }
  }
}

}  // namespace
}  // namespace pad
