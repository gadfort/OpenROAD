// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The OpenROAD Authors

// Unit tests for RDLSegment: destination filtering/sorting, iterator lifecycle,
// priority comparison, route commit/reset and access-edge forwarding, overlap/
// stub preprocessing, 90-deg and 45-deg geometry/intersection checks, and
// route-pair reporting.

#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "PadTestFixture.h"
#include "RDLNet.h"
#include "RDLRouter.h"
#include "RDLSegment.h"
#include "boost/geometry/geometry.hpp"
#include "gtest/gtest.h"
#include "odb/db.h"
#include "odb/dbTypes.h"
#include "odb/geom.h"
#include "odb/geom_boost.h"  // IWYU pragma: keep (boost::geometry traits)
#include "tst/physical_builder.h"

namespace pad {
namespace {

class RDLSegmentTest : public PadTestFixture
{
 protected:
  void SetUp() override
  {
    PadTestFixture::SetUp();
    m3_ = metal(3);
    m2_ = metal(2);
    bump_master_ = makeBumpMaster("BUMP", m3_, {0, 0, 2000, 2000}, 2000, 2000);
    pad_master_
        = makePadMaster("PAD_CELL", m3_, {0, 0, 2000, 2000}, 2000, 2000);
    net_ = odb::dbNet::create(block_, "sig0");
  }

  odb::dbITerm* makeConnectedInst(odb::dbMaster* master,
                                  const char* name,
                                  const odb::Point& origin,
                                  const char* pin_name = "PAD")
  {
    odb::dbInst* inst = placeInst(master, name, origin);
    odb::dbITerm* iterm = inst->findITerm(pin_name);
    iterm->connect(net_);
    return iterm;
  }

  RouteTarget makeTarget(odb::dbITerm* iterm) const
  {
    const odb::Rect bbox = iterm->getBBox();
    return RouteTarget{
        .center = bbox.center(),
        .shape = bbox,
        .terminal = iterm,
        .layer = m3_,
        .grid_access = {},
    };
  }

  odb::dbTechLayer* m3_{nullptr};
  odb::dbTechLayer* m2_{nullptr};
  odb::dbMaster* bump_master_{nullptr};
  odb::dbMaster* pad_master_{nullptr};
  odb::dbNet* net_{nullptr};
};

TEST_F(RDLSegmentTest, FiltersSameInstanceAndSortsNonCoverThenDistanceThenId)
{
  odb::dbMaster* two_pin_bump
      = tst::makeMaster(lib_,
                        "BUMP_2PIN",
                        2000,
                        2000,
                        {
                            {
                                .name = "P0",
                                .io_type = odb::dbIoType::INOUT,
                                .layer = m3_,
                                .rect = {0, 0, 1000, 1000},
                            },
                            {
                                .name = "P1",
                                .io_type = odb::dbIoType::INOUT,
                                .layer = m3_,
                                .rect = {1000, 0, 2000, 1000},
                            },
                        },
                        odb::dbMasterType::COVER_BUMP);

  odb::dbInst* src_inst = placeInst(two_pin_bump, "src_bump", {10000, 10000});
  odb::dbITerm* src = src_inst->findITerm("P0");
  odb::dbITerm* same_inst_pin = src_inst->findITerm("P1");
  src->connect(net_);
  same_inst_pin->connect(net_);

  // Cover bumps: one close, one far.
  odb::dbITerm* near_bump
      = makeConnectedInst(bump_master_, "b_near", {12000, 10000});
  odb::dbITerm* far_bump
      = makeConnectedInst(bump_master_, "b_far", {30000, 10000});

  // Non-cover pads: two equidistant (to test ID tie-breaking) and one farther.
  // Source P0 center is (10500, 10500).
  odb::dbITerm* eq_pad_a
      = makeConnectedInst(pad_master_, "p_eq_a", {19500, 9500});
  odb::dbITerm* eq_pad_b
      = makeConnectedInst(pad_master_, "p_eq_b", {9500, 19500});
  odb::dbITerm* far_pad
      = makeConnectedInst(pad_master_, "p_far", {50000, 10000});

  RDLNet rdl_net(net_);
  RDLSegment seg(
      &rdl_net,
      src,
      {far_bump, far_pad, same_inst_pin, eq_pad_b, near_bump, eq_pad_a});

  EXPECT_EQ(seg.getRDLNet(), &rdl_net);
  EXPECT_EQ(seg.getNet(), net_);
  EXPECT_EQ(seg.getTerminal(), src);
  EXPECT_EQ(seg.getPriority(), 0);
  EXPECT_FALSE(seg.isRouted());
  EXPECT_FALSE(seg.isFailed());  // route_pending_ is true initially
  EXPECT_TRUE(seg.hasNextTerminal());
  EXPECT_EQ(seg.peakNextTerminal(), eq_pad_a);

  // Same-instance pin must be filtered out. Non-cover pads come before cover
  // bumps; within each group sorted by distance, then by iterm ID.
  ASSERT_EQ(seg.getTerminals().size(), 5);
  EXPECT_EQ(seg.getTerminals()[0], eq_pad_a);
  EXPECT_EQ(seg.getTerminals()[1], eq_pad_b);
  EXPECT_EQ(seg.getTerminals()[2], far_pad);
  EXPECT_EQ(seg.getTerminals()[3], near_bump);
  EXPECT_EQ(seg.getTerminals()[4], far_bump);

  // Negative case: destination list containing only same-instance pins ends up
  // empty with hasNextTerminal() == false.
  RDLSegment same_only(&rdl_net, src, {src, same_inst_pin});
  EXPECT_TRUE(same_only.getTerminals().empty());
  EXPECT_FALSE(same_only.hasNextTerminal());
  EXPECT_EQ(same_only.getNextDestinationTerminal(), nullptr);
}

TEST_F(RDLSegmentTest, HasNextPeakNextAndGetNextTerminalLifecycle)
{
  odb::dbITerm* src = makeConnectedInst(bump_master_, "b0", {0, 0});
  odb::dbITerm* p0 = makeConnectedInst(pad_master_, "p0", {2000, 0});
  odb::dbITerm* p1 = makeConnectedInst(pad_master_, "p1", {6000, 0});
  odb::dbITerm* b1 = makeConnectedInst(bump_master_, "b1", {10000, 0});

  RDLNet rdl_net(net_);

  // Empty segment starts exhausted.
  RDLSegment empty_seg(&rdl_net, src, {});
  EXPECT_FALSE(empty_seg.hasNextTerminal());
  EXPECT_EQ(empty_seg.getNextDestinationTerminal(), nullptr);
  EXPECT_FALSE(empty_seg.isFailed());
  empty_seg.markRouting();
  EXPECT_TRUE(empty_seg.isFailed());

  // Populated segment: peakNextTerminal does not advance; getNextTerminal does.
  RDLSegment seg(&rdl_net, src, {b1, p1, p0});
  ASSERT_TRUE(seg.hasNextTerminal());
  EXPECT_EQ(seg.peakNextTerminal(), p0);
  EXPECT_EQ(seg.peakNextTerminal(), p0);  // non-advancing
  EXPECT_EQ(seg.getNextTerminal(), p0);

  ASSERT_TRUE(seg.hasNextTerminal());
  EXPECT_EQ(seg.peakNextTerminal(), p1);
  EXPECT_EQ(seg.getNextTerminal(), p1);

  ASSERT_TRUE(seg.hasNextTerminal());
  EXPECT_EQ(seg.peakNextTerminal(), b1);
  EXPECT_EQ(seg.getNextTerminal(), b1);

  EXPECT_FALSE(seg.hasNextTerminal());
  EXPECT_EQ(seg.getNextDestinationTerminal(), nullptr);

  // resetRoute rewinds iterator back to the beginning.
  seg.resetRoute();
  EXPECT_TRUE(seg.hasNextTerminal());
  EXPECT_EQ(seg.peakNextTerminal(), p0);

  // moveNextTerminalToEnd exhausts iterator from any position.
  seg.moveNextTerminalToEnd();
  EXPECT_FALSE(seg.hasNextTerminal());
}

TEST_F(RDLSegmentTest, DestinationIterationSkipsAlreadyRoutedTargets)
{
  odb::dbITerm* src = makeConnectedInst(bump_master_, "b0", {0, 0});
  odb::dbITerm* pad0 = makeConnectedInst(pad_master_, "p0", {5000, 0});
  odb::dbITerm* pad1 = makeConnectedInst(pad_master_, "p1", {10000, 0});
  odb::dbITerm* bump1 = makeConnectedInst(bump_master_, "b1", {2000, 0});
  odb::dbITerm* bump2 = makeConnectedInst(bump_master_, "b2", {20000, 0});

  RDLNet rdl_net(net_);
  // Order in seg: pad0, pad1 (non-cover first), then bump1, bump2 (cover).
  RDLSegment seg(&rdl_net, src, {pad0, pad1, bump1, bump2});

  // Mark pad0 as already routed via another segment so it is skipped.
  RDLSegment other_seg(&rdl_net, bump1, {pad0});
  const std::unordered_map<GridGraphVertex, odb::Point> vmap
      = {{0, {3000, 1000}}, {1, {6000, 1000}}};
  const RouteTarget src_target = makeTarget(bump1);
  const RouteTarget dst_target = makeTarget(pad0);
  other_seg.setRoute(vmap, {0, 1}, {}, &src_target, &dst_target, {}, {});

  // Connect src -> bump1 on a third segment so src is already routed to bump1.
  RDLSegment link_seg(&rdl_net, src, {bump1});
  const RouteTarget link_src = makeTarget(src);
  const RouteTarget link_dst = makeTarget(bump1);
  link_seg.setRoute(vmap, {0, 1}, {}, &link_src, &link_dst, {}, {});

  // Before first call: hasNextTerminal is true and peakNextTerminal points to
  // pad0, which getNextDestinationTerminal skips (isNonCoverRouted).
  ASSERT_TRUE(seg.hasNextTerminal());
  EXPECT_EQ(seg.peakNextTerminal(), pad0);
  EXPECT_EQ(seg.getNextDestinationTerminal(), pad1);

  // After returning pad1, next points to bump1 (not yet exhausted).
  ASSERT_TRUE(seg.hasNextTerminal());
  EXPECT_EQ(seg.peakNextTerminal(), bump1);
  // bump1 is skipped (already routed to src), returning unrouted bump2.
  EXPECT_EQ(seg.getNextDestinationTerminal(), bump2);

  // Now exhausted: hasNextTerminal is false and subsequent call returns null.
  EXPECT_FALSE(seg.hasNextTerminal());
  EXPECT_EQ(seg.getNextDestinationTerminal(), nullptr);

  // isFailed stays false until markRouting() clears route_pending_.
  EXPECT_FALSE(seg.isFailed());
  seg.markRouting();
  EXPECT_TRUE(seg.isFailed());
}

TEST_F(RDLSegmentTest, GetNextDestinationReturnsNullWhenAllRemainingSkipped)
{
  odb::dbITerm* src = makeConnectedInst(bump_master_, "b0", {0, 0});
  odb::dbITerm* pad0 = makeConnectedInst(pad_master_, "p0", {5000, 0});
  odb::dbITerm* helper_bump = makeConnectedInst(bump_master_, "b1", {10000, 0});

  RDLNet rdl_net(net_);
  RDLSegment seg(&rdl_net, src, {pad0});

  // Route helper_bump -> pad0 so pad0 is marked non-cover routed.
  RDLSegment other(&rdl_net, helper_bump, {pad0});
  const std::unordered_map<GridGraphVertex, odb::Point> vmap
      = {{0, {11000, 1000}}, {1, {6000, 1000}}};
  const RouteTarget src_target = makeTarget(helper_bump);
  const RouteTarget dst_target = makeTarget(pad0);
  other.setRoute(vmap, {0, 1}, {}, &src_target, &dst_target, {}, {});

  ASSERT_TRUE(seg.hasNextTerminal());
  EXPECT_EQ(seg.peakNextTerminal(), pad0);
  EXPECT_EQ(seg.getNextDestinationTerminal(), nullptr);
  EXPECT_FALSE(seg.hasNextTerminal());
}

TEST_F(RDLSegmentTest, CompareOrdersByPriorityThenDistanceThenId)
{
  odb::dbITerm* b0 = makeConnectedInst(bump_master_, "b0", {0, 0});
  odb::dbITerm* b1 = makeConnectedInst(bump_master_, "b1", {10000, 0});
  odb::dbITerm* p_near = makeConnectedInst(pad_master_, "p_near", {2000, 0});
  odb::dbITerm* p_far = makeConnectedInst(pad_master_, "p_far", {20000, 0});

  RDLNet rdl_net(net_);
  RDLSegment seg_short(&rdl_net, b0, {p_near});  // dist = 2000
  RDLSegment seg_long(&rdl_net, b1, {p_far});    // dist = 10000

  // Equal priority: shorter distance has higher priority, so compare(long,
  // short) is true (std::priority_queue places the "true" lhs behind rhs).
  EXPECT_TRUE(seg_long.compare(&seg_short));
  EXPECT_FALSE(seg_short.compare(&seg_long));

  // Equal priority, one segment exhausted: falls back to priority comparison
  // (0 > 0 is false in both directions).
  RDLSegment seg_empty(&rdl_net, b0, {});
  EXPECT_FALSE(seg_empty.hasNextTerminal());
  EXPECT_FALSE(seg_empty.compare(&seg_short));
  EXPECT_FALSE(seg_short.compare(&seg_empty));

  // Increasing priority on seg_long gives it higher priority than seg_short.
  seg_long.increasePriority();
  EXPECT_EQ(seg_long.getPriority(), 1);
  EXPECT_TRUE(seg_short.compare(&seg_long));
  EXPECT_FALSE(seg_long.compare(&seg_short));

  // With different priorities and an exhausted segment, priority still wins.
  seg_short.moveNextTerminalToEnd();
  EXPECT_FALSE(seg_short.hasNextTerminal());
  EXPECT_TRUE(seg_short.compare(&seg_long));
  EXPECT_FALSE(seg_long.compare(&seg_short));

  // Equal priority and equal distance: tie-broken by terminal ID.
  odb::dbITerm* p_sym0 = makeConnectedInst(pad_master_, "p_sym0", {5000, 0});
  odb::dbITerm* p_sym1 = makeConnectedInst(pad_master_, "p_sym1", {15000, 0});
  RDLSegment seg_tie0(&rdl_net, b0, {p_sym0});  // dist = 5000
  RDLSegment seg_tie1(&rdl_net, b1, {p_sym1});  // dist = 5000
  EXPECT_EQ(seg_tie0.compare(&seg_tie1), b0->getId() < b1->getId());
  EXPECT_EQ(seg_tie1.compare(&seg_tie0), b1->getId() < b0->getId());
}

TEST_F(RDLSegmentTest, SetRouteAndResetRouteUpdateBBoxAndForwardAccessEdges)
{
  odb::dbITerm* src = makeConnectedInst(bump_master_, "b0", {0, 0});
  odb::dbITerm* dst0 = makeConnectedInst(pad_master_, "p0", {10000, 0});
  odb::dbITerm* dst1 = makeConnectedInst(pad_master_, "p1", {20000, 0});

  RDLNet rdl_net(net_);
  RDLSegment seg(&rdl_net, src, {dst0, dst1});

  // Unrouted segment cannot be ripped up regardless of priority.
  EXPECT_FALSE(seg.allowRipup(0));
  EXPECT_FALSE(seg.allowRipup(10));
  EXPECT_TRUE(seg.getRoutedTerminals().empty());
  EXPECT_EQ(seg.getUnroutedTerminals().size(), 2);

  // Route detours well outside the union of src [0,0]-[2000,2000] and dst0
  // [10000,0]-[12000,2000] using both 90-degree and 45-degree steps, ensuring
  // setRouted() merges route_pts_ into bbox_ beyond the terminal bboxes.
  const std::unordered_map<GridGraphVertex, odb::Point> vmap = {
      {0, {1000, 1000}},
      {1, {1000, 8000}},    // 90-deg vertical detour above terminals
      {2, {7000, 2000}},    // 45-deg diagonal descent
      {3, {11000, -2000}},  // 45-deg diagonal below terminals
      {4, {11000, 1000}},   // 90-deg vertical into dst0
  };
  const RouteTarget src_target = makeTarget(src);
  const RouteTarget dst_target = makeTarget(dst0);

  const std::vector<RDLRouter::GridEdge> committed_edges = {
      {.source = {1000, 1000}, .target = {1000, 8000}, .weight = 7000},
  };
  RDLRouter::TerminalAccess access_src;
  // Match via source only, match via target only, and match neither.
  access_src.removed_edges.push_back(
      {.source = {1000, 1000}, .target = {1000, 3000}, .weight = 2000});
  access_src.removed_edges.push_back(
      {.source = {3000, 8000}, .target = {1000, 8000}, .weight = 2000});
  access_src.removed_edges.push_back(
      {.source = {99000, 99000}, .target = {99000, 98000}, .weight = 1000});

  RDLRouter::TerminalAccess access_dst;
  // Match via source only, match via target only, and match neither.
  access_dst.removed_edges.push_back(
      {.source = {11000, 1000}, .target = {13000, 1000}, .weight = 2000});
  access_dst.removed_edges.push_back(
      {.source = {11000, 3000}, .target = {11000, 1000}, .weight = 2000});
  access_dst.removed_edges.push_back(
      {.source = {88000, 88000}, .target = {88000, 87000}, .weight = 1000});

  seg.setRoute(vmap,
               {0, 1, 2, 3, 4},
               committed_edges,
               &src_target,
               &dst_target,
               access_src,
               access_dst);

  EXPECT_TRUE(seg.isRouted());
  seg.markRouting();
  seg.moveNextTerminalToEnd();
  // Even when routing is no longer pending and next_ is at end, routed
  // segments must report isFailed() == false.
  EXPECT_FALSE(seg.isFailed());

  EXPECT_EQ(seg.getRouteVerticies().size(), 5);
  EXPECT_EQ(seg.getRoutePoints().size(), 5);
  // 1 committed + 2 matching from access_src + 2 matching from access_dst.
  EXPECT_EQ(seg.getRouteEdges().size(), 5);
  EXPECT_EQ(seg.getRouteTargetSource(), &src_target);
  EXPECT_EQ(seg.getRouteTargetDestination(), &dst_target);
  EXPECT_EQ(seg.getTerminalAccessSource().removed_edges.size(), 3);
  EXPECT_EQ(seg.getTerminalAccessDestination().removed_edges.size(), 3);

  const auto routed_terms = seg.getRoutedTerminals();
  EXPECT_EQ(routed_terms.size(), 2);
  EXPECT_TRUE(routed_terms.contains(src));
  EXPECT_TRUE(routed_terms.contains(dst0));
  EXPECT_TRUE(rdl_net.isRouted(src, dst0));

  const auto unrouted = seg.getUnroutedTerminals();
  ASSERT_EQ(unrouted.size(), 1);
  EXPECT_EQ(unrouted[0], dst1);

  // setRouted() must expand bbox_ vertically to [-2000, 8000] from route_pts_
  // while keeping horizontal extent [0, 12000] from the terminal bboxes.
  EXPECT_EQ(seg.getBBox(0), odb::Rect(0, -2000, 12000, 8000));
  EXPECT_EQ(seg.getBBox(500), odb::Rect(-500, -2500, 12500, 8500));

  // Ripup allowed iff routed and other_priority >= priority_.
  seg.increasePriority();
  EXPECT_FALSE(seg.allowRipup(0));
  EXPECT_TRUE(seg.allowRipup(1));
  EXPECT_TRUE(seg.allowRipup(2));

  // Reset clears route state, updates parent RDLNet, and rewinds next_.
  seg.resetRoute();
  EXPECT_FALSE(seg.isRouted());
  EXPECT_FALSE(seg.allowRipup(10));
  EXPECT_TRUE(seg.getRouteVerticies().empty());
  EXPECT_TRUE(seg.getRoutePoints().empty());
  EXPECT_TRUE(seg.getRouteEdges().empty());
  EXPECT_EQ(seg.getRouteTargetSource(), nullptr);
  EXPECT_EQ(seg.getRouteTargetDestination(), nullptr);
  EXPECT_FALSE(rdl_net.isRouted(src, dst0));
  EXPECT_TRUE(seg.hasNextTerminal());
  EXPECT_EQ(seg.peakNextTerminal(), dst0);
}

TEST_F(RDLSegmentTest, PreprocessSkipsWhenSourceOrAnyDestMissingLayer)
{
  odb::dbMaster* m2_bump = makeBumpMaster("BUMP_M2", m2_, {0, 0, 2000, 2000});
  odb::dbMaster* m2_pad = makePadMaster("PAD_M2", m2_, {0, 0, 2000, 2000});

  odb::dbITerm* src_m2 = makeConnectedInst(m2_bump, "b_m2", {0, 0});
  odb::dbITerm* dst_m3 = makeConnectedInst(pad_master_, "p_m3", {0, 0});
  odb::dbITerm* src_m3 = makeConnectedInst(bump_master_, "b_m3", {0, 0});
  odb::dbITerm* dst_m2 = makeConnectedInst(m2_pad, "p_m2", {0, 0});

  RDLNet rdl_net(net_);
  RDLSegment seg_missing_src(&rdl_net, src_m2, {dst_m3});
  seg_missing_src.preprocess(m3_, getLogger());
  EXPECT_FALSE(seg_missing_src.isRouted());
  EXPECT_TRUE(seg_missing_src.getStubs().empty());

  RDLSegment seg_missing_dst(&rdl_net, src_m3, {dst_m2});
  seg_missing_dst.preprocess(m3_, getLogger());
  EXPECT_FALSE(seg_missing_dst.isRouted());
  EXPECT_TRUE(seg_missing_dst.getStubs().empty());

  // Even if one dest overlaps on M3, another dest lacking M3 causes early exit.
  RDLSegment seg_partial_missing(&rdl_net, src_m3, {dst_m3, dst_m2});
  seg_partial_missing.preprocess(m3_, getLogger());
  EXPECT_FALSE(seg_partial_missing.isRouted());
}

TEST_F(RDLSegmentTest, PreprocessOverlappingShapesLocksHorizontalAndVertical)
{
  // Horizontal overlap: source [0,0]-[2000,2000], far dest
  // [20000,0]-[22000,2000], overlapping dest [1000,0]-[3000,2000].
  odb::dbITerm* src = makeConnectedInst(bump_master_, "b_ov_h", {0, 0});
  odb::dbITerm* dst_far = makeConnectedInst(pad_master_, "p_far_h", {20000, 0});
  odb::dbITerm* dst_ov = makeConnectedInst(pad_master_, "p_ov_h", {1000, 0});

  RDLNet rdl_net(net_);
  RDLSegment seg_h(&rdl_net, src, {dst_far, dst_ov});
  seg_h.preprocess(m3_, getLogger());

  EXPECT_TRUE(seg_h.isRouted());
  EXPECT_TRUE(seg_h.getStubs().empty());
  const auto routed_h = seg_h.getRoutedTerminals();
  EXPECT_EQ(routed_h.size(), 2);
  EXPECT_TRUE(routed_h.contains(src));
  EXPECT_TRUE(routed_h.contains(dst_ov));
  // setRouted() sets bbox_ to union of the two overlapping terminals.
  EXPECT_EQ(seg_h.getBBox(0), odb::Rect(0, 0, 3000, 2000));

  // Locked segment must ignore resetRoute().
  seg_h.resetRoute();
  EXPECT_TRUE(seg_h.isRouted());

  // Vertical overlap: source [10000,10000]-[12000,12000], dest
  // [10000,11500]-[12000,13500].
  odb::dbITerm* src_v
      = makeConnectedInst(bump_master_, "b_ov_v", {10000, 10000});
  odb::dbITerm* dst_v
      = makeConnectedInst(pad_master_, "p_ov_v", {10000, 11500});
  RDLSegment seg_v(&rdl_net, src_v, {dst_v});
  seg_v.preprocess(m3_, getLogger());
  EXPECT_TRUE(seg_v.isRouted());
  EXPECT_TRUE(seg_v.getStubs().empty());
  EXPECT_EQ(seg_v.getBBox(0), odb::Rect(10000, 10000, 12000, 13500));
}

TEST_F(RDLSegmentTest, PreprocessCloseShapesCreatesStubWithinSpacingOnly)
{
  // M3 spacing is 1000.
  // Horizontal close: source [0,0]-[2000,2000], dest [2500,0]-[4500,2000]
  // (gap = 500 <= 1000).
  odb::dbITerm* src_h = makeConnectedInst(bump_master_, "b_close_h", {0, 0});
  odb::dbITerm* dst_h = makeConnectedInst(pad_master_, "p_close_h", {2500, 0});

  RDLNet rdl_net(net_);
  RDLSegment seg_h(&rdl_net, src_h, {dst_h});
  seg_h.preprocess(m3_, getLogger());

  EXPECT_TRUE(seg_h.isRouted());
  ASSERT_FALSE(seg_h.getStubs().empty());
  EXPECT_EQ(seg_h.getBBox(0), odb::Rect(0, 0, 4500, 2000));
  EXPECT_EQ(seg_h.getBBox(200), odb::Rect(-200, -200, 4700, 2200));

  odb::Rect stub_union;
  stub_union.mergeInit();
  for (const odb::Rect& stub : seg_h.getStubs()) {
    // Stubs subtract source_iterms, so they must not overlap source interior.
    EXPECT_FALSE(stub.overlaps(odb::Rect(0, 0, 2000, 2000)));
    stub_union.merge(stub);
  }
  EXPECT_LE(stub_union.xMin(), 2000);
  EXPECT_GE(stub_union.xMax(), 2500);

  // Locked segment stays routed after resetRoute().
  seg_h.resetRoute();
  EXPECT_TRUE(seg_h.isRouted());

  // Vertical close at exact spacing boundary: gap == 1000 (<= spacing).
  odb::dbITerm* src_v
      = makeConnectedInst(bump_master_, "b_close_v", {20000, 0});
  odb::dbITerm* dst_v
      = makeConnectedInst(pad_master_, "p_close_v", {20000, 3000});
  RDLSegment seg_v(&rdl_net, src_v, {dst_v});
  seg_v.preprocess(m3_, getLogger());
  EXPECT_TRUE(seg_v.isRouted());
  EXPECT_FALSE(seg_v.getStubs().empty());
  EXPECT_EQ(seg_v.getBBox(0), odb::Rect(20000, 0, 22000, 5000));

  // Negative boundary case: gap == 1001 (> spacing of 1000) stays unrouted.
  odb::dbITerm* src_far = makeConnectedInst(bump_master_, "b_far0", {40000, 0});
  odb::dbITerm* dst_far = makeConnectedInst(pad_master_, "p_far0", {43001, 0});
  RDLSegment seg_far(&rdl_net, src_far, {dst_far});
  seg_far.preprocess(m3_, getLogger());
  EXPECT_FALSE(seg_far.isRouted());
  EXPECT_TRUE(seg_far.getStubs().empty());
}

TEST_F(RDLSegmentTest, GeometryHelpersPointAndEdgeObstructions90And45)
{
  // getPointObstruction: positive, zero dist, negative coords.
  EXPECT_EQ(RDLSegment::getPointObstruction({1000, 2000}, 250),
            odb::Rect(750, 1750, 1250, 2250));
  EXPECT_EQ(RDLSegment::getPointObstruction({-100, 50}, 0),
            odb::Rect(-100, 50, -100, 50));

  // is45DegreeEdge: all 4 orthogonal directions & degenerate vs all 4 diagonal
  // quadrants.
  EXPECT_FALSE(RDLSegment::is45DegreeEdge({1000, 1000}, {2000, 1000}));  // E
  EXPECT_FALSE(RDLSegment::is45DegreeEdge({1000, 1000}, {0, 1000}));     // W
  EXPECT_FALSE(RDLSegment::is45DegreeEdge({1000, 1000}, {1000, 2000}));  // N
  EXPECT_FALSE(RDLSegment::is45DegreeEdge({1000, 1000}, {1000, 0}));     // S
  EXPECT_FALSE(RDLSegment::is45DegreeEdge({500, 500}, {500, 500}));      // zero
  EXPECT_TRUE(RDLSegment::is45DegreeEdge({1000, 1000}, {2000, 2000}));   // NE
  EXPECT_TRUE(RDLSegment::is45DegreeEdge({1000, 1000}, {0, 2000}));      // NW
  EXPECT_TRUE(RDLSegment::is45DegreeEdge({1000, 1000}, {2000, 0}));      // SE
  EXPECT_TRUE(RDLSegment::is45DegreeEdge({1000, 1000}, {0, 0}));         // SW

  // Positive slope (Oct::RIGHT), both point orderings.
  for (const auto& [p0, p1] : std::vector<std::pair<odb::Point, odb::Point>>{
           {{0, 0}, {2000, 2000}},
           {{2000, 2000}, {0, 0}},
       }) {
    const odb::Polygon right_obs = RDLSegment::getEdgeObstruction(p0, p1, 500);
    EXPECT_EQ(right_obs.getPoints().size(), 9);
    EXPECT_EQ(right_obs.getPoints().front(), right_obs.getPoints().back());
    EXPECT_EQ(right_obs.getEnclosingRect(), odb::Rect(-500, -500, 2500, 2500));

    // Affirmative: endpoints, midpoint, and exact diagonal-band boundaries on
    // both upper-left (y - x = 2 * dist) and lower-right (x - y = 2 * dist).
    EXPECT_TRUE(boost::geometry::covered_by(odb::Point(0, 0), right_obs));
    EXPECT_TRUE(boost::geometry::covered_by(odb::Point(1000, 1000), right_obs));
    EXPECT_TRUE(boost::geometry::covered_by(odb::Point(2000, 2000), right_obs));
    EXPECT_TRUE(boost::geometry::covered_by(odb::Point(1000, 2000), right_obs));
    EXPECT_TRUE(boost::geometry::covered_by(odb::Point(1500, 500), right_obs));
    EXPECT_TRUE(boost::geometry::covered_by(odb::Point(2000, 1000), right_obs));
    // Negative: 1 DBU outside both diagonal bands and chamfered corners.
    EXPECT_FALSE(
        boost::geometry::covered_by(odb::Point(1000, 2001), right_obs));
    EXPECT_FALSE(boost::geometry::covered_by(odb::Point(1501, 500), right_obs));
    EXPECT_FALSE(
        boost::geometry::covered_by(odb::Point(2001, 1000), right_obs));
    EXPECT_FALSE(
        boost::geometry::covered_by(odb::Point(-400, 2400), right_obs));
    EXPECT_FALSE(
        boost::geometry::covered_by(odb::Point(2400, -400), right_obs));
  }

  // Negative slope (Oct::LEFT), both point orderings.
  for (const auto& [p0, p1] : std::vector<std::pair<odb::Point, odb::Point>>{
           {{0, 2000}, {2000, 0}},
           {{2000, 0}, {0, 2000}},
       }) {
    const odb::Polygon left_obs = RDLSegment::getEdgeObstruction(p0, p1, 500);
    EXPECT_EQ(left_obs.getPoints().size(), 9);
    EXPECT_EQ(left_obs.getPoints().front(), left_obs.getPoints().back());
    EXPECT_EQ(left_obs.getEnclosingRect(), odb::Rect(-500, -500, 2500, 2500));

    // Affirmative: endpoints, midpoint, and exact diagonal-band boundary
    // (|(x + y) - 2000| <= 2 * dist).
    EXPECT_TRUE(boost::geometry::covered_by(odb::Point(0, 2000), left_obs));
    EXPECT_TRUE(boost::geometry::covered_by(odb::Point(1000, 1000), left_obs));
    EXPECT_TRUE(boost::geometry::covered_by(odb::Point(2000, 0), left_obs));
    EXPECT_TRUE(boost::geometry::covered_by(odb::Point(1000, 2000), left_obs));
    // Negative: 1 DBU outside diagonal band and chamfered corners inside bbox.
    EXPECT_FALSE(boost::geometry::covered_by(odb::Point(1000, 2001), left_obs));
    EXPECT_FALSE(boost::geometry::covered_by(odb::Point(-400, -400), left_obs));
    EXPECT_FALSE(boost::geometry::covered_by(odb::Point(2400, 2400), left_obs));
  }
}

TEST_F(RDLSegmentTest, IsIntersectingLine90And45Degree)
{
  odb::dbITerm* b0 = makeConnectedInst(bump_master_, "b0", {0, 0});
  odb::dbITerm* p0 = makeConnectedInst(pad_master_, "p0", {10000, 10000});

  RDLNet rdl_net(net_);
  RDLSegment seg(&rdl_net, b0, {p0});

  // Unrouted segment never intersects any line.
  EXPECT_FALSE(seg.isIntersecting(odb::Line({5000, 0}, {5000, 10000}), 500));

  // Mixed 90-degree and 45-degree route:
  // (1000, 1000) -> (5000, 1000) [H] -> (9000, 5000) [45] -> (9000, 11000) [V].
  const std::unordered_map<GridGraphVertex, odb::Point> vmap = {
      {0, {1000, 1000}},
      {1, {5000, 1000}},
      {2, {9000, 5000}},
      {3, {9000, 11000}},
  };
  const RouteTarget src_target = makeTarget(b0);
  const RouteTarget dst_target = makeTarget(p0);
  seg.setRoute(vmap, {0, 1, 2, 3}, {}, &src_target, &dst_target, {}, {});

  // 90-degree vertical & horizontal lines: hit vs miss and exact extent edge.
  EXPECT_TRUE(seg.isIntersecting(odb::Line({5000, 0}, {5000, 2000}), 500));
  EXPECT_TRUE(seg.isIntersecting(odb::Line({5500, 0}, {5500, 2000}), 500));
  EXPECT_FALSE(seg.isIntersecting(odb::Line({5501, 0}, {5501, 2000}), 500));
  EXPECT_TRUE(
      seg.isIntersecting(odb::Line({8000, 11000}, {10000, 11000}), 500));
  EXPECT_FALSE(
      seg.isIntersecting(odb::Line({8000, 12000}, {10000, 12000}), 500));

  // 45-degree diagonal lines: crossing a route vertex vs clear of all vertices.
  EXPECT_TRUE(seg.isIntersecting(odb::Line({8000, 6000}, {10000, 4000}), 500));
  EXPECT_FALSE(seg.isIntersecting(odb::Line({0, 8000}, {4000, 12000}), 500));
}

TEST_F(RDLSegmentTest, IsIntersectingPoint90And45DegreeRightAndLeft)
{
  odb::dbITerm* src = makeConnectedInst(bump_master_, "b_pt", {0, 0});
  odb::dbITerm* dst = makeConnectedInst(pad_master_, "p_pt", {10000, 10000});
  RDLNet rdl_net(net_);

  // 1) Pure 90-degree L-shaped route: (1000, 1000) -> (5000, 1000) -> (5000,
  // 9000).
  RDLSegment seg90(&rdl_net, src, {dst});
  EXPECT_FALSE(seg90.isIntersecting({5000, 1000}, 1000, 1000));  // unrouted

  const std::unordered_map<GridGraphVertex, odb::Point> vmap90 = {
      {0, {1000, 1000}},
      {1, {5000, 1000}},
      {2, {5000, 9000}},
  };
  const RouteTarget src_target = makeTarget(src);
  const RouteTarget dst_target = makeTarget(dst);
  seg90.setRoute(vmap90, {0, 1, 2}, {}, &src_target, &dst_target, {}, {});

  // With width=1000, spacing=1000 -> sq_extect = 1000, so two point squares
  // intersect when |dx| <= 2000 and |dy| <= 2000.
  EXPECT_FALSE(
      seg90.isIntersecting({50000, 50000}, 1000, 1000));        // outside bbox
  EXPECT_TRUE(seg90.isIntersecting({5000, 1000}, 1000, 1000));  // at vertex
  EXPECT_TRUE(seg90.isIntersecting({7000, 1000}, 1000, 1000));  // boundary hit
  EXPECT_FALSE(
      seg90.isIntersecting({7001, 4000}, 1000, 1000));  // inside bbox, clear
  EXPECT_FALSE(
      seg90.isIntersecting({1000, 8000}, 1000, 1000));  // inside bbox, clear

  // 2) 45-degree Oct::RIGHT route: (1000, 1000) -> (11000, 11000).
  RDLSegment seg45_r(&rdl_net, src, {dst});
  const std::unordered_map<GridGraphVertex, odb::Point> vmap45_r = {
      {0, {1000, 1000}},
      {1, {11000, 11000}},
  };
  seg45_r.setRoute(vmap45_r, {0, 1}, {}, &src_target, &dst_target, {}, {});

  // Midpoint is far from endpoints so vertex square check misses; 45-deg
  // octagon check (oct_extent = width/2 + spacing + 1 = 1501, diagonal band
  // |y - x| <= 2 * oct_extent = 3002) handles it.
  EXPECT_TRUE(seg45_r.isIntersecting({6000, 6000}, 1000, 1000));    // diagonal
  EXPECT_TRUE(seg45_r.isIntersecting({6000, 9002}, 1000, 1000));    // boundary
  EXPECT_FALSE(seg45_r.isIntersecting({6000, 9003}, 1000, 1000));   // outside
  EXPECT_FALSE(seg45_r.isIntersecting({1500, 10500}, 1000, 1000));  // corner

  // 3) 45-degree Oct::LEFT route: (1000, 11000) -> (11000, 1000).
  RDLSegment seg45_l(&rdl_net, src, {dst});
  const std::unordered_map<GridGraphVertex, odb::Point> vmap45_l = {
      {0, {1000, 11000}},
      {1, {11000, 1000}},
  };
  seg45_l.setRoute(vmap45_l, {0, 1}, {}, &src_target, &dst_target, {}, {});

  // Diagonal centerline is x + y = 12000, band is |x + y - 12000| <= 3002.
  EXPECT_TRUE(seg45_l.isIntersecting({6000, 6000}, 1000, 1000));   // diagonal
  EXPECT_TRUE(seg45_l.isIntersecting({6000, 2998}, 1000, 1000));   // boundary
  EXPECT_FALSE(seg45_l.isIntersecting({6000, 2997}, 1000, 1000));  // outside
  EXPECT_FALSE(seg45_l.isIntersecting({1500, 1500}, 1000, 1000));  // corner

  // 4) Mixed 90-degree + 45-degree route: verifies both checks cooperate.
  RDLSegment seg_mix(&rdl_net, src, {dst});
  const std::unordered_map<GridGraphVertex, odb::Point> vmap_mix = {
      {0, {1000, 1000}},
      {1, {3000, 1000}},   // 90-deg horizontal
      {2, {9000, 7000}},   // 45-deg Oct::RIGHT
      {3, {9000, 11000}},  // 90-deg vertical
  };
  seg_mix.setRoute(
      vmap_mix, {0, 1, 2, 3}, {}, &src_target, &dst_target, {}, {});

  EXPECT_TRUE(
      seg_mix.isIntersecting({3000, 1000}, 1000, 1000));  // 90-deg vertex
  EXPECT_TRUE(
      seg_mix.isIntersecting({6000, 4000}, 1000, 1000));  // 45-deg midpoint
  EXPECT_FALSE(
      seg_mix.isIntersecting({2000, 9000}, 1000, 1000));  // clear inside bbox
}

TEST_F(RDLSegmentTest, IsIntersectingSegmentPriorityCyclingAndMarginScaling)
{
  odb::dbITerm* b0 = makeConnectedInst(bump_master_, "b0", {0, 0});
  odb::dbITerm* p0 = makeConnectedInst(pad_master_, "p0", {10000, 0});
  odb::dbITerm* b1 = makeConnectedInst(bump_master_, "b1", {4000, 10000});
  odb::dbITerm* p1_cross
      = makeConnectedInst(pad_master_, "p1_cross", {4000, 0});
  odb::dbITerm* p1_clear
      = makeConnectedInst(pad_master_, "p1_clear", {4000, 20000});

  RDLNet rdl_net(net_);
  RDLSegment routed_seg(&rdl_net, b0, {p0});
  const std::unordered_map<GridGraphVertex, odb::Point> vmap = {
      {0, {1000, 1000}},
      {1, {5000, 1000}},
      {2, {9000, 5000}},  // 45-degree leg as well
  };
  const RouteTarget src_target = makeTarget(b0);
  const RouteTarget dst_target = makeTarget(p0);
  routed_seg.setRoute(vmap, {0, 1, 2}, {}, &src_target, &dst_target, {}, {});

  // Priority cycling modulo terminals_.size() (2 destinations):
  // p1_cross and p1_clear are equidistant from b1(5000, 11000), tie-broken by
  // ID so index 0 is p1_cross, index 1 is p1_clear.
  RDLSegment seg_cycle(&rdl_net, b1, {p1_cross, p1_clear});
  EXPECT_TRUE(
      seg_cycle.isIntersecting(&routed_seg, 500));  // priority 0 -> cross
  seg_cycle.increasePriority();
  EXPECT_FALSE(
      seg_cycle.isIntersecting(&routed_seg, 500));  // priority 1 -> clear
  seg_cycle.increasePriority();
  EXPECT_TRUE(seg_cycle.isIntersecting(&routed_seg,
                                       500));  // priority 2 -> wraps to cross

  // Margin scaling: margin = (priority + 1) * extent.
  // Vertical line at x = 9750 passes 750 DBU from route point (9000, 5000):
  // misses at priority 0 (margin 500) and hits at priority 1 (margin 1000).
  odb::dbITerm* b_near = makeConnectedInst(bump_master_, "b_near", {8750, 0});
  odb::dbITerm* p_near
      = makeConnectedInst(pad_master_, "p_near", {8750, 10000});
  RDLSegment seg_margin(&rdl_net, b_near, {p_near});
  EXPECT_FALSE(seg_margin.isIntersecting(&routed_seg, 500));
  seg_margin.increasePriority();
  EXPECT_TRUE(seg_margin.isIntersecting(&routed_seg, 500));
}

TEST_F(RDLSegmentTest,
       ReportRoutePairsFormatsEmptySingleAndMultipleDestinations)
{
  odb::dbITerm* src = makeConnectedInst(bump_master_, "b_rep", {0, 0});
  odb::dbITerm* d0 = makeConnectedInst(pad_master_, "p_rep0", {2000, 0});
  odb::dbITerm* d1 = makeConnectedInst(pad_master_, "p_rep1", {6000, 0});

  RDLNet rdl_net(net_);

  auto capture = [this](const RDLSegment& seg) {
    return captureLog([&] { seg.reportRoutePairs(getLogger()); });
  };

  RDLSegment seg_empty(&rdl_net, src, {});
  EXPECT_EQ(capture(seg_empty), "Route b_rep/PAD -> \n");

  RDLSegment seg_single(&rdl_net, src, {d0});
  EXPECT_EQ(capture(seg_single), "Route b_rep/PAD -> p_rep0/PAD\n");

  // Input passed out of distance order; output must list sorted order with ",
  // ".
  RDLSegment seg_multi(&rdl_net, src, {d1, d0});
  EXPECT_EQ(capture(seg_multi), "Route b_rep/PAD -> p_rep0/PAD, p_rep1/PAD\n");
}

}  // namespace
}  // namespace pad
