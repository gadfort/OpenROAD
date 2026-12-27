// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The OpenROAD Authors

// Unit tests for RDLNet: segment lifecycle, cover-only finalization, aggregate
// routed/failed status, bidirectional pair and non-cover tracking, and
// transitive DFS connectivity with cycles and ripup.

#include <unordered_map>
#include <vector>

#include "PadTestFixture.h"
#include "RDLNet.h"
#include "RDLRouter.h"
#include "RDLSegment.h"
#include "gtest/gtest.h"
#include "odb/db.h"
#include "odb/geom.h"

namespace pad {
namespace {

class RDLNetTest : public PadTestFixture
{
 protected:
  void SetUp() override
  {
    PadTestFixture::SetUp();
    m3_ = metal(3);
    bump_master_ = makeBumpMaster("BUMP", m3_, {0, 0, 2000, 2000}, 2000, 2000);
    pad_master_
        = makePadMaster("PAD_CELL", m3_, {0, 0, 2000, 2000}, 2000, 2000);
    net_ = odb::dbNet::create(block_, "rdl_sig");
  }

  odb::dbITerm* makeConnectedInst(odb::dbMaster* master,
                                  const char* name,
                                  const odb::Point& origin)
  {
    odb::dbInst* inst = placeInst(master, name, origin);
    odb::dbITerm* iterm = inst->findITerm("PAD");
    iterm->connect(net_);
    return iterm;
  }

  void routeSegment(RDLSegment* seg,
                    const RouteTarget* src_target,
                    const RouteTarget* dst_target)
  {
    const std::unordered_map<GridGraphVertex, odb::Point> vmap = {
        {0, src_target->center},
        {1, dst_target->center},
    };
    seg->setRoute(vmap, {0, 1}, {}, src_target, dst_target, {}, {});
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
  odb::dbMaster* bump_master_{nullptr};
  odb::dbMaster* pad_master_{nullptr};
  odb::dbNet* net_{nullptr};
};

TEST_F(RDLNetTest, EmptyNetInitialState)
{
  RDLNet rdl_net(net_);
  EXPECT_EQ(rdl_net.getNet(), net_);
  EXPECT_TRUE(rdl_net.getSegments().empty());
  EXPECT_TRUE(rdl_net.getRoutedPairs().empty());
  EXPECT_TRUE(rdl_net.isRouted());
  EXPECT_FALSE(rdl_net.isFailed());

  // finalizeSegments on an empty net is a safe no-op.
  rdl_net.finalizeSegments();
  EXPECT_TRUE(rdl_net.getSegments().empty());
}

TEST_F(RDLNetTest,
       FinalizeSegmentsPopsOneForAllCoverAndKeepsWhenNonCoverPresent)
{
  odb::dbITerm* b0 = makeConnectedInst(bump_master_, "b0", {0, 0});
  odb::dbITerm* b1 = makeConnectedInst(bump_master_, "b1", {4000, 0});
  odb::dbITerm* b2 = makeConnectedInst(bump_master_, "b2", {8000, 0});
  odb::dbITerm* p0 = makeConnectedInst(pad_master_, "p0", {12000, 0});

  // Bump-to-bump only: 3 cover segments collapse to N-1 = 2 segments.
  RDLNet cover_only(net_);
  cover_only.addSegment(b0, {b1, b2});
  cover_only.addSegment(b1, {b0, b2});
  cover_only.addSegment(b2, {b0, b1});
  ASSERT_EQ(cover_only.getSegments().size(), 3);
  cover_only.finalizeSegments();
  EXPECT_EQ(cover_only.getSegments().size(), 2);

  // When any segment targets a non-cover pad, all segments are preserved.
  RDLNet mixed(net_);
  mixed.addSegment(b0, {b1, p0});
  mixed.addSegment(b1, {b0});
  ASSERT_EQ(mixed.getSegments().size(), 2);
  mixed.finalizeSegments();
  EXPECT_EQ(mixed.getSegments().size(), 2);
}

TEST_F(RDLNetTest, AggregateIsRoutedAndIsFailedAcrossSegments)
{
  odb::dbITerm* b0 = makeConnectedInst(bump_master_, "b0", {0, 0});
  odb::dbITerm* b1 = makeConnectedInst(bump_master_, "b1", {4000, 0});
  odb::dbITerm* p0 = makeConnectedInst(pad_master_, "p0", {8000, 0});
  odb::dbITerm* p1 = makeConnectedInst(pad_master_, "p1", {12000, 0});

  RDLNet rdl_net(net_);
  rdl_net.addSegment(b0, {p0});
  rdl_net.addSegment(b1, {p1});
  RDLSegment* seg0 = rdl_net.getSegments()[0].get();
  RDLSegment* seg1 = rdl_net.getSegments()[1].get();

  // Neither routed, both pending.
  EXPECT_FALSE(rdl_net.isRouted());
  EXPECT_FALSE(rdl_net.isFailed());

  // Route seg0 only -> still not fully routed.
  const RouteTarget t_b0 = makeTarget(b0);
  const RouteTarget t_p0 = makeTarget(p0);
  routeSegment(seg0, &t_b0, &t_p0);
  EXPECT_FALSE(rdl_net.isRouted());
  EXPECT_FALSE(rdl_net.isFailed());

  // Fail seg1 -> aggregate isFailed() becomes true.
  seg1->markRouting();
  seg1->moveNextTerminalToEnd();
  EXPECT_FALSE(rdl_net.isRouted());
  EXPECT_TRUE(rdl_net.isFailed());

  // Reset and route seg1 -> aggregate isRouted() becomes true, isFailed()
  // false.
  seg1->resetRoute();
  const RouteTarget t_b1 = makeTarget(b1);
  const RouteTarget t_p1 = makeTarget(p1);
  routeSegment(seg1, &t_b1, &t_p1);
  EXPECT_TRUE(rdl_net.isRouted());
  EXPECT_FALSE(rdl_net.isFailed());
}

TEST_F(RDLNetTest,
       UpdateRouteTracksBidirectionalPairsAndNonCoverSourcesAndDests)
{
  odb::dbITerm* b0 = makeConnectedInst(bump_master_, "b0", {0, 0});
  odb::dbITerm* p0 = makeConnectedInst(pad_master_, "p0", {4000, 0});
  odb::dbITerm* p1 = makeConnectedInst(pad_master_, "p1", {8000, 0});

  RDLNet rdl_net(net_);
  // seg_cover: cover source -> non-cover dest.
  rdl_net.addSegment(b0, {p0});
  // seg_pad: non-cover source -> cover dest (exercises non-cover source paths).
  rdl_net.addSegment(p1, {b0});
  RDLSegment* seg_cover = rdl_net.getSegments()[0].get();
  RDLSegment* seg_pad = rdl_net.getSegments()[1].get();

  // Calling updateRoute on an unrouted segment when maps are empty is a no-op.
  rdl_net.updateRoute(seg_cover);
  EXPECT_TRUE(rdl_net.getRoutedPairs().empty());
  EXPECT_FALSE(rdl_net.isNonCoverRouted(b0));
  EXPECT_FALSE(rdl_net.isNonCoverRouted(p0));

  const RouteTarget t_b0 = makeTarget(b0);
  const RouteTarget t_p0 = makeTarget(p0);
  const RouteTarget t_p1 = makeTarget(p1);

  routeSegment(seg_cover, &t_b0, &t_p0);
  EXPECT_FALSE(rdl_net.isNonCoverRouted(b0));
  EXPECT_TRUE(rdl_net.isNonCoverRouted(p0));
  EXPECT_TRUE(rdl_net.getRoutedPairs().at(b0).contains(p0));
  EXPECT_TRUE(rdl_net.getRoutedPairs().at(p0).contains(b0));

  routeSegment(seg_pad, &t_p1, &t_b0);
  EXPECT_TRUE(rdl_net.isNonCoverRouted(p1));
  EXPECT_FALSE(rdl_net.isNonCoverRouted(b0));
  EXPECT_TRUE(rdl_net.getRoutedPairs().at(p1).contains(b0));
  EXPECT_TRUE(rdl_net.getRoutedPairs().at(b0).contains(p1));

  // Resetting removes both directions and clears non-cover tracking.
  seg_pad->resetRoute();
  EXPECT_FALSE(rdl_net.isNonCoverRouted(p1));
  EXPECT_FALSE(rdl_net.getRoutedPairs().at(p1).contains(b0));
  EXPECT_FALSE(rdl_net.getRoutedPairs().at(b0).contains(p1));
  EXPECT_TRUE(rdl_net.isNonCoverRouted(p0));

  seg_cover->resetRoute();
  EXPECT_FALSE(rdl_net.isNonCoverRouted(p0));
  EXPECT_FALSE(rdl_net.isRouted(b0, p0));
}

TEST_F(RDLNetTest, IsRoutedHandlesSelfDirectTransitiveCyclesAndRipup)
{
  odb::dbITerm* a = makeConnectedInst(bump_master_, "a", {0, 0});
  odb::dbITerm* b = makeConnectedInst(bump_master_, "b", {4000, 0});
  odb::dbITerm* c = makeConnectedInst(bump_master_, "c", {8000, 0});
  odb::dbITerm* d = makeConnectedInst(bump_master_, "d", {12000, 0});
  odb::dbITerm* isolated = makeConnectedInst(bump_master_, "iso", {20000, 0});

  RDLNet rdl_net(net_);
  // Self is always routed, even before any segments exist.
  EXPECT_TRUE(rdl_net.isRouted(a, a));
  // Unknown source returns false.
  EXPECT_FALSE(rdl_net.isRouted(a, b));

  rdl_net.addSegment(a, {b, c});
  rdl_net.addSegment(b, {c});
  rdl_net.addSegment(c, {d});
  rdl_net.addSegment(c, {a});  // cycle link A-B-C-A
  RDLSegment* seg_ab = rdl_net.getSegments()[0].get();
  RDLSegment* seg_bc = rdl_net.getSegments()[1].get();
  RDLSegment* seg_cd = rdl_net.getSegments()[2].get();
  RDLSegment* seg_ca = rdl_net.getSegments()[3].get();

  const RouteTarget ta = makeTarget(a);
  const RouteTarget tb = makeTarget(b);
  const RouteTarget tc = makeTarget(c);
  const RouteTarget td = makeTarget(d);

  routeSegment(seg_ab, &ta, &tb);
  routeSegment(seg_bc, &tb, &tc);
  routeSegment(seg_cd, &tc, &td);

  // Direct and multi-hop transitive connectivity in both directions.
  EXPECT_TRUE(rdl_net.isRouted(a, b));
  EXPECT_TRUE(rdl_net.isRouted(b, a));
  EXPECT_TRUE(rdl_net.isRouted(a, d));
  EXPECT_TRUE(rdl_net.isRouted(d, a));
  EXPECT_FALSE(rdl_net.isRouted(a, isolated));

  // Add cycle edge C <-> A and verify DFS terminates on unreachable target.
  routeSegment(seg_ca, &tc, &ta);
  EXPECT_TRUE(rdl_net.isRouted(a, d));
  EXPECT_FALSE(rdl_net.isRouted(a, isolated));

  // Rip up cycle edge and middle edge B <-> C -> A and D disconnect.
  seg_ca->resetRoute();
  seg_bc->resetRoute();
  EXPECT_TRUE(rdl_net.isRouted(a, b));
  EXPECT_TRUE(rdl_net.isRouted(c, d));
  EXPECT_FALSE(rdl_net.isRouted(a, d));
  EXPECT_FALSE(rdl_net.isRouted(b, c));
}

}  // namespace
}  // namespace pad
