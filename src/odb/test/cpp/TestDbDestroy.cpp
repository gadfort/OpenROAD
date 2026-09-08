// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2025-2026, The OpenROAD Authors

#include <cstdint>

#include "gtest/gtest.h"
#include "helper.h"
#include "odb/db.h"
#include "odb/dbSet.h"
#include "odb/dbTypes.h"
#include "odb/dbWireCodec.h"

namespace odb {
namespace {

class TestDbDestroy : public SimpleDbFixture
{
 protected:
  TestDbDestroy()
  {
    createSimpleDB();
    block_ = db_->getChip()->getBlock();
    tech_ = db_->getTech();
    lib_ = db_->findLib("lib1");
    layer_ = tech_->findLayer("L1");
  }

  static uint32_t countBoxes(dbVia* via) { return via->getBoxes().size(); }

  dbBlock* block_;
  dbTech* tech_;
  dbLib* lib_;
  dbTechLayer* layer_;
};

///////////////////////////////////////////////////////////////////////////
// dbGCellGrid
///////////////////////////////////////////////////////////////////////////

TEST_F(TestDbDestroy, DestroyGCellGridClearsTheBlockSingleton)
{
  dbGCellGrid* grid = dbGCellGrid::create(block_);
  ASSERT_NE(grid, nullptr);
  ASSERT_EQ(block_->getGCellGrid(), grid);

  dbGCellGrid::destroy(grid);

  EXPECT_EQ(block_->getGCellGrid(), nullptr);
}

TEST_F(TestDbDestroy, GCellGridCanBeRecreatedAfterDestroy)
{
  dbGCellGrid* grid = dbGCellGrid::create(block_);
  grid->addGridPatternX(0, 20, 10);
  // The block already holds a grid, so a second create is refused.
  ASSERT_EQ(dbGCellGrid::create(block_), nullptr);

  dbGCellGrid::destroy(grid);

  dbGCellGrid* grid2 = dbGCellGrid::create(block_);
  ASSERT_NE(grid2, nullptr);
  EXPECT_EQ(block_->getGCellGrid(), grid2);
  // A fresh grid, not the old one's contents.
  EXPECT_EQ(grid2->getNumGridPatternsX(), 0);
}

TEST_F(TestDbDestroy, DestroyNullGCellGridIsANoOp)
{
  dbGCellGrid::destroy(nullptr);
  SUCCEED();
}

///////////////////////////////////////////////////////////////////////////
// dbSite
///////////////////////////////////////////////////////////////////////////

TEST_F(TestDbDestroy, DestroyUnusedSiteSucceeds)
{
  dbSite* site = dbSite::create(lib_, "site1");
  ASSERT_NE(site, nullptr);
  ASSERT_EQ(lib_->findSite("site1"), site);

  dbSite::destroy(site);

  EXPECT_EQ(lib_->findSite("site1"), nullptr);
  // The name is free again.
  EXPECT_NE(dbSite::create(lib_, "site1"), nullptr);
}

TEST_F(TestDbDestroy, DestroySiteRejectedWhileUsedByAMaster)
{
  dbSite* site = dbSite::create(lib_, "site1");
  dbMaster* master = lib_->findMaster("and2");
  ASSERT_NE(master, nullptr);
  master->setSite(site);

  EXPECT_ANY_THROW(dbSite::destroy(site));
  EXPECT_EQ(lib_->findSite("site1"), site);
}

TEST_F(TestDbDestroy, DestroySiteRejectedWhileUsedByARow)
{
  dbSite* site = dbSite::create(lib_, "site1");
  site->setWidth(100);
  site->setHeight(200);
  dbRow* row = dbRow::create(block_,
                             "row1",
                             site,
                             0,
                             0,
                             dbOrientType::R0,
                             dbRowDir::HORIZONTAL,
                             10,
                             100);
  ASSERT_NE(row, nullptr);

  EXPECT_ANY_THROW(dbSite::destroy(site));
  EXPECT_EQ(lib_->findSite("site1"), site);

  // Once the row is gone the site can be released.
  dbRow::destroy(row);
  dbSite::destroy(site);
  EXPECT_EQ(lib_->findSite("site1"), nullptr);
}

TEST_F(TestDbDestroy, DestroySiteRejectedWhileUsedByAHybridRowPattern)
{
  dbSite* site = dbSite::create(lib_, "site1");
  site->setWidth(100);
  site->setHeight(200);
  dbSite* hybrid = dbSite::create(lib_, "hybrid");
  hybrid->setRowPattern({{site, dbOrientType::R0}});
  ASSERT_TRUE(hybrid->hasRowPattern());

  EXPECT_ANY_THROW(dbSite::destroy(site));
  EXPECT_EQ(lib_->findSite("site1"), site);

  // The hybrid site itself is not named by anything and can go.
  dbSite::destroy(hybrid);
  EXPECT_EQ(lib_->findSite("hybrid"), nullptr);
}

TEST_F(TestDbDestroy, DestroyNullSiteIsANoOp)
{
  dbSite::destroy(nullptr);
  SUCCEED();
}

///////////////////////////////////////////////////////////////////////////
// dbVia
///////////////////////////////////////////////////////////////////////////

class TestViaDestroy : public TestDbDestroy
{
 protected:
  // A block via with one shape on L1, which also gives it a cached bbox.
  dbVia* makeVia(const char* name)
  {
    dbVia* via = dbVia::create(block_, name);
    dbBox::create(via, layer_, 0, 0, 100, 100);
    return via;
  }
};

TEST_F(TestViaDestroy, DestroyUnusedViaSucceeds)
{
  dbVia* via = makeVia("via1");
  ASSERT_EQ(block_->findVia("via1"), via);
  ASSERT_EQ(countBoxes(via), 1);

  dbVia::destroy(via);

  EXPECT_EQ(block_->findVia("via1"), nullptr);
  EXPECT_EQ(block_->getVias().size(), 0);
  // The name is free again.
  EXPECT_NE(dbVia::create(block_, "via1"), nullptr);
}

TEST_F(TestViaDestroy, DestroyViaRejectedWhileOnASpecialWire)
{
  dbVia* via = makeVia("via1");
  dbNet* net = dbNet::create(block_, "n1");
  dbSWire* swire = dbSWire::create(net, dbWireType::ROUTED);
  ASSERT_NE(dbSBox::create(swire, via, 50, 50, dbWireShapeType::STRIPE),
            nullptr);

  EXPECT_ANY_THROW(dbVia::destroy(via));
  EXPECT_EQ(block_->findVia("via1"), via);
}

TEST_F(TestViaDestroy, DestroyViaRejectedWhileRotatedIntoAnotherVia)
{
  dbVia* via = makeVia("via1");
  dbVia* rotated = dbVia::create(block_, "via1_r90", via, dbOrientType::R90);
  ASSERT_NE(rotated, nullptr);

  EXPECT_ANY_THROW(dbVia::destroy(via));
  EXPECT_EQ(block_->findVia("via1"), via);

  // The rotated via names nothing itself, so it can be removed first.
  dbVia::destroy(rotated);
  dbVia::destroy(via);
  EXPECT_EQ(block_->findVia("via1"), nullptr);
}

TEST_F(TestViaDestroy, DestroyViaRejectedWhileOnARoutingWire)
{
  dbVia* via = makeVia("via1");
  dbNet* net = dbNet::create(block_, "n1");
  dbWire* wire = dbWire::create(net);

  dbWireEncoder encoder;
  encoder.begin(wire);
  encoder.newPath(layer_, dbWireType::ROUTED);
  encoder.addPoint(0, 0);
  encoder.addVia(via);
  encoder.end();

  EXPECT_ANY_THROW(dbVia::destroy(via));
  EXPECT_EQ(block_->findVia("via1"), via);
}

TEST_F(TestViaDestroy, DestroyViaReleasesItsShapeBoxes)
{
  dbVia* via = makeVia("via1");
  dbBox::create(via, layer_, 200, 200, 300, 300);
  ASSERT_EQ(countBoxes(via), 2);
  ASSERT_NE(via->getBBox(), nullptr);

  // Another via keeps its own shapes across the destroy below.
  dbVia* keeper = makeVia("keeper");

  dbVia::destroy(via);

  EXPECT_EQ(block_->findVia("via1"), nullptr);
  EXPECT_EQ(countBoxes(keeper), 1);
  EXPECT_NE(keeper->getBBox(), nullptr);
}

TEST_F(TestViaDestroy, DestroyNullViaIsANoOp)
{
  dbVia::destroy(nullptr);
  SUCCEED();
}

}  // namespace
}  // namespace odb
