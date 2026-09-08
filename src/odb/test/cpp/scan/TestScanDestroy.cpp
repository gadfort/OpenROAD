// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2025-2026, The OpenROAD Authors

#include <cstdint>
#include <vector>

#include "gtest/gtest.h"
#include "helper.h"
#include "odb/db.h"
#include "odb/dbSet.h"

namespace odb {
namespace {

class TestScanDestroy : public SimpleDbFixture
{
 protected:
  TestScanDestroy()
  {
    create2LevetDbWithBTerms();
    block_ = db_->getChip()->getBlock();
    dft_ = block_->getDft();
    for (const char* name : {"i1", "i2", "i3"}) {
      instances_.push_back(block_->findInst(name));
    }
  }

  // One chain holding one partition per instance, each with a single-element
  // scan list. Every setter below mints a fresh dbScanPin: two for the chain
  // and two for each scan inst, so eight in total.
  dbScanChain* buildChain()
  {
    dbScanChain* chain = dbScanChain::create(dft_);
    chain->setName("chain1");
    chain->setScanIn(block_->findBTerm("IN1"));
    chain->setScanOut(block_->findBTerm("IN3"));

    for (dbInst* inst : instances_) {
      dbScanPartition* partition = dbScanPartition::create(chain);
      partition->setName("partition");
      dbScanList* scan_list = dbScanList::create(partition);
      dbScanInst* scan_inst = scan_list->add(inst);
      scan_inst->setBits(1);
      scan_inst->setAccessPins(
          {.scan_in = inst->findITerm("a"), .scan_out = inst->findITerm("o")});
    }
    return chain;
  }

  static uint32_t countScanInsts(dbScanChain* chain)
  {
    uint32_t count = 0;
    for (dbScanPartition* partition : chain->getScanPartitions()) {
      for (dbScanList* scan_list : partition->getScanLists()) {
        count += scan_list->getScanInsts().size();
      }
    }
    return count;
  }

  dbBlock* block_;
  dbDft* dft_;
  std::vector<dbInst*> instances_;
};

TEST_F(TestScanDestroy, DestroyScanInstUnlinksFromItsList)
{
  dbScanChain* chain = buildChain();
  dbScanList* scan_list
      = *(*chain->getScanPartitions().begin())->getScanLists().begin();

  // Three insts on one list so removing the middle, the head and the tail are
  // all exercised.
  scan_list->add(instances_[1]);
  scan_list->add(instances_[2]);
  ASSERT_EQ(scan_list->getScanInsts().size(), 3);

  auto middle = scan_list->getScanInsts().begin();
  ++middle;
  dbScanInst::destroy(*middle);
  EXPECT_EQ(scan_list->getScanInsts().size(), 2);

  dbScanInst::destroy(*scan_list->getScanInsts().begin());
  EXPECT_EQ(scan_list->getScanInsts().size(), 1);

  dbScanInst::destroy(*scan_list->getScanInsts().begin());
  EXPECT_EQ(scan_list->getScanInsts().size(), 0);
}

TEST_F(TestScanDestroy, DestroyScanInstLeavesTheDbInst)
{
  dbScanChain* chain = buildChain();
  dbScanList* scan_list
      = *(*chain->getScanPartitions().begin())->getScanLists().begin();
  dbScanInst* scan_inst = *scan_list->getScanInsts().begin();
  dbInst* inst = scan_inst->getInst();

  dbScanInst::destroy(scan_inst);

  EXPECT_EQ(scan_list->getScanInsts().size(), 0);
  EXPECT_EQ(block_->findInst("i1"), inst);
}

TEST_F(TestScanDestroy, DestroyScanInstReleasesItsScanPins)
{
  dbScanChain* chain = buildChain();
  dbScanList* scan_list
      = *(*chain->getScanPartitions().begin())->getScanLists().begin();

  const uint32_t before = dft_->getScanPins().size();
  dbScanInst::destroy(*scan_list->getScanInsts().begin());

  // setAccessPins created a scan-in and a scan-out pin for this scan inst.
  EXPECT_EQ(dft_->getScanPins().size(), before - 2);
}

TEST_F(TestScanDestroy, DestroyScanListDestroysItsScanInsts)
{
  dbScanChain* chain = buildChain();
  dbScanPartition* partition = *chain->getScanPartitions().begin();
  ASSERT_EQ(partition->getScanLists().size(), 1);
  const uint32_t pins_before = dft_->getScanPins().size();

  dbScanList::destroy(*partition->getScanLists().begin());

  EXPECT_EQ(partition->getScanLists().size(), 0);
  EXPECT_EQ(countScanInsts(chain), 2);
  EXPECT_EQ(dft_->getScanPins().size(), pins_before - 2);
}

TEST_F(TestScanDestroy, DestroyScanPartitionCascades)
{
  dbScanChain* chain = buildChain();
  ASSERT_EQ(chain->getScanPartitions().size(), 3);
  ASSERT_EQ(countScanInsts(chain), 3);
  const uint32_t pins_before = dft_->getScanPins().size();

  dbScanPartition::destroy(*chain->getScanPartitions().begin());

  EXPECT_EQ(chain->getScanPartitions().size(), 2);
  EXPECT_EQ(countScanInsts(chain), 2);
  EXPECT_EQ(dft_->getScanPins().size(), pins_before - 2);
}

TEST_F(TestScanDestroy, DestroyScanChainCascadesAndReleasesEveryScanPin)
{
  const uint32_t pins_at_rest = dft_->getScanPins().size();
  dbScanChain* chain = buildChain();

  ASSERT_EQ(dft_->getScanChains().size(), 1);
  // Two pins on the chain plus two per scan inst.
  ASSERT_EQ(dft_->getScanPins().size(), pins_at_rest + 2 + 3 * 2);

  dbScanChain::destroy(chain);

  EXPECT_EQ(dft_->getScanChains().size(), 0);
  EXPECT_EQ(dft_->getScanPins().size(), pins_at_rest);
}

TEST_F(TestScanDestroy, DestroyScanPinRejectedWhileUsedByAChain)
{
  dbScanChain* chain = dbScanChain::create(dft_);
  chain->setName("chain1");
  chain->setScanIn(block_->findBTerm("IN1"));

  ASSERT_EQ(dft_->getScanPins().size(), 1);
  dbScanPin* pin = *dft_->getScanPins().begin();

  EXPECT_ANY_THROW(dbScanPin::destroy(pin));
  EXPECT_EQ(dft_->getScanPins().size(), 1);
}

TEST_F(TestScanDestroy, DestroyScanPinRejectedWhileUsedByAScanInst)
{
  dbScanChain* chain = dbScanChain::create(dft_);
  chain->setName("chain1");
  dbScanPartition* partition = dbScanPartition::create(chain);
  dbScanList* scan_list = dbScanList::create(partition);
  dbScanInst* scan_inst = scan_list->add(instances_[0]);
  scan_inst->setScanEnable(block_->findBTerm("IN1"));

  ASSERT_EQ(dft_->getScanPins().size(), 1);
  dbScanPin* pin = *dft_->getScanPins().begin();

  EXPECT_ANY_THROW(dbScanPin::destroy(pin));
  EXPECT_EQ(dft_->getScanPins().size(), 1);
}

TEST_F(TestScanDestroy, DestroyUnreferencedScanPinSucceeds)
{
  dbScanPin* pin = dbScanPin::create(dft_, block_->findBTerm("IN1"));
  ASSERT_EQ(dft_->getScanPins().size(), 1);

  dbScanPin::destroy(pin);

  EXPECT_EQ(dft_->getScanPins().size(), 0);
}

TEST_F(TestScanDestroy, InstCannotBeDestroyedUntilItsScanInstIs)
{
  dbScanChain* chain = buildChain();
  dbScanList* scan_list
      = *(*chain->getScanPartitions().begin())->getScanLists().begin();
  dbScanInst* scan_inst = *scan_list->getScanInsts().begin();
  dbInst* inst = scan_inst->getInst();
  ASSERT_EQ(inst->getScanInst(), scan_inst);

  // dbInst::destroy refuses while a scan inst still covers the instance.
  EXPECT_ANY_THROW(dbInst::destroy(inst));
  EXPECT_EQ(block_->findInst("i1"), inst);

  dbScanInst::destroy(scan_inst);

  EXPECT_EQ(inst->getScanInst(), nullptr);
  dbInst::destroy(inst);
  EXPECT_EQ(block_->findInst("i1"), nullptr);
}

TEST_F(TestScanDestroy, DestroyingTheChainUnblocksItsInsts)
{
  dbScanChain* chain = buildChain();
  dbInst* inst = instances_[0];
  ASSERT_NE(inst->getScanInst(), nullptr);

  // The cascade drops the block's dbInst -> dbScanInst mapping too, so the
  // instances the chain covered become deletable again.
  dbScanChain::destroy(chain);

  EXPECT_EQ(inst->getScanInst(), nullptr);
  dbInst::destroy(inst);
  EXPECT_EQ(block_->findInst("i1"), nullptr);
}

TEST_F(TestScanDestroy, DestroyNullIsANoOp)
{
  dbScanChain::destroy(nullptr);
  dbScanPartition::destroy(nullptr);
  dbScanList::destroy(nullptr);
  dbScanInst::destroy(nullptr);
  dbScanPin::destroy(nullptr);
  SUCCEED();
}

}  // namespace
}  // namespace odb
