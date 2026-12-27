// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The OpenROAD Authors

// Unit tests for Utilities::makeSpecial: special-net propagation across
// signal, power, ground, clock, and empty nets, plus idempotency.

#include "PadTestFixture.h"
#include "Utilities.h"
#include "gtest/gtest.h"
#include "odb/db.h"
#include "odb/dbTypes.h"
#include "tst/physical_builder.h"

namespace pad {
namespace {

class UtilitiesTest : public PadTestFixture
{
 protected:
  void SetUp() override
  {
    PadTestFixture::SetUp();
    m3_ = metal(3);
  }

  odb::dbMaster* makeTypedPinMaster(const char* name,
                                    const char* pin_name,
                                    odb::dbSigType sig_type)
  {
    return tst::makeMaster(lib_,
                           name,
                           2000,
                           2000,
                           {
                               {
                                   .name = pin_name,
                                   .io_type = odb::dbIoType::INOUT,
                                   .layer = m3_,
                                   .rect = {0, 0, 2000, 2000},
                                   .sig_type = sig_type,
                               },
                           },
                           odb::dbMasterType::PAD);
  }

  odb::dbTechLayer* m3_{nullptr};
};

TEST_F(UtilitiesTest,
       MakeSpecialMarksSignalNetItermsAndBtermsWithoutChangingType)
{
  odb::dbMaster* sig_master
      = makeTypedPinMaster("SIG_PAD", "PAD", odb::dbSigType::SIGNAL);
  odb::dbNet* net = odb::dbNet::create(block_, "sig_net");
  odb::dbInst* inst0 = placeInst(sig_master, "u0", {0, 0});
  odb::dbInst* inst1 = placeInst(sig_master, "u1", {4000, 0});
  odb::dbITerm* it0 = inst0->findITerm("PAD");
  odb::dbITerm* it1 = inst1->findITerm("PAD");
  it0->connect(net);
  it1->connect(net);
  odb::dbBTerm* bt = odb::dbBTerm::create(net, "sig_port");

  ASSERT_FALSE(net->isSpecial());
  ASSERT_FALSE(it0->isSpecial());
  ASSERT_FALSE(it1->isSpecial());
  ASSERT_FALSE(bt->isSpecial());

  Utilities::makeSpecial(net);

  EXPECT_TRUE(net->isSpecial());
  EXPECT_TRUE(it0->isSpecial());
  EXPECT_TRUE(it1->isSpecial());
  EXPECT_TRUE(bt->isSpecial());
  EXPECT_EQ(net->getSigType(), odb::dbSigType::SIGNAL);
  EXPECT_EQ(bt->getSigType(), odb::dbSigType::SIGNAL);
}

TEST_F(UtilitiesTest,
       MakeSpecialPropagatesPowerSupplyTypeFromItermToNetAndBterms)
{
  odb::dbMaster* sig_master
      = makeTypedPinMaster("SIG_PAD", "PAD", odb::dbSigType::SIGNAL);
  odb::dbMaster* pwr_master
      = makeTypedPinMaster("PWR_PAD", "VDD", odb::dbSigType::POWER);

  odb::dbNet* net = odb::dbNet::create(block_, "vdd_net");
  odb::dbInst* sig_inst = placeInst(sig_master, "u_sig", {0, 0});
  odb::dbInst* pwr_inst = placeInst(pwr_master, "u_pwr", {4000, 0});
  odb::dbITerm* sig_it = sig_inst->findITerm("PAD");
  odb::dbITerm* pwr_it = pwr_inst->findITerm("VDD");
  sig_it->connect(net);
  pwr_it->connect(net);

  odb::dbBTerm* bt0 = odb::dbBTerm::create(net, "vdd_p0");
  odb::dbBTerm* bt1 = odb::dbBTerm::create(net, "vdd_p1");
  ASSERT_EQ(net->getSigType(), odb::dbSigType::SIGNAL);
  ASSERT_EQ(bt0->getSigType(), odb::dbSigType::SIGNAL);

  Utilities::makeSpecial(net);

  EXPECT_TRUE(net->isSpecial());
  EXPECT_TRUE(sig_it->isSpecial());
  EXPECT_TRUE(pwr_it->isSpecial());
  EXPECT_TRUE(bt0->isSpecial());
  EXPECT_TRUE(bt1->isSpecial());
  EXPECT_EQ(net->getSigType(), odb::dbSigType::POWER);
  EXPECT_EQ(bt0->getSigType(), odb::dbSigType::POWER);
  EXPECT_EQ(bt1->getSigType(), odb::dbSigType::POWER);
}

TEST_F(UtilitiesTest, MakeSpecialPropagatesGroundSupplyType)
{
  odb::dbMaster* gnd_master
      = makeTypedPinMaster("GND_PAD", "VSS", odb::dbSigType::GROUND);
  odb::dbNet* net = odb::dbNet::create(block_, "vss_net");
  odb::dbInst* gnd_inst = placeInst(gnd_master, "u_gnd", {0, 0});
  gnd_inst->findITerm("VSS")->connect(net);
  odb::dbBTerm* bt = odb::dbBTerm::create(net, "vss_port");

  Utilities::makeSpecial(net);

  EXPECT_TRUE(net->isSpecial());
  EXPECT_TRUE(bt->isSpecial());
  EXPECT_EQ(net->getSigType(), odb::dbSigType::GROUND);
  EXPECT_EQ(bt->getSigType(), odb::dbSigType::GROUND);
}

TEST_F(UtilitiesTest, MakeSpecialHandlesEmptyNetAndPreservesExistingSupplyType)
{
  odb::dbNet* empty_sig = odb::dbNet::create(block_, "empty_sig");
  Utilities::makeSpecial(empty_sig);
  EXPECT_TRUE(empty_sig->isSpecial());
  EXPECT_EQ(empty_sig->getSigType(), odb::dbSigType::SIGNAL);

  odb::dbNet* empty_pwr = odb::dbNet::create(block_, "empty_pwr");
  empty_pwr->setSigType(odb::dbSigType::POWER);
  Utilities::makeSpecial(empty_pwr);
  EXPECT_TRUE(empty_pwr->isSpecial());
  EXPECT_EQ(empty_pwr->getSigType(), odb::dbSigType::POWER);

  // Idempotent on already-special net.
  Utilities::makeSpecial(empty_pwr);
  EXPECT_TRUE(empty_pwr->isSpecial());
  EXPECT_EQ(empty_pwr->getSigType(), odb::dbSigType::POWER);
}

TEST_F(UtilitiesTest, MakeSpecialDoesNotTreatClockOrAnalogAsSupply)
{
  odb::dbMaster* clk_master
      = makeTypedPinMaster("CLK_PAD", "CLK", odb::dbSigType::CLOCK);
  odb::dbNet* sig_net = odb::dbNet::create(block_, "clk_sig_net");
  odb::dbInst* inst = placeInst(clk_master, "u_clk", {0, 0});
  inst->findITerm("CLK")->connect(sig_net);
  odb::dbBTerm* bt = odb::dbBTerm::create(sig_net, "clk_port");

  // CLOCK is not a supply sigType, so sig_net remains SIGNAL.
  Utilities::makeSpecial(sig_net);
  EXPECT_TRUE(sig_net->isSpecial());
  EXPECT_TRUE(bt->isSpecial());
  EXPECT_EQ(sig_net->getSigType(), odb::dbSigType::SIGNAL);
  EXPECT_EQ(bt->getSigType(), odb::dbSigType::SIGNAL);

  // If the net itself is already CLOCK (with no supply ITerms), CLOCK is
  // preserved and propagated to BTerms.
  odb::dbNet* clk_net = odb::dbNet::create(block_, "clk_net");
  clk_net->setSigType(odb::dbSigType::CLOCK);
  odb::dbBTerm* clk_bt = odb::dbBTerm::create(clk_net, "clk_port2");
  Utilities::makeSpecial(clk_net);
  EXPECT_EQ(clk_net->getSigType(), odb::dbSigType::CLOCK);
  EXPECT_EQ(clk_bt->getSigType(), odb::dbSigType::CLOCK);
}

}  // namespace
}  // namespace pad
