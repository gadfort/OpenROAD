// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2019-2025, The OpenROAD Authors

// Generator Code Begin Cpp
#include "dbChipBump.h"

#include "dbChip.h"
#include "dbCore.h"
#include "dbDatabase.h"
#include "dbInst.h"
#include "dbTable.h"
#include "odb/db.h"
// User Code Begin Includes
#include "dbBTerm.h"
#include "dbBlock.h"
#include "dbChipBumpInst.h"
#include "dbChipRegion.h"
#include "dbDatabase.h"
#include "dbNet.h"
#include "odb/dbSet.h"
#include "utl/Logger.h"
// User Code End Includes
namespace odb {
template class dbTable<_dbChipBump>;

bool _dbChipBump::operator==(const _dbChipBump& rhs) const
{
  // NOLINTBEGIN(readability-simplify-boolean-expr)
  if (inst_ != rhs.inst_) {
    return false;
  }
  if (chip_ != rhs.chip_) {
    return false;
  }
  if (chip_region_ != rhs.chip_region_) {
    return false;
  }
  if (net_ != rhs.net_) {
    return false;
  }
  if (bterm_ != rhs.bterm_) {
    return false;
  }

  return true;
  // NOLINTEND(readability-simplify-boolean-expr)
}

bool _dbChipBump::operator<(const _dbChipBump& rhs) const
{
  return true;
}

_dbChipBump::_dbChipBump(_dbDatabase* db)
{
}

dbIStream& operator>>(dbIStream& stream, _dbChipBump& obj)
{
  stream >> obj.inst_;
  stream >> obj.chip_;
  stream >> obj.chip_region_;
  stream >> obj.net_;
  stream >> obj.bterm_;
  return stream;
}

dbOStream& operator<<(dbOStream& stream, const _dbChipBump& obj)
{
  stream << obj.inst_;
  stream << obj.chip_;
  stream << obj.chip_region_;
  stream << obj.net_;
  stream << obj.bterm_;
  return stream;
}

void _dbChipBump::collectMemInfo(MemInfo& info)
{
  info.cnt++;
  info.size += sizeof(*this);
}

////////////////////////////////////////////////////////////////////
//
// dbChipBump - Methods
//
////////////////////////////////////////////////////////////////////

// User Code Begin dbChipBumpPublicMethods

dbChip* dbChipBump::getChip() const
{
  _dbChipBump* obj = (_dbChipBump*) this;
  _dbDatabase* db = obj->getDatabase();
  return (dbChip*) db->chip_tbl_->getPtr(obj->chip_);
}

dbChipRegion* dbChipBump::getChipRegion() const
{
  _dbChipBump* obj = (_dbChipBump*) this;
  _dbChip* chip = (_dbChip*) getChip();
  return (dbChipRegion*) chip->chip_region_tbl_->getPtr(obj->chip_region_);
}

dbInst* dbChipBump::getInst() const
{
  _dbChipBump* obj = (_dbChipBump*) this;
  if (obj->inst_ == 0) {
    return nullptr;
  }
  _dbBlock* block = (_dbBlock*) getChip()->getBlock();
  return (dbInst*) block->inst_tbl_->getPtr(obj->inst_);
}

dbNet* dbChipBump::getNet() const
{
  _dbChipBump* obj = (_dbChipBump*) this;
  if (obj->net_ == 0) {
    return nullptr;
  }
  _dbBlock* block = (_dbBlock*) getChip()->getBlock();
  return (dbNet*) block->net_tbl_->getPtr(obj->net_);
}

dbBTerm* dbChipBump::getBTerm() const
{
  _dbChipBump* obj = (_dbChipBump*) this;
  if (obj->bterm_ == 0) {
    return nullptr;
  }
  _dbBlock* block = (_dbBlock*) getChip()->getBlock();
  return (dbBTerm*) block->bterm_tbl_->getPtr(obj->bterm_);
}

void dbChipBump::setNet(dbNet* net)
{
  _dbChipBump* obj = (_dbChipBump*) this;
  obj->net_ = net->getId();
}

void dbChipBump::setBTerm(dbBTerm* bterm)
{
  _dbChipBump* obj = (_dbChipBump*) this;
  obj->bterm_ = bterm->getId();
  _dbBTerm* _bterm = (_dbBTerm*) bterm;
  _bterm->chip_region_ = obj->chip_region_;
  _bterm->chip_bump_ = obj->getOID();
}

dbChipBump* dbChipBump::create(dbChipRegion* chip_region, dbInst* inst)
{
  if (chip_region == nullptr || inst == nullptr
      || chip_region->getChip() == nullptr
      || chip_region->getChip()->getBlock() == nullptr) {
    return nullptr;
  }
  _dbChipRegion* _chip_region = (_dbChipRegion*) chip_region;
  _dbChip* _chip = (_dbChip*) chip_region->getChip();
  _dbInst* _inst = (_dbInst*) inst;
  utl::Logger* logger = _chip->getLogger();
  if (inst->getBlock() != chip_region->getChip()->getBlock()) {
    logger->error(utl::ODB,
                  513,
                  "Cannot create chip bump. Inst {} is not in the same block "
                  "as the chip region {}",
                  inst->getName(),
                  chip_region->getName());
  }
  if (inst->getChipBump() != nullptr) {
    logger->error(
        utl::ODB,
        534,
        "Cannot create chip bump. Inst {} already has an associated chip bump",
        inst->getName());
  }

  _dbChipBump* obj = _chip_region->chip_bump_tbl_->create();
  obj->inst_ = _inst->getOID();
  obj->chip_ = _chip->getOID();
  obj->chip_region_ = _chip_region->getOID();
  _inst->chip_region_ = _chip_region->getOID();
  _inst->bump_ = obj->getOID();
  return (dbChipBump*) obj;
}

void dbChipBump::destroy(dbChipBump* chip_bump_)
{
  if (chip_bump_ == nullptr) {
    return;
  }

  _dbChipBump* chip_bump = (_dbChipBump*) chip_bump_;
  _dbChipRegion* chip_region = (_dbChipRegion*) chip_bump->getOwner();
  _dbDatabase* db = chip_bump->getDatabase();
  utl::Logger* logger = chip_bump->getImpl()->getLogger();

  // A dbChipBumpInst is an instantiation of this bump in an assembled
  // hierarchy. Tearing the bump out would leave those instances dangling, and
  // silently deleting them would quietly change the assembly, so refuse.
  // Every chip region owns its own bump table, so bump ids repeat across
  // regions and only the resolved pointer identifies the bump.
  for (dbChipBumpInst* bump_inst :
       dbSet<dbChipBumpInst>((dbObject*) db, db->chip_bump_inst_tbl_)) {
    if (bump_inst->getChipBump() == chip_bump_) {
      logger->error(utl::ODB,
                    566,
                    "Cannot destroy chip bump of inst {} because it is still "
                    "instantiated by a chip bump inst",
                    chip_bump_->getInst()->getName());
    }
  }

  _dbBlock* block = (_dbBlock*) chip_bump_->getChip()->getBlock();

  if (chip_bump->inst_ != 0) {
    _dbInst* inst = block->inst_tbl_->getPtr(chip_bump->inst_);
    inst->bump_ = 0;
    inst->chip_region_ = 0;
  }

  if (chip_bump->bterm_ != 0) {
    _dbBTerm* bterm = block->bterm_tbl_->getPtr(chip_bump->bterm_);
    bterm->chip_bump_ = 0;
    bterm->chip_region_ = 0;
  }

  // The dbNet association is a plain forward reference; the net keeps no
  // pointer back to the bump.
  chip_region->chip_bump_tbl_->destroy(chip_bump);
}

// User Code End dbChipBumpPublicMethods
}  // namespace odb
// Generator Code End Cpp
