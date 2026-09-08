// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2022-2025, The OpenROAD Authors

// Generator Code Begin Cpp
#include "dbScanList.h"

#include <cstdint>

#include "dbCore.h"
#include "dbDatabase.h"
#include "dbDft.h"
#include "dbScanChain.h"
#include "dbScanListScanInstItr.h"
#include "dbScanPartition.h"
#include "dbTable.h"
#include "odb/db.h"
// User Code Begin Includes
#include "dbBlock.h"
#include "dbScanInst.h"
#include "dbScanPin.h"
#include "odb/dbSet.h"
// User Code End Includes
namespace odb {
template class dbTable<_dbScanList>;

bool _dbScanList::operator==(const _dbScanList& rhs) const
{
  // NOLINTBEGIN(readability-simplify-boolean-expr)
  if (unused_ != rhs.unused_) {
    return false;
  }
  if (first_scan_inst_ != rhs.first_scan_inst_) {
    return false;
  }

  return true;
  // NOLINTEND(readability-simplify-boolean-expr)
}

bool _dbScanList::operator<(const _dbScanList& rhs) const
{
  return true;
}

_dbScanList::_dbScanList(_dbDatabase* db)
{
  unused_ = 0;
}

dbIStream& operator>>(dbIStream& stream, _dbScanList& obj)
{
  if (obj.getDatabase()->isSchema(kSchemaBlockOwnsScanInsts)) {
    stream >> obj.unused_;
  }
  if (obj.getDatabase()->isSchema(kSchemaBlockOwnsScanInsts)) {
    stream >> obj.first_scan_inst_;
  }
  return stream;
}

dbOStream& operator<<(dbOStream& stream, const _dbScanList& obj)
{
  stream << obj.unused_;
  stream << obj.first_scan_inst_;
  return stream;
}

void _dbScanList::collectMemInfo(MemInfo& info)
{
  info.cnt++;
  info.size += sizeof(*this);
}

////////////////////////////////////////////////////////////////////
//
// dbScanList - Methods
//
////////////////////////////////////////////////////////////////////

// User Code Begin dbScanListPublicMethods
dbSet<dbScanInst> dbScanList::getScanInsts() const
{
  _dbScanList* scan_list = (_dbScanList*) this;
  _dbScanPartition* scan_partition = (_dbScanPartition*) scan_list->getOwner();
  _dbScanChain* scan_chain = (_dbScanChain*) scan_partition->getOwner();
  _dbDft* dft = (_dbDft*) scan_chain->getOwner();
  _dbBlock* block = (_dbBlock*) dft->getOwner();
  return dbSet<dbScanInst>(scan_list, block->scan_list_scan_inst_itr_);
}

dbScanInst* dbScanList::add(dbInst* inst)
{
  dbScanInst* scan_inst = dbScanInst::create(this, inst);
  scan_inst->insertAtFront(this);
  return scan_inst;
}

dbScanList* dbScanList::create(dbScanPartition* scan_partition)
{
  _dbScanPartition* obj = (_dbScanPartition*) scan_partition;
  return (dbScanList*) obj->scan_lists_->create();
}

namespace {

// Destroys every dbScanInst on a scan list and empties the list. The scan
// insts live in the block table rather than in the list, so they have to be
// released explicitly. Detaching the head first keeps this linear: it stops
// each _dbScanInst from searching the dft for the list that heads it.
void destroyScanInsts(_dbScanList* scan_list)
{
  _dbScanPartition* scan_partition = (_dbScanPartition*) scan_list->getOwner();
  _dbScanChain* scan_chain = (_dbScanChain*) scan_partition->getOwner();
  _dbDft* dft = (_dbDft*) scan_chain->getOwner();
  _dbBlock* block = (_dbBlock*) dft->getOwner();

  uint32_t scan_inst_id = scan_list->first_scan_inst_;
  scan_list->first_scan_inst_ = 0;

  while (scan_inst_id != 0) {
    _dbScanInst* scan_inst = block->scan_inst_tbl_->getPtr(scan_inst_id);
    const uint32_t next_id = scan_inst->next_list_scan_inst_;

    // A dbInst may be covered by more than one dbScanInst, so only drop the
    // mapping when it still points at the scan inst being destroyed.
    auto entry = block->inst_scan_inst_map_.find(scan_inst->inst_);
    if (entry != block->inst_scan_inst_map_.end()
        && entry->second == scan_inst_id) {
      block->inst_scan_inst_map_.erase(entry);
    }

    // The scan pins are created fresh by setAccessPins/setScanEnable and are
    // reachable only through this scan inst, so they go with it.
    _dbScanPin::destroy(dft, scan_inst->access_pins_.first);
    _dbScanPin::destroy(dft, scan_inst->access_pins_.second);
    _dbScanPin::destroy(dft, scan_inst->scan_enable_);

    block->scan_inst_tbl_->destroy(scan_inst);
    scan_inst_id = next_id;
  }
}

}  // namespace

void dbScanList::destroy(dbScanList* scan_list_)
{
  if (scan_list_ == nullptr) {
    return;
  }

  _dbScanList* scan_list = (_dbScanList*) scan_list_;
  _dbScanPartition* scan_partition = (_dbScanPartition*) scan_list->getOwner();

  destroyScanInsts(scan_list);
  scan_partition->scan_lists_->destroy(scan_list);
}
// User Code End dbScanListPublicMethods
}  // namespace odb
// Generator Code End Cpp
