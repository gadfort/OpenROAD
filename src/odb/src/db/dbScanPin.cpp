// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2022-2025, The OpenROAD Authors

// Generator Code Begin Cpp
#include "dbScanPin.h"

#include <variant>

#include "dbBlock.h"
#include "dbCore.h"
#include "dbDatabase.h"
#include "dbDft.h"
#include "dbTable.h"
#include "odb/db.h"
// User Code Begin Includes
#include <cstdint>
#include <type_traits>

#include "dbScanChain.h"
#include "dbScanInst.h"
#include "odb/dbSet.h"
#include "utl/Logger.h"
namespace {
template <class>
inline constexpr bool always_false_v = false;
}  // namespace
// User Code End Includes
namespace odb {
template class dbTable<_dbScanPin>;

bool _dbScanPin::operator==(const _dbScanPin& rhs) const
{
  // NOLINTBEGIN(readability-simplify-boolean-expr)

  // User Code Begin ==
  if (pin_ != rhs.pin_) {
    return false;
  }
  // User Code End ==
  return true;
  // NOLINTEND(readability-simplify-boolean-expr)
}

bool _dbScanPin::operator<(const _dbScanPin& rhs) const
{
  // User Code Begin <
  return std::visit(
      [rhs](auto&& pin) {
        return std::visit([&pin](auto&& rhs_pin) { return pin < rhs_pin; },
                          rhs.pin_);
      },
      pin_);
  // User Code End <
  return true;
}

_dbScanPin::_dbScanPin(_dbDatabase* db)
{
}

dbIStream& operator>>(dbIStream& stream, _dbScanPin& obj)
{
  stream >> obj.pin_;
  return stream;
}

dbOStream& operator<<(dbOStream& stream, const _dbScanPin& obj)
{
  stream << obj.pin_;
  return stream;
}

void _dbScanPin::collectMemInfo(MemInfo& info)
{
  info.cnt++;
  info.size += sizeof(*this);
}

// User Code Begin PrivateMethods
void _dbScanPin::destroy(_dbDft* dft, dbId<_dbScanPin> pin_id)
{
  if (pin_id == 0) {
    return;
  }
  dft->scan_pins_->destroy(dft->scan_pins_->getPtr(pin_id));
}
// User Code End PrivateMethods

////////////////////////////////////////////////////////////////////
//
// dbScanPin - Methods
//
////////////////////////////////////////////////////////////////////

// User Code Begin dbScanPinPublicMethods
std::variant<dbBTerm*, dbITerm*> dbScanPin::getPin() const
{
  const _dbScanPin* scan_pin = (_dbScanPin*) this;
  const _dbDft* dft = (_dbDft*) scan_pin->getOwner();
  const _dbBlock* block = (_dbBlock*) dft->getOwner();

  return std::visit(
      [block](auto&& pin) {
        using T = std::decay_t<decltype(pin)>;
        if constexpr (std::is_same_v<T, dbId<_dbBTerm>>) {
          return std::variant<dbBTerm*, dbITerm*>(
              (dbBTerm*) block->bterm_tbl_->getPtr(pin));
        } else if constexpr (std::is_same_v<T, dbId<_dbITerm>>) {
          return std::variant<dbBTerm*, dbITerm*>(
              (dbITerm*) block->iterm_tbl_->getPtr(pin));
        } else {
          static_assert(always_false_v<T>, "non-exhaustive visitor!");
        }
      },
      scan_pin->pin_);
}

void dbScanPin::setPin(dbBTerm* bterm)
{
  _dbScanPin* scan_pin = (_dbScanPin*) this;
  scan_pin->pin_.emplace<dbId<_dbBTerm>>(((_dbBTerm*) bterm)->getId());
}

void dbScanPin::setPin(dbITerm* iterm)
{
  _dbScanPin* scan_pin = (_dbScanPin*) this;
  scan_pin->pin_.emplace<dbId<_dbITerm>>(((_dbITerm*) iterm)->getId());
}

dbScanPin* dbScanPin::create(dbDft* dft, dbBTerm* bterm)
{
  _dbDft* obj = (_dbDft*) dft;
  _dbScanPin* scan_pin = (_dbScanPin*) obj->scan_pins_->create();
  ((dbScanPin*) scan_pin)->setPin(bterm);
  return (dbScanPin*) scan_pin;
}

dbScanPin* dbScanPin::create(dbDft* dft, dbITerm* iterm)
{
  _dbDft* obj = (_dbDft*) dft;
  _dbScanPin* scan_pin = (_dbScanPin*) obj->scan_pins_->create();
  ((dbScanPin*) scan_pin)->setPin(iterm);
  return (dbScanPin*) scan_pin;
}

void dbScanPin::destroy(dbScanPin* scan_pin_)
{
  if (scan_pin_ == nullptr) {
    return;
  }

  _dbScanPin* scan_pin = (_dbScanPin*) scan_pin_;
  _dbDft* dft = (_dbDft*) scan_pin->getOwner();
  _dbBlock* block = (_dbBlock*) dft->getOwner();
  const uint32_t oid = scan_pin->getOID();
  utl::Logger* logger = scan_pin->getImpl()->getLogger();

  // A scan pin is shared: chains and scan insts hold ids into the dft's pin
  // table. Dropping one out from under them would leave dangling ids, so
  // refuse and let the caller clear the reference first.
  for (dbScanChain* chain : ((dbDft*) dft)->getScanChains()) {
    _dbScanChain* scan_chain = (_dbScanChain*) chain;
    if (scan_chain->scan_in_ == oid || scan_chain->scan_out_ == oid
        || scan_chain->scan_enable_ == oid || scan_chain->test_mode_ == oid) {
      logger->error(utl::ODB,
                    564,
                    "Can't destroy scan pin still referenced by scan chain {}",
                    scan_chain->name_);
    }
  }

  for (dbScanInst* scan_inst_ :
       dbSet<dbScanInst>((dbObject*) block, block->scan_inst_tbl_)) {
    _dbScanInst* scan_inst = (_dbScanInst*) scan_inst_;
    if (scan_inst->access_pins_.first == oid
        || scan_inst->access_pins_.second == oid
        || scan_inst->scan_enable_ == oid) {
      logger->error(
          utl::ODB,
          565,
          "Can't destroy scan pin still referenced by the scan inst of {}",
          scan_inst_->getInst()->getName());
    }
  }

  dft->scan_pins_->destroy(scan_pin);
}

// User Code End dbScanPinPublicMethods
}  // namespace odb
   // Generator Code End Cpp
