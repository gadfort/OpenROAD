// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2022-2025, The OpenROAD Authors

// Generator Code Begin Header
#pragma once

#include <cstdint>
#include <variant>

#include "dbBTerm.h"
#include "dbCore.h"
#include "dbITerm.h"
#include "odb/dbId.h"

namespace odb {
class dbIStream;
class dbOStream;
class _dbDatabase;
// User Code Begin Classes
class _dbDft;
// User Code End Classes

class _dbScanPin : public _dbObject
{
 public:
  _dbScanPin(_dbDatabase*);

  bool operator==(const _dbScanPin& rhs) const;
  bool operator!=(const _dbScanPin& rhs) const { return !operator==(rhs); }
  bool operator<(const _dbScanPin& rhs) const;
  void collectMemInfo(MemInfo& info);
  // User Code Begin Methods
  // Destroys the scan pin `pin_id` owned by `dft`, without checking whether
  // anything still refers to it. Every dbScanPin is created fresh by the
  // setter that stores it, so a pin belongs to exactly one dbScanChain or
  // dbScanInst field and is released when that owner is destroyed. Does
  // nothing when pin_id is 0.
  //
  // dbScanPin::destroy() is the checked entry point for callers that are not
  // already removing the referring object.
  static void destroy(_dbDft* dft, dbId<_dbScanPin> pin_id);
  // User Code End Methods

  std::variant<dbId<_dbBTerm>, dbId<_dbITerm>> pin_;
};
dbIStream& operator>>(dbIStream& stream, _dbScanPin& obj);
dbOStream& operator<<(dbOStream& stream, const _dbScanPin& obj);
}  // namespace odb
   // Generator Code End Header
