/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *********************************************************************************/

#pragma once

#include "ParserUtils.h"

#include <string>
#include <vector>

namespace CPS::PSSE::detail {

/// PSLF DYD records, separated by section. Only the Generator Models section
/// feeds the generator resolver.
struct DydCase {
  std::vector<DydModelData> models;
  std::vector<DydLoadModelData> loadModels;
  std::vector<DydModelData> unassigned;
};

DydCase parseDydFile(const std::string &fileName, ParseDiagnostics &diag);

} // namespace CPS::PSSE::detail
