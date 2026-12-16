/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *********************************************************************************/

#pragma once

#include "ParserUtils.h"

#include <string>
#include <vector>

namespace CPS::PSSE::detail {

/// Parse a PSS/E DYR file into raw model records (bus, model, ID, numeric
/// parameters). Resolution against RAW generators/loads is done by the Reader.
std::vector<DynamicModelData> parseDyrFile(const std::string &fileName,
                                           ParseDiagnostics &diag);

} // namespace CPS::PSSE::detail
