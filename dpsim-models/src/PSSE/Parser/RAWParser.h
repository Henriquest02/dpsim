/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *********************************************************************************/

#pragma once

#include "ParserUtils.h"

#include <string>
#include <vector>

namespace CPS::PSSE::detail {

/// Static network data read from a PSS/E RAW file, in source-file units.
struct RawCase {
  double baseMVA = 100.0;
  double frequencyHz = 60.0;
  int version = 0;
  std::vector<BusData> buses;
  std::vector<LoadData> loads;
  std::vector<FixedShuntData> fixedShunts;
  std::vector<GeneratorData> generators;
  std::vector<BranchData> branches;
  std::vector<TransformerData> transformers;
  std::vector<ThreeWindingTransformerData> threeWindingTransformers;
};

/// Parse a PSS/E RAW file (v33 field layout). Throws std::runtime_error on
/// malformed input. Warnings and provenance entries are appended to `diag`.
RawCase parseRawFile(const std::string &fileName,
                     UnsupportedSectionPolicy unsupportedPolicy,
                     ParseDiagnostics &diag);

} // namespace CPS::PSSE::detail
