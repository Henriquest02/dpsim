/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *********************************************************************************/

#pragma once

#include <dpsim-models/PSSE/Reader.h>

#include <cstddef>
#include <string>
#include <vector>

/// Internal helpers shared by the RAW, DYR and DYD parsers. Not installed and
/// not part of the public DPSim API.
namespace CPS::PSSE::detail {

/// Diagnostics collected while parsing. A single instance is shared by the RAW,
/// DYR and DYD parsers so that warning and provenance order is preserved.
struct ParseDiagnostics {
  bool recordSourceEntries = true;
  std::vector<std::string> warnings;
  std::vector<ReaderReportEntry> report;
};

std::string trim(std::string s);
std::string upper(std::string s);
std::vector<std::string> splitCsv(const std::string &line);
std::string stripSlashComment(const std::string &line);
double number(const std::string &raw, const std::string &context);
int integer(const std::string &s, const std::string &context);
std::vector<std::string> tokenizeRecord(const std::string &record);
std::vector<double> numericTail(const std::vector<std::string> &tokens,
                                std::size_t begin, const std::string &context);
/// Canonical RAW section name that follows a `BEGIN <name> DATA` marker.
std::string sectionAfterBegin(const std::string &line);

} // namespace CPS::PSSE::detail
