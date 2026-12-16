/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *********************************************************************************/

#include "DYRParser.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <unordered_set>

namespace CPS::PSSE::detail {

std::vector<DynamicModelData> parseDyrFile(const std::string &fileName,
                                           ParseDiagnostics &diag) {
  std::vector<DynamicModelData> out;
  std::ifstream in(fileName);
  if (!in)
    throw std::runtime_error("PSSE Reader: cannot open DYR file: " + fileName);

  std::string line, record;
  std::size_t lineNo = 0, recordLine = 0;
  // PSS/E records normally quote the model and machine ID, but valid exports
  // from other tools may leave either token unquoted. The tokenizer below is
  // the authority for the full record; this expression only detects whether
  // text after a slash begins another record on the same physical line.
  const std::regex recordStart(
      R"(^\s*[+-]?\d+(?:\s*,\s*|\s+)(?:'[^']*'|[^,\s/]+)(?:\s*,\s*|\s+)(?:'[^']*'|[^,\s/]+)(?:\s|,|$))");
  const auto parseRecord = [&](const std::string &text,
                               std::size_t sourceLine) {
    const auto tokens = tokenizeRecord(text);
    if (tokens.size() < 3)
      throw std::runtime_error("Malformed DYR record at " + fileName + ":" +
                               std::to_string(sourceLine));
    DynamicModelData model;
    model.bus = integer(tokens[0], fileName + ":" + std::to_string(sourceLine));
    model.model = upper(tokens[1]);
    model.id = tokens[2];
    model.sourceLine = sourceLine;
    model.parameters =
        numericTail(tokens, 3, fileName + ":" + std::to_string(sourceLine));
    diag.report.push_back({"source", model.bus, model.id, model.model, "",
                           "DYR", fileName, model.sourceLine,
                           "Dynamic model record parsed"});
    out.push_back(std::move(model));
  };

  while (std::getline(in, line)) {
    ++lineNo;
    const std::string trimmedLine = trim(line);
    if (trimmedLine.empty())
      continue;
    // A free-form comment can itself contain a slash (for example,
    // "Note: 50/60 Hz"). When no record is active, only a valid
    // bus/model/ID prefix may start a DYR record. Do this before searching
    // for '/' so comment text is never passed to parseRecord(). An active
    // record still accepts ordinary multiline continuation text.
    if (record.empty() && !std::regex_search(trimmedLine, recordStart))
      continue;

    std::size_t cursor = 0;
    while (cursor < line.size()) {
      bool quoted = false;
      std::size_t slash = std::string::npos;
      for (std::size_t i = cursor; i < line.size(); ++i) {
        if (line[i] == '\'') {
          if (quoted && i + 1 < line.size() && line[i + 1] == '\'') {
            ++i;
            continue;
          }
          quoted = !quoted;
        }
        if (line[i] == '/' && !quoted) {
          slash = i;
          break;
        }
      }

      if (slash == std::string::npos) {
        const std::string tail = line.substr(cursor);
        const std::string trimmedTail = trim(tail);
        if (!trimmedTail.empty()) {
          // A DYR continuation line belongs to the active, unterminated
          // record. When no record is active, only a valid bus/model/ID
          // prefix can begin one; free-form comments between records must
          // not become a phantom record that fails at EOF.
          if (record.empty()) {
            if (!std::regex_search(trimmedTail, recordStart))
              break;
            recordLine = lineNo;
          }
          record += " " + tail;
        }
        break;
      }

      const std::string segment = line.substr(cursor, slash - cursor);
      if (!trim(segment).empty()) {
        if (record.empty())
          recordLine = lineNo;
        record += " " + segment;
      }
      if (!trim(record).empty())
        parseRecord(record, recordLine);
      record.clear();
      cursor = slash + 1;

      // The material after a completed record is either another DYR record
      // (some tools place several on one physical line) or a comment. Only
      // continue when a valid bus/model/ID prefix is present. In particular,
      // do not scan slashes inside a trailing comment as additional record
      // delimiters.
      const std::string remaining = line.substr(cursor);
      if (trim(remaining).empty() || !std::regex_search(remaining, recordStart))
        break;
      recordLine = lineNo;
    }
  }

  if (!trim(record).empty())
    throw std::runtime_error("Unterminated DYR record (missing '/') at " +
                             fileName + ":" + std::to_string(recordLine));
  return out;
}

} // namespace CPS::PSSE::detail
