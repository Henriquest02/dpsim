/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *********************************************************************************/

#include "ParserUtils.h"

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

std::string trim(std::string s) {
  const auto first = s.find_first_not_of(" \t\r\n");
  if (first == std::string::npos)
    return {};
  const auto last = s.find_last_not_of(" \t\r\n");
  return s.substr(first, last - first + 1);
}

std::string upper(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
    return static_cast<char>(std::toupper(c));
  });
  return s;
}

std::vector<std::string> splitCsv(const std::string &line) {
  std::vector<std::string> fields;
  fields.reserve(20);
  std::string field;
  bool quoted = false;
  for (std::size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (c == '\'') {
      if (quoted && i + 1 < line.size() && line[i + 1] == '\'') {
        field.push_back('\'');
        ++i;
      } else {
        quoted = !quoted;
      }
    } else if (c == ',' && !quoted) {
      fields.push_back(trim(field));
      field.clear();
    } else {
      field.push_back(c);
    }
  }
  fields.push_back(trim(field));
  return fields;
}

std::string stripSlashComment(const std::string &line) {
  bool quoted = false;
  for (std::size_t i = 0; i < line.size(); ++i) {
    if (line[i] == '\'') {
      if (quoted && i + 1 < line.size() && line[i + 1] == '\'') {
        ++i; // escaped apostrophe inside a quoted field
        continue;
      }
      quoted = !quoted;
    }
    if (line[i] == '/' && !quoted)
      return line.substr(0, i);
  }
  return line;
}

double number(const std::string &raw, const std::string &context) {
  std::string s = trim(raw);
  if (s.empty())
    throw std::runtime_error("Missing numeric field in " + context);
  std::replace(s.begin(), s.end(), 'D', 'E');
  std::replace(s.begin(), s.end(), 'd', 'e');
  char *end = nullptr;
  const double v = std::strtod(s.c_str(), &end);
  if (end == s.c_str() || *end != '\0' || !std::isfinite(v))
    throw std::runtime_error("Invalid numeric value '" + raw + "' in " +
                             context);
  return v;
}

int integer(const std::string &s, const std::string &context) {
  const double v = number(s, context);
  const double rounded = std::round(v);
  if (std::abs(v - rounded) > 1e-9 ||
      rounded < static_cast<double>(std::numeric_limits<int>::min()) ||
      rounded > static_cast<double>(std::numeric_limits<int>::max()))
    throw std::runtime_error("Expected an in-range integer, received '" + s +
                             "' in " + context);
  return static_cast<int>(rounded);
}

std::vector<std::string> tokenizeRecord(const std::string &record) {
  std::vector<std::string> out;
  out.reserve(24);
  std::string token;
  bool quoted = false;
  for (std::size_t i = 0; i < record.size(); ++i) {
    const char c = record[i];
    if (c == '\'') {
      if (quoted && i + 1 < record.size() && record[i + 1] == '\'') {
        token.push_back('\'');
        ++i;
      } else {
        quoted = !quoted;
        if (!quoted) {
          out.push_back(token);
          token.clear();
        }
      }
    } else if (!quoted &&
               (std::isspace(static_cast<unsigned char>(c)) || c == ',')) {
      if (!token.empty()) {
        out.push_back(token);
        token.clear();
      }
    } else {
      token.push_back(c);
    }
  }
  if (!token.empty())
    out.push_back(token);
  return out;
}

std::string sectionAfterBegin(const std::string &line) {
  const auto u = upper(line);
  const auto p = u.find("BEGIN ");
  if (p == std::string::npos)
    return {};
  auto result = trim(u.substr(p + 6));
  const auto end = result.find(" DATA");
  if (end != std::string::npos)
    result = result.substr(0, end);
  result = trim(result);
  // PSS/E exports commonly call this section "AREA DATA", while the
  // section-order table and the records it contains use AREA INTERCHANGE.
  if (result == "AREA")
    result = "AREA INTERCHANGE";
  else if (result == "VSC DC LINE")
    result = "VSC DC";
  else if (result == "FACTS DEVICE")
    result = "FACTS CONTROL DEVICE";
  else if (result == "GNE")
    result = "GNE DEVICE";
  return result;
}

std::vector<double> numericTail(const std::vector<std::string> &tokens,
                                std::size_t begin, const std::string &context) {
  std::vector<double> values;
  if (tokens.size() > begin)
    values.reserve(tokens.size() - begin);
  for (std::size_t i = begin; i < tokens.size(); ++i) {
    const auto eq = tokens[i].find('=');
    const std::string value =
        (eq == std::string::npos) ? tokens[i] : tokens[i].substr(eq + 1);
    if (value.empty())
      continue;
    // PSLF DYD may annotate a record with mva=<base>; the base is exposed
    // separately as modelBaseMVA and must not shift the model parameter list.
    if (eq != std::string::npos && upper(tokens[i].substr(0, eq)) == "MVA")
      continue;
    char *end = nullptr;
    std::string v = value;
    std::replace(v.begin(), v.end(), 'D', 'E');
    std::replace(v.begin(), v.end(), 'd', 'e');
    const double d = std::strtod(v.c_str(), &end);
    if (end != v.c_str() && *end == '\0' && std::isfinite(d))
      values.push_back(d);
    else if (eq == std::string::npos)
      throw std::runtime_error("Non-numeric parameter '" + tokens[i] + "' in " +
                               context);
  }
  return values;
}

} // namespace CPS::PSSE::detail
