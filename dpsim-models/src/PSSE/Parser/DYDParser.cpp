/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *********************************************************************************/

#include "DYDParser.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string_view>

namespace CPS::PSSE::detail {
namespace {

bool isSpace(char c) noexcept {
  return std::isspace(static_cast<unsigned char>(c)) != 0;
}

bool isBaseNumChar(char c) noexcept {
  return std::isdigit(static_cast<unsigned char>(c)) != 0 || c == '+' ||
         c == '-' || c == '.' || c == 'e' || c == 'E' || c == 'd' || c == 'D';
}

/// Fast zero-allocation parser for PSLF DYD headers:
/// MODEL BUS "NAME" BASE "ID" : TAIL
bool parseDydHeader(std::string_view s, std::string &modelOut,
                    std::string &busOut, std::string &nameOut,
                    std::string &baseOut, std::string &idOut,
                    std::string &tailOut) {
  std::size_t i = 0;
  const std::size_t n = s.size();
  while (i < n && isSpace(s[i]))
    ++i;
  if (i >= n || !std::isalpha(static_cast<unsigned char>(s[i])))
    return false;
  const std::size_t m0 = i++;
  while (i < n &&
         (std::isalnum(static_cast<unsigned char>(s[i])) || s[i] == '_'))
    ++i;
  const std::size_t m1 = i;

  const auto requireSpace = [&]() -> bool {
    const std::size_t start = i;
    while (i < n && isSpace(s[i]))
      ++i;
    return i > start;
  };
  const auto readQuoted = [&](std::string &dest) -> bool {
    if (i >= n || s[i] != '"')
      return false;
    ++i;
    const std::size_t q0 = i;
    while (i < n && s[i] != '"')
      ++i;
    if (i >= n)
      return false;
    dest.assign(s.substr(q0, i - q0));
    ++i;
    return true;
  };

  if (!requireSpace())
    return false;
  const std::size_t b0 = i;
  if (i < n && s[i] == '-')
    ++i;
  const std::size_t bd0 = i;
  while (i < n && std::isdigit(static_cast<unsigned char>(s[i])))
    ++i;
  if (i == bd0)
    return false;
  const std::size_t b1 = i;

  if (!requireSpace() || !readQuoted(nameOut) || !requireSpace())
    return false;
  const std::size_t v0 = i;
  while (i < n && isBaseNumChar(s[i]))
    ++i;
  if (i == v0)
    return false;
  const std::size_t v1 = i;

  if (!requireSpace() || !readQuoted(idOut))
    return false;
  while (i < n && isSpace(s[i]))
    ++i;
  if (i >= n || s[i] != ':')
    return false;
  ++i;
  while (i < n && isSpace(s[i]))
    ++i;

  modelOut.assign(s.substr(m0, m1 - m0));
  busOut.assign(s.substr(b0, b1 - b0));
  baseOut.assign(s.substr(v0, v1 - v0));
  tailOut.assign(s.substr(i));
  return true;
}

} // namespace

DydCase parseDydFile(const std::string &fileName, ParseDiagnostics &diag) {
  DydCase out;
  std::ifstream in(fileName);
  if (!in)
    throw std::runtime_error("PSSE Reader: cannot open PSLF DYD file: " +
                             fileName);

  enum class Section { None, LoadCharacteristics, GeneratorModels };
  Section section = Section::None;
  std::string line;
  std::string rawModel, rawBus, rawName, rawBase, rawId, tail;
  std::size_t lineNo = 0;
  while (std::getline(in, line)) {
    ++lineNo;
    const auto t = trim(line);
    if (t.empty())
      continue;
    if (t[0] == '#') {
      const auto heading = upper(t);
      if (heading.find("LOAD CHARACTERISTIC MODELS") != std::string::npos)
        section = Section::LoadCharacteristics;
      else if (heading.find("GENERATOR MODELS") != std::string::npos ||
               heading.find("LIST OF OUT OF SERVICE MODELS") !=
                   std::string::npos)
        section = Section::GeneratorModels;
      else if (heading.find("MODELS") != std::string::npos)
        section = Section::None;
      continue;
    }
    const auto u = upper(t);
    if (u == "MODELS" || u == "LODREP" ||
        u.find("LIST OF OUT OF SERVICE MODELS") != std::string::npos)
      continue;

    if (!parseDydHeader(t, rawModel, rawBus, rawName, rawBase, rawId, tail))
      continue; // DYD section delimiters and non-record metadata

    const std::string model = upper(rawModel);
    const int bus = integer(rawBus, fileName);
    const std::string objectName = trim(rawName);
    const double modelBaseMVA = number(rawBase, fileName);
    const std::string id = trim(rawId);
    const bool hasParameterBlock = tail.find("#9") != std::string::npos;
    std::string parameterText = tail;
    if (hasParameterBlock)
      parameterText = tail.substr(tail.find("#9") + 2);
    auto tokens = tokenizeRecord(parameterText);
    double effectiveBaseMVA = modelBaseMVA;
    for (const auto &tok : tokens) {
      const auto eq = tok.find('=');
      if (eq != std::string::npos && upper(tok.substr(0, eq)) == "MVA")
        effectiveBaseMVA =
            number(tok.substr(eq + 1), fileName + ":" + std::to_string(lineNo));
    }
    auto parameters =
        numericTail(tokens, 0, fileName + ":" + std::to_string(lineNo));
    // The #9 marker distinguishes an in-service record from PSLF's separate
    // out-of-service listing (': 0'). A zero model MVA base is not a service
    // flag; generator records may legitimately fall back to RAW MBASE.
    const bool inService = hasParameterBlock;

    if (section == Section::LoadCharacteristics) {
      DydLoadModelData x;
      x.model = model;
      x.bus = bus;
      x.loadName = objectName;
      x.modelBaseMVA = effectiveBaseMVA;
      x.id = id;
      x.parameters = inService ? std::move(parameters) : std::vector<double>{};
      x.inService = inService;
      x.sourceLine = lineNo;
      if (diag.recordSourceEntries)
        diag.report.push_back(
            {"source", x.bus, x.id, x.model, x.loadName, "DYD", fileName,
             x.sourceLine,
             x.inService
                 ? "Load-characteristic model parsed; native dynamic-load "
                   "mapping must explicitly choose a replacement"
                 : "Load-characteristic model listed without #9 parameter "
                   "block; retained as out of service"});
      out.loadModels.push_back(std::move(x));
      continue;
    }

    if (section != Section::GeneratorModels) {
      DydModelData x;
      x.model = model;
      x.bus = bus;
      x.machineName = objectName;
      x.modelBaseMVA = effectiveBaseMVA;
      x.id = id;
      x.parameters = inService ? std::move(parameters) : std::vector<double>{};
      x.inService = inService;
      x.sourceSection = "Unrecognized DYD section";
      x.sourceLine = lineNo;
      const std::string message =
          "DYD record " + model + " at " + fileName + ":" +
          std::to_string(lineNo) +
          " is outside a recognized Load Characteristic Models or Generator "
          "Models section; it is retained as unassigned and active records "
          "block dynamic construction";
      diag.warnings.push_back(message);
      diag.report.push_back({"warning", bus, id, model, objectName, "DYD",
                             fileName, lineNo, message});
      out.unassigned.push_back(std::move(x));
      continue;
    }

    DydModelData x;
    x.model = model;
    x.bus = bus;
    x.machineName = objectName;
    x.modelBaseMVA = effectiveBaseMVA;
    x.id = id;
    x.parameters = inService ? std::move(parameters) : std::vector<double>{};
    x.inService = inService;
    x.sourceSection = "Generator Models";
    x.sourceLine = lineNo;
    if (x.parameters.empty() && x.inService)
      diag.warnings.push_back(
          "DYD " + x.model + " at bus " + std::to_string(x.bus) +
          " has an empty numeric #9 parameter block (line " +
          std::to_string(lineNo) + ").");
    if (diag.recordSourceEntries)
      diag.report.push_back(
          {"source", x.bus, x.id, x.model, "", "DYD", fileName, x.sourceLine,
           x.inService ? "Generator dynamic model record parsed and in service"
                       : "Generator model listed without #9 parameter block; "
                         "retained as out of service"});
    out.models.push_back(std::move(x));
  }
  return out;
}

} // namespace CPS::PSSE::detail
