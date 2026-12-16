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
#include <map>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <unordered_set>

namespace CPS::PSSE::detail {

DydCase parseDydFile(const std::string &fileName, ParseDiagnostics &diag) {
  DydCase out;
  std::ifstream in(fileName);
  if (!in)
    throw std::runtime_error("PSSE Reader: cannot open PSLF DYD file: " +
                             fileName);

  enum class Section { None, LoadCharacteristics, GeneratorModels };
  Section section = Section::None;
  // DYD's header carries model, bus, quoted name, model base, quoted ID,
  // then ':' and an optional #9 parameter marker. The section is material:
  // WLWSCC/BLWSCC load-characteristic records must never be treated as
  // generator controllers merely because their bus and ID coincide.
  const std::regex prefix(
      R"REGEX(^\s*([A-Za-z][A-Za-z0-9_]*)\s+(-?\d+)\s+"([^"]*)"\s+([+\-0-9.eEdD]+)\s+"([^"]*)"\s*:\s*(.*)$)REGEX");
  std::string line;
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
    if (upper(t) == "MODELS")
      continue;
    if (upper(t) == "LODREP")
      continue;
    if (upper(t).find("LIST OF OUT OF SERVICE MODELS") != std::string::npos)
      continue;

    std::smatch m;
    if (!std::regex_match(t, m, prefix))
      continue; // DYD section delimiters and non-record metadata

    const std::string model = upper(m[1].str());
    const int bus = integer(m[2].str(), fileName);
    const std::string objectName = trim(m[3].str());
    const double modelBaseMVA = number(m[4].str(), fileName);
    const std::string id = trim(m[5].str());
    const std::string tail = m[6].str();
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
      diag.report.push_back(
          {"source", x.bus, x.id, x.model, x.loadName, "DYD", fileName,
           x.sourceLine,
           x.inService
               ? "Load-characteristic model parsed; native dynamic-load "
                 "mapping must explicitly choose a replacement"
               : "Load-characteristic model listed without #9 parameter block; "
                 "retained as out of service"});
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
