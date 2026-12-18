/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *********************************************************************************/

#include "RAWParser.h"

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

RawCase parseRawFile(const std::string &fileName,
                     UnsupportedSectionPolicy unsupportedPolicy,
                     ParseDiagnostics &diag) {
  RawCase out;
  std::ifstream in(fileName);
  if (!in)
    throw std::runtime_error("PSSE Reader: cannot open RAW file: " + fileName);
  std::string line;
  if (!std::getline(in, line))
    throw std::runtime_error("PSSE Reader: empty RAW file: " + fileName);
  std::size_t lineNo = 1;
  auto header = splitCsv(stripSlashComment(line));
  if (header.size() < 3)
    throw std::runtime_error("PSSE Reader: invalid RAW header in " + fileName);
  out.baseMVA = number(header[1], "RAW system base MVA");
  out.version = integer(header[2], "RAW version");
  if (header.size() > 5 && !trim(header[5]).empty())
    out.frequencyHz = number(header[5], "RAW frequency");
  if (out.baseMVA <= 0.0 || out.frequencyHz <= 0.0)
    throw std::runtime_error(
        "PSSE Reader: system base MVA and frequency must be positive");
  if (out.version != 33)
    diag.warnings.push_back(
        "RAW version " + std::to_string(out.version) +
        " detected. Parser was audited against the supplied v33 cases; check "
        "field layouts before using another version.");

  // PSS/E RAW permits zero, one or two title lines. Do not blindly skip two
  // non-empty lines: supplied cases can omit titles. The BUS parser below
  // bounds title recognition and handles numeric titles separately.
  bool busDataStarted = false;
  std::size_t busTitleLinesSeen = 0;
  bool sectionEndedOnPreviousLine = false;
  std::string section = "BUS";
  std::string ctx = fileName + ":BUS";
  std::unordered_set<std::string> reportedUnsupportedSections;
  while (std::getline(in, line)) {
    ++lineNo;
    const std::string t = trim(line);
    if (t.empty())
      continue;
    const std::string u = upper(t);
    static const std::vector<std::string> rawSectionOrder = {
        "BUS",
        "LOAD",
        "FIXED SHUNT",
        "GENERATOR",
        "BRANCH",
        "TRANSFORMER",
        "AREA INTERCHANGE",
        "TWO-TERMINAL DC",
        "VSC DC",
        "IMPEDANCE CORRECTION",
        "MULTI-TERMINAL DC",
        "MULTI-SECTION LINE",
        "ZONE",
        "INTER-AREA TRANSFER",
        "OWNER",
        "FACTS CONTROL DEVICE",
        "SWITCHED SHUNT",
        "GNE DEVICE",
        "INDUCTION MACHINE",
        "SUBSTATION"};
    const std::string beginSection = sectionAfterBegin(t);
    if (!beginSection.empty()) {
      section = beginSection;
      ctx = fileName + ":" + section;
      sectionEndedOnPreviousLine = false;
      continue;
    }
    if (u.find("END OF ") != std::string::npos) {
      const auto current =
          std::find(rawSectionOrder.begin(), rawSectionOrder.end(), section);
      if (current != rawSectionOrder.end() &&
          std::next(current) != rawSectionOrder.end())
        section = *std::next(current);
      else
        section = "END";
      ctx = fileName + ":" + section;
      sectionEndedOnPreviousLine = true;
      continue;
    }
    if (t == "Q" || t == "q" || t.rfind("Q ", 0) == 0 || t.rfind("q ", 0) == 0)
      break; // PSS/E end-of-file record
    const auto slash = t.find('/');
    const std::string beforeSlash =
        trim(slash == std::string::npos ? t : t.substr(0, slash));
    if (beforeSlash == "0") {
      if (!sectionEndedOnPreviousLine) {
        const auto current =
            std::find(rawSectionOrder.begin(), rawSectionOrder.end(), section);
        if (current != rawSectionOrder.end() &&
            std::next(current) != rawSectionOrder.end())
          section = *std::next(current);
        else
          section = "END";
        ctx = fileName + ":" + section;
      }
      sectionEndedOnPreviousLine = false;
      continue;
    }
    sectionEndedOnPreviousLine = false;
    const auto f = splitCsv(stripSlashComment(line));
    if (f.empty() || f[0].empty())
      continue;

    if (section == "BUS") {
      // PSS/E permits up to two free-form title lines. A title may itself
      // begin with an integer (for example "2026, TEXAS SYNTHETIC GRID"), so
      // a numeric first field alone is not enough to classify a BUS record.
      // A standards-conforming BUS record has a quoted name field; use that
      // distinction only while the two title slots remain. Once bus data
      // starts, malformed rows are always rejected.
      int parsedBusNumber = 0;
      try {
        parsedBusNumber = integer(f[0], ctx);
      } catch (const std::exception &) {
        if (!busDataStarted && busTitleLinesSeen < 2) {
          ++busTitleLinesSeen;
          continue;
        }
        throw std::runtime_error(
            "Unexpected non-numeric line before BUS data in " + ctx +
            " at line " + std::to_string(lineNo));
      }

      bool secondFieldQuoted = false;
      const std::string rawDataLine = stripSlashComment(line);
      const auto firstComma = rawDataLine.find(',');
      if (firstComma != std::string::npos) {
        const auto secondFieldStart =
            rawDataLine.find_first_not_of(" \t", firstComma + 1);
        secondFieldQuoted = secondFieldStart != std::string::npos &&
                            rawDataLine[secondFieldStart] == '\'';
      }
      if (f.size() < 9) {
        const bool numericTitleLine =
            !busDataStarted && busTitleLinesSeen < 2 && !secondFieldQuoted;
        if (numericTitleLine) {
          ++busTitleLinesSeen;
          continue;
        }
        throw std::runtime_error(
            "Malformed BUS record (expected at least 9 fields) in " + ctx +
            " at line " + std::to_string(lineNo));
      }
      busDataStarted = true;
      BusData b;
      b.number = parsedBusNumber;
      b.name = f[1];
      b.baseKV = number(f[2], ctx);
      b.type = integer(f[3], ctx);
      b.area = integer(f[4], ctx);
      b.zone = integer(f[5], ctx);
      b.owner = integer(f[6], ctx);
      b.vmPu = number(f[7], ctx);
      b.vaDeg = number(f[8], ctx);
      if (diag.recordSourceEntries)
        diag.report.push_back(
            {"source", b.number, "", "BUS", b.name, "RAW", fileName, lineNo,
             "Static bus record parsed; BASKV is retained in kV"});
      out.buses.push_back(std::move(b));
    } else if (section == "LOAD") {
      if (f.size() < 7)
        throw std::runtime_error("Malformed LOAD record in " + ctx);
      LoadData x;
      x.bus = integer(f[0], ctx);
      x.id = f[1];
      x.status = integer(f[2], ctx);
      x.area = integer(f[3], ctx);
      x.zone = integer(f[4], ctx);
      x.pMW = number(f[5], ctx);
      x.qMvar = number(f[6], ctx);
      if (f.size() > 7)
        x.ipMW = number(f[7], ctx);
      if (f.size() > 8)
        x.iqMvar = number(f[8], ctx);
      if (f.size() > 9)
        x.ypMW = number(f[9], ctx);
      if (f.size() > 10)
        x.yqMvar = number(f[10], ctx);
      if (diag.recordSourceEntries)
        diag.report.push_back(
            {"source", x.bus, x.id, "LOAD",
             std::to_string(x.pMW) + " MW / " + std::to_string(x.qMvar) +
                 " Mvar",
             "RAW", fileName, lineNo,
             x.status ? "In-service load" : "Out-of-service load retained"});
      out.loads.push_back(std::move(x));
    } else if (section == "FIXED SHUNT") {
      if (f.size() < 5)
        throw std::runtime_error("Malformed FIXED SHUNT record in " + ctx);
      FixedShuntData x;
      x.bus = integer(f[0], ctx);
      x.id = f[1];
      x.status = integer(f[2], ctx);
      x.gMW = number(f[3], ctx);
      x.bMvar = number(f[4], ctx);
      if (diag.recordSourceEntries)
        diag.report.push_back(
            {"source", x.bus, x.id, "FIXED SHUNT",
             std::to_string(x.gMW) + " MW / " + std::to_string(x.bMvar) +
                 " Mvar at 1 pu",
             "RAW", fileName, lineNo,
             x.status ? "In-service shunt" : "Out-of-service shunt retained"});
      out.fixedShunts.push_back(std::move(x));
    } else if (section == "GENERATOR") {
      if (f.size() < 16)
        throw std::runtime_error("Malformed GENERATOR record in " + ctx);
      GeneratorData x;
      x.bus = integer(f[0], ctx);
      x.id = f[1];
      x.pMW = number(f[2], ctx);
      x.qMvar = number(f[3], ctx);
      x.qmaxMvar = number(f[4], ctx);
      x.qminMvar = number(f[5], ctx);
      x.vsPu = number(f[6], ctx);
      x.regulatedBus = integer(f[7], ctx);
      x.mbaseMVA = number(f[8], ctx);
      x.zrPu = number(f[9], ctx);
      x.zxPu = number(f[10], ctx);
      x.rtPu = number(f[11], ctx);
      x.xtPu = number(f[12], ctx);
      if (f.size() > 13 && !f[13].empty())
        x.generatorTapRatio = number(f[13], ctx);
      x.status = integer(f[14], ctx);
      if (f.size() > 15 && !f[15].empty())
        x.reactiveParticipationPercent = number(f[15], ctx);
      x.sourceLine = lineNo;
      if (f.size() > 16 && !f[16].empty())
        x.pmaxMW = number(f[16], ctx);
      if (f.size() > 17 && !f[17].empty())
        x.pminMW = number(f[17], ctx);
      if (diag.recordSourceEntries)
        diag.report.push_back(
            {"source", x.bus, x.id, "GENERATOR",
             std::to_string(x.pMW) + " MW / " + std::to_string(x.qMvar) +
                 " Mvar",
             "RAW", fileName, lineNo,
             x.status ? "In-service generator record"
                      : "Out-of-service generator record retained"});
      out.generators.push_back(std::move(x));
    } else if (section == "BRANCH") {
      if (f.size() < 6)
        throw std::runtime_error("Malformed BRANCH record in " + ctx);
      BranchData x;
      const int rawFromBus = integer(f[0], ctx);
      const int rawToBus = integer(f[1], ctx);
      x.fromBus = std::abs(rawFromBus);
      x.toBus = std::abs(rawToBus);
      x.id = f[2];
      x.rPu = number(f[3], ctx);
      x.xPu = number(f[4], ctx);
      x.bPu = number(f[5], ctx);
      if (f.size() > 6)
        x.rateAMVA = number(f[6], ctx);
      if (f.size() > 7)
        x.rateBMVA = number(f[7], ctx);
      if (f.size() > 8)
        x.rateCMVA = number(f[8], ctx);
      if (f.size() > 9)
        x.giPu = number(f[9], ctx);
      if (f.size() > 10)
        x.biPu = number(f[10], ctx);
      if (f.size() > 11)
        x.gjPu = number(f[11], ctx);
      if (f.size() > 12)
        x.bjPu = number(f[12], ctx);
      if (f.size() > 13)
        x.status = integer(f[13], ctx);
      if (diag.recordSourceEntries)
        diag.report.push_back(
            {"source", x.fromBus, x.id, "BRANCH",
             std::to_string(x.fromBus) + "-" + std::to_string(x.toBus), "RAW",
             fileName, lineNo,
             x.status ? "In-service branch; R/X/B retained in pu"
                      : "Out-of-service branch retained"});
      out.branches.push_back(std::move(x));
    } else if (section == "TRANSFORMER") {
      // A two-winding PSS/E transformer is a four-record block. Three-winding
      // transformers are rejected rather than being silently misread.
      if (f.size() < 12)
        throw std::runtime_error("Malformed TRANSFORMER header in " + ctx);
      TransformerData x;
      x.fromBus = std::abs(integer(f[0], ctx));
      x.toBus = std::abs(integer(f[1], ctx));
      x.thirdBus = std::abs(integer(f[2], ctx));
      x.id = f[3];
      x.cw = integer(f[4], ctx);
      x.cz = integer(f[5], ctx);
      x.cm = integer(f[6], ctx);
      x.mag1Pu = number(f[7], ctx);
      x.mag2Pu = number(f[8], ctx);
      x.name = f[10];
      x.status = integer(f[11], ctx);
      if (x.thirdBus != 0) {
        const std::size_t transformerLine = lineNo;
        std::string l2, l3, l4, l5;
        if (!std::getline(in, l2) || !std::getline(in, l3) ||
            !std::getline(in, l4) || !std::getline(in, l5))
          throw std::runtime_error(
              "Incomplete five-record three-winding transformer block in " +
              fileName);
        lineNo += 4;
        if (x.status == 0) {
          const std::string msg =
              "Out-of-service three-winding transformer " +
              std::to_string(x.fromBus) + "-" + std::to_string(x.toBus) + "-" +
              std::to_string(x.thirdBus) + " ID '" + x.id +
              "' (STAT=0) skipped during RAW parsing.";
          diag.warnings.push_back(msg);
          diag.report.push_back(
              {"warning", x.fromBus, x.id, "TRANSFORMER_3W",
               std::to_string(x.fromBus) + "-" + std::to_string(x.toBus) + "-" +
                   std::to_string(x.thirdBus),
               "RAW", fileName, transformerLine, msg});
          continue;
        }
        if (x.cw < 1 || x.cw > 3)
          throw std::runtime_error("Invalid 3W transformer CW=" +
                                   std::to_string(x.cw) + " in " + fileName);
        if (x.cz < 1 || x.cz > 3)
          throw std::runtime_error("Invalid 3W transformer CZ=" +
                                   std::to_string(x.cz) + " in " + fileName);
        if (x.cm < 1 || x.cm > 2)
          throw std::runtime_error("Invalid 3W transformer CM=" +
                                   std::to_string(x.cm) + " in " + fileName);
        auto z = splitCsv(stripSlashComment(l2));
        auto w1 = splitCsv(stripSlashComment(l3));
        auto w2 = splitCsv(stripSlashComment(l4));
        auto w3 = splitCsv(stripSlashComment(l5));
        if (z.size() < 9 || w1.size() < 3 || w2.size() < 3 || w3.size() < 3)
          throw std::runtime_error(
              "Malformed winding data in three-winding transformer " + x.id +
              " in " + fileName);
        ThreeWindingTransformerData t3;
        t3.fromBus = x.fromBus;
        t3.toBus = x.toBus;
        t3.thirdBus = x.thirdBus;
        t3.id = x.id;
        t3.name = x.name;
        t3.cw = x.cw;
        t3.cz = x.cz;
        t3.cm = x.cm;
        t3.mag1Pu = x.mag1Pu;
        t3.mag2Pu = x.mag2Pu;
        t3.status = x.status;
        t3.r12Pu = number(z[0], ctx);
        t3.x12Pu = number(z[1], ctx);
        t3.sbase12MVA = number(z[2], ctx);
        t3.r23Pu = number(z[3], ctx);
        t3.x23Pu = number(z[4], ctx);
        t3.sbase23MVA = number(z[5], ctx);
        t3.r31Pu = number(z[6], ctx);
        t3.x31Pu = number(z[7], ctx);
        t3.sbase31MVA = number(z[8], ctx);
        if (z.size() > 9 && !z[9].empty())
          t3.vmStarPu = number(z[9], ctx);
        if (z.size() > 10 && !z[10].empty())
          t3.anStarDeg = number(z[10], ctx);
        const auto parseWinding = [&](const std::vector<std::string> &w,
                                      double &windv, double &nomv, double &ang,
                                      int &cod, int &tab, double &cr,
                                      double &cx) {
          windv = number(w[0], ctx);
          nomv = number(w[1], ctx);
          ang = number(w[2], ctx);
          if (w.size() > 6 && !w[6].empty())
            cod = integer(w[6], ctx);
          if (w.size() > 13 && !w[13].empty())
            tab = integer(w[13], ctx);
          if (w.size() > 14 && !w[14].empty())
            cr = number(w[14], ctx);
          if (w.size() > 15 && !w[15].empty())
            cx = number(w[15], ctx);
        };
        parseWinding(w1, t3.winding1Pu, t3.nominal1KV, t3.angle1Deg,
                     t3.winding1ControlCode, t3.winding1TapTable,
                     t3.winding1LoadDropR, t3.winding1LoadDropX);
        parseWinding(w2, t3.winding2Pu, t3.nominal2KV, t3.angle2Deg,
                     t3.winding2ControlCode, t3.winding2TapTable,
                     t3.winding2LoadDropR, t3.winding2LoadDropX);
        parseWinding(w3, t3.winding3Pu, t3.nominal3KV, t3.angle3Deg,
                     t3.winding3ControlCode, t3.winding3TapTable,
                     t3.winding3LoadDropR, t3.winding3LoadDropX);
        t3.sourceLine = transformerLine;
        if (diag.recordSourceEntries)
          diag.report.push_back(
              {"source", t3.fromBus, t3.id, "TRANSFORMER_3W",
               std::to_string(t3.fromBus) + "-" + std::to_string(t3.toBus) +
                   "-" + std::to_string(t3.thirdBus),
               "RAW", fileName, transformerLine,
               "Three-winding transformer record parsed; star equivalent "
               "data retained"});
        out.threeWindingTransformers.push_back(std::move(t3));
        continue;
      }
      const std::size_t transformerLine = lineNo;
      std::string l2, l3, l4;
      if (!std::getline(in, l2) || !std::getline(in, l3) ||
          !std::getline(in, l4))
        throw std::runtime_error(
            "Incomplete four-record transformer block in " + fileName);
      lineNo += 3;
      auto z = splitCsv(stripSlashComment(l2));
      auto w1 = splitCsv(stripSlashComment(l3));
      auto w2 = splitCsv(stripSlashComment(l4));
      if (z.size() < 3 || w1.size() < 3 || w2.size() < 2)
        throw std::runtime_error("Malformed winding data in transformer " +
                                 x.id + " in " + fileName);
      x.rPu = number(z[0], ctx);
      x.xPu = number(z[1], ctx);
      x.impedanceBaseMVA = number(z[2], ctx);
      x.winding1Pu = number(w1[0], ctx);
      x.nominal1KV = number(w1[1], ctx);
      x.angle1Deg = number(w1[2], ctx);
      if (w1.size() > 3)
        x.rateA1MVA = number(w1[3], ctx);
      if (w1.size() > 4)
        x.rateB1MVA = number(w1[4], ctx);
      if (w1.size() > 5)
        x.rateC1MVA = number(w1[5], ctx);
      if (w1.size() > 6 && !w1[6].empty())
        x.winding1ControlCode = integer(w1[6], ctx);
      if (w1.size() > 7 && !w1[7].empty())
        x.winding1ControlBus = integer(w1[7], ctx);
      if (w1.size() > 13 && !w1[13].empty())
        x.winding1TapCorrectionTable = integer(w1[13], ctx);
      if (w1.size() > 14 && !w1[14].empty())
        x.winding1LoadDropR = number(w1[14], ctx);
      if (w1.size() > 15 && !w1[15].empty())
        x.winding1LoadDropX = number(w1[15], ctx);
      x.winding2Pu = number(w2[0], ctx);
      x.nominal2KV = number(w2[1], ctx);
      if (w2.size() > 2)
        x.angle2Deg = number(w2[2], ctx);
      if (w2.size() > 3)
        x.rateA2MVA = number(w2[3], ctx);
      if (w2.size() > 4)
        x.rateB2MVA = number(w2[4], ctx);
      if (w2.size() > 5)
        x.rateC2MVA = number(w2[5], ctx);
      if (x.cw < 1 || x.cw > 3)
        throw std::runtime_error("Invalid transformer CW=" +
                                 std::to_string(x.cw) + " in " + fileName);
      if (x.cz < 1 || x.cz > 3)
        throw std::runtime_error("Invalid transformer CZ=" +
                                 std::to_string(x.cz) + " in " + fileName);
      if (x.cm < 1 || x.cm > 2)
        throw std::runtime_error("Invalid transformer CM=" +
                                 std::to_string(x.cm) + " in " + fileName);
      if (diag.recordSourceEntries)
        diag.report.push_back(
            {"source", x.fromBus, x.id, "TRANSFORMER",
             std::to_string(x.fromBus) + "-" + std::to_string(x.toBus), "RAW",
             fileName, transformerLine,
             "Two-winding transformer record parsed; CW/CZ/CM and both "
             "winding records retained"});
      out.transformers.push_back(std::move(x));
    } else if (section == "SWITCHED SHUNT") {
      // v33: I, MODSW, ADJM, STAT, VSWHI, VSWLO, SWREM, RMPCT, RMIDNT, BINIT, N1, B1, ...
      // The voltage control is not modelled: an in-service device is kept as a
      // fixed shunt at its initial admittance BINIT and reported as such.
      if (f.size() < 10)
        throw std::runtime_error("Malformed SWITCHED SHUNT record in " + ctx);
      const int bus = integer(f[0], ctx);
      const int status = integer(f[3], ctx);
      const double binit = number(f[9], ctx);
      const int mode = integer(f[1], ctx);
      if (status != 0 && binit != 0.0) {
        FixedShuntData x;
        x.bus = bus;
        x.id = "SWITCHED_" + std::to_string(lineNo);
        x.status = 1;
        x.bMvar = binit;
        out.fixedShunts.push_back(x);
        diag.warnings.push_back("Switched shunt at bus " + std::to_string(bus) +
                                " (MODSW=" + std::to_string(mode) +
                                ") is modelled as a fixed shunt at BINIT = " +
                                std::to_string(binit) +
                                " Mvar; its voltage control is ignored.");
        if (diag.recordSourceEntries)
          diag.report.push_back(
              {"source", bus, x.id, "SWITCHED SHUNT",
               std::to_string(binit) + " Mvar", "RAW", fileName, lineNo,
               "Fixed at BINIT; voltage control and steps ignored"});
      } else {
        if (diag.recordSourceEntries)
          diag.report.push_back(
              {"source", bus, "SWITCHED_" + std::to_string(lineNo),
               "SWITCHED SHUNT", "inactive", "RAW", fileName, lineNo,
               "Out of service or zero initial admittance; not used"});
      }
    } else if (section == "AREA" || section == "AREA INTERCHANGE" ||
               section == "ZONE" || section == "OWNER" ||
               section == "INTER-AREA TRANSFER") {
      // Administrative data without influence on the network equations.
    } else {
      // Anything else changes or adds network elements (DC links, VSC, FACTS,
      // multi-section lines, GNE devices, ...) and must not disappear silently.
      const std::string message =
          "RAW section '" + section + "' contains records (first at line " +
          std::to_string(lineNo) +
          ") that this Reader does not represent; the dynamic and power-flow "
          "models would omit them.";
      if (unsupportedPolicy == UnsupportedSectionPolicy::Warn) {
        if (reportedUnsupportedSections.insert(section).second)
          diag.warnings.push_back(message);
      } else {
        throw std::runtime_error(
            "PSSE Reader: " + message +
            " Remove them from the case or call "
            "setUnsupportedSectionPolicy(Warn) before loadCase().");
      }
    }
  }
  return out;
}

} // namespace CPS::PSSE::detail
