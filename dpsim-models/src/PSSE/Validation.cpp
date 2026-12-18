/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *********************************************************************************/

#include <dpsim-models/PSSE/Reader.h>

#include "Parser/ParserUtils.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <limits>
#include <map>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <unordered_set>

namespace CPS::PSSE {
using detail::trim;

void Reader::validate() {
  if (mBuses.empty())
    throw std::runtime_error("PSSE Reader: RAW contains no BUS records");
  std::unordered_set<int> buses;
  buses.reserve(mBuses.size());
  for (const auto &b : mBuses) {
    if (b.number <= 0 || b.baseKV <= 0.0)
      throw std::runtime_error("Invalid bus number/base kV in RAW");
    if (!buses.insert(b.number).second)
      throw std::runtime_error("Duplicate RAW bus number " +
                               std::to_string(b.number));
  }
  auto checkBus = [&](int b, const std::string &what) {
    if (!buses.count(b))
      throw std::runtime_error("PSSE Reader: " + what +
                               " references missing bus " + std::to_string(b));
  };
  for (const auto &x : mLoads)
    checkBus(x.bus, "LOAD");
  for (const auto &x : mFixedShunts)
    checkBus(x.bus, "FIXED SHUNT");
  for (const auto &x : mGenerators)
    checkBus(x.bus, "GENERATOR");
  for (const auto &x : mBranches) {
    checkBus(x.fromBus, "BRANCH from");
    checkBus(x.toBus, "BRANCH to");
  }
  for (const auto &x : mTransformers) {
    checkBus(x.fromBus, "TRANSFORMER from");
    checkBus(x.toBus, "TRANSFORMER to");
  }
  for (const auto &x : mThreeWindingTransformers) {
    checkBus(x.fromBus, "TRANSFORMER_3W winding 1");
    checkBus(x.toBus, "TRANSFORMER_3W winding 2");
    checkBus(x.thirdBus, "TRANSFORMER_3W winding 3");
  }
  constexpr std::size_t kMaxPerElementWarnings = 50;
  std::size_t cod1WarnCount = 0;
  // COD=1 is accepted as a frozen operating-point tap snapshot only
  // when no tap-correction table or load-drop compensation is configured.
  for (const auto &t : mTransformers) {
    if (t.status != 1 || t.winding1ControlCode != 1 ||
        t.winding1TapCorrectionTable != 0 ||
        std::abs(t.winding1LoadDropR) > 1e-12 ||
        std::abs(t.winding1LoadDropX) > 1e-12)
      continue;
    ++cod1WarnCount;
    if (cod1WarnCount <= kMaxPerElementWarnings) {
      const std::string transformerId =
          std::to_string(t.fromBus) + "-" +
          std::to_string(t.toBus) + "/" + t.id;
      const std::string note =
          "COD=1 voltage regulation is represented using the current "
          "RAW WINDV1/ANG1 snapshot as a fixed tap. Automatic tap "
          "regulation is not simulated.";
      mWarnings.push_back("Transformer " + transformerId + ": " + note);
      addReport({"warning", t.fromBus, t.id, "COD", "1", "RAW", mRawFile, 0,
                 note});
    }
  }
  if (cod1WarnCount > kMaxPerElementWarnings) {
    const std::string msg =
        std::to_string(cod1WarnCount - kMaxPerElementWarnings) +
        " additional COD=1 transformers represented as fixed WINDV1 snapshots.";
    mWarnings.push_back(msg);
    addReport({"warning", 0, "", "COD", std::to_string(cod1WarnCount), "RAW",
               mRawFile, 0, msg});
  }
  for (const auto &x : mDynamicModels)
    checkBus(x.bus, "DYR " + x.model);
  for (const auto &x : mDydModels) {
    if (buses.count(x.bus) == 0 && x.model != "WLWSCC")
      mWarnings.push_back("DYD model " + x.model + " references bus " +
                          std::to_string(x.bus) + " not present in RAW.");
    if (!x.inService)
      mWarnings.push_back(
          "DYD model " + x.model + " at bus " + std::to_string(x.bus) +
          " ID '" + x.id +
          "' is out of service and will not be enabled implicitly.");
  }
  // Generator source/step-up data are not anonymous trailing fields. Preserve
  // their meanings and report what the current DPSim model path does with them.
  std::unordered_map<int, std::size_t> activeGeneratorsByBus;
  activeGeneratorsByBus.reserve(mGenerators.size());
  std::size_t zrzxWarnCount = 0;
  std::size_t rmpctWarnCount = 0;
  for (const auto &g : mGenerators) {
    if (!std::isfinite(g.zrPu) || !std::isfinite(g.zxPu) ||
        !std::isfinite(g.rtPu) || !std::isfinite(g.xtPu) ||
        !std::isfinite(g.generatorTapRatio) ||
        !std::isfinite(g.reactiveParticipationPercent))
      throw std::runtime_error(
          "PSSE Reader: non-finite generator source, "
          "step-up transformer, tap or RMPCT field at bus " +
          std::to_string(g.bus) + " ID '" + g.id + "'.");
    if (g.reactiveParticipationPercent <= 0.0)
      throw std::runtime_error("PSSE Reader: RMPCT must be positive at bus " +
                               std::to_string(g.bus) + " ID '" + g.id + "'.");
    if (g.status == 1) {
      ++activeGeneratorsByBus[g.bus];
      if (std::abs(g.zrPu) > 1e-12 || std::abs(g.zxPu) > 1e-12) {
        ++zrzxWarnCount;
        if (zrzxWarnCount <= kMaxPerElementWarnings) {
          const std::string note =
              "RAW ZR/ZX machine source impedance is retained as source "
              "metadata; "
              "the reduced-order DPSim machine is parameterized from its "
              "DYR/DYD model, not by stamping ZSORCE as a separate network "
              "branch.";
          mWarnings.push_back("Generator " + std::to_string(g.bus) + "/" +
                              g.id + ": " + note);
          addReport({"warning", g.bus, g.id, "ZR/ZX",
                     std::to_string(g.zrPu) + " + j" + std::to_string(g.zxPu) +
                         " pu on MBASE",
                     "RAW", mRawFile, g.sourceLine, note});
        }
      }
      if (std::abs(g.reactiveParticipationPercent - 100.0) > 1e-9) {
        ++rmpctWarnCount;
        if (rmpctWarnCount <= kMaxPerElementWarnings) {
          const std::string note =
              "Non-default RMPCT requires coordinated reactive-power sharing. "
              "The current DPSim PF mapping does not implement that "
              "participation rule; topology construction rejects it under "
              "GeneratorVoltageControlPolicy::Strict.";
          mWarnings.push_back("Generator " + std::to_string(g.bus) + "/" +
                              g.id + ": " + note);
          addReport({"warning", g.bus, g.id, "RMPCT",
                     std::to_string(g.reactiveParticipationPercent) + "%",
                     "RAW", mRawFile, g.sourceLine, note});
        }
      }
    }
  }
  if (zrzxWarnCount > kMaxPerElementWarnings)
    mWarnings.push_back(
        std::to_string(zrzxWarnCount - kMaxPerElementWarnings) +
        " additional generators carry RAW ZR/ZX metadata.");
  if (rmpctWarnCount > kMaxPerElementWarnings)
    mWarnings.push_back(
        std::to_string(rmpctWarnCount - kMaxPerElementWarnings) +
        " additional generators carry non-default RMPCT.");
  for (const auto &entry : activeGeneratorsByBus) {
    if (entry.second < 2)
      continue;
    const auto busIt = mBusIndex.find(entry.first);
    if (busIt != mBusIndex.end() &&
        (mBuses[busIt->second].type == 2 || mBuses[busIt->second].type == 3)) {
      const std::string note =
          "Multiple in-service generators share a PV/slack bus. DPSim PF uses "
          "one voltage-controlling generator; additional machines remain "
          "identified components with fixed RAW P/Q setpoints. PSS/E RMPCT/Q "
          "sharing is not reproduced.";
      mWarnings.push_back("Bus " + std::to_string(entry.first) + ": " + note);
      addReport({"warning", entry.first, "", "MultipleGeneratorPV", "", "RAW",
                 mRawFile, 0, note});
    }
  }

  // An active RAW generator without a machine model is structurally valid for
  // PF but cannot be made into a dynamic synchronous machine automatically.
  std::size_t missingMachineWarnCount = 0;
  for (const auto &g : mGenerators) {
    if (g.status == 0)
      continue;
    if (!hasMachineModel(g.bus, g.id)) {
      ++missingMachineWarnCount;
      if (missingMachineWarnCount <= kMaxPerElementWarnings)
        mWarnings.push_back("Active RAW generator at bus " +
                            std::to_string(g.bus) + " ID '" + g.id +
                            "' has no in-service GEN* model in DYR/DYD; "
                            "PF data are available, but a dynamic "
                            "representation must be selected explicitly.");
    }
  }
  if (missingMachineWarnCount > kMaxPerElementWarnings)
    mWarnings.push_back(
        std::to_string(missingMachineWarnCount - kMaxPerElementWarnings) +
        " additional active RAW generators have no in-service GEN* model.");
}

void Reader::requireGeneratorRecord(int bus,
                                    const std::string &machineId) const {
  const auto it = mActiveGenerator.find({bus, normalizeId(machineId)});
  if (it == mActiveGenerator.end() || !it->second)
    throw std::out_of_range("PSSE Reader: no in-service RAW generator at bus " +
                            std::to_string(bus) + " with machine ID '" +
                            machineId + "'.");
}

std::vector<std::string>
Reader::validateVoltageBases(double suspectAtOrBelowKV) const {
  if (!std::isfinite(suspectAtOrBelowKV) || suspectAtOrBelowKV < 0.0)
    throw std::invalid_argument(
        "PSSE Reader: suspect voltage threshold must be non-negative kV.");
  std::vector<std::string> issues;
  for (const auto &bus : mBuses) {
    const double kv = effectiveBaseKV(bus.number);
    // A caller-supplied override is an explicit acknowledgement of the base
    // voltage, including legitimate sub-1-kV distribution buses. Still reject
    // non-positive/non-finite values; only the heuristic low-voltage warning
    // is bypassed by an explicit override.
    const bool explicitlyOverridden =
        mBaseVoltageOverridesKV.find(bus.number) !=
            mBaseVoltageOverridesKV.end() ||
        mGlobalBaseVoltageOverrideKV.has_value();
    if (!std::isfinite(kv) || kv <= 0.0 ||
        (kv <= suspectAtOrBelowKV && !explicitlyOverridden)) {
      std::ostringstream message;
      message << "Bus " << bus.number << " (" << bus.name
              << ") has effective base voltage " << kv
              << " kV, at or below the suspect threshold " << suspectAtOrBelowKV
              << " kV. Check BASKV or setBaseVoltageOverride().";
      issues.push_back(message.str());
    }
  }
  return issues;
}

void Reader::requireValidVoltageBases(double suspectAtOrBelowKV) const {
  const auto issues = validateVoltageBases(suspectAtOrBelowKV);
  if (issues.empty())
    return;
  std::ostringstream message;
  message << "PSSE Reader: invalid/suspect bus voltage bases; apply explicit "
             "overrides before topology construction:";
  constexpr std::size_t kMaxListed = 10;
  for (std::size_t i = 0; i < issues.size() && i < kMaxListed; ++i)
    message << "\n - " << issues[i];
  if (issues.size() > kMaxListed)
    message << "\n ... and " << (issues.size() - kMaxListed) << " more buses ("
            << issues.size() << " in total).";
  throw std::runtime_error(message.str());
}

} // namespace CPS::PSSE
