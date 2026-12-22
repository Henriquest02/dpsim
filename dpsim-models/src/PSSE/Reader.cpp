/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *********************************************************************************/
#include <dpsim-models/MathUtils.h>
#include <dpsim-models/PSSE/Reader.h>

#include "Parser/DYDParser.h"
#include "Parser/DYRParser.h"
#include "Parser/ParserUtils.h"
#include "Parser/RAWParser.h"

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
using detail::upper;

void Reader::loadCase(const std::string &rawFile, const std::string &dyrFile,
                      const std::string &dydFile) {
  // Parse transactionally. A malformed replacement case must not leave the
  // Reader holding half of the new network or destroy a previously loaded case.
  Reader parsed;
  parsed.mUnsupportedSectionPolicy = mUnsupportedSectionPolicy;
  parsed.mReportVerbosity = mReportVerbosity;
  parsed.mThreeWindingTransformerPolicy = mThreeWindingTransformerPolicy;
  parsed.mRawFile = rawFile;
  parsed.mDyrFile = dyrFile;
  parsed.mDydFile = dydFile;

  detail::ParseDiagnostics diag;
  diag.recordSourceEntries = (mReportVerbosity == ReportVerbosity::Full);
  auto raw = detail::parseRawFile(rawFile, mUnsupportedSectionPolicy, diag);
  parsed.mBaseMVA = raw.baseMVA;
  parsed.mFrequencyHz = raw.frequencyHz;
  parsed.mRawVersion = raw.version;
  parsed.mBuses = std::move(raw.buses);
  parsed.mLoads = std::move(raw.loads);
  parsed.mFixedShunts = std::move(raw.fixedShunts);
  parsed.mGenerators = std::move(raw.generators);
  parsed.mBranches = std::move(raw.branches);
  parsed.mTransformers = std::move(raw.transformers);
  parsed.mThreeWindingTransformers = std::move(raw.threeWindingTransformers);
  if (!dyrFile.empty())
    parsed.mDynamicModels = detail::parseDyrFile(dyrFile, diag);
  if (!dydFile.empty()) {
    auto dyd = detail::parseDydFile(dydFile, diag);
    parsed.mDydModels = std::move(dyd.models);
    parsed.mDydLoadModels = std::move(dyd.loadModels);
    parsed.mUnassignedDydModels = std::move(dyd.unassigned);
  }
  parsed.mWarnings = std::move(diag.warnings);
  parsed.mReport = std::move(diag.report);

  parsed.buildIndices();
  parsed.validate();
  parsed.addReport({"source", 0, "", "RAW", rawFile, "RAW", rawFile, 0,
                    "Static network source"});
  if (!dyrFile.empty())
    parsed.addReport({"source", 0, "", "DYR", dyrFile, "DYR", dyrFile, 0,
                      "PSS/E dynamic model source"});
  if (!dydFile.empty())
    parsed.addReport({"source", 0, "", "DYD", dydFile, "DYD", dydFile, 0,
                      "PSLF dynamic model source"});
  parsed.mLoaded = true;
  // A successful load replaces the case and clears all prior study overrides.
  // The attached logger is a diagnostics sink, not case data, so it survives.
  auto log = std::move(mLog);
  *this = std::move(parsed);
  mLog = std::move(log);
  logReport();
}

void Reader::buildIndices() {
  mBusIndex.clear();
  mBusIndex.reserve(mBuses.size());
  for (std::size_t i = 0; i < mBuses.size(); ++i)
    mBusIndex.emplace(mBuses[i].number,
                      i); // first record wins; validate() rejects duplicates
  mDyrByMachine.clear();
  mDydByMachine.clear();
  mActiveGenerator.clear();
  mDyrLoadModels.clear();
  mUnassignedDynamicModels.clear();
  mTransformerIndex.clear();

  std::unordered_map<MachineKey, bool, MachineKeyHash> generatorKeys;
  std::unordered_map<MachineKey, bool, MachineKeyHash> loadKeys;
  generatorKeys.reserve(mGenerators.size());
  loadKeys.reserve(mLoads.size());
  mActiveGenerator.reserve(mGenerators.size());
  for (const auto &g : mGenerators) {
    const MachineKey key{g.bus, normalizeId(g.id)};
    generatorKeys[key] = true;
    bool &active = mActiveGenerator[key];
    active = active || g.status != 0;
  }
  for (const auto &load : mLoads) {
    const MachineKey key{load.bus, normalizeId(load.id)};
    bool &active = loadKeys[key];
    active = active || load.status != 0;
  }

  // DYR files can contain generator controllers/machines and load models.
  // Resolve by the complete RAW device key. If the same (bus, ID) denotes
  // both a generator and a load, accept only unambiguous standard model
  // families; otherwise preserve the record as unassigned and refuse dynamic
  // construction later rather than silently attaching it to the wrong device.
  const std::unordered_set<std::string> generatorControllerModels = {
      "SEXS",   "SCRX",    "EXST1",  "ESST1A", "EXDC1",  "ESDC1A",
      "IEEET1", "IEEET2",  "IEEET3", "IEEET5", "IEEET6", "IEEEST",
      "TGOV1",  "GAST",    "HYGOV",  "IEEEG1", "IEEEG2", "IEEEG3",
      "GGOV1",  "GGOV1DU", "PSS1A",  "PSS2A",  "PSS2B",  "PSS4B"};
  const std::unordered_set<std::string> loadModelNames = {
      "CIM5BL", "CIM6BL", "CLOD",  "CLOD2",  "IEELBL", "LD1PAC", "LD1PVA",
      "LDFRBL", "LDSHBL", "LDMPR", "USRLOD", "MOTOR",  "CMPLDW"};

  mDyrByMachine.reserve(mDynamicModels.size());
  for (std::size_t i = 0; i < mDynamicModels.size(); ++i) {
    const auto &record = mDynamicModels[i];
    const MachineKey key{record.bus, normalizeId(record.id)};
    const bool isGenerator = generatorKeys.find(key) != generatorKeys.end();
    const auto loadIt = loadKeys.find(key);
    const bool isLoad = loadIt != loadKeys.end();
    const bool generatorNamed = record.model.rfind("GEN", 0) == 0 ||
                                generatorControllerModels.count(record.model);
    const bool loadNamed = loadModelNames.count(record.model) != 0;

    if (isGenerator && isLoad) {
      if (generatorNamed && !loadNamed) {
        mDyrByMachine[key].push_back(i);
      } else if (loadNamed && !generatorNamed) {
        mDyrLoadModels.push_back({record.bus, record.model, record.id,
                                  record.parameters, loadIt->second,
                                  record.sourceLine});
      } else {
        mUnassignedDynamicModels.push_back(record);
        const std::string message =
            "DYR model " + record.model + " at bus " +
            std::to_string(record.bus) + " ID '" + record.id +
            "' is ambiguous: this RAW bus/ID belongs to both a generator and a "
            "load. "
            "The Reader will not guess which device owns the model.";
        mWarnings.push_back(message);
        mReport.push_back({"warning", record.bus, record.id, record.model, "",
                           "DYR", mDyrFile, record.sourceLine, message});
      }
    } else if (isGenerator) {
      mDyrByMachine[key].push_back(i);
    } else if (isLoad) {
      mDyrLoadModels.push_back({record.bus, record.model, record.id,
                                record.parameters, loadIt->second,
                                record.sourceLine});
      if (mReportVerbosity == ReportVerbosity::Full)
        mReport.push_back(
            {"source", record.bus, record.id, record.model, "", "DYR", mDyrFile,
             record.sourceLine,
             loadIt->second
                 ? "DYR load model associated with an in-service RAW LOAD "
                   "record"
                 : "DYR load model retained for an out-of-service RAW LOAD "
                   "record"});
    } else {
      mUnassignedDynamicModels.push_back(record);
      const std::string message =
          "DYR model " + record.model + " at bus " +
          std::to_string(record.bus) + " ID '" + record.id +
          "' does not match a RAW generator or LOAD record; dynamic topology "
          "construction will reject this unassigned model.";
      mWarnings.push_back(message);
      mReport.push_back({"warning", record.bus, record.id, record.model, "",
                         "DYR", mDyrFile, record.sourceLine, message});
    }
  }

  mDydByMachine.reserve(mDydModels.size());
  for (std::size_t i = 0; i < mDydModels.size(); ++i)
    mDydByMachine[{mDydModels[i].bus, normalizeId(mDydModels[i].id)}].push_back(
        i);
  for (std::size_t i = 0; i < mTransformers.size(); ++i)
    mTransformerIndex.emplace(std::make_tuple(mTransformers[i].fromBus,
                                              mTransformers[i].toBus,
                                              normalizeId(mTransformers[i].id)),
                              i);
}

bool Reader::hasMachineModel(int bus, const std::string &machineId) const {
  return machineModelSourceLine(bus, machineId) != 0;
}

std::size_t Reader::machineModelSourceLine(int bus,
                                           const std::string &machineId) const {
  const MachineKey key{bus, normalizeId(machineId)};
  const auto dyr = mDyrByMachine.find(key);
  if (dyr != mDyrByMachine.end())
    for (const auto i : dyr->second)
      if (mDynamicModels[i].model.rfind("GEN", 0) == 0)
        return std::max<std::size_t>(mDynamicModels[i].sourceLine, 1);
  const auto dyd = mDydByMachine.find(key);
  if (dyd != mDydByMachine.end())
    for (const auto i : dyd->second)
      if (mDydModels[i].inService && mDydModels[i].model.rfind("GEN", 0) == 0)
        return std::max<std::size_t>(mDydModels[i].sourceLine, 1);
  return 0;
}

std::vector<int> Reader::busNumbers() const {
  std::vector<int> out;
  out.reserve(mBuses.size());
  for (const auto &b : mBuses)
    out.push_back(b.number);
  return out;
}
std::vector<int> Reader::generatorBuses() const {
  std::vector<int> out;
  out.reserve(mGenerators.size());
  for (const auto &g : mGenerators)
    if (g.status)
      out.push_back(g.bus);
  return out;
}
std::vector<int> Reader::loadBuses(bool activeOnly) const {
  std::vector<int> out;
  out.reserve(mLoads.size());
  for (const auto &l : mLoads)
    if (!activeOnly || l.status)
      out.push_back(l.bus);
  return out;
}
std::string Reader::normalizeId(const std::string &id) {
  std::string result = trim(id);
  std::transform(
      result.begin(), result.end(), result.begin(),
      [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  return result;
}

std::vector<ResolvedDynamicModelData>
Reader::dynamicModelsForGenerator(int bus, const std::string &machineId) const {
  if (!mLoaded)
    throw std::logic_error("PSSE Reader: loadCase() must be called before "
                           "resolving dynamic models.");
  requireGeneratorRecord(bus, machineId);

  const std::string normalizedId = normalizeId(machineId);
  std::map<std::string, ResolvedDynamicModelData> selectedDyr;
  std::map<std::string, ResolvedDynamicModelData> selectedDyd;

  // PSLF can list a model in the main model section and repeat the same
  // (bus, machine ID, model) in the later "list of out of service models"
  // section. The inactive declaration is authoritative for the DYD source:
  // retain both source records for audit, but do not expose the active copy
  // through the resolved in-service view.
  const MachineKey machineKey{bus, normalizedId};
  static const std::vector<std::size_t> kNoRecords;
  const auto dyrIt = mDyrByMachine.find(machineKey);
  const auto dydIt = mDydByMachine.find(machineKey);
  const auto &dyrRecords =
      dyrIt == mDyrByMachine.end() ? kNoRecords : dyrIt->second;
  const auto &dydRecords =
      dydIt == mDydByMachine.end() ? kNoRecords : dydIt->second;

  std::unordered_set<std::string> explicitlyOutOfServiceDydModels;
  for (const auto index : dydRecords) {
    const auto &record = mDydModels[index];
    if (!record.inService)
      explicitlyOutOfServiceDydModels.insert(normalizeId(record.model));
  }

  for (const auto dyrIndex : dyrRecords) {
    const auto &record = mDynamicModels[dyrIndex];
    const std::string modelName = normalizeId(record.model);
    ResolvedDynamicModelData resolved;
    resolved.bus = record.bus;
    resolved.model = modelName;
    resolved.id = record.id;
    resolved.parameters = record.parameters;
    resolved.source = "DYR";
    resolved.sourceLine = record.sourceLine;
    const auto inserted = selectedDyr.emplace(modelName, std::move(resolved));
    if (!inserted.second) {
      throw std::runtime_error(
          "PSSE Reader: duplicate DYR model " + modelName + " for generator " +
          std::to_string(bus) + "/" + normalizedId + " at lines " +
          std::to_string(inserted.first->second.sourceLine) + " and " +
          std::to_string(record.sourceLine) +
          ". Resolve the duplicate in the source file.");
    }
  }

  for (const auto dydIndex : dydRecords) {
    const auto &record = mDydModels[dydIndex];
    if (!record.inService)
      continue;
    const std::string modelName = normalizeId(record.model);
    // An explicit out-of-service declaration masks a same-key in-service
    // DYD copy. Keep the original declarations in dydModels() for inspection.
    if (explicitlyOutOfServiceDydModels.find(modelName) !=
        explicitlyOutOfServiceDydModels.end())
      continue;
    // The DYR record takes precedence only for the same model name on the
    // same generator. Different models remain visible for study validation.
    if (selectedDyr.find(modelName) != selectedDyr.end())
      continue;
    ResolvedDynamicModelData resolved;
    resolved.bus = record.bus;
    resolved.model = modelName;
    resolved.id = record.id;
    resolved.parameters = record.parameters;
    resolved.source = "DYD";
    resolved.sourceLine = record.sourceLine;
    resolved.modelBaseMVA = record.modelBaseMVA;
    const auto inserted = selectedDyd.emplace(modelName, std::move(resolved));
    if (!inserted.second) {
      throw std::runtime_error(
          "PSSE Reader: duplicate in-service DYD model " + modelName +
          " for generator " + std::to_string(bus) + "/" + normalizedId +
          " at lines " + std::to_string(inserted.first->second.sourceLine) +
          " and " + std::to_string(record.sourceLine) +
          ". Resolve the duplicate in the source file.");
    }
  }

  std::vector<ResolvedDynamicModelData> result;
  result.reserve(selectedDyr.size() + selectedDyd.size());
  for (auto &entry : selectedDyr)
    result.push_back(std::move(entry.second));
  for (auto &entry : selectedDyd)
    result.push_back(std::move(entry.second));
  return result;
}

std::optional<ResolvedDynamicModelData>
Reader::findDynamicModel(int bus, const std::string &machineId,
                         const std::string &model) const {
  const std::string requested = normalizeId(model);
  if (requested.empty())
    throw std::invalid_argument(
        "PSSE Reader: dynamic model name cannot be empty.");
  const auto resolved = dynamicModelsForGenerator(bus, machineId);
  const auto it = std::find_if(resolved.begin(), resolved.end(),
                               [&](const ResolvedDynamicModelData &entry) {
                                 return normalizeId(entry.model) == requested;
                               });
  if (it == resolved.end())
    return std::nullopt;
  return *it;
}

std::map<std::string, std::size_t> Reader::dynamicModelInventory() const {
  if (!mLoaded)
    throw std::logic_error("PSSE Reader: loadCase() must be called before "
                           "building a dynamic-model inventory.");
  std::map<std::string, std::size_t> inventory;
  for (const auto &generator : mGenerators) {
    if (generator.status == 0)
      continue;
    for (const auto &model :
         dynamicModelsForGenerator(generator.bus, generator.id))
      ++inventory[model.model];
  }
  return inventory;
}

void Reader::setBaseVoltageOverride(double baseKV) {
  if (!std::isfinite(baseKV) || baseKV <= 0.0)
    throw std::invalid_argument(
        "PSSE Reader: global base-voltage override must be positive kV.");
  mGlobalBaseVoltageOverrideKV = baseKV;
  addReport(
      {"override", 0, "", "BASKV", std::to_string(baseKV), "Override", "", 0,
       "Global voltage-base fallback (per-bus overrides take precedence)"});
}

void Reader::setBaseVoltageOverride(int bus, double baseKV) {
  if (bus <= 0 || !std::isfinite(baseKV) || baseKV <= 0.0)
    throw std::invalid_argument("PSSE Reader: per-bus base-voltage override "
                                "requires a positive bus and kV.");
  (void)effectiveBaseKV(
      bus); // verifies that the bus belongs to the loaded case
  mBaseVoltageOverridesKV[bus] = baseKV;
  addReport({"override", bus, "", "BASKV", std::to_string(baseKV), "Override",
             "", 0, "Per-bus voltage base; overrides global and RAW BASKV"});
}

void Reader::clearBaseVoltageOverrides() {
  mGlobalBaseVoltageOverrideKV.reset();
  mBaseVoltageOverridesKV.clear();
  addReport({"override", 0, "", "BASKV", "cleared", "Override", "", 0,
             "All voltage-base overrides cleared"});
}

double Reader::effectiveBaseKV(int bus) const {
  const auto local = mBaseVoltageOverridesKV.find(bus);
  if (local != mBaseVoltageOverridesKV.end())
    return local->second;
  if (mGlobalBaseVoltageOverrideKV)
    return *mGlobalBaseVoltageOverrideKV;
  const auto it = mBusIndex.find(bus);
  if (it == mBusIndex.end())
    throw std::out_of_range("PSSE Reader: bus " + std::to_string(bus) +
                            " is not in the loaded RAW case.");
  return mBuses[it->second].baseKV;
}

void Reader::setTransformerReferenceWinding(
    int fromBus, int toBus, const std::string &transformerId,
    TransformerReferenceWinding winding) {
  if (winding != TransformerReferenceWinding::Winding1 &&
      winding != TransformerReferenceWinding::Winding2)
    throw std::invalid_argument(
        "PSSE Reader: invalid transformer reference-winding value.");
  const auto it = mTransformerIndex.find(
      std::make_tuple(fromBus, toBus, normalizeId(transformerId)));
  if (it == mTransformerIndex.end())
    throw std::out_of_range("PSSE Reader: transformer " +
                            std::to_string(fromBus) + "-" +
                            std::to_string(toBus) + " ID '" + transformerId +
                            "' is not present in the loaded RAW case.");
  mTransformerReferenceOverrides[{fromBus, toBus, normalizeId(transformerId)}] =
      winding;
  addReport({"override", fromBus, transformerId, "ReferenceWinding",
             winding == TransformerReferenceWinding::Winding1 ? "Winding1"
                                                              : "Winding2",
             "Override", mRawFile, 0,
             "Explicit transformer impedance reference side for DPSim "
             "component conversion"});
}

void Reader::setTransformerReferenceWindingPolicy(
    TransformerReferencePolicy policy) {
  if (policy != TransformerReferencePolicy::HigherVoltage &&
      policy != TransformerReferencePolicy::Winding1 &&
      policy != TransformerReferencePolicy::Winding2)
    throw std::invalid_argument(
        "PSSE Reader: invalid transformer reference-winding policy.");
  mTransformerReferencePolicy = policy;
  const char *name =
      policy == TransformerReferencePolicy::HigherVoltage ? "HigherVoltage"
      : policy == TransformerReferencePolicy::Winding1    ? "Winding1"
                                                          : "Winding2";
  addReport({"override", 0, "", "TransformerReferencePolicy", name, "Override",
             mRawFile, 0,
             "Default reference-winding policy; per-transformer overrides take "
             "precedence"});
}

double
Reader::effectiveWindingVoltageKV(const TransformerData &t,
                                  TransformerReferenceWinding winding) const {
  const bool first = winding == TransformerReferenceWinding::Winding1;
  const int bus = first ? t.fromBus : t.toBus;
  const double windingValue = first ? t.winding1Pu : t.winding2Pu;
  const double nominalKV = first ? t.nominal1KV : t.nominal2KV;
  switch (t.cw) {
  case 1:
    // WINDV is pu on the connected bus voltage base.
    return windingValue * effectiveBaseKV(bus);
  case 2:
    // WINDV is entered directly in kV.
    return windingValue;
  case 3: {
    // WINDV is pu on the nominal winding voltage. PSS/E defines NOMVn=0
    // to mean that the connected bus base voltage is the nominal winding
    // voltage, so zero is a valid default rather than a malformed record.
    const double nominalBaseKV =
        nominalKV > 0.0 ? nominalKV : effectiveBaseKV(bus);
    if (!std::isfinite(nominalBaseKV) || nominalBaseKV <= 0.0)
      throw std::runtime_error(
          "PSSE Reader: CW=3 transformer has no valid nominal/bus voltage "
          "base for winding " +
          (first ? std::string("1") : std::string("2")) + ".");
    return windingValue * nominalBaseKV;
  }
  default:
    throw std::runtime_error("PSSE Reader: unsupported transformer CW code " +
                             std::to_string(t.cw));
  }
}

TransformerReferenceWinding
Reader::transformerReferenceWinding(const TransformerData &t) const {
  const auto key = std::make_tuple(t.fromBus, t.toBus, normalizeId(t.id));
  const auto overrideIt = mTransformerReferenceOverrides.find(key);
  if (overrideIt != mTransformerReferenceOverrides.end())
    return overrideIt->second;
  switch (mTransformerReferencePolicy) {
  case TransformerReferencePolicy::Winding1:
    return TransformerReferenceWinding::Winding1;
  case TransformerReferencePolicy::Winding2:
    return TransformerReferenceWinding::Winding2;
  case TransformerReferencePolicy::HigherVoltage: {
    // Reference the leakage impedance to the higher *nominal* winding base,
    // not the present off-nominal voltage implied by WINDV. The tap belongs
    // to the ideal ratio and must not change the impedance reference side.
    // Under CW=1 and CZ=1 (both on bus voltage bases), PSS/E defines ratios
    // and impedances on BASKV rather than NOMV1/NOMV2, so bus voltage-base
    // overrides apply directly.
    const bool useBusBase = (t.cw == 1 && t.cz == 1);
    const double v1 = (!useBusBase && t.nominal1KV > 0.0)
                          ? t.nominal1KV
                          : effectiveBaseKV(t.fromBus);
    const double v2 = (!useBusBase && t.nominal2KV > 0.0)
                          ? t.nominal2KV
                          : effectiveBaseKV(t.toBus);
    if (!std::isfinite(v1) || v1 <= 0.0 || !std::isfinite(v2) || v2 <= 0.0)
      throw std::runtime_error(
          "PSSE Reader: cannot select transformer reference winding because "
          "a nominal voltage base (NOMVn/BASKV) is invalid.");
    // A tie is deterministic: winding 1. This is important for repeatable builds.
    return v1 >= v2 ? TransformerReferenceWinding::Winding1
                    : TransformerReferenceWinding::Winding2;
  }
  }
  throw std::logic_error("PSSE Reader: invalid transformer reference policy.");
}

std::pair<double, double>
Reader::transformerImpedanceOhm(const TransformerData &t,
                                TransformerReferenceWinding winding) const {
  if (t.cz != 1 && t.cz != 2 && t.cz != 3)
    throw std::runtime_error("PSSE Reader: unsupported transformer CZ code " +
                             std::to_string(t.cz));

  // PSS/E defines the two-winding transformer Y-bus with ideal off-nominal
  // taps t1 = V1_eff / V_bus1 on Winding 1 and t2 = V2_eff / V_bus2 on
  // Winding 2, and leakage impedance Z_sys_pu between the 1:1 sides:
  //   Y_11 = y_sys / t1^2,  Y_22 = y_sys / t2^2.
  // DPSim's native Transformer places its leakage impedance on the chosen
  // reference winding (mReferenceTerminal) and stamps Y_ref = 1 / Z_ref_pu.
  // Therefore Z_ref_pu = Z_sys_pu * t_ref^2, which in physical ohms is
  //   Z_ohm = Z_pu * (V_eff_ref)^2 / S_base,
  // where V_eff_ref = effectiveWindingVoltageKV(t, winding). This guarantees
  // exact PSS/E Y-bus equivalence and invariance between Winding1 and Winding2.
  const double vEffKV = effectiveWindingVoltageKV(t, winding);
  const double sBaseMVA =
      t.cz == 1 ? mBaseMVA
                : (t.impedanceBaseMVA > 0.0 ? t.impedanceBaseMVA : mBaseMVA);
  if (!std::isfinite(vEffKV) || vEffKV <= 0.0 || !std::isfinite(sBaseMVA) ||
      sBaseMVA <= 0.0 || !std::isfinite(t.rPu) || !std::isfinite(t.xPu))
    throw std::runtime_error(
        "PSSE Reader: invalid transformer impedance base/data; check CW, CZ, "
        "BASKV, NOMVn, WINDVn, SBASE12, R1-2 and X1-2.");

  const double zBaseOhm =
      (vEffKV * 1e3) * (vEffKV * 1e3) / (sBaseMVA * 1e6);
  double rPu = t.rPu;
  double xPu = t.xPu;
  if (t.cz == 3) {
    // CZ=3: R1-2 is three-phase load loss in watts; X1-2 is |Z| in pu
    // on SBASE1-2. At 1 pu current, P_loss/S_base is the resistive pu part.
    if (rPu < 0.0 || xPu <= 0.0)
      throw std::runtime_error(
          "PSSE Reader: CZ=3 requires non-negative transformer load loss "
          "and positive impedance magnitude.");
    rPu /= sBaseMVA * 1e6;
    if (rPu > xPu + 1e-12)
      throw std::runtime_error(
          "PSSE Reader: CZ=3 load-loss resistance exceeds the specified "
          "impedance magnitude; check R1-2, X1-2 and SBASE12.");
    xPu = std::sqrt(std::max(0.0, xPu * xPu - rPu * rPu));
  }
  return {rPu * zBaseOhm, xPu * zBaseOhm};
}

std::pair<double, double>
Reader::transformerMagnetizingAdmittanceS(const TransformerData &t) const {
  if (!std::isfinite(t.mag1Pu) || !std::isfinite(t.mag2Pu))
    throw std::runtime_error(
        "PSSE Reader: transformer MAG1/MAG2 values must be finite.");
  if (t.cm == 1) {
    // CM=1: pu admittance on system MVA and winding-1 bus voltage base.
    // PSS/E specifies MAG1 as a conductance and MAG2 as a negative
    // (inductive) susceptance for this code.
    if (t.mag1Pu < 0.0 || t.mag2Pu > 0.0)
      throw std::runtime_error(
          "PSSE Reader: CM=1 requires non-negative MAG1 conductance and "
          "non-positive MAG2 inductive susceptance.");
    const double vBase = effectiveBaseKV(t.fromBus) * 1e3;
    const double sBase = mBaseMVA * 1e6;
    if (!std::isfinite(vBase) || vBase <= 0.0 || !std::isfinite(sBase) ||
        sBase <= 0.0)
      throw std::runtime_error(
          "PSSE Reader: invalid CM=1 transformer magnetizing base.");
    const double scale = sBase / (vBase * vBase);
    return {t.mag1Pu * scale, t.mag2Pu * scale};
  }
  if (t.cm == 2) {
    // CM=2: MAG1 is three-phase no-load loss [W]; MAG2 is exciting
    // current [pu] on SBASE1-2 and NOMV1. Convert the no-load test into an
    // equivalent shunt at winding 1: G=P0/V^2 and B=-Q0/V^2 (inductive).
    if (t.mag1Pu < 0.0 || t.mag2Pu < 0.0)
      throw std::runtime_error(
          "PSSE Reader: CM=2 requires non-negative no-load loss MAG1 and "
          "exciting-current MAG2.");
    const double sBaseMVA =
        t.impedanceBaseMVA > 0.0 ? t.impedanceBaseMVA : mBaseMVA;
    const double nominalBaseKV =
        t.nominal1KV > 0.0 ? t.nominal1KV : effectiveBaseKV(t.fromBus);
    const double sBaseVA = sBaseMVA * 1e6;
    const double vBase = nominalBaseKV * 1e3;
    if (!std::isfinite(sBaseVA) || sBaseVA <= 0.0 || !std::isfinite(vBase) ||
        vBase <= 0.0)
      throw std::runtime_error(
          "PSSE Reader: invalid CM=2 transformer magnetizing base; check "
          "SBASE12, NOMV1 and bus BASKV.");
    const double apparentPowerVA = t.mag2Pu * sBaseVA;
    const double lossW = t.mag1Pu;
    if (lossW > apparentPowerVA + 1e-9 * std::max(1.0, apparentPowerVA))
      throw std::runtime_error(
          "PSSE Reader: CM=2 no-load loss MAG1 exceeds the apparent power "
          "implied by exciting current MAG2.");
    const double reactivePowerVar = -std::sqrt(
        std::max(0.0, apparentPowerVA * apparentPowerVA - lossW * lossW));
    const double voltageSquared = vBase * vBase;
    return {lossW / voltageSquared, reactivePowerVar / voltageSquared};
  }
  throw std::runtime_error("PSSE Reader: unsupported transformer CM code " +
                           std::to_string(t.cm));
}

double Reader::transformerPhaseShiftRad(const TransformerData &t) const {
  if (!std::isfinite(t.angle1Deg) || t.angle1Deg <= -180.0 ||
      t.angle1Deg > 180.0)
    throw std::runtime_error(
        "PSSE Reader: transformer ANG1 must be finite and in (-180, 180] deg.");
  // PSS/E ignores ANG2 for two-winding transformers. ANG1 is the phase
  // displacement from winding 1 to winding 2.
  return Math::degToRad(t.angle1Deg);
}

double Reader::resolveBranchResistancePu(const BranchData &branch) const {
  if (!std::isfinite(branch.rPu) || branch.rPu < 0.0)
    throw std::invalid_argument(
        "PSSE Reader: branch resistance in the RAW source must be finite and "
        "non-negative; "
        "a numerical floor cannot conceal invalid source data.");
  if (!mNumericalOptions.minimumLineResistancePu)
    return branch.rPu;
  const double floor = *mNumericalOptions.minimumLineResistancePu;
  if (!std::isfinite(floor) || floor < 0.0)
    throw std::invalid_argument(
        "PSSE Reader: minimum line-resistance regularisation must be finite "
        "and non-negative.");
  return std::max(branch.rPu, floor);
}

double Reader::resolveBranchReactancePu(const BranchData &branch) const {
  if (!std::isfinite(branch.xPu))
    throw std::invalid_argument(
        "PSSE Reader: branch reactance in the RAW source must be finite.");
  if (branch.xPu < 0.0)
    return branch.xPu; // series capacitive branch: native R-C model in PF/SP/DP/EMT
  if (branch.xPu > 0.0) {
    if (mNumericalOptions.minimumBranchReactancePu)
      return std::max(branch.xPu, *mNumericalOptions.minimumBranchReactancePu);
    return branch.xPu;
  }
  if (mNumericalOptions.minimumBranchReactancePu)
    return *mNumericalOptions.minimumBranchReactancePu;
  throw std::runtime_error(
      "PSSE topology builder: zero branch X at " +
      std::to_string(branch.fromBus) + "-" + std::to_string(branch.toBus) +
      "/" + branch.id +
      "; set NumericalOptions.minimumBranchReactancePu for zero-impedance "
      "branches");
}

std::pair<double, double> Reader::resolveLoadPowerMWMvar(const LoadData &load,
                                                         double vmPu) const {
  const bool hasZip = std::abs(load.ipMW) > 0.0 || std::abs(load.iqMvar) > 0.0 ||
                      std::abs(load.ypMW) > 0.0 || std::abs(load.yqMvar) > 0.0;
  if (!hasZip)
    return {load.pMW, load.qMvar};
  if (mZipLoadPolicy == ZipLoadPolicy::Reject)
    throw std::runtime_error(
        "PSSE topology builder: ZIP load " + std::to_string(load.bus) + "/" +
        load.id +
        " contains IP/IQ/YP/YQ terms; native SP ZIP mapping "
        "is not implemented, so the load was not approximated "
        "(call setZipLoadPolicy(EquivalentConstantPQWithWarning, reason) to "
        "evaluate an explicit operating-point constant-PQ equivalent)");
  if (!std::isfinite(vmPu) || vmPu <= 0.0)
    throw std::runtime_error(
        "PSSE Reader: invalid bus voltage magnitude while evaluating ZIP load "
        "at bus " +
        std::to_string(load.bus));
  const double pEq = load.pMW + load.ipMW * vmPu + load.ypMW * vmPu * vmPu;
  const double qEq = load.qMvar + load.iqMvar * vmPu + load.yqMvar * vmPu * vmPu;
  return {pEq, qEq};
}

bool Reader::isTransformerControlSupported(int controlCode, int tapTable,
                                           double loadDropR,
                                           double loadDropX) const {
  if (mTransformerControlPolicy ==
      TransformerControlPolicy::FrozenTapSnapshotWithWarning)
    return true;
  return (controlCode == 0 || controlCode == 1) && tapTable == 0 &&
         std::abs(loadDropR) <= 1e-12 && std::abs(loadDropX) <= 1e-12;
}

Reader::ThreeWindingStarModel
Reader::buildThreeWindingStarModel(const ThreeWindingTransformerData &t) const {
  const std::string lbl = "three-winding transformer " +
                          std::to_string(t.fromBus) + "-" +
                          std::to_string(t.toBus) + "-" +
                          std::to_string(t.thirdBus) + "/" + t.id;
  if (t.cz < 1 || t.cz > 3)
    throw std::runtime_error("PSSE Reader: unsupported CZ=" +
                             std::to_string(t.cz) + " on " + lbl);
  if (t.cw < 1 || t.cw > 3)
    throw std::runtime_error("PSSE Reader: unsupported CW=" +
                             std::to_string(t.cw) + " on " + lbl);
  if (t.cm < 1 || t.cm > 2)
    throw std::runtime_error("PSSE Reader: unsupported CM=" +
                             std::to_string(t.cm) + " on " + lbl);

  const auto pairToSystemPu = [&](double rIn, double xIn,
                                  double sbasePairMVA) -> std::pair<double, double> {
    if (!std::isfinite(rIn) || !std::isfinite(xIn))
      throw std::runtime_error("PSSE Reader: non-finite impedance on " + lbl);
    const double sPair = sbasePairMVA > 0.0 ? sbasePairMVA : mBaseMVA;
    if (t.cz == 1)
      return {rIn, xIn};
    if (t.cz == 2) {
      const double scale = mBaseMVA / sPair;
      return {rIn * scale, xIn * scale};
    }
    // CZ=3: rIn is 3-phase load loss [W], xIn is |Z| [pu] on sPair
    if (rIn < 0.0 || xIn <= 0.0)
      throw std::runtime_error("PSSE Reader: invalid CZ=3 data on " + lbl);
    const double rPuPair = rIn / (sPair * 1e6);
    if (rPuPair > xIn + 1e-12)
      throw std::runtime_error(
          "PSSE Reader: CZ=3 load-loss R exceeds |Z| on " + lbl);
    const double xPuPair = std::sqrt(std::max(0.0, xIn * xIn - rPuPair * rPuPair));
    const double scale = mBaseMVA / sPair;
    return {rPuPair * scale, xPuPair * scale};
  };

  const auto z12 = pairToSystemPu(t.r12Pu, t.x12Pu, t.sbase12MVA);
  const auto z23 = pairToSystemPu(t.r23Pu, t.x23Pu, t.sbase23MVA);
  const auto z31 = pairToSystemPu(t.r31Pu, t.x31Pu, t.sbase31MVA);

  ThreeWindingStarModel out;
  out.starBaseKV = effectiveBaseKV(t.fromBus);
  out.vmStarPu = (std::isfinite(t.vmStarPu) && t.vmStarPu > 0.0) ? t.vmStarPu : 1.0;
  out.anStarDeg = std::isfinite(t.anStarDeg) ? t.anStarDeg : 0.0;

  // Star-equivalent leg impedances on system Sbase
  const double rStar[3] = {
      0.5 * (z12.first + z31.first - z23.first),
      0.5 * (z12.first + z23.first - z31.first),
      0.5 * (z23.first + z31.first - z12.first),
  };
  const double xStar[3] = {
      0.5 * (z12.second + z31.second - z23.second),
      0.5 * (z12.second + z23.second - z31.second),
      0.5 * (z23.second + z31.second - z12.second),
  };

  const int extBuses[3] = {t.fromBus, t.toBus, t.thirdBus};
  const double windv[3] = {t.winding1Pu, t.winding2Pu, t.winding3Pu};
  const double nomv[3] = {t.nominal1KV, t.nominal2KV, t.nominal3KV};
  const double angDeg[3] = {t.angle1Deg, t.angle2Deg, t.angle3Deg};
  const int cod[3] = {t.winding1ControlCode, t.winding2ControlCode,
                      t.winding3ControlCode};
  const int tab[3] = {t.winding1TapTable, t.winding2TapTable,
                      t.winding3TapTable};
  const double cr[3] = {t.winding1LoadDropR, t.winding2LoadDropR,
                        t.winding3LoadDropR};
  const double cx[3] = {t.winding1LoadDropX, t.winding2LoadDropX,
                        t.winding3LoadDropX};
  // PSS/E STAT: 1=all active, 2=W2 OOS, 3=W3 OOS, 4=W1 OOS
  const bool activeWinding[3] = {t.status != 4, t.status != 2, t.status != 3};

  for (int i = 0; i < 3; ++i) {
    ThreeWindingStarLeg leg;
    leg.externalBus = extBuses[i];
    leg.windingNumber = i + 1;
    leg.active = activeWinding[i];
    leg.extBusBaseKV = effectiveBaseKV(extBuses[i]);
    if (t.cw == 1)
      leg.windingExtKV = windv[i] * leg.extBusBaseKV;
    else if (t.cw == 2)
      leg.windingExtKV = windv[i];
    else {
      const double nb = nomv[i] > 0.0 ? nomv[i] : leg.extBusBaseKV;
      leg.windingExtKV = windv[i] * nb;
    }
    if (!std::isfinite(angDeg[i]) || angDeg[i] <= -180.0 || angDeg[i] > 180.0)
      throw std::runtime_error("PSSE Reader: invalid ANG on " + lbl);
    leg.angleRad = Math::degToRad(angDeg[i]);
    leg.controlCode = cod[i];
    leg.tapTable = tab[i];
    leg.loadDropR = cr[i];
    leg.loadDropX = cx[i];

    double rLeg = rStar[i];
    double xLeg = xStar[i];
    if (rLeg < 0.0 && std::abs(rLeg) <= 1e-9)
      rLeg = 0.0;
    if (mNumericalOptions.minimumLineResistancePu && rLeg >= 0.0)
      rLeg = std::max(rLeg, *mNumericalOptions.minimumLineResistancePu);
    if (leg.active) {
      if (rLeg < 0.0)
        throw std::runtime_error("PSSE Reader: negative star-equivalent R on " +
                                 lbl + " winding " + std::to_string(i + 1));
      if (xLeg <= 0.0) {
        if (mNumericalOptions.minimumBranchReactancePu &&
            xLeg >= -1e-9) {
          xLeg = *mNumericalOptions.minimumBranchReactancePu;
        } else {
          throw std::runtime_error(
              "PSSE Reader: non-positive star-equivalent X (" +
              std::to_string(xLeg) + " pu) on " + lbl + " winding " +
              std::to_string(i + 1) +
              "; DPsim Transformer requires positive leakage inductance");
        }
      }
    }
    leg.rStarPu = rLeg;
    leg.xStarPu = xLeg;
    out.legs[i] = leg;
  }

  // Magnetizing admittance at Winding 1 (exact same CM=1/2 semantics)
  TransformerData magProxy;
  magProxy.fromBus = t.fromBus;
  magProxy.toBus = t.toBus;
  magProxy.cm = t.cm;
  magProxy.mag1Pu = t.mag1Pu;
  magProxy.mag2Pu = t.mag2Pu;
  magProxy.impedanceBaseMVA = t.sbase12MVA;
  magProxy.nominal1KV = t.nominal1KV;
  const auto mag = transformerMagnetizingAdmittanceS(magProxy);
  out.mag1S = mag.first;
  out.mag2S = mag.second;
  return out;
}

double Reader::resolveLineCapacitanceF(const BranchData &branch,
                                       int baseBus) const {
  if (mNumericalOptions.lineCapacitanceF)
    return *mNumericalOptions.lineCapacitanceF;
  const double vBase = effectiveBaseKV(baseBus) * 1e3;
  const double omega = 2.0 * PI * mFrequencyHz;
  if (vBase <= 0.0 || omega <= 0.0)
    throw std::runtime_error(
        "PSSE Reader: cannot convert line B to capacitance without positive "
        "voltage/frequency base.");
  // B is total line-charging susceptance in p.u. on the system MVA base.
  return branch.bPu * (mBaseMVA * 1e6) / (vBase * vBase * omega);
}

double Reader::resolveLineShuntConductanceS(const BranchData &branch,
                                            int baseBus, bool fromEnd) const {
  if (mNumericalOptions.lineShuntConductanceS)
    return *mNumericalOptions.lineShuntConductanceS;
  const double gPu = fromEnd ? branch.giPu : branch.gjPu;
  const double vBase = effectiveBaseKV(baseBus) * 1e3;
  if (vBase <= 0.0)
    throw std::runtime_error("PSSE Reader: cannot convert branch shunt G to "
                             "siemens without positive voltage base.");
  return gPu * (mBaseMVA * 1e6) / (vBase * vBase);
}

double Reader::resolveFixedShuntConductanceS(const FixedShuntData &shunt,
                                             int bus) const {
  if (mNumericalOptions.fixedShuntConductanceS)
    return *mNumericalOptions.fixedShuntConductanceS;
  const double vBase = effectiveBaseKV(bus) * 1e3;
  if (vBase <= 0.0)
    throw std::runtime_error("PSSE Reader: cannot convert fixed-shunt G to "
                             "siemens without positive voltage base.");
  // G in the RAW fixed-shunt record is specified as MW at 1.0 pu.
  return shunt.gMW * 1e6 / (vBase * vBase);
}

double Reader::resolveFixedShuntCapacitanceF(const FixedShuntData &shunt,
                                             int bus) const {
  const double vBase = effectiveBaseKV(bus) * 1e3;
  const double omega = 2.0 * PI * mFrequencyHz;
  if (vBase <= 0.0 || omega <= 0.0)
    throw std::runtime_error(
        "PSSE Reader: cannot convert fixed-shunt B to capacitance without "
        "positive voltage/frequency base.");
  // Positive B Mvar at 1.0 pu denotes capacitive injection.
  return shunt.bMvar * 1e6 / (omega * vBase * vBase);
}

void Reader::setNumericalOptions(const NumericalOptions &options) {
  const auto check = [](const std::optional<double> &value, const char *name) {
    if (value && (!std::isfinite(*value) || *value < 0.0))
      throw std::invalid_argument(std::string("PSSE Reader: ") + name +
                                  " must be finite and non-negative.");
  };
  check(options.minimumLineResistancePu, "minimumLineResistancePu");
  if (options.minimumBranchReactancePu &&
      (!std::isfinite(*options.minimumBranchReactancePu) ||
       *options.minimumBranchReactancePu <= 0.0))
    throw std::invalid_argument(
        "PSSE Reader: minimumBranchReactancePu must be finite and strictly "
        "positive.");
  check(options.lineCapacitanceF, "lineCapacitanceF");
  check(options.lineShuntConductanceS, "lineShuntConductanceS");
  check(options.fixedShuntConductanceS, "fixedShuntConductanceS");
  mNumericalOptions = options;
  auto note = [&](const char *name, const std::optional<double> &value) {
    if (value)
      addReport({"regularization", 0, "", name, std::to_string(*value),
                 "NumericalOptions", "", 0,
                 "Explicit study-level numerical regularization; not present "
                 "in the source file"});
  };
  note("minimumLineResistancePu", options.minimumLineResistancePu);
  note("minimumBranchReactancePu", options.minimumBranchReactancePu);
  note("lineCapacitanceF", options.lineCapacitanceF);
  note("lineShuntConductanceS", options.lineShuntConductanceS);
  note("fixedShuntConductanceS", options.fixedShuntConductanceS);
}

void Reader::setThreeWindingTransformerPolicy(
    ThreeWindingTransformerPolicy policy, const std::string &reason) {
  if (policy != ThreeWindingTransformerPolicy::StarEquivalent &&
      policy != ThreeWindingTransformerPolicy::Reject)
    throw std::invalid_argument(
        "PSSE Reader: invalid three-winding transformer policy.");
  mThreeWindingTransformerPolicy = policy;
  const char *name =
      policy == ThreeWindingTransformerPolicy::StarEquivalent
          ? "StarEquivalent"
          : "Reject";
  addReport({"override", 0, "", "ThreeWindingTransformerPolicy", name,
             "Override", "", 0,
             reason.empty() ? "Three-winding transformer expansion policy"
                            : reason});
}

void Reader::setTransformerControlPolicy(TransformerControlPolicy policy,
                                         const std::string &reason) {
  if (policy != TransformerControlPolicy::Strict &&
      policy != TransformerControlPolicy::FrozenTapSnapshotWithWarning)
    throw std::invalid_argument(
        "PSSE Reader: invalid transformer control policy.");
  if (policy == TransformerControlPolicy::FrozenTapSnapshotWithWarning &&
      reason.empty())
    throw std::invalid_argument(
        "PSSE Reader: FrozenTapSnapshotWithWarning requires a study rationale.");
  mTransformerControlPolicy = policy;
  mTransformerControlPolicyReason = reason;
  const char *name =
      policy == TransformerControlPolicy::Strict
          ? "Strict"
          : "FrozenTapSnapshotWithWarning";
  addReport({"override", 0, "", "TransformerControlPolicy", name, "Override",
             "", 0, reason});
}

void Reader::setGeneratorVoltageControlPolicy(
    GeneratorVoltageControlPolicy policy, const std::string &reason) {
  if (policy != GeneratorVoltageControlPolicy::Strict &&
      policy != GeneratorVoltageControlPolicy::LocalBusWithWarning)
    throw std::invalid_argument(
        "PSSE Reader: invalid generator voltage control policy.");
  if (policy == GeneratorVoltageControlPolicy::LocalBusWithWarning &&
      reason.empty())
    throw std::invalid_argument(
        "PSSE Reader: LocalBusWithWarning requires a study rationale.");
  mGeneratorVoltageControlPolicy = policy;
  mGeneratorVoltageControlPolicyReason = reason;
  const char *name =
      policy == GeneratorVoltageControlPolicy::Strict
          ? "Strict"
          : "LocalBusWithWarning";
  addReport({"override", 0, "", "GeneratorVoltageControlPolicy", name,
             "Override", "", 0, reason});
}

void Reader::setZipLoadPolicy(ZipLoadPolicy policy, const std::string &reason) {
  if (policy != ZipLoadPolicy::Reject &&
      policy != ZipLoadPolicy::EquivalentConstantPQWithWarning)
    throw std::invalid_argument("PSSE Reader: invalid ZIP load policy.");
  if (policy == ZipLoadPolicy::EquivalentConstantPQWithWarning &&
      reason.empty())
    throw std::invalid_argument(
        "PSSE Reader: EquivalentConstantPQWithWarning requires a rationale.");
  mZipLoadPolicy = policy;
  mZipLoadPolicyReason = reason;
  const char *name =
      policy == ZipLoadPolicy::Reject ? "Reject"
                                      : "EquivalentConstantPQWithWarning";
  addReport({"override", 0, "", "ZipLoadPolicy", name, "Override", "", 0,
             reason});
}

void Reader::setControllerNumericalOptions(
    const ControllerNumericalOptions &options) {
  if (options.minimumExciterTeS &&
      (!std::isfinite(*options.minimumExciterTeS) ||
       *options.minimumExciterTeS <= 0.0))
    throw std::invalid_argument(
        "PSSE Reader: minimumExciterTeS must be finite and strictly positive.");
  mControllerNumericalOptions = options;
  if (options.minimumExciterTeS)
    addReport({"regularization", 0, "", "minimumExciterTeS",
               std::to_string(*options.minimumExciterTeS),
               "ControllerNumericalOptions", "", 0,
               "Explicit controller-side numerical regularization; separate "
               "from network electrical regularization"});
}

void Reader::setExciterStatic(int bus, const std::string &machineId,
                              const ExciterStaticOverride &p,
                              const std::string &sourceModel) {
  if (sourceModel.empty())
    throw std::invalid_argument(
        "PSSE Reader: ExciterStatic override must document its source model.");
  requireGeneratorRecord(bus, machineId);
  const MachineKey key{bus, normalizeId(machineId)};
  const double values[] = {p.Tr, p.Ta,     p.Tb,     p.Te,
                           p.Ka, p.MaxEfd, p.MinEfd, p.Kbc};
  for (double v : values)
    if (!std::isfinite(v))
      throw std::invalid_argument(
          "PSSE Reader: ExciterStatic override contains a non-finite value.");
  if (p.Tr < 0.0 || p.Ta < 0.0 || p.Tb <= 0.0 || p.Te < 0.0)
    throw std::invalid_argument(
        "PSSE Reader: ExciterStatic requires Tr/Ta/Te >= 0 and Tb > 0.");
  if (std::abs(p.Ka) <= 1e-12)
    throw std::invalid_argument(
        "PSSE Reader: ExciterStatic Ka must be non-zero (DPSim divides by Ka "
        "during initialization).");
  if (p.MinEfd > p.MaxEfd)
    throw std::invalid_argument(
        "PSSE Reader: ExciterStatic MinEfd cannot exceed MaxEfd.");
  mExciterDC1Overrides.erase(key);
  mExciterDC1SimpOverrides.erase(key);
  mExciterST1SimpOverrides.erase(key);
  mExciterOverrides[key] = p;
  reportControllerOverrideSources(
      bus, machineId,
      {"SEXS", "SCRX", "EXST1", "ESST1A", "IEEET1", "EXDC1", "ESDC1A"},
      "ExciterStatic", sourceModel);
  addReport({"override", bus, machineId, "ExciterStatic", sourceModel,
             "Override", "", 0,
             "Explicit source-model approximation; not an automatic model "
             "equivalence"});
}

void Reader::setExciterDC1(int bus, const std::string &machineId,
                           const ExciterDC1Override &p,
                           const std::string &sourceModel) {
  if (sourceModel.empty())
    throw std::invalid_argument(
        "PSSE Reader: ExciterDC1 override must document its source model.");
  requireGeneratorRecord(bus, machineId);
  const MachineKey key{bus, normalizeId(machineId)};
  const double values[] = {p.Tr, p.Ta,  p.Tb,  p.Tc,    p.Tef,   p.Tf,  p.Ka,
                           p.Kef, p.Kf, p.Aef, p.Bef, p.MaxVa, p.MinVa};
  for (double v : values)
    if (!std::isfinite(v))
      throw std::invalid_argument(
          "PSSE Reader: ExciterDC1 override contains a non-finite value.");
  if (p.Tr <= 0.0 || p.Ta <= 0.0 || p.Tb <= 0.0 || p.Tc < 0.0 || p.Tef <= 0.0 ||
      p.Tf <= 0.0)
    throw std::invalid_argument(
        "PSSE Reader: ExciterDC1 requires Tr/Ta/Tb/Tef/Tf > 0 and Tc >= 0 "
        "(DPSim uses Tr, Ta, Tb, Tef and Tf as divisors).");
  if (std::abs(p.Ka) <= 1e-12)
    throw std::invalid_argument(
        "PSSE Reader: ExciterDC1 Ka must be non-zero.");
  if (p.MinVa > p.MaxVa)
    throw std::invalid_argument(
        "PSSE Reader: ExciterDC1 MinVa cannot exceed MaxVa.");
  mExciterOverrides.erase(key);
  mExciterDC1SimpOverrides.erase(key);
  mExciterST1SimpOverrides.erase(key);
  mExciterDC1Overrides[key] = p;
  reportControllerOverrideSources(
      bus, machineId,
      {"SEXS", "SCRX", "EXST1", "ESST1A", "IEEET1", "EXDC1", "ESDC1A"},
      "ExciterDC1", sourceModel);
  addReport({"override", bus, machineId, "ExciterDC1", sourceModel, "Override",
             "", 0, "Native DPsim ExciterDC1 parameters"});
}

void Reader::setExciterDC1Simp(int bus, const std::string &machineId,
                               const ExciterDC1SimpOverride &p,
                               const std::string &sourceModel) {
  if (sourceModel.empty())
    throw std::invalid_argument(
        "PSSE Reader: ExciterDC1Simp override must document its source model.");
  requireGeneratorRecord(bus, machineId);
  const MachineKey key{bus, normalizeId(machineId)};
  const double values[] = {p.Tr,  p.Ta,  p.Tef, p.Tf,    p.Ka,   p.Kef,
                           p.Kf,  p.Aef, p.Bef, p.MaxVa, p.MinVa};
  for (double v : values)
    if (!std::isfinite(v))
      throw std::invalid_argument(
          "PSSE Reader: ExciterDC1Simp override contains a non-finite value.");
  if (p.Tr <= 0.0 || p.Ta <= 0.0 || p.Tef <= 0.0 || p.Tf <= 0.0)
    throw std::invalid_argument(
        "PSSE Reader: ExciterDC1Simp requires Tr/Ta/Tef/Tf > 0 (DPSim uses "
        "them as divisors).");
  if (std::abs(p.Ka) <= 1e-12)
    throw std::invalid_argument(
        "PSSE Reader: ExciterDC1Simp Ka must be non-zero.");
  if (p.MinVa > p.MaxVa)
    throw std::invalid_argument(
        "PSSE Reader: ExciterDC1Simp MinVa cannot exceed MaxVa.");
  mExciterOverrides.erase(key);
  mExciterDC1Overrides.erase(key);
  mExciterST1SimpOverrides.erase(key);
  mExciterDC1SimpOverrides[key] = p;
  reportControllerOverrideSources(
      bus, machineId,
      {"SEXS", "SCRX", "EXST1", "ESST1A", "IEEET1", "EXDC1", "ESDC1A"},
      "ExciterDC1Simp", sourceModel);
  addReport({"override", bus, machineId, "ExciterDC1Simp", sourceModel,
             "Override", "", 0, "Native DPsim ExciterDC1Simp parameters"});
}

void Reader::setExciterST1Simp(int bus, const std::string &machineId,
                               const ExciterST1SimpOverride &p,
                               const std::string &sourceModel) {
  if (sourceModel.empty())
    throw std::invalid_argument(
        "PSSE Reader: ExciterST1Simp override must document its source model.");
  requireGeneratorRecord(bus, machineId);
  const MachineKey key{bus, normalizeId(machineId)};
  const double values[] = {p.Tr, p.Ka, p.MaxVa, p.MinVa};
  for (double v : values)
    if (!std::isfinite(v))
      throw std::invalid_argument(
          "PSSE Reader: ExciterST1Simp override contains a non-finite value.");
  if (p.Tr <= 0.0)
    throw std::invalid_argument(
        "PSSE Reader: ExciterST1Simp requires Tr > 0.");
  if (std::abs(p.Ka) <= 1e-12)
    throw std::invalid_argument(
        "PSSE Reader: ExciterST1Simp Ka must be non-zero.");
  if (p.MinVa > p.MaxVa)
    throw std::invalid_argument(
        "PSSE Reader: ExciterST1Simp MinVa cannot exceed MaxVa.");
  mExciterOverrides.erase(key);
  mExciterDC1Overrides.erase(key);
  mExciterDC1SimpOverrides.erase(key);
  mExciterST1SimpOverrides[key] = p;
  reportControllerOverrideSources(
      bus, machineId,
      {"SEXS", "SCRX", "EXST1", "ESST1A", "IEEET1", "EXDC1", "ESDC1A"},
      "ExciterST1Simp", sourceModel);
  addReport({"override", bus, machineId, "ExciterST1Simp", sourceModel,
             "Override", "", 0, "Native DPsim ExciterST1Simp parameters"});
}

void Reader::setPSS1A(int bus, const std::string &machineId,
                      const PSS1AOverride &p, const std::string &sourceModel) {
  if (sourceModel.empty())
    throw std::invalid_argument(
        "PSSE Reader: PSS1A override must document its source model.");
  requireGeneratorRecord(bus, machineId);
  const MachineKey key{bus, normalizeId(machineId)};
  const double values[] = {p.Kp, p.Kv, p.Kw,     p.T1,     p.T2,
                           p.T3, p.T4, p.Vs_max, p.Vs_min, p.Tw};
  for (double v : values)
    if (!std::isfinite(v))
      throw std::invalid_argument(
          "PSSE Reader: PSS1A override contains a non-finite value.");
  if (p.T1 < 0.0 || p.T2 <= 0.0 || p.T3 < 0.0 || p.T4 <= 0.0 || p.Tw <= 0.0)
    throw std::invalid_argument(
        "PSSE Reader: PSS1A requires T1/T3 >= 0 and T2/T4/Tw > 0.");
  if (p.Vs_min > p.Vs_max)
    throw std::invalid_argument(
        "PSSE Reader: PSS1A Vs_min cannot exceed Vs_max.");
  mPSSOverrides[key] = p;
  reportControllerOverrideSources(
      bus, machineId, {"IEEEST", "PSS1A", "PSS2A", "PSS2B", "PSS4B"}, "PSS1A",
      sourceModel);
  addReport({"override", bus, machineId, "PSS1A", sourceModel, "Override", "",
             0,
             "Explicit source-model approximation; out-of-service source "
             "records are not auto-enabled"});
}

void Reader::setGovernorType1(int bus, const std::string &machineId,
                              const GovernorType1Override &p,
                              const std::string &sourceModel) {
  if (sourceModel.empty())
    throw std::invalid_argument(
        "PSSE Reader: governor override must document its source/model basis.");
  requireGeneratorRecord(bus, machineId);
  const MachineKey key{bus, normalizeId(machineId)};
  const double values[] = {p.T3, p.T4,   p.T5,   p.Tc,   p.Ts,
                           p.R,  p.Tmin, p.Tmax, p.OmRef};
  for (double v : values)
    if (!std::isfinite(v))
      throw std::invalid_argument(
          "PSSE Reader: governor override contains a non-finite value.");
  if (p.T3 < 0.0 || p.T4 < 0.0 || p.T5 <= 0.0 || p.Tc <= 0.0 || p.Ts <= 0.0 ||
      p.R <= 0.0 || p.OmRef <= 0.0)
    throw std::invalid_argument(
        "PSSE Reader: governor requires T3/T4 >= 0 and T5/Tc/Ts/R/OmRef > 0.");
  if (p.Tmin > p.Tmax)
    throw std::invalid_argument(
        "PSSE Reader: governor Tmin cannot exceed Tmax.");
  mHydroGovernorOverrides.erase(key);
  mSteamGovernorOverrides.erase(key);
  mGovernorOverrides[key] = p;
  reportControllerOverrideSources(
      bus, machineId,
      {"TGOV1", "GAST", "HYGOV", "IEEEG1", "IEEEG2", "IEEEG3", "GGOV1",
       "GGOV1DU"},
      "TurbineGovernorType1", sourceModel);
  addReport({"override", bus, machineId, "TurbineGovernorType1", sourceModel,
             "Override", "", 0,
             "Explicit study-level governor parameters; DPSim initializes the "
             "governor reference from the machine PF torque"});
}

void Reader::setHydroTurbineGovernor(int bus, const std::string &machineId,
                                     const HydroTurbineGovernorOverride &p,
                                     const std::string &sourceModel) {
  if (sourceModel.empty())
    throw std::invalid_argument(
        "PSSE Reader: hydro governor override must document its source basis.");
  requireGeneratorRecord(bus, machineId);
  const MachineKey key{bus, normalizeId(machineId)};
  const double values[] = {p.R,    p.T1,   p.T2,    p.T3,
                           p.Pmax, p.Pmin, p.OmRef, p.Tw};
  for (double v : values)
    if (!std::isfinite(v))
      throw std::invalid_argument(
          "PSSE Reader: hydro governor override contains a non-finite value.");
  if (p.R <= 0.0 || p.T1 <= 0.0 || p.T2 < 0.0 || p.T3 <= 0.0 || p.Tw <= 0.0 ||
      p.OmRef <= 0.0)
    throw std::invalid_argument(
        "PSSE Reader: HydroTurbineGovernor requires R, T1, T3, Tw, OmRef > 0 "
        "and T2 >= 0.");
  if (std::abs(p.T1 - p.T3) <= 1e-12)
    throw std::invalid_argument(
        "PSSE Reader: HydroTurbineGovernor requires T1 != T3 (DPsim divides "
        "by T1 - T3).");
  if (p.Pmin > p.Pmax)
    throw std::invalid_argument(
        "PSSE Reader: HydroTurbineGovernor Pmin cannot exceed Pmax.");
  mGovernorOverrides.erase(key);
  mSteamGovernorOverrides.erase(key);
  mHydroGovernorOverrides[key] = p;
  reportControllerOverrideSources(
      bus, machineId,
      {"TGOV1", "GAST", "HYGOV", "IEEEG1", "IEEEG2", "IEEEG3", "GGOV1",
       "GGOV1DU"},
      "HydroTurbineGovernor", sourceModel);
  addReport({"override", bus, machineId, "HydroTurbineGovernor", sourceModel,
             "Override", "", 0,
             "Native DPsim HydroTurbineGovernor + HydroTurbine parameters"});
}

void Reader::setSteamTurbineGovernor(int bus, const std::string &machineId,
                                     const SteamTurbineGovernorOverride &p,
                                     const std::string &sourceModel) {
  if (sourceModel.empty())
    throw std::invalid_argument(
        "PSSE Reader: steam governor override must document its source basis.");
  requireGeneratorRecord(bus, machineId);
  const MachineKey key{bus, normalizeId(machineId)};
  const double values[] = {p.R,     p.T1,    p.T2,    p.T3,    p.dPmax, p.dPmin,
                           p.Pmax,  p.Pmin,  p.OmRef, p.Kbc,   p.Fhp,   p.Fip,
                           p.Flp,   p.Tch,   p.Trh,   p.Tco};
  for (double v : values)
    if (!std::isfinite(v))
      throw std::invalid_argument(
          "PSSE Reader: steam governor override contains a non-finite value.");
  if (p.R <= 0.0 || p.T1 < 0.0 || p.T2 < 0.0 || p.T3 <= 0.0 || p.OmRef <= 0.0 ||
      p.Kbc < 0.0 || p.Tch < 0.0 || p.Trh < 0.0 || p.Tco < 0.0)
    throw std::invalid_argument(
        "PSSE Reader: SteamTurbineGovernor requires R, T3, OmRef > 0 and "
        "T1, T2, Kbc, Tch, Trh, Tco >= 0.");
  if (p.dPmin > p.dPmax)
    throw std::invalid_argument(
        "PSSE Reader: SteamTurbineGovernor dPmin cannot exceed dPmax.");
  if (p.Pmin > p.Pmax)
    throw std::invalid_argument(
        "PSSE Reader: SteamTurbineGovernor Pmin cannot exceed Pmax.");
  const double fracSum = p.Fhp + p.Fip + p.Flp;
  if (std::abs(fracSum - 1.0) > 1e-9)
    throw std::invalid_argument(
        "PSSE Reader: SteamTurbine requires Fhp + Fip + Flp == 1.0.");
  mGovernorOverrides.erase(key);
  mHydroGovernorOverrides.erase(key);
  mSteamGovernorOverrides[key] = p;
  reportControllerOverrideSources(
      bus, machineId,
      {"TGOV1", "GAST", "HYGOV", "IEEEG1", "IEEEG2", "IEEEG3", "GGOV1",
       "GGOV1DU"},
      "SteamTurbineGovernor", sourceModel);
  addReport({"override", bus, machineId, "SteamTurbineGovernor", sourceModel,
             "Override", "", 0,
             "Native DPsim SteamTurbineGovernor + SteamTurbine parameters"});
}

void Reader::setMachineSaturationPolicy(MachineSaturationPolicy policy,
                                        const std::string &reason) {
  if (policy != MachineSaturationPolicy::RejectNonZero &&
      policy != MachineSaturationPolicy::IgnoreWithWarning)
    throw std::invalid_argument(
        "PSSE Reader: invalid machine saturation policy.");
  if (reason.empty())
    throw std::invalid_argument("PSSE Reader: saturation policy changes must "
                                "document the study rationale.");
  mMachineSaturationPolicy = policy;
  mMachineSaturationPolicyReason = reason;
  const char *name = policy == MachineSaturationPolicy::RejectNonZero
                         ? "RejectNonZero"
                         : "IgnoreWithWarning";
  addReport({"override", 0, "", "MachineSaturationPolicy", name, "Override", "",
             0, reason});
  if (policy == MachineSaturationPolicy::IgnoreWithWarning)
    mWarnings.push_back("Non-zero PSS/E machine saturation S1/S12 will be "
                        "ignored by explicit study policy: " +
                        reason);
}

void Reader::setL0Policy(int bus, const std::string &machineId,
                         const L0Policy &policy, const std::string &domain) {
  if (policy.kind != L0PolicyKind::Unspecified &&
      policy.kind != L0PolicyKind::Zero &&
      policy.kind != L0PolicyKind::FromXl && policy.kind != L0PolicyKind::Fixed)
    throw std::invalid_argument("PSSE Reader: invalid L0 policy.");
  requireGeneratorRecord(bus, machineId);
  if (policy.kind == L0PolicyKind::Fixed &&
      (!std::isfinite(policy.fixedValuePu) || policy.fixedValuePu < 0.0))
    throw std::invalid_argument(
        "PSSE Reader: fixed L0 must be finite and non-negative pu.");

  std::string d = domain;
  d = trim(d);
  std::transform(d.begin(), d.end(), d.begin(), [](unsigned char c) {
    return static_cast<char>(std::toupper(c));
  });
  if (d != "ALL" && d != "PF" && d != "SP" && d != "DP" && d != "EMT")
    throw std::invalid_argument(
        "PSSE Reader: L0 policy domain must be ALL, PF, SP, DP or EMT.");

  const auto key = std::make_tuple(bus, normalizeId(machineId), d);
  mL0Policies[key] = policy;
  std::string value =
      policy.kind == L0PolicyKind::Unspecified ? "Unspecified"
      : policy.kind == L0PolicyKind::Zero      ? "Zero"
      : policy.kind == L0PolicyKind::FromXl
          ? "FromXl"
          : "Fixed(" + std::to_string(policy.fixedValuePu) + ")";
  addReport({"override", bus, machineId, "L0Policy[" + d + "]", value,
             "Override", "", 0,
             "Explicit domain-specific L0 rule; FromXl is a modelling choice, "
             "not a universal source-file default"});
}

L0Policy Reader::l0Policy(int bus, const std::string &machineId,
                          const std::string &domain) const {
  std::string d = trim(domain);
  std::transform(d.begin(), d.end(), d.begin(), [](unsigned char c) {
    return static_cast<char>(std::toupper(c));
  });
  if (d != "ALL" && d != "PF" && d != "SP" && d != "DP" && d != "EMT")
    throw std::invalid_argument(
        "PSSE Reader: L0 policy domain must be ALL, PF, SP, DP or EMT.");

  const auto machine = normalizeId(machineId);
  auto it = mL0Policies.find(std::make_tuple(bus, machine, d));
  if (it != mL0Policies.end())
    return it->second;
  if (d == "PF") {
    it = mL0Policies.find(std::make_tuple(bus, machine, "SP"));
    if (it != mL0Policies.end())
      return it->second;
  }
  it = mL0Policies.find(std::make_tuple(bus, machine, "ALL"));
  if (it != mL0Policies.end())
    return it->second;
  // Study-wide defaults: specific domain first, then ALL.
  auto def = mDefaultL0Policies.find(d);
  if (def == mDefaultL0Policies.end() && d == "PF")
    def = mDefaultL0Policies.find("SP");
  if (def == mDefaultL0Policies.end())
    def = mDefaultL0Policies.find("ALL");
  return def == mDefaultL0Policies.end() ? L0Policy{} : def->second;
}

void Reader::setDefaultL0Policy(const L0Policy &policy,
                                const std::string &domain) {
  if (policy.kind != L0PolicyKind::Unspecified &&
      policy.kind != L0PolicyKind::Zero &&
      policy.kind != L0PolicyKind::FromXl && policy.kind != L0PolicyKind::Fixed)
    throw std::invalid_argument("PSSE Reader: invalid default L0 policy.");
  std::string d = trim(domain);
  std::transform(d.begin(), d.end(), d.begin(), [](unsigned char c) {
    return static_cast<char>(std::toupper(c));
  });
  if (d != "ALL" && d != "PF" && d != "SP" && d != "DP" && d != "EMT")
    throw std::invalid_argument(
        "PSSE Reader: L0 policy domain must be ALL, PF, SP, DP or EMT.");
  if (policy.kind == L0PolicyKind::Fixed &&
      (!std::isfinite(policy.fixedValuePu) || policy.fixedValuePu < 0.0))
    throw std::invalid_argument(
        "PSSE Reader: fixed L0 must be finite and non-negative.");
  mDefaultL0Policies[d] = policy;
  addReport({"override", 0, "", "DefaultL0Policy", d, "Override", "", 0,
             "Study-wide default zero-sequence inductance policy"});
}

double Reader::resolveL0Pu(int bus, const std::string &machineId, double xlPu,
                           const std::string &domain) const {
  std::string d = trim(domain);
  std::transform(d.begin(), d.end(), d.begin(), [](unsigned char c) {
    return static_cast<char>(std::toupper(c));
  });
  if (d != "PF" && d != "SP" && d != "DP" && d != "EMT")
    throw std::invalid_argument(
        "PSSE Reader: L0 resolution domain must be PF, SP, DP or EMT.");

  const auto policy = l0Policy(bus, machineId, d);
  switch (policy.kind) {
  case L0PolicyKind::Zero:
    return 0.0;
  case L0PolicyKind::FromXl:
    if (!std::isfinite(xlPu) || xlPu < 0.0)
      throw std::invalid_argument("PSSE Reader: Xl used to resolve L0 must be "
                                  "finite and non-negative.");
    return xlPu;
  case L0PolicyKind::Fixed:
    return policy.fixedValuePu;
  case L0PolicyKind::Unspecified:
    throw std::runtime_error("PSSE Reader: L0 is unspecified for bus " +
                             std::to_string(bus) + ", machine ID '" +
                             machineId + "', domain " + d +
                             ". Set an explicit Zero, FromXl or Fixed policy.");
  }
  throw std::logic_error("PSSE Reader: invalid L0 policy.");
}

void Reader::setGeneratorRepresentation(
    int bus, const std::string &machineId,
    GeneratorRepresentation representation) {
  if (representation != GeneratorRepresentation::DynamicMachine &&
      representation != GeneratorRepresentation::NetworkInjection &&
      representation != GeneratorRepresentation::Ignore)
    throw std::invalid_argument(
        "PSSE Reader: invalid generator representation.");
  requireGeneratorRecord(bus, machineId);
  mGeneratorRepresentations[{bus, normalizeId(machineId)}] = representation;
  std::string value =
      representation == GeneratorRepresentation::DynamicMachine
          ? "DynamicMachine"
      : representation == GeneratorRepresentation::NetworkInjection
          ? "NetworkInjection"
          : "Ignore";
  addReport(
      {"override", bus, machineId, "GeneratorRepresentation", value, "Override",
       "", 0,
       "Explicit representation choice; no GENCLS/H=0 heuristic is applied"});
}

bool Reader::hasGeneratorRepresentation(int bus,
                                        const std::string &machineId) const {
  return mGeneratorRepresentations.find({bus, normalizeId(machineId)}) !=
         mGeneratorRepresentations.end();
}

GeneratorRepresentation
Reader::generatorRepresentation(int bus, const std::string &machineId) const {
  const auto it = mGeneratorRepresentations.find({bus, normalizeId(machineId)});
  if (it == mGeneratorRepresentations.end())
    throw std::out_of_range(
        "PSSE Reader: no explicit generator representation for bus " +
        std::to_string(bus) + ", machine ID '" + machineId + "'.");
  return it->second;
}

void Reader::setDefaultGeneratorModel(GeneratorModelKind model,
                                      const std::string &reason) {
  if (reason.empty())
    throw std::invalid_argument(
        "PSSE Reader: default generator model selection must include a "
        "provenance reason.");
  if (model != GeneratorModelKind::VBR3 && model != GeneratorModelKind::VBR4 &&
      model != GeneratorModelKind::VBR5 && model != GeneratorModelKind::VBR6a &&
      model != GeneratorModelKind::VBR6b)
    throw std::invalid_argument(
        "PSSE Reader: invalid default DPSim VBR machine model.");
  mDefaultGeneratorModel = model;
  const char *name = model == GeneratorModelKind::VBR3    ? "VBR3"
                     : model == GeneratorModelKind::VBR4  ? "VBR4"
                     : model == GeneratorModelKind::VBR5  ? "VBR5"
                     : model == GeneratorModelKind::VBR6a ? "VBR6a"
                                                          : "VBR6b";
  addReport({"override", 0, "", "DefaultDPSimMachineModel", name, "Override",
             mDyrFile, 0, reason});
}

void Reader::clearDefaultGeneratorModel() {
  if (mDefaultGeneratorModel) {
    mDefaultGeneratorModel.reset();
    addReport({"override", 0, "", "DefaultDPSimMachineModel", "auto",
               "Override", mDyrFile, 0,
               "Cleared study-wide VBR model selection; using DYR-derived "
               "machine order (GENSAE/GENSAL -> VBR5, GENROU/GENROE -> VBR6b)"});
  }
}

void Reader::setGeneratorModelOverride(int bus, const std::string &machineId,
                                       GeneratorModelKind model,
                                       const std::string &reason) {
  requireGeneratorRecord(bus, machineId);
  if (reason.empty())
    throw std::invalid_argument("PSSE Reader: generator model override must "
                                "include a provenance reason.");
  const std::size_t sourceLine = machineModelSourceLine(bus, machineId);
  if (sourceLine == 0)
    throw std::out_of_range("PSSE Reader: no dynamic GEN model for bus " +
                            std::to_string(bus) + ", machine ID '" + machineId +
                            "'.");
  if (model != GeneratorModelKind::VBR3 && model != GeneratorModelKind::VBR4 &&
      model != GeneratorModelKind::VBR5 && model != GeneratorModelKind::VBR6a &&
      model != GeneratorModelKind::VBR6b)
    throw std::invalid_argument(
        "PSSE Reader: invalid DPSim VBR machine model override.");
  mGeneratorModelOverrides[{bus, normalizeId(machineId)}] = model;
  const char *name = model == GeneratorModelKind::VBR3    ? "VBR3"
                     : model == GeneratorModelKind::VBR4  ? "VBR4"
                     : model == GeneratorModelKind::VBR5  ? "VBR5"
                     : model == GeneratorModelKind::VBR6a ? "VBR6a"
                                                          : "VBR6b";
  addReport({"override", bus, machineId, "DPSimMachineModel", name, "Override",
             mDyrFile, sourceLine, reason});
}

bool Reader::hasGeneratorModelOverride(int bus,
                                       const std::string &machineId) const {
  return mGeneratorModelOverrides.find({bus, normalizeId(machineId)}) !=
         mGeneratorModelOverrides.end();
}

GeneratorModelKind
Reader::generatorModelOverride(int bus, const std::string &machineId) const {
  const auto it = mGeneratorModelOverrides.find({bus, normalizeId(machineId)});
  if (it == mGeneratorModelOverrides.end())
    throw std::out_of_range(
        "PSSE Reader: no explicit DPSim machine model override for bus " +
        std::to_string(bus) + ", machine ID '" + machineId + "'.");
  return it->second;
}

void Reader::setDynamicLoadRepresentation(
    DynamicLoadRepresentation representation, const std::string &reason) {
  if (representation != DynamicLoadRepresentation::ConstantImpedance)
    throw std::invalid_argument(
        "PSSE Reader: this Reader currently supports only ConstantImpedance "
        "loads for DP/EMT. ConstantPower dynamic loads are not implemented "
        "by the native components used here.");
  if (reason.empty())
    throw std::invalid_argument("PSSE Reader: dynamic load representation must "
                                "include a provenance reason.");
  mDynamicLoadRepresentation = representation;
  const char *name = representation == DynamicLoadRepresentation::ConstantPower
                         ? "ConstantPower"
                         : "ConstantImpedance";
  addReport({"override", 0, "", "DynamicLoadRepresentation", name, "Override",
             mRawFile, 0, reason});
  for (const auto &model : mDyrLoadModels) {
    if (!model.inService)
      continue;
    const std::string note =
        "Explicit dynamic-load choice replaces this PSS/E DYR load model with "
        "the selected native load representation: " +
        reason;
    addReport({"warning", model.bus, model.id, model.model, name, "DYR",
               mDyrFile, model.sourceLine, note});
  }
  for (const auto &model : mDydLoadModels) {
    if (!model.inService)
      continue;
    const std::string note = "Explicit dynamic-load choice replaces this PSLF "
                             "DYD load-characteristic model with the selected "
                             "native load representation: " +
                             reason;
    addReport({"warning", model.bus, model.id, model.model, name, "DYD",
               mDydFile, model.sourceLine, note});
  }
}

void Reader::setMachineParameter(int bus, const std::string &machineId,
                                 const std::string &parameter, double value,
                                 const std::string &reason) {
  if (parameter.empty())
    throw std::invalid_argument(
        "PSSE Reader: machine parameter name cannot be empty.");
  if (reason.empty())
    throw std::invalid_argument("PSSE Reader: missing machine parameter "
                                "override must include a provenance reason.");
  if (!std::isfinite(value))
    throw std::invalid_argument(
        "PSSE Reader: machine parameter override must be finite.");
  if (!hasMachineModel(bus, machineId))
    throw std::out_of_range("PSSE Reader: no DYR/DYD machine model for bus " +
                            std::to_string(bus) + ", machine ID '" + machineId +
                            "' to attach parameter override.");
  const auto key =
      std::make_tuple(bus, normalizeId(machineId), normalizeId(parameter));
  mMachineParameterOverrides[key] = value;
  addReport({"override", bus, machineId, parameter, std::to_string(value),
             "Override", "", 0,
             reason.empty() ? "Explicit parameter override" : reason});
}

bool Reader::machineParameterOverride(int bus, const std::string &machineId,
                                      const std::string &parameter,
                                      double &value) const {
  const auto it = mMachineParameterOverrides.find(
      std::make_tuple(bus, normalizeId(machineId), normalizeId(parameter)));
  if (it == mMachineParameterOverrides.end())
    return false;
  value = it->second;
  return true;
}

SourceControllerMapSummary
Reader::mapSourceControllers(const SourceControllerMapOptions &options) {
  if (!mLoaded)
    throw std::logic_error("PSSE Reader: loadCase() must be called before "
                           "mapSourceControllers().");
  if (!std::isfinite(options.simpleExciterTr) || options.simpleExciterTr < 0.0)
    throw std::invalid_argument(
        "PSSE Reader: simple exciter Tr must be finite and non-negative.");

  SourceControllerMapSummary summary;
  constexpr double tol = 1e-10;
  const auto closeToZero = [](double x) { return std::abs(x) <= 1e-10; };
  const auto skip = [&](const GeneratorData &g, const std::string &model,
                        const std::string &why) {
    ++summary.skipped;
    const std::string text = model + " of generator " + std::to_string(g.bus) +
                             "/" + g.id + " not mapped: " + why;
    mWarnings.push_back(text);
    addReport({"warning", g.bus, g.id, model, "", "Reader", "", 0, text});
  };
  const auto sizeOk = [&](const GeneratorData &g,
                          const ResolvedDynamicModelData &m, std::size_t need) {
    if (m.parameters.size() >= need)
      return true;
    skip(g, m.model,
         "record has " + std::to_string(m.parameters.size()) +
             " parameters, at least " + std::to_string(need) + " are required");
    return false;
  };

  for (const auto &g : mGenerators) {
    if (g.status == 0)
      continue;
    const MachineKey key{g.bus, normalizeId(g.id)};
    if (hasGeneratorRepresentation(g.bus, g.id) &&
        generatorRepresentation(g.bus, g.id) !=
            GeneratorRepresentation::DynamicMachine)
      continue;

    const auto models = dynamicModelsForGenerator(g.bus, g.id);
    std::vector<const ResolvedDynamicModelData *> exciters, stabilizers,
        governors;
    for (const auto &m : models) {
      if (m.model == "SEXS" || m.model == "SCRX" || m.model == "EXST1" ||
          m.model == "ESST1A" || m.model == "IEEET1" || m.model == "EXDC1" ||
          m.model == "ESDC1A")
        exciters.push_back(&m);
      else if (m.model == "IEEEST")
        stabilizers.push_back(&m);
      else if (m.model == "IEEEG1" || m.model == "IEEEG2")
        governors.push_back(&m);
    }

    const auto computeExponentialSaturation =
        [](double e1, double se1, double e2, double se2, double &aef,
           double &bef, std::string &error) -> bool {
      if (!std::isfinite(e1) || !std::isfinite(se1) || !std::isfinite(e2) ||
          !std::isfinite(se2) || se1 < 0.0 || se2 < 0.0) {
        error = "saturation points (E1, SE1, E2, SE2) must be finite with "
                "non-negative SE values";
        return false;
      }
      if (std::abs(se1) <= 1e-12 && std::abs(se2) <= 1e-12) {
        aef = 0.0;
        bef = 0.0;
        return true;
      }
      if (se1 <= 0.0 || se2 <= 0.0 || e1 <= 0.0 || e2 <= 0.0 ||
          std::abs(e2 - e1) <= 1e-12) {
        error = "exponential exciter saturation Se(E)=Aef*exp(Bef*E) requires "
                "positive E1, E2 (E1 != E2) and strictly positive SE1, SE2 "
                "(or SE1 == SE2 == 0 for linear excitation)";
        return false;
      }
      bef = std::log(se2 / se1) / (e2 - e1);
      aef = se1 * std::exp(-bef * e1);
      if (!std::isfinite(aef) || !std::isfinite(bef)) {
        error = "computed exponential saturation coefficients are non-finite";
        return false;
      }
      return true;
    };

    bool hasExciter = mExciterOverrides.count(key) != 0 ||
                      mExciterDC1Overrides.count(key) != 0 ||
                      mExciterDC1SimpOverrides.count(key) != 0 ||
                      mExciterST1SimpOverrides.count(key) != 0;
    if (options.useExciter && !hasExciter && exciters.size() > 1) {
      for (const auto *m : exciters)
        skip(g, m->model,
             "multiple in-service excitation models are attached to this "
             "machine; select one explicitly");
    } else if (options.useExciter && !hasExciter && exciters.size() == 1) {
      const auto &m = *exciters.front();
      const auto &p = m.parameters;
      if (m.model == "IEEET1") {
        // PSS/E v33 IEEET1: TR, KA, TA, VRMAX, VRMIN, KE, TE, KF, TF,
        // SWITCH, E1, SE1, E2, SE2 (14 params, no Tb/Tc lead-lag).
        if (sizeOk(g, m, 14)) {
          if (!closeToZero(p[9])) {
            skip(g, m.model,
                 "non-zero SWITCH parameter is not supported by ExciterDC1Simp");
          } else {
            double aef = 0.0, bef = 0.0;
            std::string satErr;
            if (!computeExponentialSaturation(p[10], p[11], p[12], p[13], aef,
                                              bef, satErr)) {
              skip(g, m.model, satErr);
            } else {
              ExciterDC1SimpOverride o;
              o.Tr = p[0];
              o.Ka = p[1];
              o.Ta = p[2];
              o.MaxVa = p[3];
              o.MinVa = p[4];
              o.Kef = p[5];
              o.Tef = p[6];
              o.Kf = p[7];
              o.Tf = p[8];
              o.Aef = aef;
              o.Bef = bef;
              try {
                setExciterDC1Simp(
                    g.bus, g.id, o,
                    "IEEET1-to-ExciterDC1Simp (exact IEEE Type 1 DC exciter "
                    "mapping with exponential saturation)");
                ++summary.exciters;
                hasExciter = true;
              } catch (const std::exception &e) {
                skip(g, m.model, e.what());
              }
            }
          }
        }
      } else if (m.model == "EXDC1" || m.model == "ESDC1A") {
        // PSS/E v33 EXDC1/ESDC1A: TR, KA, TA, TB, TC, VRMAX, VRMIN, KE, TE,
        // KF, TF1, SWITCH, E1, SE1, E2, SE2 (16 params).
        if (sizeOk(g, m, 16)) {
          if (!closeToZero(p[11])) {
            skip(g, m.model,
                 "non-zero SWITCH parameter is not supported by ExciterDC1");
          } else {
            double aef = 0.0, bef = 0.0;
            std::string satErr;
            if (!computeExponentialSaturation(p[12], p[13], p[14], p[15], aef,
                                              bef, satErr)) {
              skip(g, m.model, satErr);
            } else if (closeToZero(p[3]) && closeToZero(p[4])) {
              ExciterDC1SimpOverride o;
              o.Tr = p[0];
              o.Ka = p[1];
              o.Ta = p[2];
              o.MaxVa = p[5];
              o.MinVa = p[6];
              o.Kef = p[7];
              o.Tef = p[8];
              o.Kf = p[9];
              o.Tf = p[10];
              o.Aef = aef;
              o.Bef = bef;
              try {
                setExciterDC1Simp(
                    g.bus, g.id, o,
                    m.model + "-to-ExciterDC1Simp (Tb=Tc=0 exact DC1 mapping "
                              "with exponential saturation)");
                ++summary.exciters;
                hasExciter = true;
              } catch (const std::exception &e) {
                skip(g, m.model, e.what());
              }
            } else {
              ExciterDC1Override o;
              o.Tr = p[0];
              o.Ka = p[1];
              o.Ta = p[2];
              o.Tb = p[3];
              o.Tc = p[4];
              o.MaxVa = p[5];
              o.MinVa = p[6];
              o.Kef = p[7];
              o.Tef = p[8];
              o.Kf = p[9];
              o.Tf = p[10];
              o.Aef = aef;
              o.Bef = bef;
              try {
                setExciterDC1(
                    g.bus, g.id, o,
                    m.model + "-to-ExciterDC1 (exact IEEE DC1 exciter mapping "
                              "with exponential saturation)");
                ++summary.exciters;
                hasExciter = true;
              } catch (const std::exception &e) {
                skip(g, m.model, e.what());
              }
            }
          }
        }
      } else {
      ExciterStaticOverride o;
      bool ok = false;

      if (m.model == "SEXS") {
        // PSS/E v33: TATB (ratio TA/TB), TB, K, TE, EMIN, EMAX.
        if ((ok = sizeOk(g, m, 6))) {
          o.Tr = options.simpleExciterTr;
          o.Ta = p[0] * p[1];
          o.Tb = p[1];
          o.Ka = p[2];
          o.Te = p[3];
          o.MinEfd = p[4];
          o.MaxEfd = p[5];
        }
      } else if (m.model == "SCRX") {
        // SCRX shares the six-parameter lead-lag/gain/output-lag core, but
        // also models the source switch and negative-field/crowbar logic.
        // Its reduction to ExciterStatic is therefore an opt-in approximation.
        if (!options.allowApproximateExciters) {
          skip(g, m.model,
               "SCRX-to-ExciterStatic reduction is approximate (source switch "
               "and field-current/crowbar logic are omitted); set "
               "allow_approximate_exciters=true to opt in");
        } else if ((ok = sizeOk(g, m, 8))) {
          if (std::abs(p[6]) > tol && std::abs(p[6] - 1.0) > tol) {
            skip(g, m.model, "SCRX Cswitch must be 0 or 1");
            ok = false;
          } else {
            o.Tr = options.simpleExciterTr;
            o.Ta = p[0] * p[1];
            o.Tb = p[1];
            o.Ka = p[2];
            o.Te = p[3];
            o.MinEfd = p[4];
            o.MaxEfd = p[5];
          }
        }
      } else if (m.model == "EXST1") {
        if (!options.allowApproximateExciters) {
          skip(g, m.model,
               "EXST1 reduction to ExciterStatic is approximate; set "
               "allow_approximate_exciters=true to opt in");
        } else if ((ok = sizeOk(g, m, 12))) {
          // PSS/E v33: TR,VIMAX,VIMIN,TC,TB,KA,TA,VRMAX,VRMIN,KC,KF,TF.
          // PSLF DYD appends VAMAX/VAMIN at indices 14/15 while leaving
          // VRMAX/VRMIN unconstrained (+/-999); prefer VAMAX/VAMIN for DYD.
          // ExciterStatic keeps the sensing filter, one lead-lag, regulator gain,
          // regulator lag and output limits; input/error limits and feedback
          // paths KC/KF/TF are omitted and explicitly reported as an approximation.
          o.Tr = p[0];
          o.Ta = p[3]; // TC is the lead numerator
          o.Tb = p[4]; // TB is the lag denominator
          o.Ka = p[5];
          o.Te = p[6];
          if (m.source == "DYD" && p.size() >= 16) {
            o.MaxEfd = p[14];
            o.MinEfd = p[15];
          } else {
            o.MaxEfd = p[7];
            o.MinEfd = p[8];
          }
        }
      } else { // ESST1A
        if (!options.allowApproximateExciters) {
          skip(g, m.model,
               "ESST1A reduction to ExciterStatic is approximate; set "
               "allow_approximate_exciters=true to opt in");
        } else if ((ok = sizeOk(g, m, 20))) {
          // PSS/E v33 ESST1A order: UEL,VOS,TR,VIMAX,VIMIN,TC,TB,TC1,TB1,KA,
          // TA,VAMAX,VAMIN,VRMAX,VRMIN,KC,KF,TF,KLR,ILR.
          // ExciterStatic can retain the sensing filter, first lead-lag, gain,
          // regulator lag and VR limits. The second lead-lag must be unity;
          // auxiliary inputs, intermediate limits, feedback and field-current
          // limiting are intentionally omitted by this opt-in approximation.
          if (std::abs(p[7] - p[8]) > tol) {
            skip(g, m.model,
                 "the second ESST1A lead-lag (TC1/TB1) is not unity and cannot "
                 "be represented by ExciterStatic");
          } else {
            o.Tr = p[2];
            o.Ta = p[5]; // TC lead numerator
            o.Tb = p[6]; // TB lag denominator
            o.Ka = p[9];
            o.Te = p[10];
            o.MaxEfd = p[13];
            o.MinEfd = p[14];
            ok = true;
          }
        }
      }

      if (ok) {
        try {
          std::string note = m.model + "-to-ExciterStatic approximation";
          if (m.model == "SCRX")
            note += " (omits the SCRX source-switch multiplier and "
                    "field-current/crowbar negative-field logic)";
          else if (m.model == "EXST1")
            note += " (omits VIMAX/VIMIN and KC/KF/TF feedback paths)";
          else if (m.model == "ESST1A")
            note += " (second lead-lag unity; omits UEL/VOS, Vi/VA limits, "
                    "KC/KF/TF and field-current limiter)";
          else
            note += " (SEXS transfer function mapping)";
          setExciterStatic(g.bus, g.id, o, note);
          ++summary.exciters;
          hasExciter = true;
          if (m.model == "SCRX" || m.model == "EXST1" || m.model == "ESST1A") {
            const std::string warning =
                "Approximate controller mapping used for " + m.model +
                " at generator " + std::to_string(g.bus) + "/" + g.id +
                "; inspect the Reader report before treating it as a "
                "source-model equivalent.";
            mWarnings.push_back(warning);
            addReport({"warning", g.bus, g.id, m.model, "ExciterStatic",
                       "Reader", m.source == "DYD" ? mDydFile : mDyrFile,
                       m.sourceLine, warning});
          }
        } catch (const std::exception &e) {
          skip(g, m.model, e.what());
        }
      }
      }
    } else if (options.useExciter && !hasExciter && exciters.empty()) {
      // A PSS may still be considered below; it will be reported as requiring
      // an excitation system.
    }

    const bool hasGovernor = mGovernorOverrides.count(key) != 0 ||
                             mHydroGovernorOverrides.count(key) != 0 ||
                             mSteamGovernorOverrides.count(key) != 0;
    if (options.useGovernor && !hasGovernor && governors.size() > 1) {
      for (const auto *m : governors)
        skip(g, m->model,
             "multiple in-service governor models are attached to this "
             "machine; select one explicitly");
    } else if (options.useGovernor && !hasGovernor && governors.size() == 1) {
      const auto &m = *governors.front();
      const auto &p = m.parameters;
      if (m.model == "IEEEG2") {
        // PSS/E v33 IEEEG2: K, T1, T2, T3, PMAX, PMIN, T4 (Tw).
        if (sizeOk(g, m, 7)) {
          if (!std::isfinite(p[0]) || p[0] <= 0.0) {
            skip(g, m.model, "IEEEG2 gain K must be positive (R = 1/K)");
          } else {
            HydroTurbineGovernorOverride o;
            o.R = 1.0 / p[0];
            o.T1 = p[1];
            o.T2 = p[2];
            o.T3 = p[3];
            o.Pmax = p[4];
            o.Pmin = p[5];
            o.OmRef = 1.0;
            o.Tw = p[6];
            try {
              setHydroTurbineGovernor(
                  g.bus, g.id, o,
                  "IEEEG2-to-HydroTurbineGovernor+HydroTurbine (exact linear "
                  "hydro governor/turbine transfer function)");
              ++summary.governors;
            } catch (const std::exception &e) {
              skip(g, m.model, e.what());
            }
          }
        }
      } else if (m.model == "IEEEG1") {
        // PSS/E v33 IEEEG1 (22 params): JBUS, M, K, T1, T2, T3, Uo, Uc,
        // Pmax, Pmin, T4, K1, K2, T5, K3, K4, T6, K5, K6, T7, K7, K8.
        if (sizeOk(g, m, 22)) {
          const bool crossCompound =
              !closeToZero(p[0]) || !closeToZero(p[1]) || !closeToZero(p[12]) ||
              !closeToZero(p[15]) || !closeToZero(p[18]) ||
              !closeToZero(p[20]) || !closeToZero(p[21]);
          if (crossCompound) {
            skip(g, m.model,
                 "only single-shaft tandem-compound IEEEG1 (JBUS=0, M=0, "
                 "K2=K4=K6=K7=K8=0) maps exactly to SteamTurbineGovernor + "
                 "SteamTurbine");
          } else if (!std::isfinite(p[2]) || p[2] <= 0.0) {
            skip(g, m.model, "IEEEG1 gain K must be positive (R = 1/K)");
          } else {
            SteamTurbineGovernorOverride o;
            o.R = 1.0 / p[2];
            o.T1 = p[3];
            o.T2 = p[4];
            o.T3 = p[5];
            o.dPmax = p[6];
            o.dPmin = p[7];
            o.Pmax = p[8];
            o.Pmin = p[9];
            o.OmRef = 1.0;
            o.Kbc = 0.0;
            o.Tch = p[10];
            o.Fhp = p[11];
            o.Trh = p[13];
            o.Fip = p[14];
            o.Tco = p[16];
            o.Flp = p[17];
            try {
              setSteamTurbineGovernor(
                  g.bus, g.id, o,
                  "IEEEG1-to-SteamTurbineGovernor+SteamTurbine (exact "
                  "single-shaft tandem-compound steam turbine/governor)");
              ++summary.governors;
            } catch (const std::exception &e) {
              skip(g, m.model, e.what());
            }
          }
        }
      }
    }

    if (!options.usePSS || stabilizers.empty())
      continue;
    if (mPSSOverrides.count(key) != 0)
      continue; // a manually registered override always has precedence
    if (stabilizers.size() > 1) {
      for (const auto *m : stabilizers)
        skip(g, m->model,
             "multiple in-service stabilizer models are attached to this "
             "machine; select one explicitly");
      continue;
    }
    const auto &m = *stabilizers.front();
    if (!hasExciter) {
      skip(g, "IEEEST",
           "DPsim attaches PSS1A to an excitation system; register an exciter "
           "override or opt into a supported exciter mapping");
      continue;
    }
    if (!sizeOk(g, m, 19))
      continue;
    const auto &p = m.parameters;
    // PSS/E IEEEST: MODE,BUSR,A1..A6,T1..T6,KS,LSMAX,LSMIN,VCU,VCL.
    const bool filterTerms =
        std::any_of(p.begin() + 2, p.begin() + 8,
                    [&](double a) { return !closeToZero(a); });
    const bool trailingTerms =
        p.size() > 19 && std::any_of(p.begin() + 19, p.end(),
                                     [&](double a) { return !closeToZero(a); });
    if (std::abs(p[0] - 1.0) > tol || !closeToZero(p[1]) || filterTerms ||
        !closeToZero(p[17]) || !closeToZero(p[18]) || trailingTerms ||
        !(p[13] > 0.0) || !(p[9] > 0.0) || !(p[11] > 0.0)) {
      skip(g, "IEEEST",
           "only MODE=1 (local speed input), BUSR=0, A1..A6=0, VCU=VCL=0 and "
           "positive T2/T4/T6 map to PSS1A");
      continue;
    }
    PSS1AOverride o;
    o.Kp = 0.0;
    o.Kv = 0.0;
    o.Kw = p[14] * p[12] /
           p[13]; // KS*T5/T6 gives the same washout transfer function
    o.Tw = p[13];
    o.T1 = p[8];
    o.T2 = p[9];
    o.T3 = p[10];
    o.T4 = p[11];
    o.Vs_max = p[15];
    o.Vs_min = p[16];
    try {
      setPSS1A(g.bus, g.id, o,
               "IEEEST-to-PSS1A (MODE=1, BUSR=0, A1..A6=0, VCU=VCL=0; "
               "identical linear transfer function and limits)");
      ++summary.stabilizers;
    } catch (const std::exception &e) {
      skip(g, "IEEEST", e.what());
    }
  }
  return summary;
}

} // namespace CPS::PSSE
