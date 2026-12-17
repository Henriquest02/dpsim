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
  parsed.mRawFile = rawFile;
  parsed.mDyrFile = dyrFile;
  parsed.mDydFile = dydFile;

  detail::ParseDiagnostics diag;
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
      "SEXS",  "SCRX",    "EXST1",  "ESST1A", "IEEEST", "TGOV1",  "GAST",
      "HYGOV", "IEEEG1",  "IEEET1", "IEEET2", "IEEET3", "IEEET5", "IEEET6",
      "GGOV1", "GGOV1DU", "IEEEG2", "PSS1A",  "PSS2A",  "PSS2B",  "PSS4B"};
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
      mReport.push_back(
          {"source", record.bus, record.id, record.model, "", "DYR", mDyrFile,
           record.sourceLine,
           loadIt->second
               ? "DYR load model associated with an in-service RAW LOAD record"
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
  for (const auto &g : mGenerators)
    if (g.status)
      out.push_back(g.bus);
  return out;
}
std::vector<int> Reader::loadBuses(bool activeOnly) const {
  std::vector<int> out;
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

  // PSS/E specifies the leakage impedance R1-2/X1-2 on Winding-1's voltage
  // base, independent of WINDV1/WINDV2 and independent of which side DPSim
  // will use as its numerical reference winding. Under CW=1 and CZ=1, both
  // turns ratios and impedances are on the bus voltage base (BASKV / override);
  // under CZ=2/3 or CW=3, NOMV1 (falling back to BASKV when NOMV1=0) applies.
  const bool useBusBase = (t.cw == 1 && t.cz == 1);
  const double vBase1KV = (!useBusBase && t.nominal1KV > 0.0)
                              ? t.nominal1KV
                              : effectiveBaseKV(t.fromBus);
  const double sBaseMVA =
      t.cz == 1 ? mBaseMVA
                : (t.impedanceBaseMVA > 0.0 ? t.impedanceBaseMVA : mBaseMVA);
  if (!std::isfinite(vBase1KV) || vBase1KV <= 0.0 || !std::isfinite(sBaseMVA) ||
      sBaseMVA <= 0.0 || !std::isfinite(t.rPu) || !std::isfinite(t.xPu))
    throw std::runtime_error(
        "PSSE Reader: invalid transformer impedance base/data; check CZ, "
        "BASKV, NOMVn, SBASE12, R1-2 and X1-2.");

  const double zBaseOhm =
      (vBase1KV * 1e3) * (vBase1KV * 1e3) / (sBaseMVA * 1e6);
  double rPu = t.rPu;
  double xPu = t.xPu;
  if (t.cz == 3) {
    // CZ=3: R1-2 is three-phase load loss in watts; X1-2 is |Z| in pu
    // on SBASE1-2 and the nominal winding voltage base. At 1 pu current,
    // P_loss/S_base is the resistive pu component.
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
  double rOhm = rPu * zBaseOhm;
  double xOhm = xPu * zBaseOhm;
  if (winding == TransformerReferenceWinding::Winding2) {
    // The RAW impedance is always winding-1-referred. The native DPSim
    // Transformer can instead use winding 2 as its reference; refer the
    // physical impedance through the nominal rated-voltage ratio. Tap and
    // phase settings remain in the ideal complex ratio, not in this scaling.
    const double vBase2KV = (!useBusBase && t.nominal2KV > 0.0)
                                ? t.nominal2KV
                                : effectiveBaseKV(t.toBus);
    if (!std::isfinite(vBase2KV) || vBase2KV <= 0.0)
      throw std::runtime_error(
          "PSSE Reader: invalid Winding-2 nominal/bus voltage base for "
          "transformer impedance referral.");
    const double referral = (vBase2KV / vBase1KV) * (vBase2KV / vBase1KV);
    rOhm *= referral;
    xOhm *= referral;
  }
  return {rOhm, xOhm};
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
  note("lineCapacitanceF", options.lineCapacitanceF);
  note("lineShuntConductanceS", options.lineShuntConductanceS);
  note("fixedShuntConductanceS", options.fixedShuntConductanceS);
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
  mExciterOverrides[key] = p;
  reportControllerOverrideSources(bus, machineId,
                                  {"SEXS", "SCRX", "EXST1", "ESST1A"},
                                  "ExciterStatic", sourceModel);
  addReport({"override", bus, machineId, "ExciterStatic", sourceModel,
             "Override", "", 0,
             "Explicit source-model approximation; not an automatic model "
             "equivalence"});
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
  mGovernorOverrides[key] = p;
  reportControllerOverrideSources(bus, machineId,
                                  {"TGOV1", "GAST", "HYGOV", "IEEEG1", "IEEET1",
                                   "IEEET2", "IEEET3", "IEEET5", "IEEET6",
                                   "GGOV1", "GGOV1DU", "IEEEG2"},
                                  "TurbineGovernorType1", sourceModel);
  addReport({"override", bus, machineId, "TurbineGovernorType1", sourceModel,
             "Override", "", 0,
             "Explicit study-level governor parameters; DPSim initializes the "
             "governor reference from the machine PF torque"});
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
  if (model != GeneratorModelKind::VBR4 && model != GeneratorModelKind::VBR5 &&
      model != GeneratorModelKind::VBR6a && model != GeneratorModelKind::VBR6b)
    throw std::invalid_argument(
        "PSSE Reader: invalid DPSim VBR machine model override.");
  mGeneratorModelOverrides[{bus, normalizeId(machineId)}] = model;
  const char *name = model == GeneratorModelKind::VBR4    ? "VBR4"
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
    std::vector<const ResolvedDynamicModelData *> exciters, stabilizers;
    for (const auto &m : models) {
      if (m.model == "SEXS" || m.model == "SCRX" || m.model == "EXST1" ||
          m.model == "ESST1A")
        exciters.push_back(&m);
      else if (m.model == "IEEEST")
        stabilizers.push_back(&m);
    }

    bool hasExciter = mExciterOverrides.count(key) != 0;
    if (options.useExciter && !hasExciter && exciters.size() > 1) {
      for (const auto *m : exciters)
        skip(g, m->model,
             "multiple in-service excitation models are attached to this "
             "machine; select one explicitly");
    } else if (options.useExciter && !hasExciter && exciters.size() == 1) {
      const auto &m = *exciters.front();
      const auto &p = m.parameters;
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
    } else if (options.useExciter && !hasExciter && exciters.empty()) {
      // A PSS may still be considered below; it will be reported as requiring
      // an excitation system.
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
