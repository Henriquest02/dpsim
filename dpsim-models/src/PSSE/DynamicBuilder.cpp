/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *********************************************************************************/
// Second construction phase (D6): SP, DP and EMT topologies built from the
// parsed case, the explicit study policies of the Reader and either a solved
// PF state or a validated RAW initial operating point. Nothing is inferred:
// every modelling choice not encoded by the source files must be registered
// on the Reader, otherwise an error is raised.

#include <dpsim-models/PSSE/Reader.h>

#include <dpsim-models/Components.h>
#include <dpsim-models/MathUtils.h>
#include <dpsim-models/SystemTopology.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>

namespace CPS::PSSE {
namespace {

/// PiLine substitutes conditioning shunts when C/G are passed as exact zero.
/// The smallest positive normal value bypasses that API fallback without
/// adding a physically meaningful component to the model.
constexpr double kPiLineApiZero = std::numeric_limits<double>::min();

struct SPDomain {
  using Var = Complex;
  static constexpr Domain id = Domain::SP;
  static constexpr const char *tag = "SP";
  using VBR3 = SP::Ph1::SynchronGenerator3OrderVBR;
  using VBR4 = SP::Ph1::SynchronGenerator4OrderVBR;
  using VBR5 = SP::Ph1::SynchronGenerator5OrderVBR;
  using VBR6a = SP::Ph1::SynchronGenerator6aOrderVBR;
  using VBR6b = SP::Ph1::SynchronGenerator6bOrderVBR;
  using TrStab = SP::Ph1::SynchronGeneratorTrStab;
  using Line = SP::Ph1::PiLine;
  using Trafo = SP::Ph1::Transformer;
  using Load = SP::Ph1::Load;
  using Cap = SP::Ph1::Capacitor;
  using Ind = SP::Ph1::Inductor;
  using Res = SP::Ph1::Resistor;
  using Source = SP::Ph1::NetworkInjection;
};
struct DPDomain {
  using Var = Complex;
  static constexpr Domain id = Domain::DP;
  static constexpr const char *tag = "DP";
  using VBR3 = DP::Ph1::SynchronGenerator3OrderVBR;
  using VBR4 = DP::Ph1::SynchronGenerator4OrderVBR;
  using VBR5 = DP::Ph1::SynchronGenerator5OrderVBR;
  using VBR6a = DP::Ph1::SynchronGenerator6aOrderVBR;
  using VBR6b = DP::Ph1::SynchronGenerator6bOrderVBR;
  using TrStab = DP::Ph1::SynchronGeneratorTrStab;
  using Line = DP::Ph1::PiLine;
  using Trafo = DP::Ph1::Transformer;
  using Load = DP::Ph1::RXLoad;
  using Cap = DP::Ph1::Capacitor;
  using Ind = DP::Ph1::Inductor;
  using Res = DP::Ph1::Resistor;
  using Source = DP::Ph1::NetworkInjection;
};
struct EMTDomain {
  using Var = Real;
  static constexpr Domain id = Domain::EMT;
  static constexpr const char *tag = "EMT";
  using VBR3 = EMT::Ph3::SynchronGenerator3OrderVBR;
  using VBR4 = EMT::Ph3::SynchronGenerator4OrderVBR;
  using VBR5 = EMT::Ph3::SynchronGenerator5OrderVBR;
  using VBR6a = EMT::Ph3::SynchronGenerator6aOrderVBR;
  using VBR6b = EMT::Ph3::SynchronGenerator6bOrderVBR;
  using TrStab = EMT::Ph3::SynchronGeneratorTrStab;
  using Line = EMT::Ph3::PiLine;
  using Trafo = EMT::Ph3::Transformer;
  using Load = EMT::Ph3::RXLoad;
  using Cap = EMT::Ph3::Capacitor;
  using Ind = EMT::Ph3::Inductor;
  using Res = EMT::Ph3::Resistor;
  using Source = EMT::Ph3::NetworkInjection;
};

const std::set<std::string> kMachineModels = {"GENROU", "GENROE", "GENSAL",
                                              "GENSAE", "GENCLS"};

[[noreturn]] void fail(const std::string &message) {
  throw std::runtime_error("PSSE dynamic topology builder: " + message);
}

std::string label(int bus, const std::string &id) {
  return "generator " + std::to_string(bus) + "/" + id;
}

/// Reduced-order machine data in per unit (machine base) and seconds.
struct MachineData {
  bool salient = false;
  double Td0t = 0, Td0s = 0, Tq0t = 0, Tq0s = 0, H = 0;
  double Xd = 0, Xq = 0, Xdt = 0, Xqt = 0, Xds = 0, Xqs = 0, Xl = 0;
  double D = 0, S1 = 0, S12 = 0;
};

bool isFinite(double v) { return std::isfinite(v); }

/// Reject machine data that DPsim's VBR models cannot use, with a message that
/// names the machine, the source model and the offending parameter.
void validateMachineData(const MachineData &m, GeneratorModelKind kind,
                         const std::string &label, const std::string &model) {
  const auto bad = [&](const std::string &what) {
    fail(label + " (" + model + "): " + what);
  };
  const std::pair<const char *, double> all[] = {
      {"Td0_t", m.Td0t}, {"Td0_s", m.Td0s}, {"Tq0_t", m.Tq0t},
      {"Tq0_s", m.Tq0s}, {"H", m.H},        {"D", m.D},
      {"Xd", m.Xd},      {"Xq", m.Xq},      {"Xd_t", m.Xdt},
      {"Xq_t", m.Xqt},   {"Xd_s", m.Xds},   {"Xq_s", m.Xqs},
      {"Xl", m.Xl},      {"S1", m.S1},      {"S12", m.S12}};
  for (const auto &p : all)
    if (!isFinite(p.second))
      bad(std::string(p.first) + " is not finite");
  const double tol = 1e-9;
  if (!(m.H > 0.0))
    bad("H must be positive");
  if (!(m.Xd > 0.0) || !(m.Xq > 0.0))
    bad("Xd and Xq must be positive");
  if (!(m.Xdt > 0.0) || !(m.Td0t > 0.0))
    bad("X'd and T'd0 must be positive");
  if (m.Xdt > m.Xd + tol)
    bad("X'd exceeds Xd");
  // Orders 4, 5, 6a, 6b have a q-axis transient circuit; VBR3 does not.
  if (kind != GeneratorModelKind::VBR3) {
    if (!(m.Xqt > 0.0) || !(m.Tq0t > 0.0))
      bad("X'q and T'q0 must be positive (register a missing T'q0 with "
          "setMachineParameter(bus, id, \"Tq0_t\", value, reason))");
    if (m.Xqt > m.Xq + tol)
      bad("X'q exceeds Xq");
  }
  if (kind != GeneratorModelKind::VBR3 && kind != GeneratorModelKind::VBR4) {
    if (!(m.Xds > 0.0) || !(m.Xqs > 0.0) || !(m.Td0s > 0.0) || !(m.Tq0s > 0.0))
      bad("sub-transient parameters X''d, X''q, T''d0 and T''q0 must be "
          "positive for the selected 5th/6th order model");
    if (m.Xds > m.Xdt + tol)
      bad("X''d exceeds X'd");
    if (m.Xqs > m.Xqt + tol)
      bad("X''q exceeds X'q");
    if (m.Xl > m.Xds + tol)
      bad("leakage reactance Xl exceeds X''d");
  }
  if (m.Xl < 0.0)
    bad("Xl must not be negative");
  if (m.S1 < 0.0 || m.S12 < 0.0)
    bad("saturation curve values S1/S12 must be non-negative");
}

} // namespace

std::shared_ptr<CPS::SystemTopology>
Reader::buildDynamicTopology(CPS::Domain domain,
                             const CPS::SystemTopology &systemPF) const {
  if (!mLoaded)
    throw std::logic_error(
        "PSSE dynamic topology builder: call loadCase() first");
  switch (domain) {
  case Domain::SP:
    return buildDynamic<SPDomain>(systemPF);
  case Domain::DP:
    return buildDynamic<DPDomain>(systemPF);
  case Domain::EMT:
    return buildDynamic<EMTDomain>(systemPF);
  default:
    fail("unsupported domain");
  }
}

template <typename D>
std::shared_ptr<CPS::SystemTopology>
Reader::buildDynamic(const CPS::SystemTopology &pf) const {
  using Var = typename D::Var;
  using Node = SimNode<Var>;
  constexpr bool emt = std::is_same_v<Var, Real>;
  constexpr bool sp = D::id == Domain::SP;

  validatePowerFlowTopology(pf);
  requireValidVoltageBases();
  const auto unassignedDyd =
      std::find_if(mUnassignedDydModels.begin(), mUnassignedDydModels.end(),
                   [](const DydModelData &model) { return model.inService; });
  if (unassignedDyd != mUnassignedDydModels.end())
    fail("unassigned DYD model " + unassignedDyd->model + " at bus " +
         std::to_string(unassignedDyd->bus) + " ID '" + unassignedDyd->id +
         "' in " + unassignedDyd->sourceSection + " (line " +
         std::to_string(unassignedDyd->sourceLine) +
         ") cannot be mapped because its DYD section is not supported. "
         "Inspect unassigned_dyd_models; the Reader will not silently discard "
         "active DYD models.");
  if (!mUnassignedDynamicModels.empty()) {
    const auto &model = mUnassignedDynamicModels.front();
    fail("unassigned DYR model " + model.model + " at bus " +
         std::to_string(model.bus) + " ID '" + model.id + "' (line " +
         std::to_string(model.sourceLine) +
         ") cannot be mapped to a RAW generator or load. Inspect "
         "unassigned_dynamic_models / report and correct the source identity; "
         "the Reader will not discard DYR models silently.");
  }
  if (mDynamicLoadRepresentation == DynamicLoadRepresentation::Unspecified)
    fail("the dynamic load representation is a study decision; call "
         "setDynamicLoadRepresentation() first");
  if (mDynamicLoadRepresentation !=
      DynamicLoadRepresentation::ConstantImpedance)
    fail("only the ConstantImpedance dynamic load representation is "
         "implemented");

  const double omega = 2.0 * PI * mFrequencyHz;
  const auto to3 = [](double value) {
    return Math::singlePhaseParameterToThreePhase(value);
  };

  // ---- one pass over the power-flow topology: name indices (O(N)) ----
  std::unordered_map<std::string, Complex> pfVoltageByNode;
  pfVoltageByNode.reserve(pf.mNodes.size());
  std::unordered_map<std::string, std::shared_ptr<Node>> dynNodeByName;
  dynNodeByName.reserve(pf.mNodes.size());
  TopologicalNode::List nodeList;
  nodeList.reserve(pf.mNodes.size());
  for (const auto &pfNode : pf.mNodes) {
    // `SystemTopology::addNode()` sizes and zeroes the current-voltage matrix;
    // on a freshly built PF topology, the actual RAW operating point therefore
    // lives in initialSingleVoltage(). Prefer a solved NRP voltage when one is
    // present, but never confuse the zero-filled matrix with a solved zero-V bus.
    auto simNode = std::dynamic_pointer_cast<SimNode<Complex>>(pfNode);
    if (!simNode)
      fail("power-flow node '" + pfNode->name() +
           "' is not a complex SimNode and cannot seed a dynamic topology");
    Complex operatingVoltage = simNode->singleVoltage();
    if (!std::isfinite(std::abs(operatingVoltage)) ||
        std::abs(operatingVoltage) <= 1e-9)
      operatingVoltage = simNode->initialSingleVoltage();
    if (!std::isfinite(std::abs(operatingVoltage)) ||
        std::abs(operatingVoltage) <= 1e-9)
      fail("neither solved nor RAW initial voltage is valid for bus node '" +
           pfNode->name() +
           "'; run NRP or correct RAW VM/VA before building "
           "the dynamic topology");

    // Seed nodes before the SystemTopology constructor initializes components
    // such as transformers. initWithPowerflow() is still called below to copy
    // powers, after which we restore this validated phasor for unsolved cases.
    auto node = std::make_shared<Node>(pfNode->name(), emt ? PhaseType::ABC
                                                           : PhaseType::Single);
    node->setInitialVoltage(operatingVoltage);
    nodeList.push_back(node);
    dynNodeByName.emplace(pfNode->name(), node);
    pfVoltageByNode.emplace(pfNode->name(), operatingVoltage);
  }
  std::unordered_map<std::string, std::shared_ptr<SP::Ph1::SynchronGenerator>>
      pfMachineByName;
  std::unordered_set<std::string> pfComponentNames;
  pfComponentNames.reserve(pf.mComponents.size());
  for (const auto &c : pf.mComponents) {
    pfComponentNames.insert(c->name());
    if (auto g = std::dynamic_pointer_cast<SP::Ph1::SynchronGenerator>(c))
      pfMachineByName.emplace(c->name(), g);
  }

  const auto nodeOf = [&](int bus) {
    const auto it = dynNodeByName.find(nodeName(bus));
    if (it == dynNodeByName.end())
      fail("bus " + std::to_string(bus) +
           " is not part of the power-flow topology");
    return it->second;
  };
  const auto pfVoltage = [&](int bus) -> Complex {
    const auto it = pfVoltageByNode.find(nodeName(bus));
    if (it != pfVoltageByNode.end() && std::isfinite(std::abs(it->second)) &&
        std::abs(it->second) > 0.0)
      return it->second;
    fail("no solved power-flow voltage for bus " + std::to_string(bus) +
         "; run the power flow first");
  };

  IdentifiedObject::List comps;
  comps.reserve(pf.mComponents.size() + 16);
  std::vector<
      std::pair<std::shared_ptr<Base::ReducedOrderSynchronGenerator<Var>>,
                const GeneratorData *>>
      machines;
  std::vector<
      std::pair<std::shared_ptr<typename D::TrStab>, const GeneratorData *>>
      classicMachines;
  std::vector<std::pair<std::shared_ptr<typename D::Source>, int>> injections;

  // Ideal voltage source (infinite bus / explicit machine replacement). Match
  // the full solved/RAW phasor rather than the scheduled VS magnitude: Q limits
  // or a RAW initial point can make those values differ at t=0.
  const auto addSource = [&](const std::string &name, int bus) {
    std::shared_ptr<typename D::Source> source;
    if constexpr (sp)
      source = std::make_shared<typename D::Source>(name, Logger::Level::off);
    else
      // Use direct MNA mode in DP/EMT (no child VoltageSource subcomponent).
      source = std::make_shared<typename D::Source>(name, false,
                                                    Logger::Level::off);
    const Complex operatingVoltage = pfVoltage(bus);
    const Complex ref =
        std::polar(std::abs(operatingVoltage), std::arg(operatingVoltage));
    if constexpr (emt) {
      // EMT::Ph3::VoltageSource expects line-to-line RMS phasors in V_ref and
      // applies RMS3PH_TO_PEAK1PH internally in updateVoltage().
      MatrixComp abc(3, 1);
      abc << ref, ref * SHIFT_TO_PHASE_B, ref * SHIFT_TO_PHASE_C;
      source->setParameters(abc, mFrequencyHz);
    } else {
      source->setParameters(ref, 0.0);
      if constexpr (sp) {
        source->setBaseVoltage(effectiveBaseKV(bus) * 1e3);
        source->modifyPowerFlowBusType(PowerflowBusType::VD);
      }
      injections.push_back({source, bus});
    }
    source->connect({nodeOf(bus)});
    comps.push_back(source);
  };

  // ---- generators ----
  struct GenRef {
    std::pair<int, std::string> key;
    const GeneratorData *data;
  };
  std::vector<GenRef> ordered;
  for (const auto &g : mGenerators)
    if (g.status == 1)
      ordered.push_back({{g.bus, normalizeId(g.id)}, &g});
  std::sort(ordered.begin(), ordered.end(),
            [](const GenRef &a, const GenRef &b) { return a.key < b.key; });

  std::unordered_set<int> busesWithSource; // machines or ideal sources
  for (const auto &entry : ordered) {
    const GeneratorData &g = *entry.data;
    const double baseV = effectiveBaseKV(g.bus) * 1e3;
    GeneratorRepresentation representation =
        GeneratorRepresentation::DynamicMachine;
    if (hasGeneratorRepresentation(g.bus, g.id))
      representation = generatorRepresentation(g.bus, g.id);
    if (representation == GeneratorRepresentation::Ignore)
      continue;
    busesWithSource.insert(g.bus);

    // D8: ideal voltage source only when the study asks for it
    if (representation == GeneratorRepresentation::NetworkInjection) {
      addSource(networkInjectionName(g.bus, g.id), g.bus);
      continue;
    }

    // ---- dynamic machine ----
    const auto models = dynamicModelsForGenerator(g.bus, g.id);
    const std::pair<int, std::string> key{g.bus, normalizeId(g.id)};
    const bool hasMappedExciter = mExciterOverrides.count(key) != 0 ||
                                  mExciterDC1Overrides.count(key) != 0 ||
                                  mExciterDC1SimpOverrides.count(key) != 0 ||
                                  mExciterST1SimpOverrides.count(key) != 0;
    const bool hasMappedPSS = mPSSOverrides.count(key) != 0;
    const bool hasMappedGovernor = mGovernorOverrides.count(key) != 0 ||
                                   mHydroGovernorOverrides.count(key) != 0 ||
                                   mSteamGovernorOverrides.count(key) != 0;
    const ResolvedDynamicModelData *machineModel = nullptr;
    for (const auto &m : models) {
      if (kMachineModels.count(m.model)) {
        if (machineModel)
          fail("several machine models for " + label(g.bus, g.id));
        machineModel = &m;
        continue;
      }
      const bool sourceExciter =
          m.model == "SEXS" || m.model == "SCRX" || m.model == "EXST1" ||
          m.model == "ESST1A" || m.model == "EXDC1" || m.model == "ESDC1A" ||
          m.model == "IEEET1" || m.model == "IEEET2" || m.model == "IEEET3" ||
          m.model == "IEEET5" || m.model == "IEEET6";
      const bool sourcePSS = m.model == "IEEEST" || m.model == "PSS1A" ||
                             m.model == "PSS2A" || m.model == "PSS2B" ||
                             m.model == "PSS4B";
      const bool sourceGovernor =
          m.model == "TGOV1" || m.model == "GAST" || m.model == "HYGOV" ||
          m.model == "IEEEG1" || m.model == "IEEEG2" || m.model == "IEEEG3" ||
          m.model == "GGOV1" || m.model == "GGOV1DU";
      // Explicit study-level replacements consume the corresponding source
      // controller record. The original source model is retained in the
      // Reader report with provenance; no controller is silently discarded.
      if (sourceExciter && hasMappedExciter)
        continue;
      if (sourcePSS && hasMappedPSS)
        continue;
      if (sourceGovernor && hasMappedGovernor)
        continue;
      fail(label(g.bus, g.id) + " has an in-service DY(D/R) model " + m.model +
           " from " + m.source + " (line " + std::to_string(m.sourceLine) +
           ") that is not consumed by a native DPSim machine/controller "
           "mapping. "
           "Map it with mapSourceControllers()/an explicit override, or extend "
           "the Reader with a validated model implementation; the Reader will "
           "not silently discard source dynamic models.");
    }
    if (!machineModel)
      fail("no in-service machine model for " + label(g.bus, g.id) +
           "; provide a supported DYR/DYD machine record. An explicit "
           "NetworkInjection replacement is available only for a type-3 "
           "slack bus. Ignore removes this generator from the PF and dynamic "
           "representations and may change the power-flow solution.");

    const auto resolveMachineBaseMVA = [&]() -> double {
      double machineBaseMVA = machineModel->modelBaseMVA;
      if (!(machineBaseMVA > 0.0)) {
        const auto dydIt = mDydByMachine.find(key);
        if (dydIt != mDydByMachine.end()) {
          const std::string modelName = normalizeId(machineModel->model);
          bool explicitlyOutOfService = false;
          for (const auto idx : dydIt->second) {
            const auto &dyd = mDydModels[idx];
            if (normalizeId(dyd.model) == modelName && !dyd.inService) {
              explicitlyOutOfService = true;
              break;
            }
          }
          if (!explicitlyOutOfService) {
            const DydModelData *matchingDyd = nullptr;
            for (const auto idx : dydIt->second) {
              const auto &dyd = mDydModels[idx];
              if (!dyd.inService || normalizeId(dyd.model) != modelName)
                continue;
              if (matchingDyd)
                fail("multiple active DYD metadata records for " +
                     label(g.bus, g.id) + " model " + modelName +
                     "; resolve the duplicate before selecting a machine MVA "
                     "base");
              matchingDyd = &dyd;
            }
            if (matchingDyd && matchingDyd->modelBaseMVA > 0.0)
              machineBaseMVA = matchingDyd->modelBaseMVA;
          }
        }
      }
      if (!(machineBaseMVA > 0.0))
        machineBaseMVA = g.mbaseMVA;
      if (!std::isfinite(machineBaseMVA) || machineBaseMVA <= 0.0)
        fail(label(g.bus, g.id) + " (" + machineModel->model +
             "): machine MVA base is missing or invalid in both the resolved "
             "DYD model and RAW generator record");
      return machineBaseMVA;
    };

    if (machineModel->model == "GENCLS") {
      const auto &p = machineModel->parameters;
      if (p.empty())
        fail("GENCLS of " + label(g.bus, g.id) + " has too few parameters");
      double H = p[0];
      double damping = p.size() >= 2 ? p[1] : 0.0;
      double xdt = g.zxPu;
      double tmp = 0.0;
      if (machineParameterOverride(g.bus, g.id, "H", tmp))
        H = tmp;
      if (machineParameterOverride(g.bus, g.id, "D", tmp))
        damping = tmp;
      if (machineParameterOverride(g.bus, g.id, "Xd_t", tmp))
        xdt = tmp;
      if (!std::isfinite(H) || H < 0.0)
        fail(label(g.bus, g.id) + " (GENCLS): H must be finite and non-negative");
      if (H == 0.0) {
        const auto busIndex = mBusIndex.find(g.bus);
        const int busType =
            busIndex == mBusIndex.end() ? 0 : mBuses.at(busIndex->second).type;
        if (busType == 3)
          fail(label(g.bus, g.id) +
               " has a GENCLS model with H=0. H=0 is not mapped to a rotor "
               "model; for a type-3 slack bus, explicitly select "
               "setGeneratorRepresentation(NetworkInjection) (ideal "
               "infinite-bus replacement) or Ignore. Ignore removes this "
               "generator from the PF and dynamic representations.");
        fail(label(g.bus, g.id) +
             " has a GENCLS model with H=0 at a non-slack bus (IDE=" +
             std::to_string(busType) +
             "). H=0 cannot be mapped to SynchronGeneratorTrStab, and "
             "NetworkInjection is restricted to the type-3 slack bus.");
      }
      if (!std::isfinite(damping) || damping < 0.0)
        fail(label(g.bus, g.id) + " (GENCLS): D must be finite and non-negative");
      if (!std::isfinite(xdt) || xdt <= 0.0)
        fail(label(g.bus, g.id) +
             " (GENCLS): positive transient reactance X'd (RAW ZX or explicit "
             "Xd_t override) is required for SynchronGeneratorTrStab");
      if (!std::isfinite(g.zrPu) || std::abs(g.zrPu) > 1e-12)
        fail(label(g.bus, g.id) +
             " (GENCLS): non-zero RAW stator resistance ZR=" +
             std::to_string(g.zrPu) +
             " is rejected because DPSim SP/DP SynchronGeneratorTrStab omit "
             "stator resistance in their MNA circuit (would diverge from EMT)");
      if (hasMappedExciter || hasMappedGovernor || hasMappedPSS)
        fail(label(g.bus, g.id) +
             " (GENCLS): classical SynchronGeneratorTrStab has constant |E'| "
             "and constant Pm and does not accept exciters, governors or PSS");
      if (hasGeneratorModelOverride(g.bus, g.id))
        fail(label(g.bus, g.id) +
             " (GENCLS): VBR model overrides do not apply to classical GENCLS");
      const double S = resolveMachineBaseMVA() * 1e6;
      const std::string name = generatorName(g.bus, g.id);
      std::shared_ptr<typename D::TrStab> classic;
      if constexpr (D::id == Domain::DP)
        // Use direct MNA mode in DP (no child VoltageSource/Inductor).
        // EMT::Ph3::SynchronGeneratorTrStab is already direct-only.
        classic = std::make_shared<typename D::TrStab>(name, false,
                                                       Logger::Level::off);
      else
        classic =
            std::make_shared<typename D::TrStab>(name, Logger::Level::off);
      classic->setStandardParametersPU(S, baseV, mFrequencyHz, xdt, H, 0.0,
                                       damping);
      if constexpr (!emt)
        classic->setModelFlags(false); // match EMT swing equation exactly
      classic->connect({nodeOf(g.bus)});
      comps.push_back(classic);
      classicMachines.push_back({classic, &g});
      continue;
    }

    MachineData md;
    const auto &p = machineModel->parameters;
    md.salient =
        machineModel->model == "GENSAE" || machineModel->model == "GENSAL";
    if (p.size() < (md.salient ? 10u : 12u))
      fail(machineModel->model + " of " + label(g.bus, g.id) +
           " has too few parameters");
    GeneratorModelKind kind =
        md.salient ? GeneratorModelKind::VBR5 : GeneratorModelKind::VBR6b;
    if (mDefaultGeneratorModel)
      kind = *mDefaultGeneratorModel;
    if (hasGeneratorModelOverride(g.bus, g.id))
      kind = generatorModelOverride(g.bus, g.id);
    if (md.salient) { // T'do T''do T''qo H D Xd Xq X'd X''d Xl S1 S12
      md.Td0t = p[0];
      md.Td0s = p[1];
      md.Tq0s = p[2];
      md.H = p[3];
      md.D = p[4];
      md.Xd = p[5];
      md.Xq = p[6];
      md.Xdt = p[7];
      md.Xds = p[8];
      md.Xl = p[9];
      if (p.size() > 10)
        md.S1 = p[10];
      if (p.size() > 11)
        md.S12 = p[11];
      // PSS/E GENSAE/GENSAL do not carry an independent q-axis transient
      // reactance/time constant. VBR3 needs neither; VBR4/5/6 require both as
      // explicit study assumptions (never silently synthesized).
      if (kind != GeneratorModelKind::VBR3) {
        double xqtOverride = 0.0;
        double tq0tOverride = 0.0;
        if (!machineParameterOverride(g.bus, g.id, "Xq_t", xqtOverride))
          fail(label(g.bus, g.id) + " (" + machineModel->model +
               "): DPSim VBR4/5/6 requires Xq_t, which is not independently "
               "provided by the PSS/E source model. Register an explicit "
               "setMachineParameter(..., \"Xq_t\", value, reason) or select "
               "VBR3.");
        if (!machineParameterOverride(g.bus, g.id, "Tq0_t", tq0tOverride))
          fail(label(g.bus, g.id) + " (" + machineModel->model +
               "): DPSim VBR4/5/6 requires Tq0_t, which is not provided by the "
               "PSS/E source model. Register an explicit "
               "setMachineParameter(..., \"Tq0_t\", value, reason) or select "
               "VBR3.");
        md.Xqt = xqtOverride;
        md.Tq0t = tq0tOverride;
      }
    } else { // T'do T''do T'qo T''qo H D Xd Xq X'd X'q X''d Xl S1 S12
      md.Td0t = p[0];
      md.Td0s = p[1];
      md.Tq0t = p[2];
      md.Tq0s = p[3];
      md.H = p[4];
      md.D = p[5];
      md.Xd = p[6];
      md.Xq = p[7];
      md.Xdt = p[8];
      md.Xqt = p[9];
      md.Xds = p[10];
      md.Xl = p[11];
      if (p.size() > 12)
        md.S1 = p[12];
      if (p.size() > 13)
        md.S12 = p[13];
    }
    // The supported PSS/E GENROU/GENROE/GENSAL/GENSAE data layouts do not
    // carry an independent X''q input: the standard model identity is
    // X''q = X''d. This is a source-model convention, not a numerical guess;
    // callers may still override Xq_s explicitly for a study reduction.
    md.Xqs = md.Xds;

    // D9: explicit parameter overrides (e.g. the missing GENSAE T'q0, or D)
    const auto overridden = [&](const char *name, double &value) {
      double v = 0.0;
      if (machineParameterOverride(g.bus, g.id, name, v))
        value = v;
    };
    overridden("Td0_t", md.Td0t);
    overridden("Td0_s", md.Td0s);
    overridden("Tq0_t", md.Tq0t);
    overridden("Tq0_s", md.Tq0s);
    overridden("H", md.H);
    overridden("D", md.D);
    overridden("Xd", md.Xd);
    overridden("Xq", md.Xq);
    overridden("Xd_t", md.Xdt);
    overridden("Xq_t", md.Xqt);
    overridden("Xd_s", md.Xds);
    overridden("Xq_s", md.Xqs);
    overridden("Xl", md.Xl);

    validateMachineData(md, kind, label(g.bus, g.id), machineModel->model);
    if ((md.S1 != 0.0 || md.S12 != 0.0) &&
        mMachineSaturationPolicy == MachineSaturationPolicy::RejectNonZero)
      fail(label(g.bus, g.id) + " (" + machineModel->model +
           "): non-zero machine saturation S1/S12 is not represented by "
           "DPsim's reduced-order VBR API. Set "
           "setMachineSaturationPolicy(IgnoreWithWarning, reason) only if "
           "the study explicitly accepts omitting these saturation curves.");

    // A PSS acts on the excitation reference: refuse it without an exciter
    // before anything is built (DPsim would throw from addPSS otherwise).
    const auto exc = mExciterOverrides.find(key);
    const auto excDc1 = mExciterDC1Overrides.find(key);
    const auto excDc1Simp = mExciterDC1SimpOverrides.find(key);
    const auto excSt1Simp = mExciterST1SimpOverrides.find(key);
    const auto pss = mPSSOverrides.find(key);
    if (pss != mPSSOverrides.end() && !hasMappedExciter)
      fail("a PSS1A override is registered for " + label(g.bus, g.id) +
           " but the machine has no exciter; register a native exciter "
           "(setExciterStatic/DC1/DC1Simp/ST1Simp or mapSourceControllers) "
           "or remove the PSS");

    const double L0 = resolveL0Pu(g.bus, g.id, md.Xl, D::tag);
    if (!(L0 >= 0.0) || !std::isfinite(L0))
      fail("zero-sequence inductance of " + label(g.bus, g.id) +
           " must be finite and non-negative");
    const double machineBaseMVA = resolveMachineBaseMVA();
    // ZR/ZX are retained from RAW for audit. The reduced-order DPSim VBR
    // classes selected here are parameterized from the DYR/DYD synchronous
    // machine record; ZSORCE is not added as a separate network branch.
    // RT/XT is checked and rejected by the PF topology builder when non-zero.
    const double S = machineBaseMVA * 1e6;
    const std::string name = generatorName(g.bus, g.id);
    std::shared_ptr<Base::ReducedOrderSynchronGenerator<Var>> machine;
    switch (kind) {
    case GeneratorModelKind::VBR3:
      machine = std::make_shared<typename D::VBR3>(name, Logger::Level::off);
      machine->setOperationalParametersPerUnit(S, baseV, mFrequencyHz, md.H,
                                               md.Xd, md.Xq, L0, md.Xdt,
                                               md.Td0t);
      break;
    case GeneratorModelKind::VBR4:
      machine = std::make_shared<typename D::VBR4>(name, Logger::Level::off);
      machine->setOperationalParametersPerUnit(S, baseV, mFrequencyHz, md.H,
                                               md.Xd, md.Xq, L0, md.Xdt, md.Xqt,
                                               md.Td0t, md.Tq0t);
      break;
    case GeneratorModelKind::VBR5:
      machine = std::make_shared<typename D::VBR5>(name, Logger::Level::off);
      break;
    case GeneratorModelKind::VBR6a:
      machine = std::make_shared<typename D::VBR6a>(name, Logger::Level::off);
      break;
    case GeneratorModelKind::VBR6b:
      machine = std::make_shared<typename D::VBR6b>(name, Logger::Level::off);
      break;
    }
    if (kind != GeneratorModelKind::VBR3 && kind != GeneratorModelKind::VBR4)
      machine->setOperationalParametersPerUnit(
          S, baseV, mFrequencyHz, md.H, md.Xd, md.Xq, L0, md.Xdt, md.Xqt,
          md.Td0t, md.Tq0t, md.Xds, md.Xqs, md.Td0s, md.Tq0s, 0.0);
    if (md.D != 0.0)
      machine->setDamping(md.D); // per-unit shaft damping of the swing equation

    // D2: controllers only from explicit, typed overrides
    if (exc != mExciterOverrides.end()) {
      auto params = std::make_shared<Signal::ExciterStaticParameters>();
      params->Tr = exc->second.Tr;
      params->Ta = exc->second.Ta;
      params->Tb = exc->second.Tb;
      params->Te = exc->second.Te;
      params->Ka = exc->second.Ka;
      params->MaxEfd = exc->second.MaxEfd;
      params->MinEfd = exc->second.MinEfd;
      params->Kbc = exc->second.Kbc;
      if (mControllerNumericalOptions.minimumExciterTeS &&
          params->Te < *mControllerNumericalOptions.minimumExciterTeS)
        params->Te = *mControllerNumericalOptions.minimumExciterTeS;
      if (!std::isfinite(params->Tb) || params->Tb <= 0.0)
        fail(label(g.bus, g.id) +
             ": ExciterStatic requires Tb > 0 (DPSim uses Tb as a divisor)");
      if (!std::isfinite(params->Ka) || std::abs(params->Ka) <= 1e-12)
        fail(label(g.bus, g.id) + ": ExciterStatic requires non-zero Ka (DPSim "
                                  "divides by Ka during initialization)");
      if (!std::isfinite(params->Te) || params->Te <= 0.0)
        fail(label(g.bus, g.id) +
             ": ExciterStatic requires Te > 0; configure an explicit positive "
             "minimumExciterTeS only when accepting that numerical "
             "regularization");
      auto exciter = std::make_shared<Signal::ExciterStatic>(
          name + "_EXC", Logger::Level::off);
      exciter->setParameters(params);
      machine->addExciter(exciter);
    } else if (excDc1 != mExciterDC1Overrides.end()) {
      auto params = std::make_shared<Signal::ExciterDC1Parameters>();
      params->Tr = excDc1->second.Tr;
      params->Ta = excDc1->second.Ta;
      params->Tb = excDc1->second.Tb;
      params->Tc = excDc1->second.Tc;
      params->Tef = excDc1->second.Tef;
      params->Tf = excDc1->second.Tf;
      params->Ka = excDc1->second.Ka;
      params->Kef = excDc1->second.Kef;
      params->Kf = excDc1->second.Kf;
      params->Aef = excDc1->second.Aef;
      params->Bef = excDc1->second.Bef;
      params->MaxVa = excDc1->second.MaxVa;
      params->MinVa = excDc1->second.MinVa;
      auto exciter = std::make_shared<Signal::ExciterDC1>(name + "_EXC",
                                                          Logger::Level::off);
      exciter->setParameters(params);
      machine->addExciter(exciter);
    } else if (excDc1Simp != mExciterDC1SimpOverrides.end()) {
      auto params = std::make_shared<Signal::ExciterDC1SimpParameters>();
      params->Tr = excDc1Simp->second.Tr;
      params->Ta = excDc1Simp->second.Ta;
      params->Tef = excDc1Simp->second.Tef;
      params->Tf = excDc1Simp->second.Tf;
      params->Ka = excDc1Simp->second.Ka;
      params->Kef = excDc1Simp->second.Kef;
      params->Kf = excDc1Simp->second.Kf;
      params->Aef = excDc1Simp->second.Aef;
      params->Bef = excDc1Simp->second.Bef;
      params->MaxVa = excDc1Simp->second.MaxVa;
      params->MinVa = excDc1Simp->second.MinVa;
      auto exciter = std::make_shared<Signal::ExciterDC1Simp>(
          name + "_EXC", Logger::Level::off);
      exciter->setParameters(params);
      machine->addExciter(exciter);
    } else if (excSt1Simp != mExciterST1SimpOverrides.end()) {
      auto params = std::make_shared<Signal::ExciterST1Parameters>();
      params->Tr = excSt1Simp->second.Tr;
      params->Ka = excSt1Simp->second.Ka;
      params->MaxVa = excSt1Simp->second.MaxVa;
      params->MinVa = excSt1Simp->second.MinVa;
      auto exciter = std::make_shared<Signal::ExciterST1Simp>(
          name + "_EXC", Logger::Level::off);
      exciter->setParameters(params);
      machine->addExciter(exciter);
    }
    if (pss != mPSSOverrides.end()) {
      auto params = std::make_shared<Signal::PSS1AParameters>();
      params->Kp = pss->second.Kp;
      params->Kv = pss->second.Kv;
      params->Kw = pss->second.Kw;
      params->T1 = pss->second.T1;
      params->T2 = pss->second.T2;
      params->T3 = pss->second.T3;
      params->T4 = pss->second.T4;
      params->Vs_max = pss->second.Vs_max;
      params->Vs_min = pss->second.Vs_min;
      params->Tw = pss->second.Tw;
      auto stabiliser =
          std::make_shared<Signal::PSS1A>(name + "_PSS", Logger::Level::off);
      stabiliser->setParameters(params);
      machine->addPSS(stabiliser);
    }
    const auto gov = mGovernorOverrides.find(key);
    const auto hydroGov = mHydroGovernorOverrides.find(key);
    const auto steamGov = mSteamGovernorOverrides.find(key);
    if (gov != mGovernorOverrides.end()) {
      auto governor = std::make_shared<Signal::TurbineGovernorType1>(
          name + "_GOV", Logger::Level::off);
      governor->setParameters(gov->second.T3, gov->second.T4, gov->second.T5,
                              gov->second.Tc, gov->second.Ts, gov->second.R,
                              gov->second.Tmin, gov->second.Tmax,
                              gov->second.OmRef);
      machine->addGovernor(governor);
    } else if (hydroGov != mHydroGovernorOverrides.end()) {
      auto govParams = std::make_shared<Signal::HydroGovernorParameters>();
      govParams->R = hydroGov->second.R;
      govParams->T1 = hydroGov->second.T1;
      govParams->T2 = hydroGov->second.T2;
      govParams->T3 = hydroGov->second.T3;
      govParams->Pmax = hydroGov->second.Pmax;
      govParams->Pmin = hydroGov->second.Pmin;
      govParams->OmRef = hydroGov->second.OmRef;
      auto turbParams = std::make_shared<Signal::HydroTurbineParameters>();
      turbParams->Tw = hydroGov->second.Tw;
      auto governor = std::make_shared<Signal::HydroTurbineGovernor>(
          name + "_GOV", Logger::Level::off);
      auto turbine = std::make_shared<Signal::HydroTurbine>(name + "_TURB",
                                                            Logger::Level::off);
      machine->addGovernorAndTurbine(governor, govParams, turbine, turbParams);
    } else if (steamGov != mSteamGovernorOverrides.end()) {
      auto govParams = std::make_shared<Signal::SteamGovernorParameters>();
      govParams->R = steamGov->second.R;
      govParams->T1 = steamGov->second.T1;
      govParams->T2 = steamGov->second.T2;
      govParams->T3 = steamGov->second.T3;
      govParams->dPmax = steamGov->second.dPmax;
      govParams->dPmin = steamGov->second.dPmin;
      govParams->Pmax = steamGov->second.Pmax;
      govParams->Pmin = steamGov->second.Pmin;
      govParams->OmRef = steamGov->second.OmRef;
      govParams->Kbc = steamGov->second.Kbc;
      auto turbParams = std::make_shared<Signal::SteamTurbineParameters>();
      turbParams->Fhp = steamGov->second.Fhp;
      turbParams->Fip = steamGov->second.Fip;
      turbParams->Flp = steamGov->second.Flp;
      turbParams->Tch = steamGov->second.Tch;
      turbParams->Trh = steamGov->second.Trh;
      turbParams->Tco = steamGov->second.Tco;
      auto governor = std::make_shared<Signal::SteamTurbineGovernor>(
          name + "_GOV", Logger::Level::off);
      auto turbine = std::make_shared<Signal::SteamTurbine>(name + "_TURB",
                                                            Logger::Level::off);
      machine->addGovernorAndTurbine(governor, govParams, turbine, turbParams);
    }

    machine->connect({nodeOf(g.bus)});
    comps.push_back(machine);
    machines.push_back({machine, &g});
  }

  // Synthetic slack: the PF builder creates PSSE_SLACK_<bus> when the type-3
  // bus has no usable generator; the same ideal source is needed here.
  for (const auto &bus : mBuses) {
    if (bus.type != 3 || busesWithSource.count(bus.number))
      continue;
    const std::string slackName = "PSSE_SLACK_" + std::to_string(bus.number);
    if (!pfComponentNames.count(slackName))
      continue;
    addSource(slackName, bus.number);
  }

  // ---- loads: constant impedance at the solved power-flow voltage ----
  for (const auto &l : mLoads) {
    if (l.status != 1)
      continue;
    const double vLoad = std::abs(pfVoltage(l.bus));
    const double vmPu = vLoad / (effectiveBaseKV(l.bus) * 1e3);
    const auto [pMW, qMvar] = resolveLoadPowerMWMvar(l, vmPu);
    std::shared_ptr<typename D::Load> load;
    if constexpr (sp)
      load = std::make_shared<typename D::Load>(loadName(l.bus, l.id),
                                                Logger::Level::off);
    else
      // Use direct MNA mode in DP/EMT RXLoad (no child R/L/C subcomponents).
      load = std::make_shared<typename D::Load>(loadName(l.bus, l.id), false,
                                                Logger::Level::off);
    if constexpr (emt)
      load->setParameters(Math::singlePhasePowerToThreePhase(pMW * 1e6),
                          Math::singlePhasePowerToThreePhase(qMvar * 1e6),
                          vLoad);
    else
      load->setParameters(pMW * 1e6, qMvar * 1e6, vLoad);
    load->connect({nodeOf(l.bus)});
    comps.push_back(load);
  }

  // ---- shunt elements to ground: capacitor/inductor by the sign of B and a
  // resistor by the sign of G. A negative conductance is kept as a negative
  // resistance instead of being dropped. ----
  const auto addGroundElement = [&](const std::string &name, int bus,
                                    double conductance, double susceptance) {
    const auto add = [&](auto element, double value) {
      if constexpr (emt)
        element->setParameters(to3(value));
      else
        element->setParameters(value);
      element->connect({Node::GND, nodeOf(bus)});
      comps.push_back(element);
    };
    if (susceptance > 0)
      add(std::make_shared<typename D::Cap>(name, Logger::Level::off),
          susceptance / omega);
    else if (susceptance < 0)
      add(std::make_shared<typename D::Ind>(name, Logger::Level::off),
          1.0 / (-susceptance * omega));
    if (conductance != 0.0)
      add(std::make_shared<typename D::Res>(
              susceptance != 0 ? name + "_G" : name, Logger::Level::off),
          1.0 / conductance);
  };
  for (const auto &s : mFixedShunts) {
    if (s.status != 1)
      continue;
    const double vBase = effectiveBaseKV(s.bus) * 1e3;
    addGroundElement(shuntName(s.bus, s.id), s.bus,
                     resolveFixedShuntConductanceS(s, s.bus),
                     s.bMvar * 1e6 / (vBase * vBase));
  }

  // ---- lines: PiLine plus optional end shunts, as in the PF builder ----
  const double sBaseVA = mBaseMVA * 1e6;
  for (const auto &b : mBranches) {
    if (b.status != 1)
      continue;
    const double kvFrom = effectiveBaseKV(b.fromBus);
    const double kvTo = effectiveBaseKV(b.toBus);
    if (std::abs(kvFrom - kvTo) > 1e-6 * std::max(kvFrom, kvTo))
      fail("branch " + std::to_string(b.fromBus) + "-" +
           std::to_string(b.toBus) + " connects different voltage bases");
    const double zBase = (kvFrom * 1e3) * (kvFrom * 1e3) / sBaseVA;
    const double rPu = resolveBranchResistancePu(b);
    const double xPu = resolveBranchReactancePu(b);
    if (!std::isfinite(b.bPu) || !std::isfinite(b.giPu) ||
        !std::isfinite(b.biPu) || !std::isfinite(b.gjPu) ||
        !std::isfinite(b.bjPu))
      fail("branch " + std::to_string(b.fromBus) + "-" +
           std::to_string(b.toBus) + "/" + b.id + " has non-finite shunt data");
    const double rOhm = rPu * zBase;
    const double lH = xPu * zBase / omega;
    const double cF = resolveLineCapacitanceF(b, b.fromBus);
    if (!std::isfinite(cF))
      fail("branch " + std::to_string(b.fromBus) + "-" +
           std::to_string(b.toBus) + "/" + b.id +
           " has non-finite line charging susceptance");
    const std::string name = branchName(b.fromBus, b.toBus, b.id);
    const auto endShunt = [&](int bus, double g, double bS,
                              const std::string &suffix) {
      if (!std::isfinite(g) || !std::isfinite(bS))
        fail("branch " + name + " has non-finite " + suffix +
             " terminal shunt admittance");
      if (g == 0.0 && bS == 0.0)
        return;
      addGroundElement(name + "_END_" + suffix, bus, g, bS);
    };
    const double vFrom = effectiveBaseKV(b.fromBus) * 1e3;
    const double vTo = effectiveBaseKV(b.toBus) * 1e3;

    if (xPu < 0.0) {
      // Series capacitive branch (X < 0): native series R + C in SP/DP/EMT
      // matching PF's negative-X admittance identically at fundamental freq.
      const double xOhm = xPu * zBase;
      const double cSeriesF = 1.0 / (omega * std::abs(xOhm));
      if (rOhm > 0.0) {
        const Complex v1 = pfVoltage(b.fromBus);
        const Complex v2 = pfVoltage(b.toBus);
        const Complex iBranch = (v1 - v2) / Complex(rOhm, xOhm);
        const Complex vMid = v1 - iBranch * rOhm;
        const std::string midName = name + "_SER_NODE";
        auto midNode = std::make_shared<Node>(
            midName, emt ? PhaseType::ABC : PhaseType::Single);
        midNode->setInitialVoltage(vMid);
        nodeList.push_back(midNode);
        dynNodeByName.emplace(midName, midNode);
        pfVoltageByNode.emplace(midName, vMid);

        auto res =
            std::make_shared<typename D::Res>(name + "_R", Logger::Level::off);
        auto cap = std::make_shared<typename D::Cap>(name, Logger::Level::off);
        if constexpr (emt) {
          res->setParameters(to3(rOhm));
          cap->setParameters(to3(cSeriesF));
        } else {
          res->setParameters(rOhm);
          cap->setParameters(cSeriesF);
        }
        res->connect({nodeOf(b.fromBus), midNode});
        cap->connect({midNode, nodeOf(b.toBus)});
        comps.push_back(res);
        comps.push_back(cap);
      } else {
        auto cap = std::make_shared<typename D::Cap>(name, Logger::Level::off);
        if constexpr (emt)
          cap->setParameters(to3(cSeriesF));
        else
          cap->setParameters(cSeriesF);
        cap->connect({nodeOf(b.fromBus), nodeOf(b.toBus)});
        comps.push_back(cap);
      }
      const double totalChargingS = cF * omega;
      const double bFromS =
          totalChargingS * 0.5 + b.biPu * sBaseVA / (vFrom * vFrom);
      const double bToS = totalChargingS * 0.5 + b.bjPu * sBaseVA / (vTo * vTo);
      endShunt(b.fromBus, resolveLineShuntConductanceS(b, b.fromBus, true),
               bFromS, "FROM");
      endShunt(b.toBus, resolveLineShuntConductanceS(b, b.toBus, false), bToS,
               "TO");
      continue;
    }

    std::shared_ptr<typename D::Line> line;
    if constexpr (emt)
      // Use direct MNA mode in EMT PiLine (no child R/L/C subcomponents).
      // DP::Ph1::PiLine stays on subcomponents until DP_Ph1_PiLine.cpp's direct
      // RHS stamp includes terminal0's shunt capacitance history term.
      line =
          std::make_shared<typename D::Line>(name, false, Logger::Level::off);
    else
      line = std::make_shared<typename D::Line>(name, Logger::Level::off);
    // PiLine handles positive total B internally. Negative total B is
    // represented by equivalent inductive end shunts, since the native line
    // setter has a capacitance parameter rather than a signed susceptance.
    const double lineCapacitance = cF > 0.0 ? cF : kPiLineApiZero;
    if constexpr (emt)
      line->setParameters(to3(rOhm), to3(lH), to3(lineCapacitance),
                          to3(kPiLineApiZero));
    else
      line->setParameters(rOhm, lH, lineCapacitance, kPiLineApiZero);
    if constexpr (sp)
      line->setBaseVoltage(kvFrom * 1e3);
    line->connect({nodeOf(b.fromBus), nodeOf(b.toBus)});
    comps.push_back(line);

    const double externalNegativeB = cF < 0.0 ? cF * omega : 0.0;
    const double bFromS =
        externalNegativeB * 0.5 + b.biPu * sBaseVA / (vFrom * vFrom);
    const double bToS =
        externalNegativeB * 0.5 + b.bjPu * sBaseVA / (vTo * vTo);
    endShunt(b.fromBus, resolveLineShuntConductanceS(b, b.fromBus, true),
             bFromS, "FROM");
    endShunt(b.toBus, resolveLineShuntConductanceS(b, b.toBus, false), bToS,
             "TO");
  }

  // ---- two-winding transformers ----
  for (const auto &t : mTransformers) {
    if (t.status != 1)
      continue;
    if (t.thirdBus != 0)
      fail("three-winding transformers are not supported");
    const bool supportedTapSnapshot = isTransformerControlSupported(
        t.winding1ControlCode, t.winding1TapCorrectionTable,
        t.winding1LoadDropR, t.winding1LoadDropX);

    if (!supportedTapSnapshot)
      fail("transformer " + std::to_string(t.fromBus) + "-" +
           std::to_string(t.toBus) + "/" + t.id +
           " has unsupported tap control data under Strict policy. "
           "Call setTransformerControlPolicy(FrozenTapSnapshotWithWarning, "
           "reason) to freeze other tap-control modes at their RAW snapshot.");
    const auto reference = transformerReferenceWinding(t);
    const auto impedance = transformerImpedanceOhm(t, reference);
    const double v1Eff =
        effectiveWindingVoltageKV(t, TransformerReferenceWinding::Winding1) *
        1e3;
    const double v2Eff =
        effectiveWindingVoltageKV(t, TransformerReferenceWinding::Winding2) *
        1e3;
    const double v1Base = effectiveBaseKV(t.fromBus) * 1e3;
    const double v2Base = effectiveBaseKV(t.toBus) * 1e3;
    const double ratio = v1Eff / v2Eff;
    const double phase = transformerPhaseShiftRad(t);
    // DPSim's native EMT::Ph3::Transformer explicitly supports in-phase
    // turns ratios only and throws during winding-role resolution when the
    // complex ratio has a non-zero phase. Reject here with the PSS/E device
    // identity instead of allowing a late, opaque component-initialization
    // failure. SP and DP transformer models do support ANG1.
    if constexpr (emt) {
      if (std::abs(phase) > 1e-9)
        fail("transformer " + std::to_string(t.fromBus) + "-" +
             std::to_string(t.toBus) + "/" + t.id +
             " has non-zero ANG1 phase shift; the native DPSim "
             "EMT::Ph3::Transformer supports in-phase turns ratios only. "
             "Use SP/DP for this phase-shifting transformer or supply an "
             "EMT-compatible transformer model.");
    }
    const double lH = impedance.second / omega;
    const std::string trafoName = transformerName(t.fromBus, t.toBus, t.id);
    const bool withResistiveLosses = impedance.first > 0.0;
    std::shared_ptr<typename D::Trafo> trafo;
    if constexpr (emt)
      // Use direct MNA mode in EMT Transformer (no child R/L subcomponents).
      // DP::Ph1::Transformer stays on subcomponents until DP_Ph1_Transformer.cpp
      // stamps Complex(-1., 0.)/Complex(1., 0.) instead of Real scalars.
      trafo = std::make_shared<typename D::Trafo>(
          trafoName, trafoName, false, Logger::Level::off, withResistiveLosses);
    else
      trafo = std::make_shared<typename D::Trafo>(
          trafoName, trafoName, Logger::Level::off, withResistiveLosses);
    if constexpr (emt)
      trafo->setParameters(v1Base, v2Base, 0.0, ratio, phase,
                           to3(impedance.first), to3(lH));
    else
      trafo->setParameters(v1Base, v2Base, ratio, phase, impedance.first, lH);
    trafo->setReferenceWinding(reference ==
                                       TransformerReferenceWinding::Winding1
                                   ? WindingReference::Primary
                                   : WindingReference::Secondary);
    if constexpr (sp)
      trafo->setBaseVoltage(
          reference == TransformerReferenceWinding::Winding1 ? v1Base : v2Base);
    trafo->connect({nodeOf(t.fromBus), nodeOf(t.toBus)});
    comps.push_back(trafo);

    const auto magnetizing = transformerMagnetizingAdmittanceS(t);
    if (magnetizing.first != 0.0 || magnetizing.second != 0.0)
      addGroundElement(transformerName(t.fromBus, t.toBus, t.id) + "_MAG",
                       t.fromBus, magnetizing.first, magnetizing.second);
  }

  // ---- three-winding transformers (star equivalent) ----
  for (const auto &t3 : mThreeWindingTransformers) {
    if (t3.status == 0)
      continue;
    if (mThreeWindingTransformerPolicy == ThreeWindingTransformerPolicy::Reject)
      fail("three-winding transformer is rejected by policy");
    const auto star = buildThreeWindingStarModel(t3);
    const std::string starUid =
        threeWindingStarNodeName(t3.fromBus, t3.toBus, t3.thirdBus, t3.id);
    const auto starNodeIt = dynNodeByName.find(starUid);
    if (starNodeIt == dynNodeByName.end())
      fail("internal star node '" + starUid +
           "' is missing from the power-flow topology");
    const double vStarBase = star.starBaseKV * 1e3;
    const double zBaseStar = vStarBase * vStarBase / sBaseVA;
    for (int i = 0; i < 3; ++i) {
      const auto &leg = star.legs[i];
      if (!leg.active)
        continue;
      if (!isTransformerControlSupported(leg.controlCode, leg.tapTable,
                                         leg.loadDropR, leg.loadDropX))
        fail("three-winding transformer " + std::to_string(t3.fromBus) + "-" +
             std::to_string(t3.toBus) + "-" + std::to_string(t3.thirdBus) +
             "/" + t3.id + " winding " + std::to_string(leg.windingNumber) +
             " has unsupported tap control data under Strict policy.");
      if constexpr (emt) {
        if (std::abs(leg.angleRad) > 1e-9)
          fail("three-winding transformer " + std::to_string(t3.fromBus) + "-" +
               std::to_string(t3.toBus) + "-" + std::to_string(t3.thirdBus) +
               "/" + t3.id + " winding " + std::to_string(leg.windingNumber) +
               " has non-zero ANG phase shift; native EMT::Ph3::Transformer "
               "supports in-phase turns ratios only.");
      }
      const double v1Base = leg.extBusBaseKV * 1e3;
      const double ratio = (leg.windingExtKV * 1e3) / vStarBase;
      const double rOhm = leg.rStarPu * zBaseStar;
      const double lH = (leg.xStarPu * zBaseStar) / omega;
      const std::string legName = threeWindingLegName(
          t3.fromBus, t3.toBus, t3.thirdBus, t3.id, leg.windingNumber);
      const bool withResistiveLosses = rOhm > 0.0;
      std::shared_ptr<typename D::Trafo> trafo;
      if constexpr (emt)
        trafo = std::make_shared<typename D::Trafo>(
            legName, legName, false, Logger::Level::off, withResistiveLosses);
      else
        trafo = std::make_shared<typename D::Trafo>(
            legName, legName, Logger::Level::off, withResistiveLosses);
      if constexpr (emt)
        trafo->setParameters(v1Base, vStarBase, 0.0, ratio, leg.angleRad,
                             to3(rOhm), to3(lH));
      else
        trafo->setParameters(v1Base, vStarBase, ratio, leg.angleRad, rOhm, lH);
      trafo->setReferenceWinding(WindingReference::Secondary);
      if constexpr (sp)
        trafo->setBaseVoltage(vStarBase);
      trafo->connect({nodeOf(leg.externalBus), starNodeIt->second});
      comps.push_back(trafo);
    }
    if (star.legs[0].active && (star.mag1S != 0.0 || star.mag2S != 0.0))
      addGroundElement(
          threeWindingLegName(t3.fromBus, t3.toBus, t3.thirdBus, t3.id, 1) +
              "_MAG",
          t3.fromBus, star.mag1S, star.mag2S);
  }

  auto system =
      std::make_shared<CPS::SystemTopology>(mFrequencyHz, nodeList, comps);

  // O(N + M) equivalent of SystemTopology::initWithPowerflow(pf, D::id).
  // SystemTopology::initWithPowerflow() does O(N^2 + M^2) linear scans via
  // node(name)/component(name), which stalls on 70k-bus grids. Performing the
  // exact same voltage and terminal-power transfer with our O(1) hash maps
  // preserves bit-for-bit identical behaviour across SP, DP and EMT while
  // scaling linearly to 70,000+ buses.
  for (const auto &entry : pfVoltageByNode) {
    const auto dynamicNode = dynNodeByName.find(entry.first);
    if (dynamicNode != dynNodeByName.end())
      dynamicNode->second->setInitialVoltage(entry.second);
  }

  std::unordered_map<std::string, IdentifiedObject::Ptr> dynCompByName;
  dynCompByName.reserve(comps.size());
  for (const auto &c : comps)
    dynCompByName.emplace(c->name(), c);

  for (const auto &compPF : pf.mComponents) {
    const auto dynIt = dynCompByName.find(compPF->name());
    if (dynIt == dynCompByName.end())
      continue;
    if (auto genPF =
            std::dynamic_pointer_cast<SP::Ph1::SynchronGenerator>(compPF)) {
      if (auto dynComp =
              std::dynamic_pointer_cast<SimPowerComp<Var>>(dynIt->second))
        if (!dynComp->terminals().empty())
          dynComp->terminals()[0]->setPower(-genPF->getApparentPower());
      continue;
    }

    auto pfPowerComp = std::dynamic_pointer_cast<SimPowerComp<Complex>>(compPF);
    auto dynPowerComp =
        std::dynamic_pointer_cast<SimPowerComp<Var>>(dynIt->second);
    if (!pfPowerComp || !dynPowerComp)
      continue;

    const auto &pfTerminals = pfPowerComp->terminals();
    const auto &dynTerminals = dynPowerComp->terminals();
    const UInt targetTerminalCount = dynTerminals.size();
    const auto pfLoad = std::dynamic_pointer_cast<SP::Ph1::Load>(pfPowerComp);
    const auto pfShunt = std::dynamic_pointer_cast<SP::Ph1::Shunt>(pfPowerComp);
    const bool targetIsEmtShunt =
        emt && static_cast<bool>(
                   std::dynamic_pointer_cast<EMT::Ph3::Shunt>(dynPowerComp));
    UInt targetBusTerminalIdx = 0;
    bool targetHasGroundTerminal = false;
    if (targetTerminalCount == 2) {
      for (UInt idx = 0; idx < targetTerminalCount; ++idx) {
        if (dynTerminals[idx]->node()->isGround()) {
          targetHasGroundTerminal = true;
          targetBusTerminalIdx = 1 - idx;
          break;
        }
      }
    }
    const bool mapsToGroundedTwoTerminalLoad =
        (pfLoad || pfShunt) && pfTerminals.size() == 1 &&
        targetTerminalCount == 2 && targetHasGroundTerminal;
    if (targetTerminalCount != pfTerminals.size() &&
        !mapsToGroundedTwoTerminalLoad)
      continue;

    for (UInt terminalIdx = 0; terminalIdx < pfTerminals.size();
         ++terminalIdx) {
      const UInt targetTerminalIdx =
          mapsToGroundedTwoTerminalLoad ? targetBusTerminalIdx : terminalIdx;
      Complex terminalPower = pfTerminals[terminalIdx]->singlePower();
      if (pfLoad && pfTerminals.size() == 1) {
        const Complex loadPower(**pfLoad->mActivePower,
                                **pfLoad->mReactivePower);
        terminalPower = targetIsEmtShunt ? -loadPower : loadPower;
      } else if (pfShunt && pfTerminals.size() == 1) {
        const Complex voltage =
            dynTerminals[targetTerminalIdx]->initialSingleVoltage();
        const Complex consumerPower =
            std::norm(voltage) *
            Complex(**pfShunt->mConductance, -(**pfShunt->mSusceptance));
        terminalPower = targetIsEmtShunt ? -consumerPower : consumerPower;
      }
      dynTerminals[targetTerminalIdx]->setPower(terminalPower);
    }
  }

  // Keep the ideal source at exactly the selected solved/RAW reference.
  if constexpr (!emt)
    for (auto &entry : injections) {
      const Complex operatingVoltage = pfVoltage(entry.second);
      entry.first->setParameters(
          std::polar(std::abs(operatingVoltage), std::arg(operatingVoltage)),
          0.0);
    }

  // Machine states from the selected solved-PF or RAW initial operating point
  for (auto &entry : machines) {
    const GeneratorData &g = *entry.second;
    const std::string name = generatorName(g.bus, g.id);
    const auto pfMachine = pfMachineByName.find(name);
    if (pfMachine == pfMachineByName.end())
      fail("generator " + name + " is missing in the power-flow topology");
    const Complex s0 = pfMachine->second->getApparentPower();
    entry.first->setInitialValues(s0, s0.real(),
                                  nodeOf(g.bus)->initialSingleVoltage());
  }
  for (auto &entry : classicMachines) {
    const GeneratorData &g = *entry.second;
    const std::string name = generatorName(g.bus, g.id);
    const auto pfMachine = pfMachineByName.find(name);
    if (pfMachine == pfMachineByName.end())
      fail("generator " + name + " is missing in the power-flow topology");
    const Complex s0 = pfMachine->second->getApparentPower();
    entry.first->setInitialValues(s0, s0.real());
  }
  return system;
}

} // namespace CPS::PSSE
