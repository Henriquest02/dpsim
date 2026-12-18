/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *********************************************************************************/
#include <dpsim-models/PSSE/Reader.h>

#include <dpsim-models/Logger.h>
#include <dpsim-models/MathUtils.h>
#include <dpsim-models/SP/SP_Ph1_Load.h>
#include <dpsim-models/SP/SP_Ph1_NetworkInjection.h>
#include <dpsim-models/SP/SP_Ph1_PiLine.h>
#include <dpsim-models/SP/SP_Ph1_Shunt.h>
#include <dpsim-models/SP/SP_Ph1_SynchronGenerator.h>
#include <dpsim-models/SP/SP_Ph1_Transformer.h>
#include <dpsim-models/SimNode.h>
#include <dpsim-models/SimTerminal.h>
#include <dpsim-models/SystemTopology.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <complex>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace CPS::PSSE {
namespace {
using Node = CPS::SimNode<CPS::Complex>;
using Terminal = CPS::SimTerminal<CPS::Complex>;
using Component = CPS::SimPowerComp<CPS::Complex>;

std::string safeToken(const std::string &value) {
  // Reversible byte escaping prevents two different PSS/E IDs (e.g. "A-B"
  // and "A_B") from collapsing to the same DPSim UID.
  static constexpr char hex[] = "0123456789ABCDEF";
  std::string result;
  result.reserve(value.size());
  for (unsigned char c : value) {
    if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
        (c >= '0' && c <= '9')) {
      result.push_back(static_cast<char>(c));
    } else {
      result.push_back('_');
      result.push_back(hex[(c >> 4) & 0x0F]);
      result.push_back(hex[c & 0x0F]);
    }
  }
  if (result.empty())
    result = "_00"; // reserved: literal underscores are escaped as _5F
  return result;
}

std::string deviceName(const char *kind, int bus, const std::string &id) {
  return std::string("PSSE_") + kind + "_" + std::to_string(bus) + "_" +
         safeToken(id);
}

std::string branchNameImpl(int fromBus, int toBus, const std::string &id) {
  return "PSSE_BRANCH_" + std::to_string(fromBus) + "_" +
         std::to_string(toBus) + "_" + safeToken(id);
}

void requireFinite(double value, const std::string &what) {
  if (!std::isfinite(value))
    throw std::runtime_error("PSSE topology builder: " + what +
                             " must be finite; got " + std::to_string(value));
}

void requireFinitePositive(double value, const std::string &what) {
  if (!std::isfinite(value) || value <= 0.0)
    throw std::runtime_error("PSSE topology builder: " + what +
                             " must be finite and positive; got " +
                             std::to_string(value));
}

template <typename T>
void connectOne(const std::shared_ptr<T> &component, const Node::Ptr &node,
                const std::string &terminalName) {
  auto terminal = std::make_shared<Terminal>(terminalName);
  terminal->setNode(node);
  component->setTerminalAt(terminal, 0);
}

template <typename T>
void connectTwo(const std::shared_ptr<T> &component, const Node::Ptr &from,
                const Node::Ptr &to, const std::string &name) {
  auto terminal0 = std::make_shared<Terminal>(name + "_T0");
  auto terminal1 = std::make_shared<Terminal>(name + "_T1");
  terminal0->setNode(from);
  terminal1->setNode(to);
  component->setTerminalAt(terminal0, 0);
  component->setTerminalAt(terminal1, 1);
}

void checkConnected(const Component::Ptr &component) {
  if (!component)
    throw std::runtime_error("PSSE topology builder: null SimPowerComp");
  if (component->terminalNumberConnected() != component->terminalNumber()) {
    throw std::runtime_error(
        "PSSE topology builder: component '" + component->name() + "' has " +
        std::to_string(component->terminalNumberConnected()) + " of " +
        std::to_string(component->terminalNumber()) + " terminals connected");
  }
}

} // namespace

std::shared_ptr<CPS::SystemTopology> Reader::buildPowerFlowTopology() const {
  if (!mLoaded)
    throw std::logic_error("PSSE topology builder: call loadCase() first");
  requireValidVoltageBases();

  const double omega = 2.0 * PI * mFrequencyHz;
  const double sBaseVA = mBaseMVA * 1e6;
  requireFinitePositive(omega, "system angular frequency");
  requireFinitePositive(sBaseVA, "system MVA base");

  std::unordered_map<int, const BusData *> busByNumber;
  busByNumber.reserve(mBuses.size());
  for (const auto &bus : mBuses) {
    if (!busByNumber.emplace(bus.number, &bus).second)
      throw std::runtime_error("PSSE topology builder: duplicate bus number " +
                               std::to_string(bus.number));
    if (bus.type < 1 || bus.type > 4)
      throw std::runtime_error(
          "PSSE topology builder: unsupported IDE=" + std::to_string(bus.type) +
          " at bus " + std::to_string(bus.number));
    requireFinitePositive(bus.vmPu, "voltage magnitude at bus " +
                                        std::to_string(bus.number));
    requireFinite(bus.vaDeg,
                  "voltage angle at bus " + std::to_string(bus.number));
    if (bus.type != 4)
      requireFinitePositive(effectiveBaseKV(bus.number),
                            "base voltage at bus " +
                                std::to_string(bus.number));
  }

  const auto requireBus = [&](int number,
                              const std::string &equipment) -> const BusData & {
    const auto it = busByNumber.find(number);
    if (it == busByNumber.end())
      throw std::runtime_error("PSSE topology builder: " + equipment +
                               " references missing bus " +
                               std::to_string(number));
    if (it->second->type == 4)
      throw std::runtime_error("PSSE topology builder: in-service " +
                               equipment + " references isolated bus " +
                               std::to_string(number));
    return *it->second;
  };

  // Reject duplicate source identities before creating DPSim objects using
  // O(1) hash lookups so 70k+ bus grids build in linear time.
  const auto hashCombine = [](std::size_t seed, std::size_t h) noexcept {
    return seed ^ (h + 0x9e3779b97f4a7c15ULL + (seed << 6) + (seed >> 2));
  };
  struct PairKeyHash {
    std::size_t operator()(const std::pair<int, std::string> &k) const noexcept {
      return std::hash<std::string>{}(k.second) * 1000003u ^
             std::hash<int>{}(k.first);
    }
  };
  struct BranchKeyHash {
    std::size_t
    operator()(const std::tuple<int, int, std::string> &k) const noexcept {
      std::size_t h = std::hash<int>{}(std::get<0>(k));
      h ^= std::hash<int>{}(std::get<1>(k)) + 0x9e3779b97f4a7c15ULL +
           (h << 6) + (h >> 2);
      h ^= std::hash<std::string>{}(std::get<2>(k)) + 0x9e3779b97f4a7c15ULL +
           (h << 6) + (h >> 2);
      return h;
    }
  };
  struct ThreeWindingKeyHash {
    std::size_t
    operator()(const std::tuple<int, int, int, std::string> &k) const noexcept {
      std::size_t h = std::hash<int>{}(std::get<0>(k));
      h ^= std::hash<int>{}(std::get<1>(k)) + 0x9e3779b97f4a7c15ULL +
           (h << 6) + (h >> 2);
      h ^= std::hash<int>{}(std::get<2>(k)) + 0x9e3779b97f4a7c15ULL +
           (h << 6) + (h >> 2);
      h ^= std::hash<std::string>{}(std::get<3>(k)) + 0x9e3779b97f4a7c15ULL +
           (h << 6) + (h >> 2);
      return h;
    }
  };
  (void)hashCombine;
  const auto requireUniquePair = [](const auto &records, const auto &key,
                                    const char *kind) {
    std::unordered_set<std::pair<int, std::string>, PairKeyHash> seen;
    seen.reserve(records.size());
    for (const auto &record : records)
      if (!seen.insert(key(record)).second)
        throw std::runtime_error(
            std::string("PSSE topology builder: duplicate ") + kind +
            " source identity");
  };
  const auto requireUniqueBranch = [](const auto &records, const auto &key,
                                      const char *kind) {
    std::unordered_set<std::tuple<int, int, std::string>, BranchKeyHash> seen;
    seen.reserve(records.size());
    for (const auto &record : records)
      if (!seen.insert(key(record)).second)
        throw std::runtime_error(
            std::string("PSSE topology builder: duplicate ") + kind +
            " source identity");
  };
  requireUniquePair(
      mGenerators,
      [](const GeneratorData &x) {
        return std::make_pair(x.bus, Reader::normalizeId(x.id));
      },
      "generator");
  requireUniquePair(
      mLoads,
      [](const LoadData &x) {
        return std::make_pair(x.bus, Reader::normalizeId(x.id));
      },
      "load");
  requireUniquePair(
      mFixedShunts,
      [](const FixedShuntData &x) {
        return std::make_pair(x.bus, Reader::normalizeId(x.id));
      },
      "fixed-shunt");
  requireUniqueBranch(
      mBranches,
      [](const BranchData &x) {
        return std::make_tuple(x.fromBus, x.toBus, Reader::normalizeId(x.id));
      },
      "branch");
  requireUniqueBranch(
      mTransformers,
      [](const TransformerData &x) {
        return std::make_tuple(x.fromBus, x.toBus, Reader::normalizeId(x.id));
      },
      "transformer");
  {
    std::unordered_set<std::tuple<int, int, int, std::string>,
                       ThreeWindingKeyHash>
        seen3w;
    seen3w.reserve(mThreeWindingTransformers.size());
    for (const auto &x : mThreeWindingTransformers)
      if (!seen3w
               .insert(std::make_tuple(x.fromBus, x.toBus, x.thirdBus,
                                       Reader::normalizeId(x.id)))
               .second)
        throw std::runtime_error("PSSE topology builder: duplicate "
                                 "three-winding transformer source identity");
  }

  if (!mThreeWindingTransformers.empty() &&
      mThreeWindingTransformerPolicy == ThreeWindingTransformerPolicy::Reject) {
    const auto &t3 = mThreeWindingTransformers.front();
    throw std::runtime_error(
        "PSSE topology builder: three-winding transformer " +
        std::to_string(t3.fromBus) + "-" + std::to_string(t3.toBus) + "-" +
        std::to_string(t3.thirdBus) + "/" + t3.id +
        " is rejected by ThreeWindingTransformerPolicy::Reject");
  }

  // Determine which non-isolated buses actually belong to the network and
  // build an undirected adjacency graph to validate electrical islands.
  std::unordered_set<int> usedBusSet;
  usedBusSet.reserve(mBuses.size());
  std::unordered_map<int, std::vector<int>> adjacency;
  adjacency.reserve(mBuses.size());
  const auto linkBuses = [&](int a, int b) {
    if (a != b) {
      adjacency[a].push_back(b);
      adjacency[b].push_back(a);
    }
  };
  for (const auto &g : mGenerators)
    if (g.status == 1) {
      requireBus(g.bus, "generator");
      usedBusSet.insert(g.bus);
    }
  for (const auto &l : mLoads)
    if (l.status == 1) {
      requireBus(l.bus, "load");
      usedBusSet.insert(l.bus);
    }
  for (const auto &sh : mFixedShunts)
    if (sh.status == 1) {
      requireBus(sh.bus, "fixed shunt");
      usedBusSet.insert(sh.bus);
    }
  for (const auto &br : mBranches)
    if (br.status == 1) {
      requireBus(br.fromBus, "branch");
      requireBus(br.toBus, "branch");
      usedBusSet.insert(br.fromBus);
      usedBusSet.insert(br.toBus);
      linkBuses(br.fromBus, br.toBus);
    }
  for (const auto &tr : mTransformers)
    if (tr.status == 1) {
      requireBus(tr.fromBus, "transformer");
      requireBus(tr.toBus, "transformer");
      if (tr.thirdBus != 0)
        throw std::runtime_error(
            "PSSE topology builder: three-winding transformer " + tr.id +
            " is not supported");
      usedBusSet.insert(tr.fromBus);
      usedBusSet.insert(tr.toBus);
      linkBuses(tr.fromBus, tr.toBus);
    }
  for (const auto &t3 : mThreeWindingTransformers) {
    if (t3.status == 0)
      continue;
    std::vector<int> activeEnds;
    if (t3.status != 4) {
      requireBus(t3.fromBus, "three-winding transformer winding 1");
      usedBusSet.insert(t3.fromBus);
      activeEnds.push_back(t3.fromBus);
    }
    if (t3.status != 2) {
      requireBus(t3.toBus, "three-winding transformer winding 2");
      usedBusSet.insert(t3.toBus);
      activeEnds.push_back(t3.toBus);
    }
    if (t3.status != 3) {
      requireBus(t3.thirdBus, "three-winding transformer winding 3");
      usedBusSet.insert(t3.thirdBus);
      activeEnds.push_back(t3.thirdBus);
    }
    for (std::size_t i = 1; i < activeEnds.size(); ++i)
      linkBuses(activeEnds[0], activeEnds[i]);
  }

  std::vector<int> usedBuses(usedBusSet.begin(), usedBusSet.end());
  std::sort(usedBuses.begin(), usedBuses.end());

  // Validate electrical islands: each connected component must have exactly
  // one type-3 slack bus. For single-island grids this enforces the exact
  // same rule as before; for multi-island 70k-bus grids it allows 1 slack
  // per independent synchronous island.
  std::vector<int> slackBuses;
  {
    std::unordered_set<int> visited;
    visited.reserve(usedBuses.size());
    std::vector<int> queue;
    for (int startBus : usedBuses) {
      if (!visited.insert(startBus).second)
        continue;
      queue.clear();
      queue.push_back(startBus);
      std::size_t head = 0;
      std::vector<int> islandSlacks;
      while (head < queue.size()) {
        const int u = queue[head++];
        if (busByNumber.at(u)->type == 3)
          islandSlacks.push_back(u);
        const auto adjIt = adjacency.find(u);
        if (adjIt == adjacency.end())
          continue;
        for (int v : adjIt->second)
          if (visited.insert(v).second)
            queue.push_back(v);
      }
      if (islandSlacks.size() != 1)
        throw std::runtime_error(
            "PSSE topology builder: expected exactly one active type-3 slack "
            "bus in electrical island containing bus " +
            std::to_string(startBus) + "; found " +
            std::to_string(islandSlacks.size()));
      slackBuses.push_back(islandSlacks.front());
    }
  }

  auto topology = std::make_shared<CPS::SystemTopology>(mFrequencyHz);
  topology->mNodes.reserve(usedBuses.size() + mThreeWindingTransformers.size());
  topology->mComponents.reserve(mGenerators.size() + mLoads.size() +
                                mFixedShunts.size() + mBranches.size() +
                                mTransformers.size() +
                                3 * mThreeWindingTransformers.size() + 16);
  std::unordered_map<int, Node::Ptr> nodes;
  nodes.reserve(usedBuses.size());
  UInt nodeIndex = 0;
  for (int busNo : usedBuses) {
    const auto &bus = *busByNumber.at(busNo);
    const double baseV = effectiveBaseKV(busNo) * 1e3;
    const double angle = Math::degToRad(bus.vaDeg);
    const Complex initialV = std::polar(bus.vmPu * baseV, angle);
    const std::string uid = Reader::nodeName(busNo);
    auto node = std::make_shared<Node>(uid, uid, nodeIndex++, PhaseType::Single,
                                       std::vector<Complex>{initialV});
    nodes.emplace(busNo, node);
    topology->addNode(node);
  }

  std::unordered_map<int, std::vector<const GeneratorData *>> generatorsByBus;
  generatorsByBus.reserve(mGenerators.size());
  for (const auto &g : mGenerators)
    if (g.status == 1)
      generatorsByBus[g.bus].push_back(&g);
  // A RAW PV bus needs at least one active, non-ignored generator to provide
  // its voltage set-point. Do not silently downgrade an unserved PV bus.
  for (int busNo : usedBuses) {
    const auto &bus = *busByNumber.at(busNo);
    if (bus.type != 2)
      continue;
    const auto it = generatorsByBus.find(busNo);
    if (it == generatorsByBus.end() || it->second.empty())
      throw std::runtime_error("PSSE topology builder: type-2 PV bus " +
                               std::to_string(busNo) +
                               " has no in-service generator record");
    const bool hasActivePVSource = std::any_of(
        it->second.begin(), it->second.end(), [&](const GeneratorData *g) {
          return !hasGeneratorRepresentation(busNo, g->id) ||
                 generatorRepresentation(busNo, g->id) !=
                     GeneratorRepresentation::Ignore;
        });
    if (!hasActivePVSource)
      throw std::runtime_error(
          "PSSE topology builder: all generators at PV bus " +
          std::to_string(busNo) +
          " were explicitly ignored; no PV voltage source remains");
  }

  std::unordered_set<int> slackVoltageSourceBuses;
  std::vector<int> genBusOrder;
  genBusOrder.reserve(generatorsByBus.size());
  for (auto &entry : generatorsByBus) {
    genBusOrder.push_back(entry.first);
    auto &list = entry.second;
    std::sort(list.begin(), list.end(),
              [](const GeneratorData *a, const GeneratorData *b) {
                return Reader::normalizeId(a->id) < Reader::normalizeId(b->id);
              });
  }
  std::sort(genBusOrder.begin(), genBusOrder.end());

  // A single PV/VD controller is used per bus, with additional independently
  // identified machines retained as PQ injections at their RAW P/Q operating
  // points. This avoids duplicate voltage constraints while preserving every
  // source generator as its own DPSim component.
  const auto addComponent = [&](const Component::Ptr &component) {
    checkConnected(component);
    topology->addComponent(component);
  };

  for (int busNo : genBusOrder) {
    const auto &bus = *busByNumber.at(busNo);
    const double baseV = effectiveBaseKV(busNo) * 1e3;
    const auto &list = generatorsByBus.at(busNo);
    std::size_t explicitNetworkInjections = 0;
    for (const auto *g : list)
      if (hasGeneratorRepresentation(busNo, g->id) &&
          generatorRepresentation(busNo, g->id) ==
              GeneratorRepresentation::NetworkInjection)
        ++explicitNetworkInjections;
    if (explicitNetworkInjections > 1)
      throw std::runtime_error(
          "PSSE topology builder: multiple explicit NetworkInjection "
          "representations at bus " +
          std::to_string(busNo));
    bool hasVoltageReference = explicitNetworkInjections == 1;
    bool hasPVController = false;
    for (std::size_t i = 0; i < list.size(); ++i) {
      const GeneratorData &g = *list[i];
      const std::string generatorLabel =
          "generator " + std::to_string(g.bus) + "/" + g.id;
      requireFinitePositive(g.mbaseMVA, generatorLabel + " MBASE");
      requireFinite(g.pMW, generatorLabel + " PG");
      requireFinite(g.qMvar, generatorLabel + " QG");
      requireFinite(g.qmaxMvar, generatorLabel + " QT");
      requireFinite(g.qminMvar, generatorLabel + " QB");
      requireFinitePositive(g.vsPu, generatorLabel + " VS");
      requireFinite(g.rtPu, generatorLabel + " RT");
      requireFinite(g.xtPu, generatorLabel + " XT");
      requireFinite(g.generatorTapRatio, generatorLabel + " GTAP");
      requireFinite(g.reactiveParticipationPercent, generatorLabel + " RMPCT");
      if (std::abs(g.rtPu) > 1e-12 || std::abs(g.xtPu) > 1e-12)
        throw std::runtime_error(
            "PSSE topology builder: generator " + std::to_string(g.bus) + "/" +
            g.id +
            " contains non-zero RT/XT step-up transformer "
            "impedance. Model this impedance as an explicit RAW transformer "
            "and set generator RT/XT to zero; otherwise the network would be "
            "incomplete or double-counted.");
      if (mGeneratorVoltageControlPolicy ==
              GeneratorVoltageControlPolicy::Strict &&
          std::abs(g.reactiveParticipationPercent - 100.0) > 1e-9)
        throw std::runtime_error(
            "PSSE topology builder: generator " + std::to_string(g.bus) + "/" +
            g.id + " uses non-default RMPCT=" +
            std::to_string(g.reactiveParticipationPercent) +
            ". Coordinated reactive participation is not implemented; set a "
            "supported local-voltage-control case or opt into "
            "setGeneratorVoltageControlPolicy(LocalBusWithWarning, reason).");
      if (g.qmaxMvar < g.qminMvar)
        throw std::runtime_error("PSSE topology builder: " + generatorLabel +
                                 " has QT < QB");
      if (g.pmaxMW)
        requireFinite(*g.pmaxMW, generatorLabel + " PT");
      if (g.pminMW)
        requireFinite(*g.pminMW, generatorLabel + " PB");
      if (g.pmaxMW && g.pminMW && *g.pmaxMW < *g.pminMW)
        throw std::runtime_error("PSSE topology builder: " + generatorLabel +
                                 " has PT < PB");
      if (mGeneratorVoltageControlPolicy ==
              GeneratorVoltageControlPolicy::Strict &&
          g.regulatedBus != 0 && g.regulatedBus != g.bus)
        throw std::runtime_error(
            std::string("PSSE topology builder: remote voltage regulation ") +
            "is not supported for generator " + std::to_string(g.bus) + "/" +
            g.id + " (IREG=" + std::to_string(g.regulatedBus) +
            "; call setGeneratorVoltageControlPolicy(LocalBusWithWarning, "
            "reason) to regulate the local bus)");

      const bool hasRepresentation = hasGeneratorRepresentation(busNo, g.id);
      const auto representation = hasRepresentation
                                      ? generatorRepresentation(busNo, g.id)
                                      : GeneratorRepresentation::DynamicMachine;
      if (representation == GeneratorRepresentation::Ignore)
        continue;

      // D8: a generator is only converted to an ideal network injection when
      // the study explicitly requests it. No GENCLS/H=0 heuristic is used.
      if (representation == GeneratorRepresentation::NetworkInjection) {
        if (bus.type != 3)
          throw std::runtime_error(
              std::string("PSSE topology builder: explicit NetworkInjection ") +
              "representation is currently valid only at the type-3 "
              "slack bus; got bus " +
              std::to_string(busNo));
        if (bus.type != 3 || !hasVoltageReference)
          throw std::logic_error("PSSE topology builder: inconsistent explicit "
                                 "slack source state");
        const std::string name = Reader::networkInjectionName(busNo, g.id);
        auto source = std::make_shared<SP::Ph1::NetworkInjection>(
            name, name, Logger::Level::off);
        source->setBaseVoltage(baseV);
        // NetworkInjection::setParameters(Real) takes volts, not per unit.
        source->setParameters(g.vsPu * baseV);
        source->modifyPowerFlowBusType(PowerflowBusType::VD);
        connectOne(source, nodes.at(busNo), name + "_T0");
        addComponent(source);
        hasVoltageReference = true;
        slackVoltageSourceBuses.insert(busNo);
        continue;
      }

      PowerflowBusType pfType = PowerflowBusType::PQ;
      if (!hasVoltageReference && bus.type == 3) {
        pfType = PowerflowBusType::VD;
        hasVoltageReference = true;
        slackVoltageSourceBuses.insert(busNo);
      } else if (!hasPVController && bus.type == 2) {
        pfType = PowerflowBusType::PV;
        hasPVController = true;
      }

      const std::string name = Reader::generatorName(busNo, g.id);
      auto gen = std::make_shared<SP::Ph1::SynchronGenerator>(
          name, name, Logger::Level::off);
      gen->setParameters(g.mbaseMVA * 1e6, baseV, g.pMW * 1e6, g.vsPu * baseV,
                         pfType, g.qMvar * 1e6, g.qmaxMvar * 1e6,
                         g.qminMvar * 1e6);
      gen->setBaseVoltage(baseV);
      connectOne(gen, nodes.at(busNo), name + "_T0");
      addComponent(gen);
    }
  }

  // If a type-3 bus has no online generator, create the slack source because
  // the bus type itself, not a GENCLS or H=0 heuristic, explicitly defines it.
  for (int slackBus : slackBuses) {
    if (slackVoltageSourceBuses.find(slackBus) != slackVoltageSourceBuses.end())
      continue;
    const auto &bus = *busByNumber.at(slackBus);
    const double baseV = effectiveBaseKV(slackBus) * 1e3;
    auto slack = std::make_shared<SP::Ph1::NetworkInjection>(
        "PSSE_SLACK_" + std::to_string(slackBus),
        "PSSE_SLACK_" + std::to_string(slackBus), Logger::Level::off);
    slack->setBaseVoltage(baseV);
    slack->setParameters(bus.vmPu * baseV);
    slack->modifyPowerFlowBusType(PowerflowBusType::VD);
    connectOne(slack, nodes.at(slackBus), slack->name() + "_T0");
    addComponent(slack);
    slackVoltageSourceBuses.insert(slackBus);
  }

  for (const auto &load : mLoads) {
    if (load.status != 1)
      continue;
    const std::string loadLabel =
        "load " + std::to_string(load.bus) + "/" + load.id;
    requireFinite(load.pMW, loadLabel + " PL");
    requireFinite(load.qMvar, loadLabel + " QL");
    requireFinite(load.ipMW, loadLabel + " IP");
    requireFinite(load.iqMvar, loadLabel + " IQ");
    requireFinite(load.ypMW, loadLabel + " YP");
    requireFinite(load.yqMvar, loadLabel + " YQ");
    const auto [pMW, qMvar] =
        resolveLoadPowerMWMvar(load, busByNumber.at(load.bus)->vmPu);
    const double baseV = effectiveBaseKV(load.bus) * 1e3;
    const std::string name = Reader::loadName(load.bus, load.id);
    auto component =
        std::make_shared<SP::Ph1::Load>(name, name, Logger::Level::off);
    component->setParameters(pMW * 1e6, qMvar * 1e6, baseV);
    component->modifyPowerFlowBusType(PowerflowBusType::PQ);
    connectOne(component, nodes.at(load.bus), name + "_T0");
    addComponent(component);
  }

  for (const auto &shunt : mFixedShunts) {
    if (shunt.status != 1)
      continue;
    const std::string shuntLabel =
        "fixed shunt " + std::to_string(shunt.bus) + "/" + shunt.id;
    requireFinite(shunt.gMW, shuntLabel + " GL");
    requireFinite(shunt.bMvar, shuntLabel + " BL");
    const double baseV = effectiveBaseKV(shunt.bus) * 1e3;
    const double gS = resolveFixedShuntConductanceS(shunt, shunt.bus);
    const double bS = shunt.bMvar * 1e6 / (baseV * baseV);
    const std::string name = Reader::shuntName(shunt.bus, shunt.id);
    auto component =
        std::make_shared<SP::Ph1::Shunt>(name, name, Logger::Level::off);
    component->setParameters(gS, bS);
    component->setBaseVoltage(baseV);
    connectOne(component, nodes.at(shunt.bus), name + "_T0");
    addComponent(component);
  }

  // Every branch is a native PiLine. PSS/E end shunts GI/BI and GJ/BJ are
  // represented as explicit one-terminal Shunt components so asymmetry is not
  // lost. PiLine's public setter substitutes conditioning values when passed
  // exact zero; the smallest positive *normal* double suppresses those
  // fallbacks without introducing a physically meaningful shunt.
  const double apiZero = std::numeric_limits<double>::min();
  // Reuse the validated system angular frequency declared at function entry.
  for (const auto &branch : mBranches) {
    if (branch.status != 1)
      continue;
    const double kvFrom = effectiveBaseKV(branch.fromBus);
    const double kvTo = effectiveBaseKV(branch.toBus);
    if (std::abs(kvFrom - kvTo) > 1e-6 * std::max(kvFrom, kvTo))
      throw std::runtime_error(
          "PSSE topology builder: branch " + std::to_string(branch.fromBus) +
          "-" + std::to_string(branch.toBus) + "/" + branch.id +
          " connects buses with different voltage bases; "
          "represent voltage transformation as a transformer");
    const double baseV = kvFrom * 1e3;
    const double zBase = baseV * baseV / sBaseVA;
    if (!std::isfinite(branch.rPu) || branch.rPu < 0.0)
      throw std::runtime_error(
          "PSSE topology builder: source branch resistance must be finite and "
          "non-negative at " +
          std::to_string(branch.fromBus) + "-" + std::to_string(branch.toBus) +
          "/" + branch.id);
    const double rPu = resolveBranchResistancePu(branch);
    if (!std::isfinite(rPu) || !std::isfinite(branch.xPu) ||
        !std::isfinite(branch.bPu) || !std::isfinite(branch.giPu) ||
        !std::isfinite(branch.biPu) || !std::isfinite(branch.gjPu) ||
        !std::isfinite(branch.bjPu))
      throw std::runtime_error(
          "PSSE topology builder: non-finite branch parameter at " +
          std::to_string(branch.fromBus) + "-" + std::to_string(branch.toBus) +
          "/" + branch.id);
    if (rPu < 0.0)
      throw std::runtime_error(
          "PSSE topology builder: negative branch resistance at " +
          std::to_string(branch.fromBus) + "-" + std::to_string(branch.toBus) +
          "/" + branch.id);
    const double xPu = resolveBranchReactancePu(branch);
    const double rOhm = rPu * zBase;
    const double lH = xPu * zBase / omega;
    const double cF = resolveLineCapacitanceF(branch, branch.fromBus);
    if (!std::isfinite(cF))
      throw std::runtime_error(
          "PSSE topology builder: non-finite line charging susceptance at " +
          std::to_string(branch.fromBus) + "-" + std::to_string(branch.toBus) +
          "/" + branch.id);
    const std::string name =
        Reader::branchName(branch.fromBus, branch.toBus, branch.id);
    auto line =
        std::make_shared<SP::Ph1::PiLine>(name, name, Logger::Level::off);
    // PiLine directly represents positive capacitive total B. If the RAW
    // record has negative total B, represent the equivalent inductive shunt
    // as two native end shunts below (PiLine has no negative-capacitance API).
    line->setParameters(rOhm, lH, cF > 0.0 ? cF : apiZero, apiZero);
    line->setBaseVoltage(baseV);
    connectTwo(line, nodes.at(branch.fromBus), nodes.at(branch.toBus), name);
    addComponent(line);

    const double gFrom =
        resolveLineShuntConductanceS(branch, branch.fromBus, true);
    const double gTo =
        resolveLineShuntConductanceS(branch, branch.toBus, false);
    const double totalNegativeChargingS = cF < 0.0 ? cF * omega : 0.0;
    const double bFrom = totalNegativeChargingS * 0.5 +
                         branch.biPu * sBaseVA /
                             std::pow(effectiveBaseKV(branch.fromBus) * 1e3, 2);
    const double bTo = totalNegativeChargingS * 0.5 +
                       branch.bjPu * sBaseVA /
                           std::pow(effectiveBaseKV(branch.toBus) * 1e3, 2);
    const auto addEndShunt = [&](int busNo, double g, double b,
                                 const std::string &suffix) {
      if (std::abs(g) <= 0.0 && std::abs(b) <= 0.0)
        return;
      const double v = effectiveBaseKV(busNo) * 1e3;
      const std::string shuntName = name + "_END_" + suffix;
      auto shunt = std::make_shared<SP::Ph1::Shunt>(shuntName, shuntName,
                                                    Logger::Level::off);
      shunt->setParameters(g, b);
      shunt->setBaseVoltage(v);
      connectOne(shunt, nodes.at(busNo), shuntName + "_T0");
      addComponent(shunt);
    };
    addEndShunt(branch.fromBus, gFrom, bFrom, "FROM");
    addEndShunt(branch.toBus, gTo, bTo, "TO");
  }

  for (const auto &transformer : mTransformers) {
    if (transformer.status != 1)
      continue;
    if (transformer.thirdBus != 0)
      throw std::runtime_error(
          "PSSE topology builder: three-winding transformer " + transformer.id +
          " is not supported");
    const bool supportedTapSnapshot = isTransformerControlSupported(
        transformer.winding1ControlCode, transformer.winding1TapCorrectionTable,
        transformer.winding1LoadDropR, transformer.winding1LoadDropX);

    if (!supportedTapSnapshot)
      throw std::runtime_error(
          "PSSE topology builder: transformer " +
          std::to_string(transformer.fromBus) + "-" +
          std::to_string(transformer.toBus) + "/" + transformer.id +
          " has unsupported tap control data. COD=1 is accepted only as a "
          "frozen WINDV1 snapshot with TAB=0 and CR=CX=0 under Strict policy "
          "(call setTransformerControlPolicy(FrozenTapSnapshotWithWarning, "
          "reason) to freeze other tap-control modes at their RAW snapshot).");
    const std::string transformerLabel =
        "transformer " + std::to_string(transformer.fromBus) + "-" +
        std::to_string(transformer.toBus) + "/" + transformer.id;
    requireFinite(transformer.mag1Pu, transformerLabel + " MAG1");
    requireFinite(transformer.mag2Pu, transformerLabel + " MAG2");
    requireFinite(transformer.angle1Deg, transformerLabel + " ANG1");
    requireFinite(transformer.angle2Deg, transformerLabel + " ANG2");

    const auto reference = transformerReferenceWinding(transformer);
    const auto impedance = transformerImpedanceOhm(transformer, reference);
    const double rOhm = impedance.first;
    const double xOhm = impedance.second;
    if (!std::isfinite(rOhm) || !std::isfinite(xOhm) || rOhm < 0.0 ||
        xOhm <= 0.0)
      throw std::runtime_error("PSSE topology builder: transformer " +
                               std::to_string(transformer.fromBus) + "-" +
                               std::to_string(transformer.toBus) + "/" +
                               transformer.id +
                               " has non-positive leakage reactance");
    const double v1Eff =
        effectiveWindingVoltageKV(transformer,
                                  TransformerReferenceWinding::Winding1) *
        1e3;
    const double v2Eff =
        effectiveWindingVoltageKV(transformer,
                                  TransformerReferenceWinding::Winding2) *
        1e3;
    const double v1Base = effectiveBaseKV(transformer.fromBus) * 1e3;
    const double v2Base = effectiveBaseKV(transformer.toBus) * 1e3;
    requireFinitePositive(v1Eff, "effective transformer winding-1 voltage");
    requireFinitePositive(v2Eff, "effective transformer winding-2 voltage");
    const double ratio = v1Eff / v2Eff;
    const double phase = transformerPhaseShiftRad(transformer);
    requireFinitePositive(ratio, transformerLabel + " effective turns ratio");
    requireFinite(phase, transformerLabel + " effective phase shift");
    const std::string name = Reader::transformerName(
        transformer.fromBus, transformer.toBus, transformer.id);
    auto component =
        std::make_shared<SP::Ph1::Transformer>(name, name, Logger::Level::off);
    // Keep magnetizing admittance as an explicit native shunt at winding 1.
    // SBASE12 is used only where PSS/E specifies it as a per-unit conversion
    // base; it is not misused as a transformer nameplate rating.
    component->setParameters(v1Base, v2Base, ratio, phase, rOhm, xOhm / omega);
    component->setReferenceWinding(reference ==
                                           TransformerReferenceWinding::Winding1
                                       ? WindingReference::Primary
                                       : WindingReference::Secondary);
    const double referenceBaseVoltage =
        reference == TransformerReferenceWinding::Winding1 ? v1Base : v2Base;
    component->setBaseVoltage(referenceBaseVoltage);
    connectTwo(component, nodes.at(transformer.fromBus),
               nodes.at(transformer.toBus), name);
    addComponent(component);

    const auto magnetizing = transformerMagnetizingAdmittanceS(transformer);
    if (magnetizing.first != 0.0 || magnetizing.second != 0.0) {
      const std::string shuntName = name + "_MAG";
      auto shunt = std::make_shared<SP::Ph1::Shunt>(shuntName, shuntName,
                                                    Logger::Level::off);
      shunt->setParameters(magnetizing.first, magnetizing.second);
      shunt->setBaseVoltage(v1Base);
      connectOne(shunt, nodes.at(transformer.fromBus), shuntName + "_T0");
      addComponent(shunt);
    }
  }

  // Three-winding transformers: exact PSS/E star (T/Y) equivalent consisting
  // of one internal star node + up to three 2-winding transformers whose
  // leakage impedance sits on the secondary (star) side.
  std::size_t starNodeCount = 0;
  for (const auto &t3 : mThreeWindingTransformers) {
    if (t3.status == 0)
      continue;
    const auto star = buildThreeWindingStarModel(t3);
    const std::string starUid =
        Reader::threeWindingStarNodeName(t3.fromBus, t3.toBus, t3.thirdBus, t3.id);
    const double vStarBase = star.starBaseKV * 1e3;
    const Complex vStarInit =
        std::polar(star.vmStarPu * vStarBase, Math::degToRad(star.anStarDeg));
    auto starNode = std::make_shared<Node>(starUid, starUid, nodeIndex++,
                                           PhaseType::Single,
                                           std::vector<Complex>{vStarInit});
    topology->addNode(starNode);
    ++starNodeCount;

    const double zBaseStar = vStarBase * vStarBase / sBaseVA;
    for (int i = 0; i < 3; ++i) {
      const auto &leg = star.legs[i];
      if (!leg.active)
        continue;
      if (!isTransformerControlSupported(leg.controlCode, leg.tapTable,
                                         leg.loadDropR, leg.loadDropX))
        throw std::runtime_error(
            "PSSE topology builder: three-winding transformer " +
            std::to_string(t3.fromBus) + "-" + std::to_string(t3.toBus) + "-" +
            std::to_string(t3.thirdBus) + "/" + t3.id + " winding " +
            std::to_string(leg.windingNumber) +
            " has unsupported tap control data under Strict policy.");
      const double v1Base = leg.extBusBaseKV * 1e3;
      const double v1Eff = leg.windingExtKV * 1e3;
      const double ratio = v1Eff / vStarBase;
      const double rOhm = leg.rStarPu * zBaseStar;
      const double xOhm = leg.xStarPu * zBaseStar;
      requireFinitePositive(ratio, "3W transformer turns ratio");
      const std::string legName = Reader::threeWindingLegName(
          t3.fromBus, t3.toBus, t3.thirdBus, t3.id, leg.windingNumber);
      auto comp = std::make_shared<SP::Ph1::Transformer>(legName, legName,
                                                         Logger::Level::off);
      comp->setParameters(v1Base, vStarBase, ratio, leg.angleRad, rOhm,
                          xOhm / omega);
      comp->setReferenceWinding(WindingReference::Secondary);
      comp->setBaseVoltage(vStarBase);
      connectTwo(comp, nodes.at(leg.externalBus), starNode, legName);
      addComponent(comp);
    }
    if (star.legs[0].active && (star.mag1S != 0.0 || star.mag2S != 0.0)) {
      const std::string shuntName =
          Reader::threeWindingLegName(t3.fromBus, t3.toBus, t3.thirdBus, t3.id,
                                      1) +
          "_MAG";
      auto shunt = std::make_shared<SP::Ph1::Shunt>(shuntName, shuntName,
                                                    Logger::Level::off);
      shunt->setParameters(star.mag1S, star.mag2S);
      shunt->setBaseVoltage(star.legs[0].extBusBaseKV * 1e3);
      connectOne(shunt, nodes.at(t3.fromBus), shuntName + "_T0");
      addComponent(shunt);
    }
  }

  // Ensure the component-to-node index is complete and every terminal is
  // connected before exposing the topology to the power-flow solver.
  topology->componentsAtNodeList();
  for (const auto &component : topology->mComponents) {
    auto powerComp = std::dynamic_pointer_cast<Component>(component);
    if (powerComp)
      checkConnected(powerComp);
  }

  if (topology->mNodes.size() != nodes.size() + starNodeCount)
    throw std::logic_error(
        "PSSE topology builder: internal node count mismatch");

  return topology;
}

void Reader::validatePowerFlowTopology(
    const CPS::SystemTopology &systemPF) const {
  if (!mLoaded)
    throw std::logic_error(
        "PSSE topology builder: call loadCase() before validating a topology");
  if (!std::isfinite(systemPF.mSystemFrequency) ||
      std::abs(systemPF.mSystemFrequency - mFrequencyHz) >
          1e-8 * std::max(1.0, std::abs(mFrequencyHz)))
    throw std::runtime_error(
        "PSSE topology builder: supplied SystemTopology has a different or "
        "invalid system frequency; use the topology built from this Reader");

  std::unordered_map<int, const BusData *> busByNumber;
  busByNumber.reserve(mBuses.size());
  for (const auto &bus : mBuses) {
    busByNumber.emplace(bus.number, &bus);
  }
  std::unordered_set<int> expectedBusSet;
  const auto addBus = [&](int busNo, const char *what) {
    const auto it = busByNumber.find(busNo);
    if (it == busByNumber.end())
      throw std::runtime_error("PSSE topology builder: " + std::string(what) +
                               " references missing RAW bus " +
                               std::to_string(busNo));
    if (it->second->type == 4)
      throw std::runtime_error("PSSE topology builder: active " +
                               std::string(what) + " references isolated bus " +
                               std::to_string(busNo));
    expectedBusSet.insert(busNo);
  };
  for (const auto &g : mGenerators)
    if (g.status == 1)
      addBus(g.bus, "generator");
  for (const auto &l : mLoads)
    if (l.status == 1)
      addBus(l.bus, "load");
  for (const auto &sh : mFixedShunts)
    if (sh.status == 1)
      addBus(sh.bus, "fixed shunt");
  for (const auto &br : mBranches)
    if (br.status == 1) {
      addBus(br.fromBus, "branch");
      addBus(br.toBus, "branch");
    }
  for (const auto &tr : mTransformers)
    if (tr.status == 1) {
      addBus(tr.fromBus, "transformer");
      addBus(tr.toBus, "transformer");
      if (tr.thirdBus != 0)
        throw std::runtime_error(
            "PSSE topology builder: the current Reader cannot validate a "
            "PF topology containing a three-winding transformer");
    }

  std::unordered_set<std::string> expectedNodeNames;
  expectedNodeNames.reserve(expectedBusSet.size() +
                            mThreeWindingTransformers.size());
  for (const auto &t3 : mThreeWindingTransformers) {
    if (t3.status == 0)
      continue;
    if (mThreeWindingTransformerPolicy == ThreeWindingTransformerPolicy::Reject)
      throw std::runtime_error(
          "PSSE topology builder: three-winding transformer is rejected by "
          "policy");
    if (t3.status != 4)
      addBus(t3.fromBus, "three-winding transformer winding 1");
    if (t3.status != 2)
      addBus(t3.toBus, "three-winding transformer winding 2");
    if (t3.status != 3)
      addBus(t3.thirdBus, "three-winding transformer winding 3");
    expectedNodeNames.insert(
        threeWindingStarNodeName(t3.fromBus, t3.toBus, t3.thirdBus, t3.id));
  }
  for (int busNo : expectedBusSet)
    expectedNodeNames.insert(nodeName(busNo));
  if (systemPF.mNodes.size() != expectedNodeNames.size())
    throw std::runtime_error(
        "PSSE topology builder: supplied PF topology node count does not "
        "match the connected buses of this Reader; pass the result of "
        "buildPowerFlowTopology() without adding or removing network nodes");

  std::unordered_set<std::string> foundNodeNames;
  foundNodeNames.reserve(systemPF.mNodes.size());
  for (const auto &topNode : systemPF.mNodes) {
    if (!topNode)
      throw std::runtime_error(
          "PSSE topology builder: supplied PF topology contains a null node");
    if (!std::dynamic_pointer_cast<SimNode<Complex>>(topNode))
      throw std::runtime_error("PSSE topology builder: PF topology nodes must "
                               "be complex SP SimNodes");
    const auto name = topNode->name();
    if (!expectedNodeNames.count(name))
      throw std::runtime_error(
          "PSSE topology builder: PF topology contains unexpected node '" +
          name + "' (or it was built from another Reader)");
    if (!foundNodeNames.insert(name).second)
      throw std::runtime_error(
          "PSSE topology builder: PF topology contains duplicate node name '" +
          name + "'");
  }
  if (foundNodeNames != expectedNodeNames)
    throw std::runtime_error(
        "PSSE topology builder: PF topology is missing one or more connected "
        "RAW buses");

  std::unordered_map<std::string, IdentifiedObject::Ptr> componentsByName;
  componentsByName.reserve(systemPF.mComponents.size());
  for (const auto &component : systemPF.mComponents) {
    if (!component)
      throw std::runtime_error("PSSE topology builder: supplied PF topology "
                               "contains a null component");
    if (!componentsByName.emplace(component->name(), component).second)
      throw std::runtime_error(
          "PSSE topology builder: supplied PF topology contains duplicate "
          "component name '" +
          component->name() + "'");
    if (auto powerComp =
            std::dynamic_pointer_cast<SimPowerComp<Complex>>(component)) {
      if (powerComp->terminalNumberConnected() != powerComp->terminalNumber())
        throw std::runtime_error("PSSE topology builder: PF component '" +
                                 component->name() +
                                 "' has unconnected terminals");
    }
  }
  const auto requireComponent = [&](const std::string &name,
                                    const std::string &kind,
                                    const auto &typeTag) {
    using Expected = std::remove_pointer_t<std::decay_t<decltype(typeTag)>>;
    const auto it = componentsByName.find(name);
    if (it == componentsByName.end() ||
        !std::dynamic_pointer_cast<Expected>(it->second))
      throw std::runtime_error(
          "PSSE topology builder: expected native PF component '" + name +
          "' of type " + kind +
          "; the supplied SystemTopology is not the untouched PF topology "
          "built from this Reader");
  };

  for (const auto &g : mGenerators) {
    if (g.status != 1)
      continue;
    const auto representation = hasGeneratorRepresentation(g.bus, g.id)
                                    ? generatorRepresentation(g.bus, g.id)
                                    : GeneratorRepresentation::DynamicMachine;
    if (representation == GeneratorRepresentation::Ignore)
      continue;
    if (representation == GeneratorRepresentation::NetworkInjection)
      requireComponent(networkInjectionName(g.bus, g.id),
                       "SP::Ph1::NetworkInjection",
                       static_cast<SP::Ph1::NetworkInjection *>(nullptr));
    else
      requireComponent(generatorName(g.bus, g.id), "SP::Ph1::SynchronGenerator",
                       static_cast<SP::Ph1::SynchronGenerator *>(nullptr));
  }
  for (const auto &l : mLoads)
    if (l.status == 1)
      requireComponent(loadName(l.bus, l.id), "SP::Ph1::Load",
                       static_cast<SP::Ph1::Load *>(nullptr));
  for (const auto &br : mBranches)
    if (br.status == 1)
      requireComponent(branchName(br.fromBus, br.toBus, br.id),
                       "SP::Ph1::PiLine",
                       static_cast<SP::Ph1::PiLine *>(nullptr));
  for (const auto &tr : mTransformers)
    if (tr.status == 1) {
      requireComponent(transformerName(tr.fromBus, tr.toBus, tr.id),
                       "SP::Ph1::Transformer",
                       static_cast<SP::Ph1::Transformer *>(nullptr));
      const auto magnetizing = transformerMagnetizingAdmittanceS(tr);
      if (magnetizing.first != 0.0 || magnetizing.second != 0.0)
        requireComponent(transformerName(tr.fromBus, tr.toBus, tr.id) + "_MAG",
                         "SP::Ph1::Shunt",
                         static_cast<SP::Ph1::Shunt *>(nullptr));
    }
  for (const auto &sh : mFixedShunts)
    if (sh.status == 1)
      requireComponent(shuntName(sh.bus, sh.id), "SP::Ph1::Shunt",
                       static_cast<SP::Ph1::Shunt *>(nullptr));
  for (const auto &t3 : mThreeWindingTransformers) {
    if (t3.status == 0)
      continue;
    const auto star = buildThreeWindingStarModel(t3);
    for (int i = 0; i < 3; ++i)
      if (star.legs[i].active)
        requireComponent(threeWindingLegName(t3.fromBus, t3.toBus, t3.thirdBus,
                                             t3.id, star.legs[i].windingNumber),
                         "SP::Ph1::Transformer",
                         static_cast<SP::Ph1::Transformer *>(nullptr));
    if (star.legs[0].active && (star.mag1S != 0.0 || star.mag2S != 0.0))
      requireComponent(threeWindingLegName(t3.fromBus, t3.toBus, t3.thirdBus,
                                           t3.id, 1) +
                           "_MAG",
                       "SP::Ph1::Shunt",
                       static_cast<SP::Ph1::Shunt *>(nullptr));
  }

  // A type-3 bus without any in-service, non-ignored generator gets the
  // explicit synthetic slack source in the PF builder. O(1) per slack bus.
  std::unordered_set<int> busesWithActiveGen;
  busesWithActiveGen.reserve(mGenerators.size());
  for (const auto &g : mGenerators) {
    if (g.status != 1)
      continue;
    if (!hasGeneratorRepresentation(g.bus, g.id) ||
        generatorRepresentation(g.bus, g.id) != GeneratorRepresentation::Ignore)
      busesWithActiveGen.insert(g.bus);
  }
  for (int busNo : expectedBusSet) {
    const auto bus = busByNumber.at(busNo);
    if (bus->type != 3)
      continue;
    if (!busesWithActiveGen.count(busNo))
      requireComponent("PSSE_SLACK_" + std::to_string(busNo),
                       "SP::Ph1::NetworkInjection",
                       static_cast<SP::Ph1::NetworkInjection *>(nullptr));
  }
}

std::string Reader::nodeName(int bus) {
  return "PSSE_BUS_" + std::to_string(bus);
}
std::string Reader::generatorName(int bus, const std::string &id) {
  return deviceName("GEN", bus, id);
}
std::string Reader::networkInjectionName(int bus, const std::string &id) {
  return deviceName("NETWORK_INJECTION", bus, id);
}
std::string Reader::loadName(int bus, const std::string &id) {
  return deviceName("LOAD", bus, id);
}
std::string Reader::shuntName(int bus, const std::string &id) {
  return deviceName("SHUNT", bus, id);
}
std::string Reader::branchName(int fromBus, int toBus, const std::string &id) {
  return branchNameImpl(fromBus, toBus, id);
}
std::string Reader::transformerName(int fromBus, int toBus,
                                    const std::string &id) {
  return "PSSE_TRANSFORMER_" + std::to_string(fromBus) + "_" +
         std::to_string(toBus) + "_" + safeToken(id);
}
std::string Reader::threeWindingStarNodeName(int fromBus, int toBus,
                                             int thirdBus,
                                             const std::string &id) {
  return "PSSE_3W_STAR_" + std::to_string(fromBus) + "_" +
         std::to_string(toBus) + "_" + std::to_string(thirdBus) + "_" +
         safeToken(id);
}
std::string Reader::threeWindingLegName(int fromBus, int toBus, int thirdBus,
                                        const std::string &id, int winding) {
  return "PSSE_TRANSFORMER3W_" + std::to_string(fromBus) + "_" +
         std::to_string(toBus) + "_" + std::to_string(thirdBus) + "_" +
         safeToken(id) + "_W" + std::to_string(winding);
}

} // namespace CPS::PSSE
