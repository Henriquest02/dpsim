/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *********************************************************************************/
#pragma once

#include <dpsim-models/Logger.h>

#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace CPS {
class SystemTopology;
enum class Domain; // defined in dpsim-models/Definitions.h
} // namespace CPS

namespace CPS::PSSE {

/// PSS/E RAW bus record. Values are retained in the source-file units.
struct BusData {
  int number = 0;
  std::string name;
  double baseKV = 0.0;
  int type = 1; // IDE: 1=PQ, 2=PV, 3=slack, 4=isolated
  int area = 1, zone = 1, owner = 1;
  double vmPu = 1.0, vaDeg = 0.0;
};

struct LoadData {
  int bus = 0;
  std::string id;
  int status = 1;
  int area = 1, zone = 1;
  double pMW = 0.0, qMvar = 0.0;
  double ipMW = 0.0, iqMvar = 0.0, ypMW = 0.0, yqMvar = 0.0;
};

struct FixedShuntData {
  int bus = 0;
  std::string id;
  int status = 1;
  double gMW = 0.0, bMvar = 0.0;
};

struct GeneratorData {
  int bus = 0;
  std::string id;
  double pMW = 0.0, qMvar = 0.0, qmaxMvar = 0.0, qminMvar = 0.0;
  double vsPu = 1.0;
  int regulatedBus = 0;
  double mbaseMVA = 0.0;
  // PSS/E machine source impedance ZSORCE on MBASE. Kept for audit; the
  // selected DPSim dynamic-machine implementation obtains its internal
  // reactances from the DYR/DYD model rather than stamping ZSORCE as a branch.
  double zrPu = 0.0, zxPu = 0.0;
  // PSS/E step-up transformer impedance XTRAN on MBASE and its off-nominal
  // ratio. Non-zero RT/XT is rejected until the generator-side transformer
  // can be represented without duplicating an explicit RAW transformer.
  double rtPu = 0.0, xtPu = 0.0, generatorTapRatio = 1.0;
  // PSS/E reactive participation percentage (RMPCT). Non-default participation
  // is not represented by the current one-PV-controller-per-bus PF mapping.
  double reactiveParticipationPercent = 100.0;
  int status = 1;
  std::size_t sourceLine = 0;
  // PSS/E generator record fields PT and PB (MW). Optional because older
  // RAW variants may omit trailing fields.
  std::optional<double> pmaxMW;
  std::optional<double> pminMW;
};

struct BranchData {
  int fromBus = 0, toBus = 0;
  std::string id;
  double rPu = 0.0, xPu = 0.0, bPu = 0.0;
  double giPu = 0.0, biPu = 0.0, gjPu = 0.0, bjPu = 0.0;
  int status = 1;
  double rateAMVA = 0.0, rateBMVA = 0.0, rateCMVA = 0.0;
};

struct TransformerData {
  int fromBus = 0, toBus = 0, thirdBus = 0;
  std::string id, name;
  int cw = 1, cz = 1, cm = 1;
  // MAG1/MAG2 use the units selected by CM: CM=1 stores pu conductance /
  // susceptance on system MVA and winding-1 bus-voltage base; CM=2 stores
  // no-load loss [W] and exciting current [pu] on SBASE1-2 / NOMV1.
  double mag1Pu = 0.0, mag2Pu = 0.0;
  int status = 1;
  // RAW R1-2/X1-2 are always referred to the Winding-1 nominal voltage base
  // (NOMV1, or bus-I BASKV when NOMV1=0); CZ selects the MVA base/units.
  // The Reader refers the resulting physical ohms to DPSim's chosen winding.
  double rPu = 0.0, xPu = 0.0, impedanceBaseMVA = 0.0;
  double winding1Pu = 1.0, nominal1KV = 0.0, angle1Deg = 0.0;
  double winding2Pu = 1.0, nominal2KV = 0.0, angle2Deg = 0.0;
  // PSS/E v33 winding-1 control fields. COD=0 is fixed. COD=1 may
  // be represented as a fixed operating-point snapshot only when
  // TAB=0 and CR=CX=0. Automatic tap regulation is not simulated.
  // Other unsupported control values are rejected by the builders.
  int winding1ControlCode = 0;
  int winding1ControlBus = 0;
  int winding1TapCorrectionTable = 0;
  double winding1LoadDropR = 0.0;
  double winding1LoadDropX = 0.0;
  double rateA1MVA = 0.0, rateB1MVA = 0.0, rateC1MVA = 0.0;
  double rateA2MVA = 0.0, rateB2MVA = 0.0, rateC2MVA = 0.0;
};

/// PSS/E three-winding transformer (5-record block). Stored in full source
/// units; expanded into an exact PSS/E star (T/Y) equivalent of 1 internal
/// star node + 3 two-winding transformers during topology construction.
struct ThreeWindingTransformerData {
  int fromBus = 0, toBus = 0, thirdBus = 0;
  std::string id, name;
  int cw = 1, cz = 1, cm = 1;
  double mag1Pu = 0.0, mag2Pu = 0.0;
  int status = 1; // 0=OOS, 1=all in, 2=W2 out, 3=W3 out, 4=W1 out
  double r12Pu = 0.0, x12Pu = 0.0, sbase12MVA = 0.0;
  double r23Pu = 0.0, x23Pu = 0.0, sbase23MVA = 0.0;
  double r31Pu = 0.0, x31Pu = 0.0, sbase31MVA = 0.0;
  double vmStarPu = 1.0, anStarDeg = 0.0;
  double winding1Pu = 1.0, nominal1KV = 0.0, angle1Deg = 0.0;
  double winding2Pu = 1.0, nominal2KV = 0.0, angle2Deg = 0.0;
  double winding3Pu = 1.0, nominal3KV = 0.0, angle3Deg = 0.0;
  int winding1ControlCode = 0, winding2ControlCode = 0, winding3ControlCode = 0;
  int winding1TapTable = 0, winding2TapTable = 0, winding3TapTable = 0;
  double winding1LoadDropR = 0.0, winding1LoadDropX = 0.0;
  double winding2LoadDropR = 0.0, winding2LoadDropX = 0.0;
  double winding3LoadDropR = 0.0, winding3LoadDropX = 0.0;
  std::size_t sourceLine = 0;
};

/// PSS/E DYR model record. `parameters` excludes bus/model/ID.
struct DynamicModelData {
  int bus = 0;
  std::string model;
  std::string id;
  std::vector<double> parameters;
  std::size_t sourceLine = 0;
};

/// PSLF DYD generator model record. `parameters` are numeric values after
/// the #9 marker. Only records in the DYD Generator Models section enter the
/// generator resolver.
struct DydModelData {
  int bus = 0;
  std::string model;
  std::string machineName;
  std::string id;
  double modelBaseMVA = 0.0;
  std::vector<double> parameters;
  bool inService = true;
  std::string sourceSection = "Generator Models";
  std::size_t sourceLine = 0;
};

/// PSS/E DYR load model. Device keys are resolved against RAW LOAD records;
/// a model on an out-of-service RAW load is retained but marked inactive.
struct DyrLoadModelData {
  int bus = 0;
  std::string model;
  std::string id;
  std::vector<double> parameters;
  bool inService = true;
  std::size_t sourceLine = 0;
};

/// PSLF DYD load-characteristic model. Kept separately from generator models
/// because it belongs to a load model section, not to the generator at the
/// same bus/ID. The current native load mapping does not implement these
/// PSLF characteristic equations; the chosen dynamic-load representation
/// must explicitly acknowledge their omission.
struct DydLoadModelData {
  int bus = 0;
  std::string model;
  std::string loadName;
  std::string id;
  double modelBaseMVA = 0.0;
  std::vector<double> parameters;
  bool inService = true;
  std::size_t sourceLine = 0;
};

/// Unified, source-aware view of a dynamic model. When the same model for the
/// same machine appears in both source formats, the resolver selects the DYR
/// record first and retains the DYD record separately in dydModels().
struct ResolvedDynamicModelData {
  int bus = 0;
  std::string model;
  std::string id;
  std::vector<double> parameters;
  std::string source; // DYR or DYD
  std::size_t sourceLine = 0;
  double modelBaseMVA = 0.0;
};

enum class L0PolicyKind { Unspecified, Zero, FromXl, Fixed };
struct L0Policy {
  // No default inference: L0 must be provided by the source or a study policy.
  L0PolicyKind kind = L0PolicyKind::Unspecified;
  double fixedValuePu = 0.0;
};

enum class GeneratorRepresentation { DynamicMachine, NetworkInjection, Ignore };

/// Saturation curves S1/S12 in PSS/E synchronous-machine records are not
/// represented by DPSim's reduced-order VBR generator API. Reject non-zero
/// saturation by default; ignoring it is an explicit study approximation.
enum class MachineSaturationPolicy { RejectNonZero, IgnoreWithWarning };

/// Explicit DPSim synchronous machine model selected for a source generator.
/// VBR3/VBR4/VBR5/VBR6a/VBR6b map to ReducedOrderSynchronGeneratorVBR across
/// SP, DP and EMT. Classical PSS/E GENCLS records with H > 0 map directly to
/// SynchronGeneratorTrStab across SP, DP and EMT.
enum class GeneratorModelKind { VBR3, VBR4, VBR5, VBR6a, VBR6b };

/// Dynamic load representation. Unspecified forces the study to make a choice.
enum class DynamicLoadRepresentation {
  Unspecified,
  ConstantPower,
  ConstantImpedance
};

/// Reference side used when converting a PSS/E transformer impedance into SI.
enum class TransformerReferenceWinding { Winding1, Winding2 };
enum class TransformerReferencePolicy { HigherVoltage, Winding1, Winding2 };

/// Study-level numerical regularisations. All fields are unset by default:
/// the Reader never changes source data unless the user opts in.
struct NumericalOptions {
  std::optional<double> minimumLineResistancePu;
  /// Optional positive reactance floor [pu] applied only to zero-impedance
  /// branches (0 <= X < floor). Negative capacitive X is modelled natively as
  /// a series R-C branch across PF, SP, DP and EMT.
  std::optional<double> minimumBranchReactancePu;
  std::optional<double> lineCapacitanceF;
  std::optional<double> lineShuntConductanceS;
  std::optional<double> fixedShuntConductanceS;
};

/// Controller-side numerical regularisation is intentionally kept separate
/// from network electrical regularisation. It is always opt-in and is applied
/// only by the dynamic builder, which applies it to ExciterStatic Te.
struct ControllerNumericalOptions {
  std::optional<double> minimumExciterTeS;
};

/// Explicit approximation of a source exciter by DPsim ExciterStatic.
struct ExciterStaticOverride {
  double Tr = 0.0, Ta = 0.0, Tb = 0.0, Te = 0.0, Ka = 0.0;
  double MaxEfd = 0.0, MinEfd = 0.0, Kbc = 0.0;
};

/// Explicit parameters for DPsim ExciterDC1 (IEEE Type DC1 / EXDC1 / ESDC1A).
struct ExciterDC1Override {
  double Tr = 0.0, Ta = 0.0, Tb = 0.0, Tc = 0.0;
  double Tef = 0.0, Tf = 0.0, Ka = 0.0, Kef = 0.0, Kf = 0.0;
  double Aef = 0.0, Bef = 0.0, MaxVa = 0.0, MinVa = 0.0;
};

/// Explicit parameters for DPsim ExciterDC1Simp (IEEE DC1 without Tb/Tc,
/// matching PSS/E IEEET1 and EXDC1/ESDC1A with Tb=Tc=0).
struct ExciterDC1SimpOverride {
  double Tr = 0.0, Ta = 0.0, Tef = 0.0, Tf = 0.0;
  double Ka = 0.0, Kef = 0.0, Kf = 0.0;
  double Aef = 0.0, Bef = 0.0, MaxVa = 0.0, MinVa = 0.0;
};

/// Explicit parameters for DPsim ExciterST1Simp (simplified static exciter
/// with transducer lag Tr and proportional gain Ka).
struct ExciterST1SimpOverride {
  double Tr = 0.0, Ka = 0.0, MaxVa = 0.0, MinVa = 0.0;
};

/// Explicit approximation of a source stabiliser by DPsim PSS1A.
struct PSS1AOverride {
  double Kp = 0.0, Kv = 0.0, Kw = 0.0;
  double T1 = 0.0, T2 = 0.0, T3 = 0.0, T4 = 0.0;
  double Vs_max = 0.0, Vs_min = 0.0, Tw = 0.0;
};

/// Explicit parameters for DPsim TurbineGovernorType1.
struct GovernorType1Override {
  double T3 = 0.0, T4 = 0.0, T5 = 0.0, Tc = 0.0, Ts = 0.0;
  double R = 0.0, Tmin = 0.0, Tmax = 0.0, OmRef = 1.0;
};

/// Explicit parameters for DPsim HydroTurbineGovernor + HydroTurbine
/// (exact linear match to PSS/E IEEEG2).
struct HydroTurbineGovernorOverride {
  double R = 0.0, T1 = 0.0, T2 = 0.0, T3 = 0.0;
  double Pmax = 0.0, Pmin = 0.0, OmRef = 1.0;
  double Tw = 0.0;
};

/// Explicit parameters for DPsim SteamTurbineGovernor + SteamTurbine
/// (exact tandem-compound match to single-shaft PSS/E IEEEG1).
struct SteamTurbineGovernorOverride {
  double R = 0.0, T1 = 0.0, T2 = 0.0, T3 = 0.0;
  double dPmax = 0.0, dPmin = 0.0, Pmax = 0.0, Pmin = 0.0;
  double OmRef = 1.0, Kbc = 0.0;
  double Fhp = 0.0, Fip = 0.0, Flp = 0.0;
  double Tch = 0.0, Trh = 0.0, Tco = 0.0;
};

/// Provenance item for imported, overridden or derived data.
struct ReaderReportEntry {
  std::string category; // source, override, derived, regularization, warning
  int bus = 0;
  std::string elementId;
  std::string parameter;
  std::string value;
  std::string origin; // RAW, DYR, DYD, Override, Derived, NumericalOptions
  std::string sourceFile;
  std::size_t sourceLine = 0;
  std::string note;
};

/// What to do when the RAW file contains network elements that this Reader
/// cannot represent (two-terminal DC, VSC, multi-terminal DC, multi-section
/// lines, FACTS, GNE devices, induction machines).
enum class UnsupportedSectionPolicy { Error, Warn };

/// Controls how much per-element provenance is stored in `report()`.
/// `Full` (default) records every parsed element; `Compact` omits per-element
/// `"source"` entries while keeping all warnings, overrides, regularizations,
/// and file-level summaries (recommended for 10k-70k+ bus grids).
enum class ReportVerbosity { Full, Compact };

/// How active three-winding transformers are handled during topology building.
/// `StarEquivalent` (default) expands each active record into its exact PSS/E
/// star (T/Y) equivalent (1 internal star node + 3 two-winding transformers).
/// `Reject` refuses active three-winding transformers explicitly.
enum class ThreeWindingTransformerPolicy { StarEquivalent, Reject };

/// Handling of transformer tap/phase control fields (COD, TAB, CR, CX) beyond
/// fixed taps (`COD=0`) and basic frozen `COD=1` snapshots.
enum class TransformerControlPolicy { Strict, FrozenTapSnapshotWithWarning };

/// Handling of generator remote voltage regulation (`IREG != bus`) and
/// coordinated reactive participation (`RMPCT != 100`).
enum class GeneratorVoltageControlPolicy { Strict, LocalBusWithWarning };

/// Handling of RAW loads with non-zero ZIP current/admittance terms (IP/IQ/YP/YQ).
enum class ZipLoadPolicy { Reject, EquivalentConstantPQWithWarning };

/// Options for Reader::mapSourceControllers().
struct SourceControllerMapOptions {
  bool useExciter = true;
  bool usePSS = true;
  /// Map exact native governor/turbine source records (IEEEG1 -> Steam,
  /// IEEEG2 -> Hydro). Opt-in (false by default) to preserve existing studies.
  bool useGovernor = false;
  /// SEXS/SCRX have no transducer time constant; this value is used for Tr.
  double simpleExciterTr = 0.0;
  /// Allow explicitly reported reductions of EXST1/ESST1A to ExciterStatic.
  /// Disabled by default because DPSim ExciterStatic does not represent every
  /// limiter, feedback and auxiliary-input path of those source models.
  bool allowApproximateExciters = false;
};

struct SourceControllerMapSummary {
  std::size_t exciters = 0, stabilizers = 0, governors = 0, skipped = 0;
};

/// Hash for (bus, normalised machine ID) keys.
struct MachineKeyHash {
  std::size_t operator()(const std::pair<int, std::string> &k) const noexcept {
    return std::hash<std::string>{}(k.second) * 1000003u ^
           std::hash<int>{}(k.first);
  }
};

/// Native PSS/E RAW + DYR and PSLF DYD reader.
///
/// The class owns parsing, validation, explicit modelling options, provenance,
/// source-aware dynamic-model resolution, and native PF topology construction.
/// buildDynamicTopology() creates the SP, DP and EMT topologies from the
/// current PF topology state. The builder prefers solved PF phasors and can
/// fall back to RAW VM/VA and PG/QG before NRP. This fallback only seeds the
/// topology; it does not solve or certify a valid power-flow operating point.
/// For an unsolved PF topology, the dynamic builder reads initialSingleVoltage()
/// rather than the zero-filled matrix created by SystemTopology::addNode().
class Reader {
public:
  Reader() = default;

  /// Load a PSS/E RAW case and optional DYR / PSLF DYD dynamic model files.
  /// Calling this method replaces all previously loaded case data and report.
  void loadCase(const std::string &rawFile,
                const std::string &dyrFile = std::string(),
                const std::string &dydFile = std::string());

  /// Must be called before loadCase(); survives later loadCase() calls.
  void setUnsupportedSectionPolicy(UnsupportedSectionPolicy policy) {
    mUnsupportedSectionPolicy = policy;
  }
  UnsupportedSectionPolicy unsupportedSectionPolicy() const noexcept {
    return mUnsupportedSectionPolicy;
  }

  /// Control report memory footprint for very large grids (10k-70k+ buses).
  /// Must be called before loadCase(); survives later loadCase() calls.
  void setReportVerbosity(ReportVerbosity verbosity) {
    mReportVerbosity = verbosity;
  }
  ReportVerbosity reportVerbosity() const noexcept { return mReportVerbosity; }

  /// Explicit policies for large-grid RAW features (all default to current
  /// strict behaviour except ThreeWindingTransformerPolicy::StarEquivalent).
  void setThreeWindingTransformerPolicy(ThreeWindingTransformerPolicy policy,
                                        const std::string &reason = "");
  ThreeWindingTransformerPolicy
  threeWindingTransformerPolicy() const noexcept {
    return mThreeWindingTransformerPolicy;
  }

  void setTransformerControlPolicy(TransformerControlPolicy policy,
                                   const std::string &reason);
  TransformerControlPolicy transformerControlPolicy() const noexcept {
    return mTransformerControlPolicy;
  }

  void setGeneratorVoltageControlPolicy(GeneratorVoltageControlPolicy policy,
                                        const std::string &reason);
  GeneratorVoltageControlPolicy
  generatorVoltageControlPolicy() const noexcept {
    return mGeneratorVoltageControlPolicy;
  }

  void setZipLoadPolicy(ZipLoadPolicy policy, const std::string &reason);
  ZipLoadPolicy zipLoadPolicy() const noexcept { return mZipLoadPolicy; }

  // ---- Optional diagnostics through the DPSim logger (disabled by default) ----
  // The built-in report (report(), reportText(), warnings()) is always kept.
  // Attaching a logger additionally mirrors it to a spdlog sink: the case
  // summary and warnings after loadCase(), and every later report entry as it
  // is recorded. Severity: warning -> warn, override/regularization -> info,
  // source/derived -> debug. The logger survives later loadCase() calls.

  /// Attach an existing DPSim logger (nullptr disables logging).
  void setLogger(CPS::Logger::Log log);
  /// Create/get a DPSim logger `name` and attach it.
  void enableLogging(const std::string &name,
                     CPS::Logger::Level fileLevel = CPS::Logger::Level::info,
                     CPS::Logger::Level cliLevel = CPS::Logger::Level::off);
  void disableLogging() { mLog.reset(); }
  bool loggingEnabled() const noexcept { return static_cast<bool>(mLog); }
  /// Write the complete current report (summary, entries, warnings) to the
  /// attached logger. No-op when no logger is attached.
  void logReport() const;

  bool isLoaded() const noexcept { return mLoaded; }
  double baseMVA() const noexcept { return mBaseMVA; }
  double frequencyHz() const noexcept { return mFrequencyHz; }
  int rawVersion() const noexcept { return mRawVersion; }

  const std::vector<BusData> &buses() const noexcept { return mBuses; }
  const std::vector<LoadData> &loads() const noexcept { return mLoads; }
  const std::vector<FixedShuntData> &fixedShunts() const noexcept {
    return mFixedShunts;
  }
  const std::vector<GeneratorData> &generators() const noexcept {
    return mGenerators;
  }
  const std::vector<BranchData> &branches() const noexcept { return mBranches; }
  const std::vector<TransformerData> &transformers() const noexcept {
    return mTransformers;
  }
  const std::vector<ThreeWindingTransformerData> &
  threeWindingTransformers() const noexcept {
    return mThreeWindingTransformers;
  }
  const std::vector<DynamicModelData> &dynamicModels() const noexcept {
    return mDynamicModels;
  }
  const std::vector<DydModelData> &dydModels() const noexcept {
    return mDydModels;
  }
  const std::vector<DyrLoadModelData> &dyrLoadModels() const noexcept {
    return mDyrLoadModels;
  }
  const std::vector<DydLoadModelData> &dydLoadModels() const noexcept {
    return mDydLoadModels;
  }
  const std::vector<DydModelData> &unassignedDydModels() const noexcept {
    return mUnassignedDydModels;
  }
  const std::vector<DynamicModelData> &
  unassignedDynamicModels() const noexcept {
    return mUnassignedDynamicModels;
  }

  /// Return in-service dynamic models attached to one machine. An explicit
  /// DYD out-of-service declaration masks an active copy of the same model
  /// for that (bus, machine ID); otherwise DYR takes precedence over an exact
  /// active DYD duplicate. The original source collections remain unchanged.
  std::vector<ResolvedDynamicModelData>
  dynamicModelsForGenerator(int bus, const std::string &machineId) const;

  /// Find an exact model (e.g. GENROU or EXST1) for one machine. Ambiguous
  /// duplicate records in the same source are rejected rather than guessed.
  std::optional<ResolvedDynamicModelData>
  findDynamicModel(int bus, const std::string &machineId,
                   const std::string &model) const;

  /// Count the resolved in-service models by model name after DYR precedence.
  std::map<std::string, std::size_t> dynamicModelInventory() const;

  std::vector<int> busNumbers() const;
  std::vector<int> generatorBuses() const;
  std::vector<int> loadBuses(bool inServiceOnly = true) const;
  const std::vector<std::string> &warnings() const noexcept {
    return mWarnings;
  }
  std::string summary() const;

  // D1: voltage-base overrides. The global override is a fallback; a
  // per-bus override has precedence over it and the RAW BASKV. Explicit
  // overrides also acknowledge legitimate low-voltage bases; values must
  // nevertheless remain finite and positive.
  void setBaseVoltageOverride(double baseKV);
  void setBaseVoltageOverride(int bus, double baseKV);
  void clearBaseVoltageOverrides();
  double effectiveBaseKV(int bus) const;
  std::vector<std::string>
  validateVoltageBases(double suspectAtOrBelowKV = 1.0) const;
  void requireValidVoltageBases(double suspectAtOrBelowKV = 1.0) const;

  // D5: reference-winding resolution. Default is the higher-voltage winding;
  // ties deterministically resolve to winding 1. An explicit per-transformer
  // override takes precedence over this policy.
  void setTransformerReferenceWinding(int fromBus, int toBus,
                                      const std::string &transformerId,
                                      TransformerReferenceWinding winding);
  void setTransformerReferenceWindingPolicy(TransformerReferencePolicy policy);
  TransformerReferenceWinding
  transformerReferenceWinding(const TransformerData &transformer) const;
  double effectiveWindingVoltageKV(const TransformerData &transformer,
                                   TransformerReferenceWinding winding) const;
  /// Transformer leakage impedance in ohms referred to the selected winding.
  /// CZ=1/2/3 are converted according to the PSS/E RAW definitions and scaled
  /// to the effective winding voltage (including off-nominal WINDV tap) so
  /// that DPSim's Transformer admittance matrix matches PSS/E identically
  /// regardless of which winding is chosen as reference.
  std::pair<double, double>
  transformerImpedanceOhm(const TransformerData &transformer,
                          TransformerReferenceWinding winding) const;
  /// Magnetizing shunt admittance [S] at winding-1 bus, converted from CM=1/2.
  std::pair<double, double>
  transformerMagnetizingAdmittanceS(const TransformerData &transformer) const;
  /// PSS/E two-winding phase-shift setting, in radians. ANG2 is ignored by
  /// PSS/E for two-winding transformers; ANG1 defines winding-1 to winding-2.
  double transformerPhaseShiftRad(const TransformerData &transformer) const;

  // D3: effective SI/per-unit values after explicitly requested numerical
  // options. These methods do not mutate the source records.
  double resolveBranchResistancePu(const BranchData &branch) const;
  double resolveBranchReactancePu(const BranchData &branch) const;
  /// Resolve load active/reactive power [MW, Mvar] under ZipLoadPolicy.
  /// Under Reject (default), non-zero IP/IQ/YP/YQ throws. Under
  /// EquivalentConstantPQWithWarning, evaluates P_L + I_P*V + Y_P*V^2 at RAW V.
  std::pair<double, double> resolveLoadPowerMWMvar(const LoadData &load,
                                                   double vmPu) const;
  double resolveLineCapacitanceF(const BranchData &branch, int baseBus) const;
  double resolveLineShuntConductanceS(const BranchData &branch, int baseBus,
                                      bool fromEnd) const;
  double resolveFixedShuntConductanceS(const FixedShuntData &shunt,
                                       int bus) const;
  double resolveFixedShuntCapacitanceF(const FixedShuntData &shunt,
                                       int bus) const;

  // D2: typed, explicit controller approximations. The key is (bus, machine ID).
  /// Register ExciterStatic and PSS1A overrides for every in-service machine
  /// from the SEXS/SCRX/EXST1/ESST1A and IEEEST records in the DYR/DYD files.
  /// Record sizes are validated; structurally invalid or unmappable records
  /// are skipped with a report entry (counted in `skipped`). A PSS needs an
  /// exciter, so a stabilizer is only mapped when the machine gets one.
  SourceControllerMapSummary
  mapSourceControllers(const SourceControllerMapOptions &options = {});

  void setExciterStatic(int bus, const std::string &machineId,
                        const ExciterStaticOverride &parameters,
                        const std::string &sourceModel);
  void setExciterDC1(int bus, const std::string &machineId,
                     const ExciterDC1Override &parameters,
                     const std::string &sourceModel);
  void setExciterDC1Simp(int bus, const std::string &machineId,
                         const ExciterDC1SimpOverride &parameters,
                         const std::string &sourceModel);
  void setExciterST1Simp(int bus, const std::string &machineId,
                         const ExciterST1SimpOverride &parameters,
                         const std::string &sourceModel);
  void setPSS1A(int bus, const std::string &machineId,
                const PSS1AOverride &parameters,
                const std::string &sourceModel);
  void setMachineSaturationPolicy(MachineSaturationPolicy policy,
                                  const std::string &reason);
  MachineSaturationPolicy machineSaturationPolicy() const noexcept {
    return mMachineSaturationPolicy;
  }
  void setGovernorType1(
      int bus, const std::string &machineId,
      const GovernorType1Override &parameters,
      const std::string &sourceModel = "manual study-level parameters");
  void setHydroTurbineGovernor(
      int bus, const std::string &machineId,
      const HydroTurbineGovernorOverride &parameters,
      const std::string &sourceModel = "manual study-level parameters");
  void setSteamTurbineGovernor(
      int bus, const std::string &machineId,
      const SteamTurbineGovernorOverride &parameters,
      const std::string &sourceModel = "manual study-level parameters");
  const std::map<std::pair<int, std::string>, ExciterStaticOverride> &
  exciterOverrides() const noexcept {
    return mExciterOverrides;
  }
  const std::map<std::pair<int, std::string>, ExciterDC1Override> &
  exciterDC1Overrides() const noexcept {
    return mExciterDC1Overrides;
  }
  const std::map<std::pair<int, std::string>, ExciterDC1SimpOverride> &
  exciterDC1SimpOverrides() const noexcept {
    return mExciterDC1SimpOverrides;
  }
  const std::map<std::pair<int, std::string>, ExciterST1SimpOverride> &
  exciterST1SimpOverrides() const noexcept {
    return mExciterST1SimpOverrides;
  }
  const std::map<std::pair<int, std::string>, PSS1AOverride> &
  pssOverrides() const noexcept {
    return mPSSOverrides;
  }
  const std::map<std::pair<int, std::string>, GovernorType1Override> &
  governorOverrides() const noexcept {
    return mGovernorOverrides;
  }
  const std::map<std::pair<int, std::string>, HydroTurbineGovernorOverride> &
  hydroGovernorOverrides() const noexcept {
    return mHydroGovernorOverrides;
  }
  const std::map<std::pair<int, std::string>, SteamTurbineGovernorOverride> &
  steamGovernorOverrides() const noexcept {
    return mSteamGovernorOverrides;
  }

  // D3: explicit numerical options; defaults preserve the input files.
  void setNumericalOptions(const NumericalOptions &options);
  const NumericalOptions &numericalOptions() const noexcept {
    return mNumericalOptions;
  }
  void setControllerNumericalOptions(const ControllerNumericalOptions &options);
  const ControllerNumericalOptions &
  controllerNumericalOptions() const noexcept {
    return mControllerNumericalOptions;
  }

  // D4: resolve L0 explicitly per machine and domain. "ALL" is a fallback;
  // a domain-specific policy overrides it. PF falls back to SP if no PF rule exists.
  // Unspecified is the safe default because the source models do not always
  // contain an L0 field and deriving it from Xl is a modelling assumption.
  void setL0Policy(int bus, const std::string &machineId,
                   const L0Policy &policy, const std::string &domain = "ALL");
  /// Study-wide fallback used for machines without their own policy. A
  /// per-machine policy always has precedence. Domain: ALL, PF, SP, DP, EMT.
  void setDefaultL0Policy(const L0Policy &policy,
                          const std::string &domain = "ALL");
  L0Policy l0Policy(int bus, const std::string &machineId,
                    const std::string &domain = "EMT") const;
  double resolveL0Pu(int bus, const std::string &machineId, double xlPu,
                     const std::string &domain) const;

  // D8: no inference from GENCLS/H=0. The calling study must explicitly
  // select DynamicMachine, NetworkInjection or Ignore for ambiguous records.
  void setGeneratorRepresentation(int bus, const std::string &machineId,
                                  GeneratorRepresentation representation);
  bool hasGeneratorRepresentation(int bus, const std::string &machineId) const;
  GeneratorRepresentation
  generatorRepresentation(int bus, const std::string &machineId) const;

  // D10: explicit DPSim machine-order choice. A study-wide default applies to
  // all reduced-order VBR machines (GENROU/GENROE/GENSAL/GENSAE) while leaving
  // classical GENCLS and NetworkInjection/Ignore generators untouched. A
  // per-generator override always takes precedence over the study-wide default.
  void setDefaultGeneratorModel(GeneratorModelKind model,
                                const std::string &reason);
  void clearDefaultGeneratorModel();
  bool hasDefaultGeneratorModel() const noexcept {
    return mDefaultGeneratorModel.has_value();
  }
  std::optional<GeneratorModelKind> defaultGeneratorModel() const noexcept {
    return mDefaultGeneratorModel;
  }
  void setGeneratorModelOverride(int bus, const std::string &machineId,
                                 GeneratorModelKind model,
                                 const std::string &reason);
  bool hasGeneratorModelOverride(int bus, const std::string &machineId) const;
  GeneratorModelKind generatorModelOverride(int bus,
                                            const std::string &machineId) const;

  // D11: dynamic load modelling is a study decision. A selected native load
  // representation explicitly replaces any PSLF DYD load-characteristic
  // records retained in dydLoadModels(); those characteristic equations are
  // not implemented by the current native DPSim load classes.
  void setDynamicLoadRepresentation(DynamicLoadRepresentation representation,
                                    const std::string &reason);
  DynamicLoadRepresentation dynamicLoadRepresentation() const noexcept {
    return mDynamicLoadRepresentation;
  }

  // D9: explicit machine-parameter overrides, e.g. Tq0_t when GENSAE lacks it.
  void setMachineParameter(int bus, const std::string &machineId,
                           const std::string &parameter, double value,
                           const std::string &reason);
  bool machineParameterOverride(int bus, const std::string &machineId,
                                const std::string &parameter,
                                double &value) const;

  const std::vector<ReaderReportEntry> &report() const noexcept {
    return mReport;
  }
  std::string reportText() const;

  /// Build the native single-phase SP topology used for power-flow studies.
  /// RAW VM/VA are installed as node initial voltages and generator PG/QG are
  /// installed as native machine setpoints. A solved PSS/E RAW case can be
  /// used directly as an operating point; the caller decides whether to run
  /// DPSim's NRP solver. Unsupported ZIP-load and transformer encodings fail.
  std::shared_ptr<CPS::SystemTopology> buildPowerFlowTopology() const;

  /// Build a separate SP, DP or EMT dynamic topology from the current
  /// operating point held in `systemPF` (second construction phase, D6).
  /// `systemPF` must come from buildPowerFlowTopology(). If its current voltage
  /// matrix contains a finite, non-zero value (e.g. after NRP), that solved
  /// phasor is used. Otherwise its initialSingleVoltage() (RAW VM/VA) is used.
  /// The Reader does not run or certify a power-flow solution. In the RAW
  /// fallback path, RAW PG/QG are the machine operating-point setpoints.
  /// Machines, exciters, stabilisers and governors are created only from the
  /// explicit study policies stored in this Reader; nothing is inferred.
  std::shared_ptr<CPS::SystemTopology>
  buildDynamicTopology(CPS::Domain domain,
                       const CPS::SystemTopology &systemPF) const;

  // Component and node names used by both builders. The power-flow and the
  // dynamic topology use identical names so that SystemTopology::
  // initWithPowerflow() can match them.
  static std::string nodeName(int bus);
  static std::string generatorName(int bus, const std::string &id);
  static std::string networkInjectionName(int bus, const std::string &id);
  static std::string loadName(int bus, const std::string &id);
  static std::string shuntName(int bus, const std::string &id);
  static std::string branchName(int fromBus, int toBus, const std::string &id);
  static std::string transformerName(int fromBus, int toBus,
                                     const std::string &id);
  static std::string threeWindingStarNodeName(int fromBus, int toBus,
                                              int thirdBus,
                                              const std::string &id);
  static std::string threeWindingLegName(int fromBus, int toBus, int thirdBus,
                                         const std::string &id, int winding);

private:
  bool mLoaded = false;
  CPS::Logger::Log mLog;
  double mBaseMVA = 100.0;
  double mFrequencyHz = 60.0;
  int mRawVersion = 0;
  std::string mRawFile, mDyrFile, mDydFile;
  std::vector<BusData> mBuses;
  std::vector<LoadData> mLoads;
  std::vector<FixedShuntData> mFixedShunts;
  std::vector<GeneratorData> mGenerators;
  std::vector<BranchData> mBranches;
  std::vector<TransformerData> mTransformers;
  std::vector<ThreeWindingTransformerData> mThreeWindingTransformers;
  std::vector<DynamicModelData> mDynamicModels;
  std::vector<DydModelData> mDydModels;
  std::vector<DyrLoadModelData> mDyrLoadModels;
  std::vector<DydLoadModelData> mDydLoadModels;
  std::vector<DydModelData> mUnassignedDydModels;
  std::vector<DynamicModelData> mUnassignedDynamicModels;
  std::vector<std::string> mWarnings;

  std::optional<double> mGlobalBaseVoltageOverrideKV;
  std::map<int, double> mBaseVoltageOverridesKV;
  TransformerReferencePolicy mTransformerReferencePolicy =
      TransformerReferencePolicy::HigherVoltage;
  std::map<std::tuple<int, int, std::string>, TransformerReferenceWinding>
      mTransformerReferenceOverrides;
  NumericalOptions mNumericalOptions;
  ControllerNumericalOptions mControllerNumericalOptions;
  using MachineKey = std::pair<int, std::string>;
  std::map<MachineKey, ExciterStaticOverride> mExciterOverrides;
  std::map<MachineKey, ExciterDC1Override> mExciterDC1Overrides;
  std::map<MachineKey, ExciterDC1SimpOverride> mExciterDC1SimpOverrides;
  std::map<MachineKey, ExciterST1SimpOverride> mExciterST1SimpOverrides;
  std::map<MachineKey, PSS1AOverride> mPSSOverrides;
  std::map<MachineKey, GovernorType1Override> mGovernorOverrides;
  std::map<MachineKey, HydroTurbineGovernorOverride> mHydroGovernorOverrides;
  std::map<MachineKey, SteamTurbineGovernorOverride> mSteamGovernorOverrides;
  std::map<std::tuple<int, std::string, std::string>, L0Policy> mL0Policies;
  std::map<MachineKey, GeneratorRepresentation> mGeneratorRepresentations;
  std::optional<GeneratorModelKind> mDefaultGeneratorModel;
  std::map<MachineKey, GeneratorModelKind> mGeneratorModelOverrides;
  DynamicLoadRepresentation mDynamicLoadRepresentation =
      DynamicLoadRepresentation::Unspecified;
  MachineSaturationPolicy mMachineSaturationPolicy =
      MachineSaturationPolicy::RejectNonZero;
  std::string mMachineSaturationPolicyReason;
  std::map<std::tuple<int, std::string, std::string>, double>
      mMachineParameterOverrides;
  std::vector<ReaderReportEntry> mReport;
  std::unordered_set<std::string> mReportedSourceControllerOverrides;

  UnsupportedSectionPolicy mUnsupportedSectionPolicy =
      UnsupportedSectionPolicy::Error;
  ReportVerbosity mReportVerbosity = ReportVerbosity::Full;
  ThreeWindingTransformerPolicy mThreeWindingTransformerPolicy =
      ThreeWindingTransformerPolicy::StarEquivalent;
  TransformerControlPolicy mTransformerControlPolicy =
      TransformerControlPolicy::Strict;
  std::string mTransformerControlPolicyReason;
  GeneratorVoltageControlPolicy mGeneratorVoltageControlPolicy =
      GeneratorVoltageControlPolicy::Strict;
  std::string mGeneratorVoltageControlPolicyReason;
  ZipLoadPolicy mZipLoadPolicy = ZipLoadPolicy::Reject;
  std::string mZipLoadPolicyReason;
  std::map<std::string, L0Policy> mDefaultL0Policies;

  // Lookup indices built once per loaded case (loadCase), so that every
  // per-element query is O(1) amortised. They are derived data only.
  std::unordered_map<int, std::size_t> mBusIndex;
  std::unordered_map<MachineKey, std::vector<std::size_t>, MachineKeyHash>
      mDyrByMachine, mDydByMachine;
  std::unordered_map<MachineKey, bool, MachineKeyHash> mActiveGenerator;
  std::map<std::tuple<int, int, std::string>, std::size_t> mTransformerIndex;
  void buildIndices();
  bool hasMachineModel(int bus, const std::string &machineId) const;
  std::size_t machineModelSourceLine(int bus,
                                     const std::string &machineId) const;

  void validate();
  static std::string normalizeId(const std::string &id);
  void requireGeneratorRecord(int bus, const std::string &machineId) const;
  void addReport(ReaderReportEntry entry);
  void
  reportControllerOverrideSources(int bus, const std::string &machineId,
                                  const std::vector<std::string> &sourceModels,
                                  const std::string &replacement,
                                  const std::string &replacementBasis);
  struct ThreeWindingStarLeg {
    int externalBus = 0;
    int windingNumber = 1; // 1, 2, or 3
    bool active = true;
    double rStarPu = 0.0; // pu on system Sbase, star side
    double xStarPu = 0.0; // pu on system Sbase, star side
    double windingExtKV = 0.0;
    double extBusBaseKV = 0.0;
    double angleRad = 0.0;
    int controlCode = 0;
    int tapTable = 0;
    double loadDropR = 0.0;
    double loadDropX = 0.0;
  };
  struct ThreeWindingStarModel {
    double starBaseKV = 0.0;
    double vmStarPu = 1.0;
    double anStarDeg = 0.0;
    double mag1S = 0.0;
    double mag2S = 0.0;
    ThreeWindingStarLeg legs[3];
  };
  ThreeWindingStarModel
  buildThreeWindingStarModel(const ThreeWindingTransformerData &t) const;
  bool isTransformerControlSupported(int controlCode, int tapTable,
                                     double loadDropR, double loadDropX) const;

  void validatePowerFlowTopology(const CPS::SystemTopology &systemPF) const;
  template <typename D>
  std::shared_ptr<CPS::SystemTopology>
  buildDynamic(const CPS::SystemTopology &systemPF) const;
};

} // namespace CPS::PSSE
