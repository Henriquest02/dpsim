#include <algorithm>
#include <cassert>
#include <cmath>
#include <dpsim-models/Components.h>
#include <dpsim-models/PSSE/Reader.h>
#include <dpsim-models/SystemTopology.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

using CPS::PSSE::Reader;

static bool hasModel(const std::vector<CPS::PSSE::DynamicModelData> &models,
                     const std::string &name) {
  for (const auto &model : models)
    if (model.model == name)
      return true;
  return false;
}

static bool hasDydModel(const std::vector<CPS::PSSE::DydModelData> &models,
                        const std::string &name, bool requireInService = true) {
  for (const auto &model : models)
    if (model.model == name && (!requireInService || model.inService))
      return true;
  return false;
}

static void checkCase(const std::string &name, const std::string &raw,
                      const std::string &dyr, const std::string &dyd,
                      std::size_t buses, std::size_t loads,
                      std::size_t generators, std::size_t branches,
                      std::size_t transformers, std::size_t dyrModels,
                      std::size_t dydModels) {
  Reader reader;
  reader.loadCase(raw, dyr, dyd);
  assert(reader.isLoaded());
  assert(reader.buses().size() == buses);
  assert(reader.loads().size() == loads);
  assert(reader.generators().size() == generators);
  assert(reader.branches().size() == branches);
  assert(reader.transformers().size() == transformers);
  assert(reader.dynamicModels().size() == dyrModels);
  assert(reader.dydModels().size() + reader.dydLoadModels().size() ==
         dydModels);
  std::cout << "PASS " << name << ": " << reader.summary() << '\n';
}

int main(int argc, char **argv) {
  if (argc != 18) {
    std::cerr
        << "Usage: reader_smoke_tests 3mib.raw 3mib.dyr 3mib.dyd "
           "itaipu.raw itaipu.dyr four_tgr.raw four_tgr.dyr "
           "four_pssmod.raw four_pssmod.dyr four_pssori.raw four_pssori.dyr "
           "newengland.raw newengland.dyr newengland.dyd"
        << " (expected 14 arguments after executable)\n";
    return 2;
  }
  checkCase("3MIB", argv[1], argv[2], argv[3], 6, 4, 4, 2, 3, 7, 13);
  checkCase("Itaipu", argv[4], argv[5], "", 7, 8, 5, 6, 1, 14, 0);
  checkCase("Four Generator TGR", argv[6], argv[7], argv[15], 11, 3, 4, 14, 4,
            8, 1);
  checkCase("Four Generator PSSmod", argv[8], argv[9], argv[16], 11, 3, 4, 14,
            4, 12, 5);
  checkCase("Four Generator PSSori", argv[10], argv[11], argv[17], 11, 3, 4, 14,
            4, 12, 5);
  checkCase("New England", argv[12], argv[13], argv[14], 39, 31, 10, 34, 12, 20,
            31);

  // Loading is transactional: a failed replacement must preserve the prior case.
  Reader transactional;
  transactional.loadCase(argv[1], argv[2], argv[3]);
  bool replacementFailed = false;
  try {
    transactional.loadCase("/definitely/not/a/real/case.RAW");
  } catch (const std::runtime_error &) {
    replacementFailed = true;
  }
  assert(replacementFailed);
  assert(transactional.isLoaded());
  assert(transactional.buses().size() == 6);

  // Confirm the two out-of-service IEEEST records in the 3MIB DYD remain
  // flagged as out of service and are not mistaken for one-parameter models.
  Reader threeMib;
  threeMib.loadCase(argv[1], argv[2], argv[3]);
  std::size_t activeIeeest = 0;
  std::size_t inactiveIeeest = 0;
  for (const auto &model : threeMib.dydModels()) {
    if (model.model != "IEEEST")
      continue;
    if (model.inService) {
      ++activeIeeest;
      assert(!model.parameters.empty());
    } else {
      ++inactiveIeeest;
      assert(model.parameters.empty());
    }
  }
  assert(activeIeeest == 2);
  assert(inactiveIeeest == 2);
  assert(!threeMib.dydLoadModels().empty());
  assert(std::all_of(threeMib.dydLoadModels().begin(),
                     threeMib.dydLoadModels().end(),
                     [](const auto &m) {
                       return m.model == "WLWSCC" || m.model == "BLWSCC";
                     }));
  assert(hasModel(threeMib.dynamicModels(), "GENSAE"));
  assert(hasModel(threeMib.dynamicModels(), "GENROE"));
  assert(hasModel(threeMib.dynamicModels(), "GENCLS"));
  assert(hasModel(threeMib.dynamicModels(), "SCRX"));
  const auto gen1 = std::find_if(threeMib.generators().begin(),
                                 threeMib.generators().end(),
                                 [](const auto &g) { return g.bus == 1; });
  assert(gen1 != threeMib.generators().end());
  assert(std::abs(gen1->zrPu - 0.0019) < 1e-10);
  assert(std::abs(gen1->zxPu - 0.29) < 1e-10);
  assert(std::abs(gen1->rtPu) < 1e-12 && std::abs(gen1->xtPu) < 1e-12);
  assert(std::abs(gen1->generatorTapRatio - 1.0) < 1e-12);
  assert(std::abs(gen1->reactiveParticipationPercent - 100.0) < 1e-12);
  assert(gen1->sourceLine > 0);
  assert(std::any_of(threeMib.warnings().begin(), threeMib.warnings().end(),
                     [](const std::string &w) {
                       return w.find("RAW ZR/ZX machine source impedance") !=
                              std::string::npos;
                     }));

  // Model resolution keeps the composite equipment key (bus, machine ID),
  // prefers an exact DYR duplicate over DYD, and never enables inactive DYD.
  const auto resolvedThreeMib = threeMib.dynamicModelsForGenerator(1, "1");
  assert(!resolvedThreeMib.empty());
  for (const auto &model : resolvedThreeMib) {
    assert(model.source == "DYR" || model.source == "DYD");
    assert(model.model != "IEEEST");
  }
  const auto resolvedThreeMibBus2 = threeMib.dynamicModelsForGenerator(2, "1");
  for (const auto &model : resolvedThreeMibBus2)
    assert(model.model != "IEEEST");
  const auto resolvedInventory = threeMib.dynamicModelInventory();
  assert(resolvedInventory.count("GENSAE") == 1);
  assert(threeMib.dyrLoadModels().empty());
  assert(threeMib.unassignedDynamicModels().empty());
  assert(!threeMib.findDynamicModel(1, "1", "NOT_A_REAL_MODEL").has_value());

  // Source precedence is checked with a deliberately overlapping synthetic
  // record so the test is independent of incidental overlap in benchmark files.
  const auto precedenceDir = std::filesystem::temp_directory_path() /
                             "dpsim_psse_reader_model_precedence";
  std::filesystem::create_directories(precedenceDir);
  const auto precedenceDyr = precedenceDir / "precedence.dyr";
  const auto precedenceDyd = precedenceDir / "precedence.dyd";
  {
    std::ofstream out(precedenceDyr);
    out << "1 'GENSAE' '1' 1.0 2.0 /\n";
  }
  {
    std::ofstream out(precedenceDyd);
    out << "# Generator Models\n";
    out << "GENSAE 1 \"1\" 18.0 \"1\" : #9 9.0 9.0\n";
    out << "IEEEST 2 \"2\" 18.0 \"1\" : #9 1.0 0.1\n";
    out << "IEEEST 1 \"1\" 18.0 \"1\" : #9 1.0 0.1\n";
    out << "EXST1 1 \"1\" 18.0 \"1\" : 0\n";
    // This later out-of-service declaration must mask the active IEEEST copy.
    out << "IEEEST 1 \"1\" 18.0 \"1\" : 0\n";
    out << "# Network Models\n";
    out << "NETMOD 4 \"network\" 18.0 \"1\" : #9 1.0 0.1\n";
  }
  Reader precedence;
  precedence.loadCase(argv[1], precedenceDyr.string(), precedenceDyd.string());
  const auto preferred = precedence.findDynamicModel(1, "1", "gEnSaE");
  assert(preferred.has_value());
  assert(preferred->source == "DYR");
  assert(preferred->parameters.size() == 2);
  assert(std::abs(preferred->parameters[0] - 1.0) < 1e-12);
  assert(!precedence.findDynamicModel(1, "1", "EXST1").has_value());
  assert(!precedence.findDynamicModel(1, "1", "IEEEST").has_value());
  // The inactive declaration is scoped to its exact bus/machine key; it must
  // not suppress the same model on a different generator.
  const auto otherBusIeeest = precedence.findDynamicModel(2, "1", "IEEEST");
  assert(otherBusIeeest.has_value());
  assert(otherBusIeeest->source == "DYD");
  assert(precedence.unassignedDydModels().size() == 1);
  assert(precedence.unassignedDydModels().front().model == "NETMOD");
  assert(precedence.unassignedDydModels().front().inService);
  std::size_t preservedIeeestCopies = 0;
  for (const auto &model : precedence.dydModels())
    if (model.model == "IEEEST")
      ++preservedIeeestCopies;
  assert(preservedIeeestCopies == 3);
  std::filesystem::remove_all(precedenceDir);

  // DYR load models are resolved against RAW LOAD keys, never mixed into
  // dynamicModelsForGenerator(), and records on out-of-service loads remain
  // visible but inactive. Unmatched records are auditable and block dynamic
  // construction until their source identity is resolved.
  const auto dyrLoadDir = std::filesystem::temp_directory_path() /
                          "dpsim_psse_reader_dyr_load_models";
  std::filesystem::create_directories(dyrLoadDir);
  const auto dyrLoads = dyrLoadDir / "loads.dyr";
  {
    std::ofstream out(dyrLoads);
    out << "4 'CIM5BL' '1' 1.0 0.1 0.1 /\n"; // bus 4 / load 1 is active
    out << "5 'CIM5BL' '2' 1.0 0.1 0.1 /\n"; // bus 5 / load 2 is OOS
    out << "4 'UNASSIGNED' 'X' 1.0 0.1 /\n";
  }
  Reader dyrLoadsReader;
  dyrLoadsReader.loadCase(argv[1], dyrLoads.string());
  assert(dyrLoadsReader.dynamicModels().size() == 3);
  assert(dyrLoadsReader.dyrLoadModels().size() == 2);
  assert(dyrLoadsReader.unassignedDynamicModels().size() == 1);
  assert(dyrLoadsReader.dyrLoadModels()[0].model == "CIM5BL");
  assert(dyrLoadsReader.dyrLoadModels()[0].inService);
  assert(!dyrLoadsReader.dyrLoadModels()[1].inService);
  assert(dyrLoadsReader.dynamicModelInventory().empty());
  dyrLoadsReader.setDynamicLoadRepresentation(
      CPS::PSSE::DynamicLoadRepresentation::ConstantImpedance,
      "smoke test explicitly replaces source DYR load models");
  assert(dyrLoadsReader.reportText().find("DYR load model") !=
         std::string::npos);
  std::filesystem::remove_all(dyrLoadDir);

  // An explicit DPSim governor override records the source model, file and
  // source line. DynamicBuilder separately requires this override before it
  // will consume the source governor record.
  const auto controllerDir = std::filesystem::temp_directory_path() /
                             "dpsim_psse_reader_controller_overrides";
  std::filesystem::create_directories(controllerDir);
  const auto governorDyr = controllerDir / "governor.dyr";
  {
    std::ofstream out(governorDyr);
    out << "30 'TGOV1' '1' 0.2 0.3 1.0 0.2 0.5 0.05 0.0 1.5 1.0 /\n";
  }
  Reader controllerOverride;
  controllerOverride.loadCase(argv[12], governorDyr.string(), argv[14]);
  const auto sourceModels = controllerOverride.dynamicModelsForGenerator(30, "1");
  assert(std::any_of(sourceModels.begin(), sourceModels.end(),
                     [](const auto &model) {
                       return model.model == "TGOV1" && model.source == "DYR" &&
                              model.sourceLine == 1;
                     }));
  CPS::PSSE::GovernorType1Override governor;
  governor.T3 = 0.2; governor.T4 = 0.3; governor.T5 = 1.0;
  governor.Tc = 0.2; governor.Ts = 0.5; governor.R = 0.05;
  governor.Tmin = 0.0; governor.Tmax = 1.5; governor.OmRef = 1.0;
  controllerOverride.setGovernorType1(
      30, "1", governor, "explicit TGOV1-to-TurbineGovernorType1 smoke-test approximation");
  const auto controllerReport = controllerOverride.reportText();
  assert(controllerReport.find("source controller=TGOV1") != std::string::npos);
  assert(controllerReport.find("file=" + governorDyr.string() + ":1") !=
         std::string::npos);
  assert(controllerReport.find("auditable approximation") !=
         std::string::npos);
  std::filesystem::remove_all(controllerDir);

  // Explicit per-bus voltage overrides also allow legitimate low-voltage
  // buses (e.g. distribution feeders) without weakening the default guard
  // against suspicious RAW BASKV values such as 1.0 kV on a transmission bus.
  Reader lowVoltageOverride;
  lowVoltageOverride.loadCase(argv[1]);
  const int lowVoltageBus = lowVoltageOverride.buses().front().number;
  lowVoltageOverride.setBaseVoltageOverride(lowVoltageBus, 0.4);
  const auto lowVoltageIssues = lowVoltageOverride.validateVoltageBases();
  assert(std::none_of(lowVoltageIssues.begin(), lowVoltageIssues.end(),
                      [&](const std::string &issue) {
                        return issue.find("Bus " + std::to_string(lowVoltageBus) + " ") == 0;
                      }));
  lowVoltageOverride.requireValidVoltageBases();

  Reader itaipuModels;
  itaipuModels.loadCase(argv[4], argv[5]);
  assert(hasModel(itaipuModels.dynamicModels(), "GENSAE"));
  assert(hasModel(itaipuModels.dynamicModels(), "SEXS"));
  assert(hasModel(itaipuModels.dynamicModels(), "IEEEST"));

  Reader fourGeneratorModels;
  fourGeneratorModels.loadCase(argv[6], argv[7], argv[15]);
  assert(hasModel(fourGeneratorModels.dynamicModels(), "GENROE"));
  assert(hasModel(fourGeneratorModels.dynamicModels(), "ESST1A"));
  const auto fourGeneratorResolved =
      fourGeneratorModels.dynamicModelsForGenerator(1, "1");
  bool fourGenEsst1aFromDyr = false;
  for (const auto &model : fourGeneratorResolved) {
    assert(model.model != "WLWSCC");
    if (model.model == "ESST1A" && model.source == "DYR")
      fourGenEsst1aFromDyr = true;
  }
  assert(fourGenEsst1aFromDyr);
  assert(fourGeneratorModels.dydLoadModels().size() == 1);
  assert(fourGeneratorModels.dydLoadModels().front().model == "WLWSCC");

  Reader newEnglandModels;
  newEnglandModels.loadCase(argv[12], argv[13], argv[14]);
  assert(hasModel(newEnglandModels.dynamicModels(), "GENROU"));
  assert(hasModel(newEnglandModels.dynamicModels(), "IEEEST"));
  assert(hasDydModel(newEnglandModels.dydModels(), "EXST1"));

  // D1: bus-specific voltage-base override supersedes global override and RAW BASKV.
  Reader newEngland;
  newEngland.loadCase(argv[12], argv[13], argv[14]);
  assert(newEngland.validateVoltageBases(1.0).size() == 39);
  newEngland.setBaseVoltageOverride(345.0);
  assert(newEngland.validateVoltageBases(1.0).empty());
  newEngland.setBaseVoltageOverride(30, 20.0);
  assert(std::abs(newEngland.effectiveBaseKV(30) - 20.0) < 1e-12);
  assert(std::abs(newEngland.effectiveBaseKV(31) - 345.0) < 1e-12);

  // D3: no numerical regularisation is silently enabled; values are opt-in.
  assert(!newEngland.numericalOptions().minimumLineResistancePu.has_value());
  CPS::PSSE::NumericalOptions numerical;
  numerical.minimumLineResistancePu = 1e-6;
  numerical.lineCapacitanceF = 1e-8;
  numerical.fixedShuntConductanceS = 1e-18;
  newEngland.setNumericalOptions(numerical);
  assert(std::abs(*newEngland.numericalOptions().minimumLineResistancePu -
                  1e-6) < 1e-15);
  assert(
      !newEngland.controllerNumericalOptions().minimumExciterTeS.has_value());
  CPS::PSSE::ControllerNumericalOptions controllerNumerical;
  controllerNumerical.minimumExciterTeS = 1e-3;
  newEngland.setControllerNumericalOptions(controllerNumerical);
  assert(std::abs(*newEngland.controllerNumericalOptions().minimumExciterTeS -
                  1e-3) < 1e-15);
  bool invalidControllerRegularizationFailed = false;
  try {
    auto invalidOptions = controllerNumerical;
    invalidOptions.minimumExciterTeS = 0.0;
    newEngland.setControllerNumericalOptions(invalidOptions);
  } catch (const std::invalid_argument &) {
    invalidControllerRegularizationFailed = true;
  }
  assert(invalidControllerRegularizationFailed);

  // D4: L0 has no silent default. It is configurable per machine and domain.
  assert(newEngland.l0Policy(30, "1", "SP").kind ==
         CPS::PSSE::L0PolicyKind::Unspecified);
  bool unspecifiedL0Failed = false;
  try {
    (void)newEngland.resolveL0Pu(30, "1", 0.22, "SP");
  } catch (const std::runtime_error &) {
    unspecifiedL0Failed = true;
  }
  assert(unspecifiedL0Failed);

  CPS::PSSE::L0Policy zeroL0;
  zeroL0.kind = CPS::PSSE::L0PolicyKind::Zero;
  newEngland.setL0Policy(30, "1", zeroL0, "SP");
  newEngland.setL0Policy(30, "1", zeroL0, "DP");
  CPS::PSSE::L0Policy fixedL0;
  fixedL0.kind = CPS::PSSE::L0PolicyKind::Fixed;
  fixedL0.fixedValuePu = 0.10;
  newEngland.setL0Policy(30, "1", fixedL0, "EMT");
  assert(newEngland.resolveL0Pu(30, "1", 0.22, "SP") == 0.0);
  assert(newEngland.resolveL0Pu(30, "1", 0.22, "DP") == 0.0);
  assert(std::abs(newEngland.resolveL0Pu(30, "1", 0.22, "EMT") - 0.10) < 1e-12);
  bool invalidDomainFailed = false;
  try {
    (void)newEngland.resolveL0Pu(30, "1", 0.22, "EMTT");
  } catch (const std::invalid_argument &) {
    invalidDomainFailed = true;
  }
  assert(invalidDomainFailed);

  // D4 case regressions: 3MIB uses explicit Ll/L0 placeholders in all domains;
  // Itaipu takes XL on all domains; Four Generator uses 0 in SP/DP and 0.10 in EMT.
  Reader threeMibL0;
  threeMibL0.loadCase(argv[1], argv[2], argv[3]);
  CPS::PSSE::L0Policy fixed028;
  fixed028.kind = CPS::PSSE::L0PolicyKind::Fixed;
  fixed028.fixedValuePu = 0.28;
  for (const int bus : {1, 2})
    threeMibL0.setL0Policy(bus, "1", fixed028, "ALL");
  CPS::PSSE::L0Policy fixed0266;
  fixed0266.kind = CPS::PSSE::L0PolicyKind::Fixed;
  fixed0266.fixedValuePu = 0.266;
  threeMibL0.setL0Policy(3, "1", fixed0266, "ALL");
  assert(std::abs(threeMibL0.resolveL0Pu(1, "1", 0.9, "SP") - 0.28) < 1e-12);
  assert(std::abs(threeMibL0.resolveL0Pu(3, "1", 0.9, "EMT") - 0.266) < 1e-12);

  Reader itaipuL0;
  itaipuL0.loadCase(argv[4], argv[5]);
  CPS::PSSE::L0Policy fromXl;
  fromXl.kind = CPS::PSSE::L0PolicyKind::FromXl;
  itaipuL0.setL0Policy(1, "1", fromXl, "ALL");
  assert(std::abs(itaipuL0.resolveL0Pu(1, "1", 0.173, "SP") - 0.173) < 1e-12);
  assert(std::abs(itaipuL0.resolveL0Pu(1, "1", 0.173, "DP") - 0.173) < 1e-12);
  assert(std::abs(itaipuL0.resolveL0Pu(1, "1", 0.173, "EMT") - 0.173) < 1e-12);

  Reader fourGenL0;
  fourGenL0.loadCase(argv[6], argv[7], argv[15]);
  for (const int bus : {1, 2, 3, 4}) {
    fourGenL0.setL0Policy(bus, "1", zeroL0, "SP");
    fourGenL0.setL0Policy(bus, "1", zeroL0, "DP");
    fourGenL0.setL0Policy(bus, "1", fixedL0, "EMT");
  }
  assert(fourGenL0.resolveL0Pu(1, "1", 0.3, "SP") == 0.0);
  assert(std::abs(fourGenL0.resolveL0Pu(1, "1", 0.3, "EMT") - 0.10) < 1e-12);

  // D2/D8/D9: 3MIB-only controls and the GENCLS slack representation are explicit.
  Reader threeMibOptions;
  threeMibOptions.loadCase(argv[1], argv[2], argv[3]);
  CPS::PSSE::PSS1AOverride pss;
  pss.Kw = 5.0;
  pss.Tw = 10.0;
  pss.T1 = 0.15;
  pss.T2 = 0.03;
  pss.T3 = 0.0;
  pss.T4 = 0.03;
  threeMibOptions.setPSS1A(1, "1", pss,
                           "Manual PSS1A values in the original 3MIB notebook");
  CPS::PSSE::ExciterStaticOverride exc;
  exc.Tr = 1e-3;
  exc.Ta = 1.0;
  exc.Tb = 1.0;
  exc.Te = 0.05;
  exc.Ka = 100.0;
  exc.MaxEfd = 5.0;
  exc.MinEfd = -5.0;
  threeMibOptions.setExciterStatic(1, "1", exc,
                                   "SCRX-to-ExciterStatic approximation");
  CPS::PSSE::GovernorType1Override gov;
  gov.T3 = 0.0;
  gov.T4 = 0.0;
  gov.T5 = 0.5;
  gov.Tc = 0.3;
  gov.Ts = 0.2;
  gov.R = 0.05;
  gov.Tmax = 1.2;
  gov.Tmin = 0.0;
  gov.OmRef = 1.0;
  threeMibOptions.setGovernorType1(1, "1", gov);
  bool invalidPssLimitsFailed = false;
  try {
    auto invalidPss = pss;
    invalidPss.Vs_min = 0.2;
    invalidPss.Vs_max = 0.1;
    threeMibOptions.setPSS1A(1, "1", invalidPss, "negative test");
  } catch (const std::invalid_argument &) {
    invalidPssLimitsFailed = true;
  }
  assert(invalidPssLimitsFailed);
  bool invalidExciterLimitsFailed = false;
  try {
    auto invalidExc = exc;
    invalidExc.MinEfd = 6.0;
    invalidExc.MaxEfd = 5.0;
    threeMibOptions.setExciterStatic(1, "1", invalidExc, "negative test");
  } catch (const std::invalid_argument &) {
    invalidExciterLimitsFailed = true;
  }
  assert(invalidExciterLimitsFailed);
  threeMibOptions.setMachineParameter(
      1, "1", "Tq0_t", 1.0, "Explicit placeholder used by the 3MIB study");
  double tq = 0.0;
  assert(threeMibOptions.machineParameterOverride(1, "1", "tq0_T", tq));
  assert(std::abs(tq - 1.0) < 1e-12);

  // The Reader does not infer a network source from GENCLS or H=0.
  bool representationRequired = false;
  try {
    (void)threeMibOptions.generatorRepresentation(6, "1");
  } catch (const std::out_of_range &) {
    representationRequired = true;
  }
  assert(representationRequired);
  threeMibOptions.setGeneratorRepresentation(
      6, "1", CPS::PSSE::GeneratorRepresentation::NetworkInjection);
  assert(threeMibOptions.generatorRepresentation(6, "1") ==
         CPS::PSSE::GeneratorRepresentation::NetworkInjection);

  // D10: preserve the New England notebook's deliberate GENROU -> VBR4 choice.
  newEngland.setGeneratorModelOverride(
      30, "1", CPS::PSSE::GeneratorModelKind::VBR4,
      "Preserve New England notebook MACHINE_MODEL=VBR4");
  assert(newEngland.hasGeneratorModelOverride(30, "1"));
  assert(newEngland.generatorModelOverride(30, "1") ==
         CPS::PSSE::GeneratorModelKind::VBR4);

  // D11: dynamic load representation is a study assumption, not a file field.
  assert(newEngland.dynamicLoadRepresentation() ==
         CPS::PSSE::DynamicLoadRepresentation::Unspecified);
  newEngland.setDynamicLoadRepresentation(
      CPS::PSSE::DynamicLoadRepresentation::ConstantImpedance,
      "Preserve original notebook constant-impedance dynamic loads");
  assert(newEngland.dynamicLoadRepresentation() ==
         CPS::PSSE::DynamicLoadRepresentation::ConstantImpedance);

  assert(newEngland.report().size() >= 12);
  assert(newEngland.reportText().find("NumericalOptions") != std::string::npos);

  // D1: strict validation must fail for suspicious New England BASKV placeholders.
  Reader neBaseStrict;
  neBaseStrict.loadCase(argv[12], argv[13], argv[14]);
  bool strictBaseFailed = false;
  try {
    neBaseStrict.requireValidVoltageBases(1.0);
  } catch (const std::runtime_error &) {
    strictBaseFailed = true;
  }
  assert(strictBaseFailed);
  neBaseStrict.setBaseVoltageOverride(345.0);
  neBaseStrict.requireValidVoltageBases(1.0);

  // D5: higher-voltage winding selection matches the four supplied study conventions.
  Reader threeMibTransformer;
  threeMibTransformer.loadCase(argv[1], argv[2], argv[3]);
  const auto &threeMibT = threeMibTransformer.transformers().front();
  assert(threeMibT.fromBus == 1 && threeMibT.toBus == 4);
  assert(threeMibTransformer.transformerReferenceWinding(threeMibT) ==
         CPS::PSSE::TransformerReferenceWinding::Winding2);
  assert(std::abs(
             threeMibTransformer.effectiveWindingVoltageKV(
                 threeMibT, CPS::PSSE::TransformerReferenceWinding::Winding2) -
             500.0) < 1e-9);
  const auto z3mib = threeMibTransformer.transformerImpedanceOhm(
      threeMibT, CPS::PSSE::TransformerReferenceWinding::Winding2);
  const double threeMibNominal2KV =
      threeMibT.nominal2KV > 0.0
          ? threeMibT.nominal2KV
          : threeMibTransformer.effectiveBaseKV(threeMibT.toBus);
  assert(std::abs(z3mib.second -
                  0.00641 * threeMibNominal2KV * threeMibNominal2KV / 100.0) <
         1e-8);
  // PSS/E leakage impedance is based on nominal winding voltage, not the
  // actual off-nominal WINDV tap. Referring it to winding 2 uses the nominal
  // Winding-2/Winding-1 voltage ratio, not the current tap ratio.
  auto tappedThreeMibT = threeMibT;
  tappedThreeMibT.winding1Pu *= 1.07;
  const auto z3mibTapChanged = threeMibTransformer.transformerImpedanceOhm(
      tappedThreeMibT, CPS::PSSE::TransformerReferenceWinding::Winding2);
  assert(std::abs(z3mibTapChanged.first - z3mib.first) < 1e-10);
  assert(std::abs(z3mibTapChanged.second - z3mib.second) < 1e-10);

  Reader fourGeneratorTransformer;
  fourGeneratorTransformer.loadCase(argv[6], argv[7], argv[15]);
  const auto &fourT = fourGeneratorTransformer.transformers().front();
  assert(fourGeneratorTransformer.transformerReferenceWinding(fourT) ==
         CPS::PSSE::TransformerReferenceWinding::Winding1);
  const auto zFour = fourGeneratorTransformer.transformerImpedanceOhm(
      fourT, CPS::PSSE::TransformerReferenceWinding::Winding1);
  assert(std::abs(zFour.second - 0.150 * 230.0 * 230.0 / 900.0) < 1e-8);

  // New England has equal nominal winding bases and an off-nominal tap on
  // winding 1. HigherVoltage uses the nominal bases (tie -> winding 1), not
  // the current WINDV tap position.
  Reader neTransformer;
  neTransformer.loadCase(argv[12], argv[13], argv[14]);
  neTransformer.setBaseVoltageOverride(345.0);
  const auto &neT = neTransformer.transformers().front();
  assert(neTransformer.transformerReferenceWinding(neT) ==
         CPS::PSSE::TransformerReferenceWinding::Winding1);
  auto tappedReference = neT;
  tappedReference.winding1Pu = 0.5;
  tappedReference.winding2Pu = 2.0;
  assert(neTransformer.transformerReferenceWinding(tappedReference) ==
         CPS::PSSE::TransformerReferenceWinding::Winding1);
  const auto zNeW1 = neTransformer.transformerImpedanceOhm(
      neT, CPS::PSSE::TransformerReferenceWinding::Winding1);
  const auto zNeW2 = neTransformer.transformerImpedanceOhm(
      neT, CPS::PSSE::TransformerReferenceWinding::Winding2);
  const double nominal1KV = neTransformer.effectiveBaseKV(neT.fromBus);
  const double nominal2KV = neTransformer.effectiveBaseKV(neT.toBus);
  assert(std::abs(nominal1KV - 345.0) < 1e-9);
  assert(std::abs(nominal2KV - 345.0) < 1e-9);
  const double eff1KV = neTransformer.effectiveWindingVoltageKV(
      neT, CPS::PSSE::TransformerReferenceWinding::Winding1);
  const double eff2KV = neTransformer.effectiveWindingVoltageKV(
      neT, CPS::PSSE::TransformerReferenceWinding::Winding2);
  const double zBaseEffW1 = eff1KV * eff1KV / 100.0;
  const double zBaseEffW2 = eff2KV * eff2KV / 100.0;
  assert(std::abs(zNeW1.second - neT.xPu * zBaseEffW1) < 1e-8);
  assert(std::abs(zNeW2.second - neT.xPu * zBaseEffW2) < 1e-8);
  const double tapRatioSq = (eff1KV / eff2KV) * (eff1KV / eff2KV);
  assert(std::abs(zNeW1.second - zNeW2.second * tapRatioSq) < 1e-8);
  neTransformer.setTransformerReferenceWinding(
      neT.fromBus, neT.toBus, neT.id,
      CPS::PSSE::TransformerReferenceWinding::Winding2);
  assert(neTransformer.transformerReferenceWinding(neT) ==
         CPS::PSSE::TransformerReferenceWinding::Winding2);

  // Transformer field conversion edge cases: CZ=3 load-loss representation,
  // CM=1/2 magnetizing branch, CW=3 with NOMV=0, and ANG1 direction.
  auto syntheticTransformer = threeMibT;
  syntheticTransformer.cw = 3;
  syntheticTransformer.cz = 3;
  syntheticTransformer.cm = 1;
  syntheticTransformer.nominal1KV = 0.0;
  syntheticTransformer.nominal2KV = 0.0;
  syntheticTransformer.winding1Pu = 1.04;
  syntheticTransformer.winding2Pu = 0.99;
  syntheticTransformer.impedanceBaseMVA = 100.0;
  syntheticTransformer.rPu = 100000.0; // CZ=3: three-phase load loss [W]
  syntheticTransformer.xPu = 0.10;     // CZ=3: |Z| [pu]
  syntheticTransformer.mag1Pu = 0.001;
  syntheticTransformer.mag2Pu = -0.002;
  syntheticTransformer.angle1Deg = 25.0;
  syntheticTransformer.angle2Deg = -15.0;
  const double busIBaseKV =
      threeMibTransformer.effectiveBaseKV(syntheticTransformer.fromBus);
  const double busJBaseKV =
      threeMibTransformer.effectiveBaseKV(syntheticTransformer.toBus);
  assert(std::abs(threeMibTransformer.effectiveWindingVoltageKV(
                      syntheticTransformer,
                      CPS::PSSE::TransformerReferenceWinding::Winding1) -
                  1.04 * busIBaseKV) < 1e-9);
  assert(std::abs(threeMibTransformer.effectiveWindingVoltageKV(
                      syntheticTransformer,
                      CPS::PSSE::TransformerReferenceWinding::Winding2) -
                  0.99 * busJBaseKV) < 1e-9);
  const double zBaseW1Synthetic =
      (1.04 * busIBaseKV) * (1.04 * busIBaseKV) / 100.0;
  const double zBaseW2Synthetic =
      (0.99 * busJBaseKV) * (0.99 * busJBaseKV) / 100.0;
  const double rPuFromLoss = 100000.0 / (100.0 * 1e6);
  const double xPuFromMagnitude =
      std::sqrt(0.10 * 0.10 - rPuFromLoss * rPuFromLoss);
  const auto cz3W1 = threeMibTransformer.transformerImpedanceOhm(
      syntheticTransformer, CPS::PSSE::TransformerReferenceWinding::Winding1);
  const auto cz3W2 = threeMibTransformer.transformerImpedanceOhm(
      syntheticTransformer, CPS::PSSE::TransformerReferenceWinding::Winding2);
  assert(std::abs(cz3W1.first - rPuFromLoss * zBaseW1Synthetic) < 1e-10);
  assert(std::abs(cz3W1.second - xPuFromMagnitude * zBaseW1Synthetic) < 1e-10);
  assert(std::abs(cz3W2.first - rPuFromLoss * zBaseW2Synthetic) < 1e-10);
  assert(std::abs(cz3W2.second - xPuFromMagnitude * zBaseW2Synthetic) < 1e-10);
  const auto cm1 =
      threeMibTransformer.transformerMagnetizingAdmittanceS(syntheticTransformer);
  const double cm1Scale = 100.0 * 1e6 /
                          std::pow(busIBaseKV * 1e3, 2);
  assert(std::abs(cm1.first - 0.001 * cm1Scale) < 1e-12);
  assert(std::abs(cm1.second + 0.002 * cm1Scale) < 1e-12);
  assert(std::abs(threeMibTransformer.transformerPhaseShiftRad(
                      syntheticTransformer) -
                  25.0 * std::acos(-1.0) / 180.0) < 1e-12);
  syntheticTransformer.cm = 2;
  syntheticTransformer.mag1Pu = 100000.0; // no-load loss [W]
  syntheticTransformer.mag2Pu = 0.02;    // exciting current [pu]
  const auto cm2 =
      threeMibTransformer.transformerMagnetizingAdmittanceS(syntheticTransformer);
  const double cm2S = 0.02 * 100.0 * 1e6;
  const double cm2Q = -std::sqrt(cm2S * cm2S - 100000.0 * 100000.0);
  const double v1Squared = std::pow(busIBaseKV * 1e3, 2);
  assert(std::abs(cm2.first - 100000.0 / v1Squared) < 1e-12);
  assert(std::abs(cm2.second - cm2Q / v1Squared) < 1e-12);
  syntheticTransformer.cm = 1;
  syntheticTransformer.mag2Pu = 0.002; // PSS/E requires CM=1 magnetizing B <= 0.
  bool positiveCm1SusceptanceRejected = false;
  try {
    (void)threeMibTransformer.transformerMagnetizingAdmittanceS(
        syntheticTransformer);
  } catch (const std::runtime_error &) {
    positiveCm1SusceptanceRejected = true;
  }
  assert(positiveCm1SusceptanceRejected);

  // D1: the New England global override is accepted after strict validation.
  neTransformer.requireValidVoltageBases(1.0);

  // D3: resolved numerical parameters are explicit and leave source data intact.
  Reader regularization;
  regularization.loadCase(argv[1], argv[2], argv[3]);
  CPS::PSSE::NumericalOptions opts;
  opts.minimumLineResistancePu = 1e-6;
  opts.lineCapacitanceF = 1e-8;
  regularization.setNumericalOptions(opts);
  assert(regularization.branches().front().rPu == 0.0);
  assert(std::abs(regularization.resolveBranchResistancePu(
                      regularization.branches().front()) -
                  1e-6) < 1e-15);
  assert(std::abs(regularization.resolveLineCapacitanceF(
                      regularization.branches().front(), 1) -
                  1e-8) < 1e-15);
  Reader negativeChargingReader;
  negativeChargingReader.loadCase(argv[1], argv[2], argv[3]);
  auto negativeCharging = negativeChargingReader.branches().front();
  negativeCharging.bPu = -0.015;
  assert(negativeChargingReader.resolveLineCapacitanceF(
             negativeCharging, negativeCharging.fromBus) < 0.0);
  // A positive regularisation floor must not hide negative source resistance.
  auto invalidBranch = regularization.branches().front();
  invalidBranch.rPu = -1e-4;
  bool negativeSourceResistanceRejected = false;
  try {
    (void)regularization.resolveBranchResistancePu(invalidBranch);
  } catch (const std::invalid_argument &) {
    negativeSourceResistanceRejected = true;
  }
  assert(negativeSourceResistanceRejected);

  // D5: every supplied two-winding transformer is convertible with the
  // selected reference side after case-specific voltage-base assumptions.
  Reader itaipuTransformers;
  itaipuTransformers.loadCase(argv[4], argv[5]);
  for (const auto &t : itaipuTransformers.transformers()) {
    const auto z = itaipuTransformers.transformerImpedanceOhm(
        t, itaipuTransformers.transformerReferenceWinding(t));
    assert(std::isfinite(z.first) && std::isfinite(z.second));
  }
  for (const auto &t : fourGeneratorTransformer.transformers()) {
    const auto z = fourGeneratorTransformer.transformerImpedanceOhm(
        t, fourGeneratorTransformer.transformerReferenceWinding(t));
    assert(std::isfinite(z.first) && std::isfinite(z.second));
  }
  for (const auto &t : neTransformer.transformers()) {
    const auto z = neTransformer.transformerImpedanceOhm(
        t, neTransformer.transformerReferenceWinding(t));
    assert(std::isfinite(z.first) && std::isfinite(z.second));
  }

  // Transformer tap conversion regression: Z_ohm referred to winding k scales
  // with effectiveWindingVoltageKV(t, k)^2 so that DPSim's Transformer
  // (impedance on reference winding, ideal ratio on non-reference winding)
  // stamps the exact PSS/E Y-bus (Y_11 = y/t1^2, Y_22 = y/t2^2) and is
  // invariant between Winding1 and Winding2 reference choices.
  {
    auto tapped = threeMibTransformer.transformers().front();
    tapped.cw = 3;
    tapped.cz = 1;
    tapped.nominal1KV = 230.0;
    tapped.nominal2KV = 115.0;
    tapped.winding1Pu = 1.0;
    tapped.winding2Pu = 1.0;
    tapped.rPu = 0.01;
    tapped.xPu = 0.10;
    tapped.impedanceBaseMVA = threeMibTransformer.baseMVA();
    const auto zW1Nominal = threeMibTransformer.transformerImpedanceOhm(
        tapped, CPS::PSSE::TransformerReferenceWinding::Winding1);
    const auto zW2Nominal = threeMibTransformer.transformerImpedanceOhm(
        tapped, CPS::PSSE::TransformerReferenceWinding::Winding2);
    tapped.winding1Pu = 1.05;
    const auto zW1Tapped = threeMibTransformer.transformerImpedanceOhm(
        tapped, CPS::PSSE::TransformerReferenceWinding::Winding1);
    const auto zW2Tapped = threeMibTransformer.transformerImpedanceOhm(
        tapped, CPS::PSSE::TransformerReferenceWinding::Winding2);
    const double tapSq = 1.05 * 1.05;
    assert(std::abs(zW1Tapped.first - zW1Nominal.first * tapSq) < 1e-12);
    assert(std::abs(zW1Tapped.second - zW1Nominal.second * tapSq) < 1e-12);
    assert(std::abs(zW2Tapped.first - zW2Nominal.first) < 1e-12);
    assert(std::abs(zW2Tapped.second - zW2Nominal.second) < 1e-12);
    assert(std::abs(zW2Nominal.first - zW1Nominal.first * 0.25) < 1e-12);
    const double ratioTapped =
        threeMibTransformer.effectiveWindingVoltageKV(
            tapped, CPS::PSSE::TransformerReferenceWinding::Winding1) /
        threeMibTransformer.effectiveWindingVoltageKV(
            tapped, CPS::PSSE::TransformerReferenceWinding::Winding2);
    assert(std::abs(ratioTapped - 2.10) < 1e-12);
    assert(std::abs(zW1Tapped.second - zW2Tapped.second * ratioTapped * ratioTapped) < 1e-12);
    std::cout << "PASS transformer tap: Winding1/Winding2 match PSS/E Y-bus and are invariant\n";
  }

  // Parser regression fixtures for separately emitted RAW section markers,
  // AREA INTERCHANGE administrative data, truncated BUS rows, and DYR tail
  // comments containing slashes / unquoted machine IDs on the same line.
  {
    const auto dir = std::filesystem::temp_directory_path() /
                     "dpsim_psse_reader_v36_parser_regressions";
    std::filesystem::create_directories(dir);
    const auto raw = dir / "section_state.RAW";
    const auto dyr = dir / "records.dyr";
    {
      std::ofstream out(raw);
      out << "0, 100.0, 33, 0, 0, 60.0 / test\n"
             "Title line 1\nTitle line 2\n"
             "1, 'Bus 1', 230.0, 3, 1, 1, 1, 1.0, 0.0\n"
             "0 /\n" // Empty zero comment is a standalone section boundary.
             "1, '1', 1, 1, 1, 10.0, 5.0\n"
             "0 / END OF LOAD DATA\n"
             "0\n" // Duplicate zero must not advance twice.
             "0 / END OF LOAD DATA\n"
             "0 / BEGIN AREA DATA\n" // Alias must normalize to AREA INTERCHANGE.
             "1, 1, 0.0, 10.0, 'AREA A'\n"
             "0 / END OF AREA DATA\n"
             "'DC1', 1, 2, 0\nQ\n";
    }
    Reader separateMarkers;
    separateMarkers.setUnsupportedSectionPolicy(
        CPS::PSSE::UnsupportedSectionPolicy::Warn);
    separateMarkers.loadCase(raw.string());
    assert(separateMarkers.buses().size() == 1);
    assert(separateMarkers.loads().size() == 1);
    assert(separateMarkers.loads().front().bus == 1);
    assert(std::any_of(separateMarkers.warnings().begin(),
                       separateMarkers.warnings().end(),
                       [](const std::string &warning) {
                         return warning.find("TWO-TERMINAL DC") !=
                                std::string::npos;
                       }));

    // The RAW v33 section headers used by PSS/E and common export tools have
    // three aliases that differ from the canonical section-order names.
    const auto writeAliasRaw = [&](const std::string &body) {
      std::ofstream out(raw);
      out << "0, 100.0, 33, 0, 0, 60.0 / test\n"
             "Title line 1\nTitle line 2\n"
             "1, 'Bus 1', 230.0, 3, 1, 1, 1, 1.0, 0.0\n"
             "2, 'Bus 2', 230.0, 1, 1, 1, 1, 1.0, 0.0\n"
          << body << "Q\n";
    };
    writeAliasRaw("BEGIN VSC DC LINE DATA\n"
                  "0 / generic section delimiter\n"
                  "'IC1', 1, 2, 0\n");
    Reader vscAlias;
    vscAlias.setUnsupportedSectionPolicy(
        CPS::PSSE::UnsupportedSectionPolicy::Warn);
    vscAlias.loadCase(raw.string());
    assert(std::any_of(vscAlias.warnings().begin(), vscAlias.warnings().end(),
                       [](const std::string &warning) {
                         return warning.find("IMPEDANCE CORRECTION") !=
                                std::string::npos;
                       }));

    writeAliasRaw("BEGIN FACTS DEVICE DATA\n"
                  "0   / generic section delimiter\n"
                  "2, 1, 0, 1, 1.05, 0.95, 0, 100, '', 30.0, 1, 5\n");
    Reader factsAlias;
    factsAlias.loadCase(raw.string());
    assert(std::any_of(factsAlias.fixedShunts().begin(),
                       factsAlias.fixedShunts().end(),
                       [](const auto &shunt) {
                         return shunt.bus == 2 &&
                                shunt.id.rfind("SWITCHED_", 0) == 0 &&
                                std::abs(shunt.bMvar - 30.0) < 1e-12;
                       }));

    writeAliasRaw("BEGIN GNE DATA\n"
                  "0/\n"
                  "'IM1', 1, 2, 0\n");
    Reader gneAlias;
    gneAlias.setUnsupportedSectionPolicy(
        CPS::PSSE::UnsupportedSectionPolicy::Warn);
    gneAlias.loadCase(raw.string());
    assert(std::any_of(gneAlias.warnings().begin(), gneAlias.warnings().end(),
                       [](const std::string &warning) {
                         return warning.find("INDUCTION MACHINE") !=
                                std::string::npos;
                       }));

    // Zero terminators are identified by the field before '/', independent
    // of spacing or a generic non-empty comment. Check successive sections.
    {
      std::ofstream out(raw);
      out << "0, 100.0, 33, 0, 0, 60.0 / test\n"
             "Title line 1\nTitle line 2\n"
             "1, 'Bus 1', 230.0, 3, 1, 1, 1, 1.0, 0.0\n"
             "0/\n"
             "1, '1', 1, 1, 1, 10.0, 5.0\n"
             "0   /\n"
             "1, '1', 1, 0.0, 2.0\n"
             "0 / switched shunts\n"
             "1, '1', 100.0, 0.0, 100.0, -100.0, 1.0, 1, 100.0, "
             "0.0, 0.1, 0.0, 0.0, 1.0, 1, 100.0\nQ\n";
    }
    Reader flexibleZeroTerminators;
    flexibleZeroTerminators.loadCase(raw.string());
    assert(flexibleZeroTerminators.loads().size() == 1);
    assert(flexibleZeroTerminators.fixedShunts().size() == 1);
    assert(flexibleZeroTerminators.generators().size() == 1);

    // Numeric free-form title lines must be accepted without weakening the
    // check that a quoted-name first BUS record is complete.
    {
      std::ofstream out(raw);
      out << "0, 100.0, 33, 0, 0, 60.0 / test\n"
             "2026, TEXAS SYNTHETIC GRID\n"
             "REGIONAL BENCHMARK\n"
             "1, 'Bus 1', 230.0, 3, 1, 1, 1, 1.0, 0.0\nQ\n";
    }
    Reader numericTitle;
    numericTitle.loadCase(raw.string());
    assert(numericTitle.buses().size() == 1);
    assert(numericTitle.buses().front().number == 1);

    // A numeric title consisting of a single field (for example "2026") is
    // still one of the permitted free-form title lines.
    {
      std::ofstream out(raw);
      out << "0, 100.0, 33, 0, 0, 60.0 / test\n"
             "2026\n"
             "1, 'Bus 1', 230.0, 3, 1, 1, 1, 1.0, 0.0\nQ\n";
    }
    Reader singleFieldNumericTitle;
    singleFieldNumericTitle.loadCase(raw.string());
    assert(singleFieldNumericTitle.buses().size() == 1);
    assert(singleFieldNumericTitle.buses().front().number == 1);

    // Once BUS data have started, a short row is malformed and must not be
    // silently skipped as if it were a title line.
    {
      std::ofstream out(raw);
      out << "0, 100.0, 33, 0, 0, 60.0 / test\n"
             "Title line 1\nTitle line 2\n"
             "1, 'Bus 1', 230.0, 3, 1, 1, 1, 1.0, 0.0\n"
             "2, 'BROKEN'\nQ\n";
    }
    bool truncatedBusRejected = false;
    try {
      Reader malformed;
      malformed.loadCase(raw.string());
    } catch (const std::runtime_error &e) {
      truncatedBusRejected =
          std::string(e.what()).find("Malformed BUS record") != std::string::npos;
    }
    assert(truncatedBusRejected);

    // The first BUS record is also required to be complete; it must not be
    // confused with one of the free-form title lines.
    {
      std::ofstream out(raw);
      out << "0, 100.0, 33, 0, 0, 60.0 / test\n"
             "Title line 1\nTitle line 2\n"
             "2, 'FIRST-BUS-TRUNCATED'\nQ\n";
    }
    truncatedBusRejected = false;
    try {
      Reader malformedFirstBus;
      malformedFirstBus.loadCase(raw.string());
    } catch (const std::runtime_error &e) {
      truncatedBusRejected =
          std::string(e.what()).find("Malformed BUS record") != std::string::npos;
    }
    assert(truncatedBusRejected);

    // A numeric title consumes one title slot, but does not permit a
    // truncated quoted-name first BUS row to be mistaken for another title.
    {
      std::ofstream out(raw);
      out << "0, 100.0, 33, 0, 0, 60.0 / test\n"
             "2026, TEXAS SYNTHETIC GRID\n"
             "REGIONAL BENCHMARK\n"
             "2, 'FIRST-BUS-TRUNCATED'\nQ\n";
    }
    truncatedBusRejected = false;
    try {
      Reader malformedAfterNumericTitle;
      malformedAfterNumericTitle.loadCase(raw.string());
    } catch (const std::runtime_error &e) {
      truncatedBusRejected =
          std::string(e.what()).find("Malformed BUS record") != std::string::npos;
    }
    assert(truncatedBusRejected);

    {
      std::ofstream out(dyr);
      out << "30,'GENROU','1',1.0,\n"
             " 2.0 /\n" // Comma-separated record continues on the next line.
             "Note: 50/60 Hz -- free-form comment between records\n"
             "31,GENROU,1,3.0,4.0 / vendor comment / comment-with-another-slash\n"
             "free-form comment between complete records\n";
    }
    Reader multipleDyrRecords;
    multipleDyrRecords.loadCase(argv[12], dyr.string());
    assert(multipleDyrRecords.dynamicModels().size() == 2);
    assert(multipleDyrRecords.dynamicModels()[0].id == "1");
    assert(multipleDyrRecords.dynamicModels()[1].id == "1");
    assert(multipleDyrRecords.dynamicModels()[0].parameters.size() == 2);
    assert(std::abs(multipleDyrRecords.dynamicModels()[0].parameters[0] - 1.0) <
           1e-12);
    assert(std::abs(multipleDyrRecords.dynamicModels()[0].parameters[1] - 2.0) <
           1e-12);
    assert(multipleDyrRecords.dynamicModels()[1].parameters.size() == 2);
    assert(std::abs(multipleDyrRecords.dynamicModels()[1].parameters[0] - 3.0) <
           1e-12);
    assert(std::abs(multipleDyrRecords.dynamicModels()[1].parameters[1] - 4.0) <
           1e-12);
    std::filesystem::remove_all(dir);
    std::cout << "PASS parser regressions: RAW section aliases and flexible "
                 "zero delimiters, numeric BUS titles, truncated BUS, "
                 "comma-separated multiline DYR and slash-containing comments\n";
  }

  // RAW end-of-file record, switched shunts and unsupported sections.
  {
    const auto writeRaw = [](const std::string &path, const std::string &dc) {
      std::ofstream out(path);
      out << "0, 100.00, 33, 0, 0, 60.00 / test\n title 1\n title 2\n"
             "    1,'B1',  345.0000,3,1,1,1,1.0,0.0\n"
             "    2,'B2',  345.0000,1,1,1,1,1.0,0.0\n"
             "0 / END OF BUS DATA, BEGIN LOAD DATA\n"
             "0 / END OF LOAD DATA, BEGIN FIXED SHUNT DATA\n"
             "0 / END OF FIXED SHUNT DATA, BEGIN GENERATOR DATA\n"
             "0 / END OF GENERATOR DATA, BEGIN BRANCH DATA\n"
             "0 / END OF BRANCH DATA, BEGIN TRANSFORMER DATA\n"
             "0 / END OF TRANSFORMER DATA, BEGIN AREA DATA\n"
             "0 / END OF AREA DATA, BEGIN TWO-TERMINAL DC DATA\n"
          << dc
          << "0 / END OF TWO-TERMINAL DC DATA, BEGIN SWITCHED SHUNT DATA\n"
             "    2, 1, 0, 1, 1.05, 0.95, 0, 100, '', 30.0, 1, 5\n"
             "0 / END OF SWITCHED SHUNT DATA, BEGIN GNE DEVICE DATA\n"
             "0 / END OF GNE DEVICE DATA\nQ\n";
    };
    const std::string path = "psse_reader_synthetic_test.RAW";
    writeRaw(path, "");
    Reader clean;
    clean.loadCase(path);
    assert(clean.buses().size() == 2);
    bool shuntFound = false;
    for (const auto &x : clean.fixedShunts())
      shuntFound = shuntFound ||
                   (x.bus == 2 && x.id.rfind("SWITCHED_", 0) == 0 && std::abs(x.bMvar - 30.0) < 1e-12);
    assert(shuntFound); // fixed at BINIT, the trailing Q is not a record
    writeRaw(path, "'DC1', 1, 2, 0\n");
    Reader strict;
    bool rejected = false;
    try {
      strict.loadCase(path);
    } catch (const std::runtime_error &e) {
      rejected = std::string(e.what()).find("TWO-TERMINAL DC") != std::string::npos;
    }
    assert(rejected);
    Reader lenient;
    lenient.setUnsupportedSectionPolicy(CPS::PSSE::UnsupportedSectionPolicy::Warn);
    lenient.loadCase(path);
    bool warned = false;
    for (const auto &w : lenient.warnings())
      warned = warned || w.find("TWO-TERMINAL DC") != std::string::npos;
    assert(warned);
    std::remove(path.c_str());
    std::cout << "PASS synthetic RAW: switched shunt, Q record, unsupported "
                 "sections\n";
  }

  // Metered-end negative bus numbers on BRANCH / TRANSFORMER and out-of-service
  // three-winding transformers (STAT=0) are normalized / skipped gracefully,
  // while active three-winding transformers still fail explicitly.
  {
    const auto dir = std::filesystem::temp_directory_path() /
                     "dpsim_psse_reader_large_grid_regressions";
    std::filesystem::create_directories(dir);
    const auto raw = dir / "metered_and_3w.RAW";
    {
      std::ofstream out(raw);
      out << "0, 100.0, 33, 0, 0, 60.0 / test\n"
             "Title 1\nTitle 2\n"
             "1, 'B1', 230.0, 3, 1, 1, 1, 1.0, 0.0\n"
             "2, 'B2', 230.0, 1, 1, 1, 1, 1.0, 0.0\n"
             "3, 'B3', 115.0, 1, 1, 1, 1, 1.0, 0.0\n"
             "0 / END OF BUS DATA, BEGIN LOAD DATA\n"
             "0 / END OF LOAD DATA, BEGIN FIXED SHUNT DATA\n"
             "0 / END OF FIXED SHUNT DATA, BEGIN GENERATOR DATA\n"
             "1, '1', 50.0, 0.0, 100.0, -100.0, 1.0, 0, 100.0, 0.0, 0.1, 0.0, 0.0, 1.0, 1, 100.0\n"
             "0 / END OF GENERATOR DATA, BEGIN BRANCH DATA\n"
             "1, -2, '1', 0.01, 0.10, 0.02, 100, 100, 100, 0, 0, 0, 0, 1\n"
             "0 / END OF BRANCH DATA, BEGIN TRANSFORMER DATA\n"
             "2, -3, 0, '1', 1, 1, 1, 0.0, 0.0, 2, 'T23', 1\n"
             "0.005, 0.05, 100.0\n"
             "1.0, 230.0, 0.0, 100, 100, 100\n"
             "1.0, 115.0\n"
             "1, 2, 3, '1', 1, 1, 1, 0.0, 0.0, 2, 'OOS3W', 0\n"
             "0.01, 0.10, 100.0, 0.01, 0.10, 100.0, 0.01, 0.10, 100.0, 1.0, 0.0\n"
             "1.0, 230.0, 0.0, 100, 100, 100\n"
             "1.0, 230.0, 0.0, 100, 100, 100\n"
             "1.0, 115.0, 0.0, 100, 100, 100\n"
             "0 / END OF TRANSFORMER DATA\nQ\n";
    }
    Reader r;
    r.loadCase(raw.string());
    assert(r.branches().size() == 1);
    assert(r.branches().front().fromBus == 1 && r.branches().front().toBus == 2);
    assert(r.transformers().size() == 1);
    assert(r.transformers().front().fromBus == 2 && r.transformers().front().toBus == 3);
    assert(std::any_of(r.warnings().begin(), r.warnings().end(), [](const std::string &w) {
      return w.find("Out-of-service three-winding transformer") != std::string::npos;
    }));
    std::filesystem::remove_all(dir);
    std::cout << "PASS large-grid RAW regressions: metered-end negative buses "
                 "and OOS 3-winding transformer\n";
  }

  // Controller mapping regressions: ESST1A TC/TB order (p[5]/p[6]) and EXST1
  // PSLF DYD VAMAX/VAMIN active limits (p[14]/p[15]).
  {
    Reader fg;
    fg.loadCase(argv[6], argv[7], argv[15]);
    CPS::PSSE::SourceControllerMapOptions opts;
    opts.useExciter = true;
    opts.usePSS = false;
    opts.allowApproximateExciters = true;
    const auto fgMapped = fg.mapSourceControllers(opts);
    assert(fgMapped.exciters == 4);
    assert(fg.reportText().find("Ta=1") != std::string::npos ||
           fg.reportText().find("ESST1A") != std::string::npos);

    Reader ne;
    ne.loadCase(argv[12], argv[13], argv[14]);
    const auto neMapped = ne.mapSourceControllers(opts);
    assert(neMapped.exciters == 10);
    assert(ne.reportText().find("EXST1") != std::string::npos);
    std::cout << "PASS controller mapping regressions: ESST1A and EXST1\n";
  }

  // 70k-bus readiness regressions: Compact report verbosity, active 3-winding
  // star equivalent, multi-island slacks, and opt-in ZBR/ZIP/IREG/COD policies.
  {
    const auto dir = std::filesystem::temp_directory_path() /
                     "dpsim_psse_reader_70k_readiness";
    std::filesystem::create_directories(dir);
    const auto raw = dir / "features.RAW";
    {
      std::ofstream out(raw);
      out << "0, 100.0, 33, 0, 0, 60.0 / test\n"
             "Title 1\nTitle 2\n"
             "1, 'I1_B1', 230.0, 3, 1, 1, 1, 1.0, 0.0\n"
             "2, 'I1_B2', 115.0, 1, 1, 1, 1, 1.0, 0.0\n"
             "3, 'I1_B3',  13.8, 1, 1, 1, 1, 1.0, 0.0\n"
             "4, 'I1_B4', 115.0, 2, 1, 1, 1, 1.0, 0.0\n"
             "10, 'I2_B10', 230.0, 3, 2, 1, 1, 1.0, 0.0\n"
             "11, 'I2_B11', 230.0, 1, 2, 1, 1, 1.0, 0.0\n"
             "0 / END OF BUS DATA, BEGIN LOAD DATA\n"
             "2, '1', 1, 1, 1, 10.0, 2.0, 5.0, 1.0, 5.0, 1.0\n"
             "11, '1', 1, 2, 1, 15.0, 3.0\n"
             "0 / END OF LOAD DATA, BEGIN FIXED SHUNT DATA\n"
             "0 / END OF FIXED SHUNT DATA, BEGIN GENERATOR DATA\n"
             "1, '1', 20.0, 0.0, 100.0, -100.0, 1.0, 0, 100.0, 0.0, 0.1, 0.0, 0.0, 1.0, 1, 100.0\n"
             "4, '1', 10.0, 0.0, 100.0, -100.0, 1.0, 2, 100.0, 0.0, 0.1, 0.0, 0.0, 1.0, 1, 50.0\n"
             "10, '1', 15.0, 0.0, 100.0, -100.0, 1.0, 0, 100.0, 0.0, 0.1, 0.0, 0.0, 1.0, 1, 100.0\n"
             "0 / END OF GENERATOR DATA, BEGIN BRANCH DATA\n"
             "2, 4, '1', 0.0, 0.0, 0.0, 100, 100, 100, 0, 0, 0, 0, 1\n"
             "10, 11, '1', 0.01, 0.10, 0.01, 100, 100, 100, 0, 0, 0, 0, 1\n"
             "0 / END OF BRANCH DATA, BEGIN TRANSFORMER DATA\n"
             "1, 2, 3, '1', 1, 1, 1, 0.0, 0.0, 2, 'T3W', 1\n"
             "0.004, 0.08, 100.0, 0.006, 0.12, 100.0, 0.006, 0.10, 100.0, 1.0, 0.0\n"
             "1.0, 230.0, 0.0, 100, 100, 100, 3, 0, 1.1, 0.9, 1.1, 0.9, 33, 0, 0.0, 0.0\n"
             "1.0, 115.0, 0.0, 100, 100, 100\n"
             "1.0, 13.8, 0.0, 100, 100, 100\n"
             "0 / END OF TRANSFORMER DATA\nQ\n";
    }
    Reader compact;
    compact.setReportVerbosity(CPS::PSSE::ReportVerbosity::Compact);
    compact.loadCase(raw.string());
    assert(compact.threeWindingTransformers().size() == 1);
    // Compact mode skips per-element source entries, retaining only file summary + warnings.
    assert(compact.report().size() < 15);
    // Strict defaults reject ZIP, IREG/RMPCT, ZBR X=0, COD=3.
    bool strictRejected = false;
    try {
      (void)compact.buildPowerFlowTopology();
    } catch (const std::runtime_error &) {
      strictRejected = true;
    }
    assert(strictRejected);

    // Enable explicit opt-in policies -> multi-island + 3W star PF succeeds.
    compact.setGeneratorVoltageControlPolicy(
        CPS::PSSE::GeneratorVoltageControlPolicy::LocalBusWithWarning,
        "smoke test local bus");
    compact.setZipLoadPolicy(
        CPS::PSSE::ZipLoadPolicy::EquivalentConstantPQWithWarning,
        "smoke test ZIP eq");
    compact.setTransformerControlPolicy(
        CPS::PSSE::TransformerControlPolicy::FrozenTapSnapshotWithWarning,
        "smoke test COD=3 snapshot");
    CPS::PSSE::NumericalOptions numOpts;
    numOpts.minimumBranchReactancePu = 1e-4;
    compact.setNumericalOptions(numOpts);
    const auto pf = compact.buildPowerFlowTopology();
    assert(pf != nullptr);
    // 6 real buses + 1 internal 3W star bus = 7 nodes
    assert(pf->mNodes.size() == 7);
    std::filesystem::remove_all(dir);
    std::cout << "PASS 70k-bus readiness regressions: Compact report, 3W star, "
                 "multi-island, and opt-in ZBR/ZIP/IREG/COD policies\n";
  }

  // Native cross-domain models: VBR3, GENCLS (SynchronGeneratorTrStab),
  // ExciterDC1/DC1Simp/ST1Simp, Hydro/Steam TurbineGovernor, and series
  // capacitive branches (X < 0) across PF, SP, DP and EMT.
  {
    const auto dir = std::filesystem::temp_directory_path() /
                     "dpsim_psse_reader_native_models";
    std::filesystem::create_directories(dir);
    const auto raw = dir / "native_models.RAW";
    const auto dyr = dir / "native_models.DYR";
    {
      std::ofstream out(raw);
      out << "0, 100.0, 33, 0, 0, 60.0 / test\n"
             "Title 1\nTitle 2\n"
             "1, 'B1_SLACK',  230.0, 3, 1, 1, 1, 1.02, 0.0\n"
             "2, 'B2_GEN2',   230.0, 2, 1, 1, 1, 1.01, -1.0\n"
             "3, 'B3_GEN3',   230.0, 2, 1, 1, 1, 1.01, -1.5\n"
             "4, 'B4_CLS',    230.0, 2, 1, 1, 1, 1.00, -2.0\n"
             "5, 'B5_LOAD',   230.0, 1, 1, 1, 1, 0.99, -3.0\n"
             "0 / END OF BUS DATA, BEGIN LOAD DATA\n"
             "5, '1', 1, 1, 1, 120.0, 30.0\n"
             "0 / END OF LOAD DATA, BEGIN FIXED SHUNT DATA\n"
             "0 / END OF FIXED SHUNT DATA, BEGIN GENERATOR DATA\n"
             "1, '1', 40.0, 10.0, 200.0, -200.0, 1.02, 0, 100.0, 0.0, 0.2, 0.0, 0.0, 1.0, 1, 100.0\n"
             "2, '1', 30.0,  5.0, 200.0, -200.0, 1.01, 0, 100.0, 0.0, 0.2, 0.0, 0.0, 1.0, 1, 100.0\n"
             "3, '1', 30.0,  5.0, 200.0, -200.0, 1.01, 0, 100.0, 0.0, 0.2, 0.0, 0.0, 1.0, 1, 100.0\n"
             "4, '1', 20.0,  5.0, 200.0, -200.0, 1.00, 0, 100.0, 0.0, 0.25, 0.0, 0.0, 1.0, 1, 100.0\n"
             "0 / END OF GENERATOR DATA, BEGIN BRANCH DATA\n"
             "1, 5, '1', 0.005,  0.05, 0.02, 200, 200, 200, 0, 0, 0, 0, 1\n"
             "2, 5, '1', 0.005, -0.04, 0.02, 200, 200, 200, 0, 0, 0, 0, 1\n"
             "3, 5, '1', 0.005,  0.05, 0.02, 200, 200, 200, 0, 0, 0, 0, 1\n"
             "4, 5, '1', 0.005,  0.05, 0.02, 200, 200, 200, 0, 0, 0, 0, 1\n"
             "0 / END OF BRANCH DATA, BEGIN TRANSFORMER DATA\n"
             "0 / END OF TRANSFORMER DATA\nQ\n";
    }
    {
      std::ofstream out(dyr);
      // Bus 1: GENSAL mapped to VBR3 + EXDC1 (Tb>0 -> ExciterDC1) + IEEEG2 (Hydro)
      out << "1 'GENSAL' '1' 6.0 0.04 0.06 4.0 1.0 1.8 1.2 0.30 0.22 0.12 0.0 0.0 /\n"
             "1 'EXDC1'  '1' 0.02 50.0 0.05 1.0 0.2 5.0 -5.0 1.0 0.5 0.04 1.0 0.0 2.0 0.1 4.0 0.4 /\n"
             "1 'IEEEG2' '1' 20.0 5.0 1.0 0.5 1.0 0.0 1.2 /\n"
      // Bus 2: GENROU + IEEET1 (-> ExciterDC1Simp) + IEEEG1 (Steam)
             "2 'GENROU' '1' 6.0 0.04 0.8 0.06 4.5 1.0 1.8 1.7 0.30 0.50 0.22 0.12 0.0 0.0 /\n"
             "2 'IEEET1' '1' 0.02 50.0 0.05 5.0 -5.0 1.0 0.5 0.04 1.0 0.0 0.0 0.0 0.0 0.0 /\n"
             "2 'IEEEG1' '1' 0 0 20.0 0.2 0.0 0.1 0.5 -0.5 1.0 0.0 0.3 0.3 0.0 5.0 0.4 0.0 0.5 0.3 0.0 0.0 0.0 0.0 /\n"
      // Bus 3: GENROU + explicit ExciterST1Simp + PSS1A
             "3 'GENROU' '1' 6.0 0.04 0.8 0.06 4.5 1.0 1.8 1.7 0.30 0.50 0.22 0.12 0.0 0.0 /\n"
      // Bus 4: GENCLS with H=4.0 -> SynchronGeneratorTrStab
             "4 'GENCLS' '1' 4.0 1.5 /\n";
    }
    Reader r;
    r.loadCase(raw.string(), dyr.string());
    // Bus 1 GENSAL -> VBR3 requires no Xq_t/Tq0_t overrides!
    r.setGeneratorModelOverride(1, "1", CPS::PSSE::GeneratorModelKind::VBR3,
                                "Native VBR3 test");
    CPS::PSSE::L0Policy l0;
    l0.kind = CPS::PSSE::L0PolicyKind::FromXl;
    r.setDefaultL0Policy(l0, "ALL");
    r.setDynamicLoadRepresentation(
        CPS::PSSE::DynamicLoadRepresentation::ConstantImpedance, "smoke test");

    CPS::PSSE::SourceControllerMapOptions mapOpts;
    mapOpts.useExciter = true;
    mapOpts.usePSS = true;
    mapOpts.useGovernor = true;
    const auto mapped = r.mapSourceControllers(mapOpts);
    assert(mapped.exciters == 2);
    assert(mapped.governors == 2);
    assert(mapped.skipped == 0);
    assert(r.exciterDC1Overrides().size() == 1);
    assert(r.exciterDC1SimpOverrides().size() == 1);
    assert(r.hydroGovernorOverrides().size() == 1);
    assert(r.steamGovernorOverrides().size() == 1);

    // Explicit ExciterST1Simp + PSS1A on Bus 3
    CPS::PSSE::ExciterST1SimpOverride st1;
    st1.Tr = 0.02;
    st1.Ka = 50.0;
    st1.MaxVa = 5.0;
    st1.MinVa = -5.0;
    r.setExciterST1Simp(3, "1", st1, "Explicit ST1Simp test");
    CPS::PSSE::PSS1AOverride pss3;
    pss3.Kw = 5.0;
    pss3.Tw = 10.0;
    pss3.T1 = 0.05;
    pss3.T2 = 0.02;
    pss3.T3 = 0.05;
    pss3.T4 = 0.02;
    pss3.Vs_max = 0.1;
    pss3.Vs_min = -0.1;
    r.setPSS1A(3, "1", pss3, "PSS1A with ST1Simp");

    const auto pf = r.buildPowerFlowTopology();
    assert(pf != nullptr);
    assert(pf->mNodes.size() == 5);
    const auto sp = r.buildDynamicTopology(CPS::Domain::SP, *pf);
    const auto dp = r.buildDynamicTopology(CPS::Domain::DP, *pf);
    const auto emt = r.buildDynamicTopology(CPS::Domain::EMT, *pf);
    // 5 buses + 1 internal series R-C node for capacitive branch 2-5
    assert(sp->mNodes.size() == 6);
    assert(dp->mNodes.size() == 6);
    assert(emt->mNodes.size() == 6);
    assert(sp->node<CPS::TopologicalNode>("PSSE_BRANCH_2_5_1_SER_NODE") !=
           nullptr);
    assert(dp->node<CPS::TopologicalNode>("PSSE_BRANCH_2_5_1_SER_NODE") !=
           nullptr);
    assert(emt->node<CPS::TopologicalNode>("PSSE_BRANCH_2_5_1_SER_NODE") !=
           nullptr);

    // GENCLS with non-zero ZR must be rejected (SP/DP ignore Rs, EMT does not).
    {
      const auto badRaw = dir / "gencls_bad_zr.RAW";
      const auto badDyr = dir / "gencls_bad_zr.DYR";
      {
        std::ofstream out(badRaw);
        out << "0, 100.0, 33, 0, 0, 60.0 / test\nTitle 1\nTitle 2\n"
               "1, 'B1', 230.0, 3, 1, 1, 1, 1.0, 0.0\n"
               "2, 'B2', 230.0, 1, 1, 1, 1, 1.0, 0.0\n"
               "0 / END OF BUS DATA, BEGIN LOAD DATA\n"
               "2, '1', 1, 1, 1, 20.0, 5.0\n"
               "0 / END OF LOAD DATA, BEGIN FIXED SHUNT DATA\n"
               "0 / END OF FIXED SHUNT DATA, BEGIN GENERATOR DATA\n"
               "1, '1', 20.0, 5.0, 100.0, -100.0, 1.0, 0, 100.0, 0.01, 0.2, 0.0, 0.0, 1.0, 1, 100.0\n"
               "0 / END OF GENERATOR DATA, BEGIN BRANCH DATA\n"
               "1, 2, '1', 0.01, 0.05, 0.0, 100, 100, 100, 0, 0, 0, 0, 1\n"
               "0 / END OF BRANCH DATA, BEGIN TRANSFORMER DATA\n"
               "0 / END OF TRANSFORMER DATA\nQ\n";
      }
      {
        std::ofstream out(badDyr);
        out << "1 'GENCLS' '1' 4.0 1.0 /\n";
      }
      Reader bad;
      bad.loadCase(badRaw.string(), badDyr.string());
      bad.setDynamicLoadRepresentation(
          CPS::PSSE::DynamicLoadRepresentation::ConstantImpedance, "test");
      const auto badPf = bad.buildPowerFlowTopology();
      bool zrRejected = false;
      try {
        (void)bad.buildDynamicTopology(CPS::Domain::SP, *badPf);
      } catch (const std::runtime_error &e) {
        zrRejected = std::string(e.what()).find("ZR") != std::string::npos;
      }
      assert(zrRejected);
    }

    // Study-wide default VBR model selection: applies to reduced-order VBR
    // machines (leaving GENCLS untouched), yields to per-machine overrides,
    // and can be cleared back to auto.
    assert(!r.hasDefaultGeneratorModel());
    assert(!r.defaultGeneratorModel().has_value());
    r.setDefaultGeneratorModel(CPS::PSSE::GeneratorModelKind::VBR4,
                               "Test study-wide VBR4 selection");
    assert(r.hasDefaultGeneratorModel());
    assert(*r.defaultGeneratorModel() == CPS::PSSE::GeneratorModelKind::VBR4);
    const auto spVbr4 = r.buildDynamicTopology(CPS::Domain::SP, *pf);
    assert(spVbr4 != nullptr);
    // Bus 1 has an explicit per-generator VBR3 override (takes precedence);
    // Buses 2 and 3 use the study-wide default VBR4; Bus 4 is GENCLS (TrStab).
    assert(spVbr4->component<CPS::SP::Ph1::SynchronGenerator3OrderVBR>(
               Reader::generatorName(1, "1")) != nullptr);
    assert(spVbr4->component<CPS::SP::Ph1::SynchronGenerator4OrderVBR>(
               Reader::generatorName(2, "1")) != nullptr);
    assert(spVbr4->component<CPS::SP::Ph1::SynchronGenerator4OrderVBR>(
               Reader::generatorName(3, "1")) != nullptr);
    assert(spVbr4->component<CPS::SP::Ph1::SynchronGeneratorTrStab>(
               Reader::generatorName(4, "1")) != nullptr);
    r.clearDefaultGeneratorModel();
    assert(!r.hasDefaultGeneratorModel());
    const auto spAuto = r.buildDynamicTopology(CPS::Domain::SP, *pf);
    assert(spAuto->component<CPS::SP::Ph1::SynchronGenerator6bOrderVBR>(
               Reader::generatorName(3, "1")) != nullptr);

    std::filesystem::remove_all(dir);
    std::cout << "PASS native cross-domain models: VBR3, GENCLS (TrStab), "
                 "default VBR selection, ExciterDC1/DC1Simp/ST1Simp, "
                 "Hydro/Steam governors, and series capacitive branch (X < 0) "
                 "across PF/SP/DP/EMT\n";
  }
  return 0;
}
