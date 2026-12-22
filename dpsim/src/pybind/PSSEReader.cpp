/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *********************************************************************************/

#include <DPsim.h>
#include <dpsim-models/PSSE/Reader.h>
#include <dpsim/pybind/PSSEReader.h>

namespace py = pybind11;
using namespace pybind11::literals;

/// Python bindings of the native PSS/E RAW/DYR/DYD Reader (CPS::PSSE::Reader)
/// and of its parsed record types. Must be called after the LogLevel enum has
/// been registered on the module.
void addPSSEReader(py::module_ m) {
  py::class_<CPS::PSSE::BusData>(m, "PSSEBusData")
      .def_readonly("number", &CPS::PSSE::BusData::number)
      .def_readonly("name", &CPS::PSSE::BusData::name)
      .def_readonly("base_kv", &CPS::PSSE::BusData::baseKV)
      .def_readonly("type", &CPS::PSSE::BusData::type)
      .def_readonly("area", &CPS::PSSE::BusData::area)
      .def_readonly("zone", &CPS::PSSE::BusData::zone)
      .def_readonly("owner", &CPS::PSSE::BusData::owner)
      .def_readonly("vm_pu", &CPS::PSSE::BusData::vmPu)
      .def_readonly("va_deg", &CPS::PSSE::BusData::vaDeg);

  py::class_<CPS::PSSE::LoadData>(m, "PSSELoadData")
      .def_readonly("bus", &CPS::PSSE::LoadData::bus)
      .def_readonly("id", &CPS::PSSE::LoadData::id)
      .def_readonly("status", &CPS::PSSE::LoadData::status)
      .def_readonly("p_mw", &CPS::PSSE::LoadData::pMW)
      .def_readonly("q_mvar", &CPS::PSSE::LoadData::qMvar)
      .def_readonly("ip_mw", &CPS::PSSE::LoadData::ipMW)
      .def_readonly("iq_mvar", &CPS::PSSE::LoadData::iqMvar)
      .def_readonly("yp_mw", &CPS::PSSE::LoadData::ypMW)
      .def_readonly("yq_mvar", &CPS::PSSE::LoadData::yqMvar);

  py::class_<CPS::PSSE::FixedShuntData>(m, "PSSEFixedShuntData")
      .def_readonly("bus", &CPS::PSSE::FixedShuntData::bus)
      .def_readonly("id", &CPS::PSSE::FixedShuntData::id)
      .def_readonly("status", &CPS::PSSE::FixedShuntData::status)
      .def_readonly("g_mw", &CPS::PSSE::FixedShuntData::gMW)
      .def_readonly("b_mvar", &CPS::PSSE::FixedShuntData::bMvar);

  py::class_<CPS::PSSE::GeneratorData>(m, "PSSEGeneratorData")
      .def_readonly("bus", &CPS::PSSE::GeneratorData::bus)
      .def_readonly("id", &CPS::PSSE::GeneratorData::id)
      .def_readonly("p_mw", &CPS::PSSE::GeneratorData::pMW)
      .def_readonly("q_mvar", &CPS::PSSE::GeneratorData::qMvar)
      .def_readonly("qmax_mvar", &CPS::PSSE::GeneratorData::qmaxMvar)
      .def_readonly("qmin_mvar", &CPS::PSSE::GeneratorData::qminMvar)
      .def_readonly("vs_pu", &CPS::PSSE::GeneratorData::vsPu)
      .def_readonly("regulated_bus", &CPS::PSSE::GeneratorData::regulatedBus)
      .def_readonly("mbase_mva", &CPS::PSSE::GeneratorData::mbaseMVA)
      .def_readonly("zr_pu", &CPS::PSSE::GeneratorData::zrPu)
      .def_readonly("zx_pu", &CPS::PSSE::GeneratorData::zxPu)
      .def_readonly("rt_pu", &CPS::PSSE::GeneratorData::rtPu)
      .def_readonly("xt_pu", &CPS::PSSE::GeneratorData::xtPu)
      .def_readonly("gtap", &CPS::PSSE::GeneratorData::generatorTapRatio)
      .def_readonly("rmpct_percent",
                    &CPS::PSSE::GeneratorData::reactiveParticipationPercent)
      .def_readonly("status", &CPS::PSSE::GeneratorData::status)
      .def_readonly("source_line", &CPS::PSSE::GeneratorData::sourceLine)
      .def_property_readonly(
          "pmax_mw",
          [](const CPS::PSSE::GeneratorData &g) -> py::object {
            return g.pmaxMW ? py::cast(*g.pmaxMW) : py::none();
          })
      .def_property_readonly(
          "pmin_mw", [](const CPS::PSSE::GeneratorData &g) -> py::object {
            return g.pminMW ? py::cast(*g.pminMW) : py::none();
          });

  py::class_<CPS::PSSE::BranchData>(m, "PSSEBranchData")
      .def_readonly("from_bus", &CPS::PSSE::BranchData::fromBus)
      .def_readonly("to_bus", &CPS::PSSE::BranchData::toBus)
      .def_readonly("id", &CPS::PSSE::BranchData::id)
      .def_readonly("r_pu", &CPS::PSSE::BranchData::rPu)
      .def_readonly("x_pu", &CPS::PSSE::BranchData::xPu)
      .def_readonly("b_pu", &CPS::PSSE::BranchData::bPu)
      .def_readonly("gi_pu", &CPS::PSSE::BranchData::giPu)
      .def_readonly("bi_pu", &CPS::PSSE::BranchData::biPu)
      .def_readonly("gj_pu", &CPS::PSSE::BranchData::gjPu)
      .def_readonly("bj_pu", &CPS::PSSE::BranchData::bjPu)
      .def_readonly("status", &CPS::PSSE::BranchData::status)
      .def_readonly("rate_a_mva", &CPS::PSSE::BranchData::rateAMVA)
      .def_readonly("rate_b_mva", &CPS::PSSE::BranchData::rateBMVA)
      .def_readonly("rate_c_mva", &CPS::PSSE::BranchData::rateCMVA);

  py::class_<CPS::PSSE::TransformerData>(m, "PSSETransformerData")
      .def_readonly("from_bus", &CPS::PSSE::TransformerData::fromBus)
      .def_readonly("to_bus", &CPS::PSSE::TransformerData::toBus)
      .def_readonly("third_bus", &CPS::PSSE::TransformerData::thirdBus)
      .def_readonly("id", &CPS::PSSE::TransformerData::id)
      .def_readonly("cw", &CPS::PSSE::TransformerData::cw)
      .def_readonly("cz", &CPS::PSSE::TransformerData::cz)
      .def_readonly("cm", &CPS::PSSE::TransformerData::cm)
      .def_readonly("mag1_pu", &CPS::PSSE::TransformerData::mag1Pu)
      .def_readonly("mag2_pu", &CPS::PSSE::TransformerData::mag2Pu)
      .def_readonly("status", &CPS::PSSE::TransformerData::status)
      .def_readonly("r_pu", &CPS::PSSE::TransformerData::rPu)
      .def_readonly("x_pu", &CPS::PSSE::TransformerData::xPu)
      .def_readonly("impedance_base_mva",
                    &CPS::PSSE::TransformerData::impedanceBaseMVA)
      .def_readonly("winding1_pu", &CPS::PSSE::TransformerData::winding1Pu)
      .def_readonly("nominal1_kv", &CPS::PSSE::TransformerData::nominal1KV)
      .def_readonly("angle1_deg", &CPS::PSSE::TransformerData::angle1Deg)
      .def_readonly("winding2_pu", &CPS::PSSE::TransformerData::winding2Pu)
      .def_readonly("nominal2_kv", &CPS::PSSE::TransformerData::nominal2KV)
      .def_readonly("angle2_deg", &CPS::PSSE::TransformerData::angle2Deg)
      .def_readonly("winding1_control_code",
                    &CPS::PSSE::TransformerData::winding1ControlCode)
      .def_readonly("winding1_control_bus",
                    &CPS::PSSE::TransformerData::winding1ControlBus)
      .def_readonly("winding1_tap_correction_table",
                    &CPS::PSSE::TransformerData::winding1TapCorrectionTable)
      .def_readonly("winding1_load_drop_r",
                    &CPS::PSSE::TransformerData::winding1LoadDropR)
      .def_readonly("winding1_load_drop_x",
                    &CPS::PSSE::TransformerData::winding1LoadDropX)
      .def_readonly("rate_a1_mva", &CPS::PSSE::TransformerData::rateA1MVA)
      .def_readonly("rate_b1_mva", &CPS::PSSE::TransformerData::rateB1MVA)
      .def_readonly("rate_c1_mva", &CPS::PSSE::TransformerData::rateC1MVA)
      .def_readonly("rate_a2_mva", &CPS::PSSE::TransformerData::rateA2MVA)
      .def_readonly("rate_b2_mva", &CPS::PSSE::TransformerData::rateB2MVA)
      .def_readonly("rate_c2_mva", &CPS::PSSE::TransformerData::rateC2MVA);

  py::class_<CPS::PSSE::ThreeWindingTransformerData>(
      m, "PSSEThreeWindingTransformerData")
      .def_readonly("from_bus", &CPS::PSSE::ThreeWindingTransformerData::fromBus)
      .def_readonly("to_bus", &CPS::PSSE::ThreeWindingTransformerData::toBus)
      .def_readonly("third_bus",
                    &CPS::PSSE::ThreeWindingTransformerData::thirdBus)
      .def_readonly("id", &CPS::PSSE::ThreeWindingTransformerData::id)
      .def_readonly("name", &CPS::PSSE::ThreeWindingTransformerData::name)
      .def_readonly("cw", &CPS::PSSE::ThreeWindingTransformerData::cw)
      .def_readonly("cz", &CPS::PSSE::ThreeWindingTransformerData::cz)
      .def_readonly("cm", &CPS::PSSE::ThreeWindingTransformerData::cm)
      .def_readonly("status", &CPS::PSSE::ThreeWindingTransformerData::status)
      .def_readonly("r12_pu", &CPS::PSSE::ThreeWindingTransformerData::r12Pu)
      .def_readonly("x12_pu", &CPS::PSSE::ThreeWindingTransformerData::x12Pu)
      .def_readonly("r23_pu", &CPS::PSSE::ThreeWindingTransformerData::r23Pu)
      .def_readonly("x23_pu", &CPS::PSSE::ThreeWindingTransformerData::x23Pu)
      .def_readonly("r31_pu", &CPS::PSSE::ThreeWindingTransformerData::r31Pu)
      .def_readonly("x31_pu", &CPS::PSSE::ThreeWindingTransformerData::x31Pu)
      .def_readonly("vm_star_pu",
                    &CPS::PSSE::ThreeWindingTransformerData::vmStarPu)
      .def_readonly("an_star_deg",
                    &CPS::PSSE::ThreeWindingTransformerData::anStarDeg);

  py::class_<CPS::PSSE::DynamicModelData>(m, "PSSEDynamicModelData")
      .def_readonly("bus", &CPS::PSSE::DynamicModelData::bus)
      .def_readonly("model", &CPS::PSSE::DynamicModelData::model)
      .def_readonly("id", &CPS::PSSE::DynamicModelData::id)
      .def_readonly("parameters", &CPS::PSSE::DynamicModelData::parameters)
      .def_readonly("source_line", &CPS::PSSE::DynamicModelData::sourceLine);
  // Backward-compatible alias for the original v3.3 misspelling.
  m.attr("PSSDynamicModelData") = m.attr("PSSEDynamicModelData");

  py::class_<CPS::PSSE::DydModelData>(m, "PSLFDydModelData")
      .def_readonly("bus", &CPS::PSSE::DydModelData::bus)
      .def_readonly("model", &CPS::PSSE::DydModelData::model)
      .def_readonly("machine_name", &CPS::PSSE::DydModelData::machineName)
      .def_readonly("id", &CPS::PSSE::DydModelData::id)
      .def_readonly("model_base_mva", &CPS::PSSE::DydModelData::modelBaseMVA)
      .def_readonly("parameters", &CPS::PSSE::DydModelData::parameters)
      .def_readonly("in_service", &CPS::PSSE::DydModelData::inService)
      .def_readonly("source_section", &CPS::PSSE::DydModelData::sourceSection)
      .def_readonly("source_line", &CPS::PSSE::DydModelData::sourceLine);

  py::class_<CPS::PSSE::DyrLoadModelData>(m, "PSSEDyrLoadModelData")
      .def_readonly("bus", &CPS::PSSE::DyrLoadModelData::bus)
      .def_readonly("model", &CPS::PSSE::DyrLoadModelData::model)
      .def_readonly("id", &CPS::PSSE::DyrLoadModelData::id)
      .def_readonly("parameters", &CPS::PSSE::DyrLoadModelData::parameters)
      .def_readonly("in_service", &CPS::PSSE::DyrLoadModelData::inService)
      .def_readonly("source_line", &CPS::PSSE::DyrLoadModelData::sourceLine);

  py::class_<CPS::PSSE::DydLoadModelData>(m, "PSSEDydLoadModelData")
      .def_readonly("bus", &CPS::PSSE::DydLoadModelData::bus)
      .def_readonly("model", &CPS::PSSE::DydLoadModelData::model)
      .def_readonly("load_name", &CPS::PSSE::DydLoadModelData::loadName)
      .def_readonly("id", &CPS::PSSE::DydLoadModelData::id)
      .def_readonly("model_base_mva",
                    &CPS::PSSE::DydLoadModelData::modelBaseMVA)
      .def_readonly("parameters", &CPS::PSSE::DydLoadModelData::parameters)
      .def_readonly("in_service", &CPS::PSSE::DydLoadModelData::inService)
      .def_readonly("source_line", &CPS::PSSE::DydLoadModelData::sourceLine);

  py::class_<CPS::PSSE::ResolvedDynamicModelData>(
      m, "PSSEResolvedDynamicModelData")
      .def_readonly("bus", &CPS::PSSE::ResolvedDynamicModelData::bus)
      .def_readonly("model", &CPS::PSSE::ResolvedDynamicModelData::model)
      .def_readonly("id", &CPS::PSSE::ResolvedDynamicModelData::id)
      .def_readonly("parameters",
                    &CPS::PSSE::ResolvedDynamicModelData::parameters)
      .def_readonly("source", &CPS::PSSE::ResolvedDynamicModelData::source)
      .def_readonly("source_line",
                    &CPS::PSSE::ResolvedDynamicModelData::sourceLine)
      .def_readonly("model_base_mva",
                    &CPS::PSSE::ResolvedDynamicModelData::modelBaseMVA);

  py::enum_<CPS::PSSE::L0PolicyKind>(m, "PSSEL0PolicyKind")
      .value("Unspecified", CPS::PSSE::L0PolicyKind::Unspecified)
      .value("Zero", CPS::PSSE::L0PolicyKind::Zero)
      .value("FromXl", CPS::PSSE::L0PolicyKind::FromXl)
      .value("Fixed", CPS::PSSE::L0PolicyKind::Fixed);

  py::enum_<CPS::PSSE::MachineSaturationPolicy>(m,
                                                "PSSEMachineSaturationPolicy")
      .value("RejectNonZero", CPS::PSSE::MachineSaturationPolicy::RejectNonZero)
      .value("IgnoreWithWarning",
             CPS::PSSE::MachineSaturationPolicy::IgnoreWithWarning);

  py::enum_<CPS::PSSE::GeneratorRepresentation>(m,
                                                "PSSEGeneratorRepresentation")
      .value("DynamicMachine",
             CPS::PSSE::GeneratorRepresentation::DynamicMachine)
      .value("NetworkInjection",
             CPS::PSSE::GeneratorRepresentation::NetworkInjection)
      .value("Ignore", CPS::PSSE::GeneratorRepresentation::Ignore);

  py::enum_<CPS::PSSE::GeneratorModelKind>(m, "PSSEGeneratorModelKind")
      .value("VBR3", CPS::PSSE::GeneratorModelKind::VBR3)
      .value("VBR4", CPS::PSSE::GeneratorModelKind::VBR4)
      .value("VBR5", CPS::PSSE::GeneratorModelKind::VBR5)
      .value("VBR6a", CPS::PSSE::GeneratorModelKind::VBR6a)
      .value("VBR6b", CPS::PSSE::GeneratorModelKind::VBR6b);

  py::enum_<CPS::PSSE::DynamicLoadRepresentation>(
      m, "PSSEDynamicLoadRepresentation")
      .value("Unspecified", CPS::PSSE::DynamicLoadRepresentation::Unspecified)
      .value("ConstantPower",
             CPS::PSSE::DynamicLoadRepresentation::ConstantPower)
      .value("ConstantImpedance",
             CPS::PSSE::DynamicLoadRepresentation::ConstantImpedance);

  py::enum_<CPS::PSSE::UnsupportedSectionPolicy>(m,
                                                 "PSSEUnsupportedSectionPolicy")
      .value("Error", CPS::PSSE::UnsupportedSectionPolicy::Error)
      .value("Warn", CPS::PSSE::UnsupportedSectionPolicy::Warn);

  py::enum_<CPS::PSSE::ReportVerbosity>(m, "PSSEReportVerbosity")
      .value("Full", CPS::PSSE::ReportVerbosity::Full)
      .value("Compact", CPS::PSSE::ReportVerbosity::Compact);

  py::enum_<CPS::PSSE::ThreeWindingTransformerPolicy>(
      m, "PSSEThreeWindingTransformerPolicy")
      .value("StarEquivalent",
             CPS::PSSE::ThreeWindingTransformerPolicy::StarEquivalent)
      .value("Reject", CPS::PSSE::ThreeWindingTransformerPolicy::Reject);

  py::enum_<CPS::PSSE::TransformerControlPolicy>(m,
                                                 "PSSETransformerControlPolicy")
      .value("Strict", CPS::PSSE::TransformerControlPolicy::Strict)
      .value(
          "FrozenTapSnapshotWithWarning",
          CPS::PSSE::TransformerControlPolicy::FrozenTapSnapshotWithWarning);

  py::enum_<CPS::PSSE::GeneratorVoltageControlPolicy>(
      m, "PSSEGeneratorVoltageControlPolicy")
      .value("Strict", CPS::PSSE::GeneratorVoltageControlPolicy::Strict)
      .value("LocalBusWithWarning",
             CPS::PSSE::GeneratorVoltageControlPolicy::LocalBusWithWarning);

  py::enum_<CPS::PSSE::ZipLoadPolicy>(m, "PSSEZipLoadPolicy")
      .value("Reject", CPS::PSSE::ZipLoadPolicy::Reject)
      .value("EquivalentConstantPQWithWarning",
             CPS::PSSE::ZipLoadPolicy::EquivalentConstantPQWithWarning);

  py::class_<CPS::PSSE::SourceControllerMapOptions>(
      m, "PSSESourceControllerMapOptions")
      .def(py::init<>())
      .def_readwrite("use_exciter",
                     &CPS::PSSE::SourceControllerMapOptions::useExciter)
      .def_readwrite("use_pss", &CPS::PSSE::SourceControllerMapOptions::usePSS)
      .def_readwrite("use_governor",
                     &CPS::PSSE::SourceControllerMapOptions::useGovernor)
      .def_readwrite("simple_exciter_tr",
                     &CPS::PSSE::SourceControllerMapOptions::simpleExciterTr)
      .def_readwrite(
          "allow_approximate_exciters",
          &CPS::PSSE::SourceControllerMapOptions::allowApproximateExciters);

  py::class_<CPS::PSSE::SourceControllerMapSummary>(
      m, "PSSESourceControllerMapSummary")
      .def_readonly("exciters",
                    &CPS::PSSE::SourceControllerMapSummary::exciters)
      .def_readonly("stabilizers",
                    &CPS::PSSE::SourceControllerMapSummary::stabilizers)
      .def_readonly("governors",
                    &CPS::PSSE::SourceControllerMapSummary::governors)
      .def_readonly("skipped", &CPS::PSSE::SourceControllerMapSummary::skipped);

  py::enum_<CPS::PSSE::TransformerReferenceWinding>(
      m, "PSSETransformerReferenceWinding")
      .value("Winding1", CPS::PSSE::TransformerReferenceWinding::Winding1)
      .value("Winding2", CPS::PSSE::TransformerReferenceWinding::Winding2);

  py::enum_<CPS::PSSE::TransformerReferencePolicy>(
      m, "PSSETransformerReferencePolicy")
      .value("HigherVoltage",
             CPS::PSSE::TransformerReferencePolicy::HigherVoltage)
      .value("Winding1", CPS::PSSE::TransformerReferencePolicy::Winding1)
      .value("Winding2", CPS::PSSE::TransformerReferencePolicy::Winding2);

  py::class_<CPS::PSSE::L0Policy>(m, "PSSEL0Policy")
      .def(py::init<>())
      .def_readwrite("kind", &CPS::PSSE::L0Policy::kind)
      .def_readwrite("fixed_value_pu", &CPS::PSSE::L0Policy::fixedValuePu);

  py::class_<CPS::PSSE::NumericalOptions>(m, "PSSENumericalOptions")
      .def(py::init<>())
      .def_property(
          "minimum_line_resistance_pu",
          [](const CPS::PSSE::NumericalOptions &o) -> py::object {
            return o.minimumLineResistancePu
                       ? py::cast(*o.minimumLineResistancePu)
                       : py::none();
          },
          [](CPS::PSSE::NumericalOptions &o, py::object v) {
            if (v.is_none())
              o.minimumLineResistancePu.reset();
            else
              o.minimumLineResistancePu = v.cast<double>();
          })
      .def_property(
          "minimum_branch_reactance_pu",
          [](const CPS::PSSE::NumericalOptions &o) -> py::object {
            return o.minimumBranchReactancePu
                       ? py::cast(*o.minimumBranchReactancePu)
                       : py::none();
          },
          [](CPS::PSSE::NumericalOptions &o, py::object v) {
            if (v.is_none())
              o.minimumBranchReactancePu.reset();
            else
              o.minimumBranchReactancePu = v.cast<double>();
          })
      .def_property(
          "line_capacitance_f",
          [](const CPS::PSSE::NumericalOptions &o) -> py::object {
            return o.lineCapacitanceF ? py::cast(*o.lineCapacitanceF)
                                      : py::none();
          },
          [](CPS::PSSE::NumericalOptions &o, py::object v) {
            if (v.is_none())
              o.lineCapacitanceF.reset();
            else
              o.lineCapacitanceF = v.cast<double>();
          })
      .def_property(
          "line_shunt_conductance_s",
          [](const CPS::PSSE::NumericalOptions &o) -> py::object {
            return o.lineShuntConductanceS ? py::cast(*o.lineShuntConductanceS)
                                           : py::none();
          },
          [](CPS::PSSE::NumericalOptions &o, py::object v) {
            if (v.is_none())
              o.lineShuntConductanceS.reset();
            else
              o.lineShuntConductanceS = v.cast<double>();
          })
      .def_property(
          "fixed_shunt_conductance_s",
          [](const CPS::PSSE::NumericalOptions &o) -> py::object {
            return o.fixedShuntConductanceS
                       ? py::cast(*o.fixedShuntConductanceS)
                       : py::none();
          },
          [](CPS::PSSE::NumericalOptions &o, py::object v) {
            if (v.is_none())
              o.fixedShuntConductanceS.reset();
            else
              o.fixedShuntConductanceS = v.cast<double>();
          });

  py::class_<CPS::PSSE::ControllerNumericalOptions>(
      m, "PSSEControllerNumericalOptions")
      .def(py::init<>())
      .def_property(
          "minimum_exciter_te_s",
          [](const CPS::PSSE::ControllerNumericalOptions &o) -> py::object {
            return o.minimumExciterTeS ? py::cast(*o.minimumExciterTeS)
                                       : py::none();
          },
          [](CPS::PSSE::ControllerNumericalOptions &o, py::object v) {
            if (v.is_none())
              o.minimumExciterTeS.reset();
            else
              o.minimumExciterTeS = v.cast<double>();
          });

  py::class_<CPS::PSSE::ExciterStaticOverride>(m, "PSSEExciterStaticOverride")
      .def(py::init<>())
      .def_readwrite("Tr", &CPS::PSSE::ExciterStaticOverride::Tr)
      .def_readwrite("Ta", &CPS::PSSE::ExciterStaticOverride::Ta)
      .def_readwrite("Tb", &CPS::PSSE::ExciterStaticOverride::Tb)
      .def_readwrite("Te", &CPS::PSSE::ExciterStaticOverride::Te)
      .def_readwrite("Ka", &CPS::PSSE::ExciterStaticOverride::Ka)
      .def_readwrite("MaxEfd", &CPS::PSSE::ExciterStaticOverride::MaxEfd)
      .def_readwrite("MinEfd", &CPS::PSSE::ExciterStaticOverride::MinEfd)
      .def_readwrite("Kbc", &CPS::PSSE::ExciterStaticOverride::Kbc);

  py::class_<CPS::PSSE::ExciterDC1Override>(m, "PSSEExciterDC1Override")
      .def(py::init<>())
      .def_readwrite("Tr", &CPS::PSSE::ExciterDC1Override::Tr)
      .def_readwrite("Ta", &CPS::PSSE::ExciterDC1Override::Ta)
      .def_readwrite("Tb", &CPS::PSSE::ExciterDC1Override::Tb)
      .def_readwrite("Tc", &CPS::PSSE::ExciterDC1Override::Tc)
      .def_readwrite("Tef", &CPS::PSSE::ExciterDC1Override::Tef)
      .def_readwrite("Tf", &CPS::PSSE::ExciterDC1Override::Tf)
      .def_readwrite("Ka", &CPS::PSSE::ExciterDC1Override::Ka)
      .def_readwrite("Kef", &CPS::PSSE::ExciterDC1Override::Kef)
      .def_readwrite("Kf", &CPS::PSSE::ExciterDC1Override::Kf)
      .def_readwrite("Aef", &CPS::PSSE::ExciterDC1Override::Aef)
      .def_readwrite("Bef", &CPS::PSSE::ExciterDC1Override::Bef)
      .def_readwrite("MaxVa", &CPS::PSSE::ExciterDC1Override::MaxVa)
      .def_readwrite("MinVa", &CPS::PSSE::ExciterDC1Override::MinVa);

  py::class_<CPS::PSSE::ExciterDC1SimpOverride>(m, "PSSEExciterDC1SimpOverride")
      .def(py::init<>())
      .def_readwrite("Tr", &CPS::PSSE::ExciterDC1SimpOverride::Tr)
      .def_readwrite("Ta", &CPS::PSSE::ExciterDC1SimpOverride::Ta)
      .def_readwrite("Tef", &CPS::PSSE::ExciterDC1SimpOverride::Tef)
      .def_readwrite("Tf", &CPS::PSSE::ExciterDC1SimpOverride::Tf)
      .def_readwrite("Ka", &CPS::PSSE::ExciterDC1SimpOverride::Ka)
      .def_readwrite("Kef", &CPS::PSSE::ExciterDC1SimpOverride::Kef)
      .def_readwrite("Kf", &CPS::PSSE::ExciterDC1SimpOverride::Kf)
      .def_readwrite("Aef", &CPS::PSSE::ExciterDC1SimpOverride::Aef)
      .def_readwrite("Bef", &CPS::PSSE::ExciterDC1SimpOverride::Bef)
      .def_readwrite("MaxVa", &CPS::PSSE::ExciterDC1SimpOverride::MaxVa)
      .def_readwrite("MinVa", &CPS::PSSE::ExciterDC1SimpOverride::MinVa);

  py::class_<CPS::PSSE::ExciterST1SimpOverride>(m, "PSSEExciterST1SimpOverride")
      .def(py::init<>())
      .def_readwrite("Tr", &CPS::PSSE::ExciterST1SimpOverride::Tr)
      .def_readwrite("Ka", &CPS::PSSE::ExciterST1SimpOverride::Ka)
      .def_readwrite("MaxVa", &CPS::PSSE::ExciterST1SimpOverride::MaxVa)
      .def_readwrite("MinVa", &CPS::PSSE::ExciterST1SimpOverride::MinVa);

  py::class_<CPS::PSSE::PSS1AOverride>(m, "PSSEPSS1AOverride")
      .def(py::init<>())
      .def_readwrite("Kp", &CPS::PSSE::PSS1AOverride::Kp)
      .def_readwrite("Kv", &CPS::PSSE::PSS1AOverride::Kv)
      .def_readwrite("Kw", &CPS::PSSE::PSS1AOverride::Kw)
      .def_readwrite("T1", &CPS::PSSE::PSS1AOverride::T1)
      .def_readwrite("T2", &CPS::PSSE::PSS1AOverride::T2)
      .def_readwrite("T3", &CPS::PSSE::PSS1AOverride::T3)
      .def_readwrite("T4", &CPS::PSSE::PSS1AOverride::T4)
      .def_readwrite("Vs_max", &CPS::PSSE::PSS1AOverride::Vs_max)
      .def_readwrite("Vs_min", &CPS::PSSE::PSS1AOverride::Vs_min)
      .def_readwrite("Tw", &CPS::PSSE::PSS1AOverride::Tw);

  py::class_<CPS::PSSE::GovernorType1Override>(m, "PSSEGovernorType1Override")
      .def(py::init<>())
      .def_readwrite("T3", &CPS::PSSE::GovernorType1Override::T3)
      .def_readwrite("T4", &CPS::PSSE::GovernorType1Override::T4)
      .def_readwrite("T5", &CPS::PSSE::GovernorType1Override::T5)
      .def_readwrite("Tc", &CPS::PSSE::GovernorType1Override::Tc)
      .def_readwrite("Ts", &CPS::PSSE::GovernorType1Override::Ts)
      .def_readwrite("R", &CPS::PSSE::GovernorType1Override::R)
      .def_readwrite("Tmin", &CPS::PSSE::GovernorType1Override::Tmin)
      .def_readwrite("Tmax", &CPS::PSSE::GovernorType1Override::Tmax)
      .def_readwrite("OmRef", &CPS::PSSE::GovernorType1Override::OmRef);

  py::class_<CPS::PSSE::HydroTurbineGovernorOverride>(
      m, "PSSEHydroTurbineGovernorOverride")
      .def(py::init<>())
      .def_readwrite("R", &CPS::PSSE::HydroTurbineGovernorOverride::R)
      .def_readwrite("T1", &CPS::PSSE::HydroTurbineGovernorOverride::T1)
      .def_readwrite("T2", &CPS::PSSE::HydroTurbineGovernorOverride::T2)
      .def_readwrite("T3", &CPS::PSSE::HydroTurbineGovernorOverride::T3)
      .def_readwrite("Pmax", &CPS::PSSE::HydroTurbineGovernorOverride::Pmax)
      .def_readwrite("Pmin", &CPS::PSSE::HydroTurbineGovernorOverride::Pmin)
      .def_readwrite("OmRef", &CPS::PSSE::HydroTurbineGovernorOverride::OmRef)
      .def_readwrite("Tw", &CPS::PSSE::HydroTurbineGovernorOverride::Tw);

  py::class_<CPS::PSSE::SteamTurbineGovernorOverride>(
      m, "PSSESteamTurbineGovernorOverride")
      .def(py::init<>())
      .def_readwrite("R", &CPS::PSSE::SteamTurbineGovernorOverride::R)
      .def_readwrite("T1", &CPS::PSSE::SteamTurbineGovernorOverride::T1)
      .def_readwrite("T2", &CPS::PSSE::SteamTurbineGovernorOverride::T2)
      .def_readwrite("T3", &CPS::PSSE::SteamTurbineGovernorOverride::T3)
      .def_readwrite("dPmax", &CPS::PSSE::SteamTurbineGovernorOverride::dPmax)
      .def_readwrite("dPmin", &CPS::PSSE::SteamTurbineGovernorOverride::dPmin)
      .def_readwrite("Pmax", &CPS::PSSE::SteamTurbineGovernorOverride::Pmax)
      .def_readwrite("Pmin", &CPS::PSSE::SteamTurbineGovernorOverride::Pmin)
      .def_readwrite("OmRef", &CPS::PSSE::SteamTurbineGovernorOverride::OmRef)
      .def_readwrite("Kbc", &CPS::PSSE::SteamTurbineGovernorOverride::Kbc)
      .def_readwrite("Fhp", &CPS::PSSE::SteamTurbineGovernorOverride::Fhp)
      .def_readwrite("Fip", &CPS::PSSE::SteamTurbineGovernorOverride::Fip)
      .def_readwrite("Flp", &CPS::PSSE::SteamTurbineGovernorOverride::Flp)
      .def_readwrite("Tch", &CPS::PSSE::SteamTurbineGovernorOverride::Tch)
      .def_readwrite("Trh", &CPS::PSSE::SteamTurbineGovernorOverride::Trh)
      .def_readwrite("Tco", &CPS::PSSE::SteamTurbineGovernorOverride::Tco);

  py::class_<CPS::PSSE::ReaderReportEntry>(m, "PSSEReaderReportEntry")
      .def_readonly("category", &CPS::PSSE::ReaderReportEntry::category)
      .def_readonly("bus", &CPS::PSSE::ReaderReportEntry::bus)
      .def_readonly("element_id", &CPS::PSSE::ReaderReportEntry::elementId)
      .def_readonly("parameter", &CPS::PSSE::ReaderReportEntry::parameter)
      .def_readonly("value", &CPS::PSSE::ReaderReportEntry::value)
      .def_readonly("origin", &CPS::PSSE::ReaderReportEntry::origin)
      .def_readonly("source_file", &CPS::PSSE::ReaderReportEntry::sourceFile)
      .def_readonly("source_line", &CPS::PSSE::ReaderReportEntry::sourceLine)
      .def_readonly("note", &CPS::PSSE::ReaderReportEntry::note);

  py::class_<CPS::PSSE::Reader>(m, "PSSEReader")
      .def(py::init<>())
      .def("load_case", &CPS::PSSE::Reader::loadCase, "raw_file"_a,
           "dyr_file"_a = std::string(), "dyd_file"_a = std::string())
      .def_property_readonly("is_loaded", &CPS::PSSE::Reader::isLoaded)
      .def_property_readonly("base_mva", &CPS::PSSE::Reader::baseMVA)
      .def_property_readonly("frequency_hz", &CPS::PSSE::Reader::frequencyHz)
      .def_property_readonly("raw_version", &CPS::PSSE::Reader::rawVersion)
      .def_property_readonly("buses", &CPS::PSSE::Reader::buses)
      .def_property_readonly("loads", &CPS::PSSE::Reader::loads)
      .def_property_readonly("fixed_shunts", &CPS::PSSE::Reader::fixedShunts)
      .def_property_readonly("generators", &CPS::PSSE::Reader::generators)
      .def_property_readonly("branches", &CPS::PSSE::Reader::branches)
      .def_property_readonly("transformers", &CPS::PSSE::Reader::transformers)
      .def_property_readonly("three_winding_transformers",
                             &CPS::PSSE::Reader::threeWindingTransformers)
      .def_property_readonly("dynamic_models",
                             &CPS::PSSE::Reader::dynamicModels)
      .def_property_readonly("dyd_models", &CPS::PSSE::Reader::dydModels)
      .def_property_readonly("dyr_load_models",
                             &CPS::PSSE::Reader::dyrLoadModels)
      .def_property_readonly("dyd_load_models",
                             &CPS::PSSE::Reader::dydLoadModels)
      .def_property_readonly("unassigned_dyd_models",
                             &CPS::PSSE::Reader::unassignedDydModels)
      .def_property_readonly("unassigned_dynamic_models",
                             &CPS::PSSE::Reader::unassignedDynamicModels)
      .def("dynamic_models_for_generator",
           &CPS::PSSE::Reader::dynamicModelsForGenerator, "bus"_a,
           "machine_id"_a)
      .def(
          "find_dynamic_model",
          [](const CPS::PSSE::Reader &reader, int bus,
             const std::string &machineId,
             const std::string &model) -> py::object {
            const auto result = reader.findDynamicModel(bus, machineId, model);
            return result ? py::cast(*result) : py::none();
          },
          "bus"_a, "machine_id"_a, "model"_a)
      .def("dynamic_model_inventory", &CPS::PSSE::Reader::dynamicModelInventory)
      .def("bus_numbers", &CPS::PSSE::Reader::busNumbers)
      .def("generator_buses", &CPS::PSSE::Reader::generatorBuses)
      .def("load_buses", &CPS::PSSE::Reader::loadBuses,
           "in_service_only"_a = true)
      .def("warnings", &CPS::PSSE::Reader::warnings)
      .def("summary", &CPS::PSSE::Reader::summary)
      .def(
          "set_base_voltage_override",
          py::overload_cast<double>(&CPS::PSSE::Reader::setBaseVoltageOverride),
          "base_kv"_a)
      .def("set_bus_base_voltage_override",
           py::overload_cast<int, double>(
               &CPS::PSSE::Reader::setBaseVoltageOverride),
           "bus"_a, "base_kv"_a)
      .def("clear_base_voltage_overrides",
           &CPS::PSSE::Reader::clearBaseVoltageOverrides)
      .def("effective_base_kv", &CPS::PSSE::Reader::effectiveBaseKV, "bus"_a)
      .def("validate_voltage_bases", &CPS::PSSE::Reader::validateVoltageBases,
           "suspect_at_or_below_kv"_a = 1.0)
      .def("require_valid_voltage_bases",
           &CPS::PSSE::Reader::requireValidVoltageBases,
           "suspect_at_or_below_kv"_a = 1.0)
      .def("set_transformer_reference_winding",
           &CPS::PSSE::Reader::setTransformerReferenceWinding, "from_bus"_a,
           "to_bus"_a, "transformer_id"_a, "winding"_a)
      .def("set_transformer_reference_winding_policy",
           &CPS::PSSE::Reader::setTransformerReferenceWindingPolicy, "policy"_a)
      .def("transformer_reference_winding",
           &CPS::PSSE::Reader::transformerReferenceWinding, "transformer"_a)
      .def("effective_winding_voltage_kv",
           &CPS::PSSE::Reader::effectiveWindingVoltageKV, "transformer"_a,
           "winding"_a)
      .def("transformer_impedance_ohm",
           &CPS::PSSE::Reader::transformerImpedanceOhm, "transformer"_a,
           "winding"_a)
      .def("transformer_magnetizing_admittance_s",
           &CPS::PSSE::Reader::transformerMagnetizingAdmittanceS,
           "transformer"_a)
      .def("transformer_phase_shift_rad",
           &CPS::PSSE::Reader::transformerPhaseShiftRad, "transformer"_a)
      .def("resolve_branch_resistance_pu",
           &CPS::PSSE::Reader::resolveBranchResistancePu, "branch"_a)
      .def("resolve_branch_reactance_pu",
           &CPS::PSSE::Reader::resolveBranchReactancePu, "branch"_a)
      .def("resolve_line_capacitance_f",
           &CPS::PSSE::Reader::resolveLineCapacitanceF, "branch"_a,
           "base_bus"_a)
      .def("resolve_line_shunt_conductance_s",
           &CPS::PSSE::Reader::resolveLineShuntConductanceS, "branch"_a,
           "base_bus"_a, "from_end"_a)
      .def("resolve_fixed_shunt_conductance_s",
           &CPS::PSSE::Reader::resolveFixedShuntConductanceS, "shunt"_a,
           "bus"_a)
      .def("resolve_fixed_shunt_capacitance_f",
           &CPS::PSSE::Reader::resolveFixedShuntCapacitanceF, "shunt"_a,
           "bus"_a)
      .def("set_numerical_options", &CPS::PSSE::Reader::setNumericalOptions,
           "options"_a)
      .def("set_controller_numerical_options",
           &CPS::PSSE::Reader::setControllerNumericalOptions, "options"_a)
      .def_property_readonly("controller_numerical_options",
                             &CPS::PSSE::Reader::controllerNumericalOptions)
      .def("set_exciter_static", &CPS::PSSE::Reader::setExciterStatic, "bus"_a,
           "machine_id"_a, "parameters"_a, "source_model"_a)
      .def("set_exciter_dc1", &CPS::PSSE::Reader::setExciterDC1, "bus"_a,
           "machine_id"_a, "parameters"_a, "source_model"_a)
      .def("set_exciter_dc1_simp", &CPS::PSSE::Reader::setExciterDC1Simp,
           "bus"_a, "machine_id"_a, "parameters"_a, "source_model"_a)
      .def("set_exciter_st1_simp", &CPS::PSSE::Reader::setExciterST1Simp,
           "bus"_a, "machine_id"_a, "parameters"_a, "source_model"_a)
      .def("set_pss1a", &CPS::PSSE::Reader::setPSS1A, "bus"_a, "machine_id"_a,
           "parameters"_a, "source_model"_a)
      .def("set_machine_saturation_policy",
           &CPS::PSSE::Reader::setMachineSaturationPolicy, "policy"_a,
           "reason"_a)
      .def_property_readonly("machine_saturation_policy",
                             &CPS::PSSE::Reader::machineSaturationPolicy)
      .def("set_governor_type1", &CPS::PSSE::Reader::setGovernorType1, "bus"_a,
           "machine_id"_a, "parameters"_a,
           "source_model"_a = "manual study-level parameters")
      .def("set_hydro_turbine_governor",
           &CPS::PSSE::Reader::setHydroTurbineGovernor, "bus"_a, "machine_id"_a,
           "parameters"_a, "source_model"_a = "manual study-level parameters")
      .def("set_steam_turbine_governor",
           &CPS::PSSE::Reader::setSteamTurbineGovernor, "bus"_a, "machine_id"_a,
           "parameters"_a, "source_model"_a = "manual study-level parameters")
      .def("set_unsupported_section_policy",
           &CPS::PSSE::Reader::setUnsupportedSectionPolicy, "policy"_a)
      .def("set_report_verbosity", &CPS::PSSE::Reader::setReportVerbosity,
           "verbosity"_a)
      .def_property_readonly("report_verbosity",
                             &CPS::PSSE::Reader::reportVerbosity)
      .def("set_three_winding_transformer_policy",
           &CPS::PSSE::Reader::setThreeWindingTransformerPolicy, "policy"_a,
           "reason"_a = "")
      .def_property_readonly("three_winding_transformer_policy",
                             &CPS::PSSE::Reader::threeWindingTransformerPolicy)
      .def("set_transformer_control_policy",
           &CPS::PSSE::Reader::setTransformerControlPolicy, "policy"_a,
           "reason"_a)
      .def_property_readonly("transformer_control_policy",
                             &CPS::PSSE::Reader::transformerControlPolicy)
      .def("set_generator_voltage_control_policy",
           &CPS::PSSE::Reader::setGeneratorVoltageControlPolicy, "policy"_a,
           "reason"_a)
      .def_property_readonly("generator_voltage_control_policy",
                             &CPS::PSSE::Reader::generatorVoltageControlPolicy)
      .def("set_zip_load_policy", &CPS::PSSE::Reader::setZipLoadPolicy,
           "policy"_a, "reason"_a)
      .def_property_readonly("zip_load_policy",
                             &CPS::PSSE::Reader::zipLoadPolicy)
      .def("enable_logging", &CPS::PSSE::Reader::enableLogging, "name"_a,
           "file_level"_a = CPS::Logger::Level::info,
           "cli_level"_a = CPS::Logger::Level::off)
      .def("disable_logging", &CPS::PSSE::Reader::disableLogging)
      .def_property_readonly("logging_enabled",
                             &CPS::PSSE::Reader::loggingEnabled)
      .def("log_report", &CPS::PSSE::Reader::logReport)
      .def("map_source_controllers", &CPS::PSSE::Reader::mapSourceControllers,
           "options"_a = CPS::PSSE::SourceControllerMapOptions{},
           "Register native exciter (ExciterStatic/DC1/DC1Simp), PSS1A, and "
           "optional hydro/steam governor overrides from DYR/DYD records.")
      .def("set_default_l0_policy", &CPS::PSSE::Reader::setDefaultL0Policy,
           "policy"_a, "domain"_a = "ALL")
      .def("set_l0_policy", &CPS::PSSE::Reader::setL0Policy, "bus"_a,
           "machine_id"_a, "policy"_a, "domain"_a = "ALL")
      .def("l0_policy", &CPS::PSSE::Reader::l0Policy, "bus"_a, "machine_id"_a,
           "domain"_a = "EMT")
      .def("resolve_l0_pu", &CPS::PSSE::Reader::resolveL0Pu, "bus"_a,
           "machine_id"_a, "xl_pu"_a, "domain"_a)
      .def("set_generator_representation",
           &CPS::PSSE::Reader::setGeneratorRepresentation, "bus"_a,
           "machine_id"_a, "representation"_a)
      .def("has_generator_representation",
           &CPS::PSSE::Reader::hasGeneratorRepresentation, "bus"_a,
           "machine_id"_a)
      .def("generator_representation",
           &CPS::PSSE::Reader::generatorRepresentation, "bus"_a, "machine_id"_a)
      .def("set_default_generator_model",
           &CPS::PSSE::Reader::setDefaultGeneratorModel, "model"_a, "reason"_a)
      .def("clear_default_generator_model",
           &CPS::PSSE::Reader::clearDefaultGeneratorModel)
      .def_property_readonly("has_default_generator_model",
                             &CPS::PSSE::Reader::hasDefaultGeneratorModel)
      .def_property_readonly(
          "default_generator_model",
          [](const CPS::PSSE::Reader &r) -> py::object {
            const auto model = r.defaultGeneratorModel();
            return model ? py::cast(*model) : py::none();
          })
      .def("set_generator_model_override",
           &CPS::PSSE::Reader::setGeneratorModelOverride, "bus"_a,
           "machine_id"_a, "model"_a, "reason"_a)
      .def("has_generator_model_override",
           &CPS::PSSE::Reader::hasGeneratorModelOverride, "bus"_a,
           "machine_id"_a)
      .def("generator_model_override",
           &CPS::PSSE::Reader::generatorModelOverride, "bus"_a, "machine_id"_a)
      .def("set_dynamic_load_representation",
           &CPS::PSSE::Reader::setDynamicLoadRepresentation, "representation"_a,
           "reason"_a)
      .def_property_readonly("dynamic_load_representation",
                             &CPS::PSSE::Reader::dynamicLoadRepresentation)
      .def("set_machine_parameter", &CPS::PSSE::Reader::setMachineParameter,
           "bus"_a, "machine_id"_a, "parameter"_a, "value"_a, "reason"_a)
      .def(
          "machine_parameter_override",
          [](const CPS::PSSE::Reader &r, int bus, const std::string &machineId,
             const std::string &parameter) -> py::object {
            double value = 0.0;
            if (!r.machineParameterOverride(bus, machineId, parameter, value))
              return py::none();
            return py::float_(value);
          },
          "bus"_a, "machine_id"_a, "parameter"_a)
      .def_property_readonly("report", &CPS::PSSE::Reader::report)
      .def("report_text", &CPS::PSSE::Reader::reportText)
      .def("build_powerflow_topology",
           &CPS::PSSE::Reader::buildPowerFlowTopology,
           "Build and return the native single-phase SP SystemTopology.")
      .def(
          "build_dynamic_topology", &CPS::PSSE::Reader::buildDynamicTopology,
          "domain"_a, "system_pf"_a,
          "Build the SP, DP or EMT topology from the solved power-flow system.")
      .def_static("node_name", &CPS::PSSE::Reader::nodeName, "bus"_a)
      .def_static("generator_name", &CPS::PSSE::Reader::generatorName, "bus"_a,
                  "machine_id"_a)
      .def_static("network_injection_name",
                  &CPS::PSSE::Reader::networkInjectionName, "bus"_a,
                  "machine_id"_a)
      .def_static("load_name", &CPS::PSSE::Reader::loadName, "bus"_a,
                  "load_id"_a)
      .def_static("shunt_name", &CPS::PSSE::Reader::shuntName, "bus"_a,
                  "shunt_id"_a)
      .def_static("branch_name", &CPS::PSSE::Reader::branchName, "from_bus"_a,
                  "to_bus"_a, "branch_id"_a)
      .def_static("transformer_name", &CPS::PSSE::Reader::transformerName,
                  "from_bus"_a, "to_bus"_a, "transformer_id"_a)
      .def_static("three_winding_star_node_name",
                  &CPS::PSSE::Reader::threeWindingStarNodeName, "from_bus"_a,
                  "to_bus"_a, "third_bus"_a, "transformer_id"_a)
      .def_static("three_winding_leg_name",
                  &CPS::PSSE::Reader::threeWindingLegName, "from_bus"_a,
                  "to_bus"_a, "third_bus"_a, "transformer_id"_a, "winding"_a);
}
