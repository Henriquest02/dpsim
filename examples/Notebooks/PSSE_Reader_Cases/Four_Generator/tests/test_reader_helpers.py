"""Unit tests for helper and plotting logic without the DPSim runtime."""

import io
import tempfile
import unittest
from contextlib import redirect_stdout
from types import SimpleNamespace

import matplotlib.pyplot as plt
import numpy as np

from common.plot_helpers import (  # pyright: ignore[reportMissingImports]
    bus_voltage_pu,
    coi_frequency_hz,
    distinct_colors,
    domain_frequency_error_table,
    generator_current_ka_rms,
    generator_current_pu,
    plot_domain_comparison_suite,
    plot_domain_suite,
    plot_powerflow_summary,
    select_reference_generator,
    stability_summary_table,
)
from common.reader_helpers import (  # pyright: ignore[reportMissingImports]
    DEFAULT_AUTO_MAX_BRANCH_LOGS,
    DEFAULT_AUTO_MAX_BUS_LOGS,
    DEFAULT_AUTO_MAX_GEN_LOGS,
    apply_machine_model_selection,
    attach_bus_voltage_logs,
    attach_dynamic_logs,
    branch_signal_key,
    connected_bus_numbers,
    generator_signal_key,
    last_complex_value,
    load_run_metadata,
    pf_voltage_table,
    print_reader_diagnostics,
    safe_signal_token,
    save_run_metadata,
    topology_inventory,
    validate_dynamic_initial_voltages,
    validate_fault_configuration,
    validate_time_settings,
)


class FakeSeries:
    def __init__(self, values, time=None):
        self.values = np.asarray(values)
        if time is None:
            self.time = np.linspace(0.0, 1.0, len(self.values))
        else:
            self.time = np.asarray(time, dtype=float)

    def interpolate(self, dt):
        t_new = np.arange(self.time[0], self.time[-1] + 0.5 * dt, dt)
        re = np.interp(t_new, self.time, np.real(self.values))
        im = np.interp(t_new, self.time, np.imag(self.values))
        return FakeSeries(re + 1j * im, t_new)

    def frequency_shift(self, f_hz):
        shifted = self.values * np.exp(1j * 2.0 * np.pi * f_hz * self.time)
        return FakeSeries(np.real(shifted), self.time)


class FakeNode:
    def __init__(self, voltage, node_name=None):
        self.voltage = voltage
        self._name = node_name

    def name(self):
        return self._name

    def initial_single_voltage(self):
        return self.voltage


class FakeComponent:
    def __init__(self, name):
        self._name = name

    def name(self):
        return self._name


class FakeLogger:
    def __init__(self):
        self.entries = []

    def log_attribute(self, col, attr, obj):
        self.entries.append((col, attr, obj))


class FakeSystem:
    def __init__(self, nodes, components=None):
        self._nodes = nodes
        for key, node in nodes.items():
            if getattr(node, "_name", None) is None:
                node._name = key
        self.nodes = list(nodes.values())
        self.components = components or []

    def node(self, name):
        return self._nodes[name]


class FakePSSEReader:
    @staticmethod
    def node_name(bus):
        return f"Bus_{bus}"

    @staticmethod
    def generator_name(bus, mid):
        return f"PSSE_GEN_{bus}_{mid}"

    @staticmethod
    def branch_name(fbus, tbus, bid):
        return f"PSSE_BRANCH_{fbus}_{tbus}_{bid}"

    @staticmethod
    def transformer_name(fbus, tbus, tid):
        return f"PSSE_TRANSFORMER_{fbus}_{tbus}_{tid}"


class FakeGeneratorModelKind:
    VBR3 = "VBR3"
    VBR4 = "VBR4"
    VBR5 = "VBR5"
    VBR6a = "VBR6a"
    VBR6b = "VBR6b"


class FakeDPSim:
    PSSEReader = FakePSSEReader
    PSSEGeneratorModelKind = FakeGeneratorModelKind


class ReaderHelperTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        plt.switch_backend("Agg")

    def setUp(self):
        self.reader = SimpleNamespace(
            frequency_hz=60.0,
            base_mva=100.0,
            buses=[
                SimpleNamespace(
                    number=1, name="Bus 1", type=2, vm_pu=1.0, va_deg=5.729578
                ),
                SimpleNamespace(
                    number=2,
                    name="Bus 2",
                    type=3,
                    vm_pu=1.0,
                    va_deg=-11.459156,
                ),
            ],
            generators=[
                SimpleNamespace(bus=1, id="1", status=1, mbase_mva=200.0),
                SimpleNamespace(bus=2, id="1", status=1, mbase_mva=400.0),
            ],
            branches=[
                SimpleNamespace(from_bus=1, to_bus=2, id="1", status=1),
            ],
            transformers=[],
            effective_base_kv=lambda bus: 230.0 if bus == 1 else 115.0,
            bus_numbers=lambda: [1, 2],
            dynamic_models_for_generator=lambda bus, mid: [
                SimpleNamespace(
                    model="GENROU",
                    model_base_mva=0.0,
                    parameters=[
                        5.0,
                        0.05,
                        0.5,
                        0.05,
                        6.0 if bus == 1 else 10.0,
                        0.0,
                        1.5,
                        1.4,
                        0.3,
                        0.5,
                        0.2,
                        0.1,
                    ],
                )
            ],
        )
        self.pf_results = {
            "v_bus1": FakeSeries([230e3 * np.exp(1j * 0.1)]),
            "v_bus2": FakeSeries([115e3 * np.exp(-1j * 0.2)]),
        }

    def tearDown(self):
        plt.close("all")

    def test_last_complex_value_supports_vector_and_matrix_series(self):
        self.assertAlmostEqual(
            last_complex_value(FakeSeries([1 + 2j, 3 + 4j])), 3 + 4j
        )
        self.assertAlmostEqual(
            last_complex_value(FakeSeries([[1 + 2j], [5 + 6j]])), 5 + 6j
        )

    def test_pf_voltage_table_reports_all_buses(self):
        table = pf_voltage_table(self.reader, self.pf_results)
        self.assertEqual(len(table), 2)
        self.assertTrue(bool(table["Finite"].all()))
        self.assertAlmostEqual(table.loc[1, "V [pu]"], 1.0)
        self.assertAlmostEqual(table.loc[2, "V [pu]"], 1.0)

    def test_dynamic_initial_phasors_match_pf(self):
        system = FakeSystem({
            "Bus_1": FakeNode(self.pf_results["v_bus1"].values[-1]),
            "Bus_2": FakeNode(self.pf_results["v_bus2"].values[-1]),
        })
        table = validate_dynamic_initial_voltages(
            self.reader, system, FakeDPSim, self.pf_results
        )
        self.assertTrue(bool(table["Pass"].all()))

    def test_dynamic_initial_phasor_mismatch_is_reported(self):
        system = FakeSystem({
            "Bus_1": FakeNode(220e3 + 0j),
            "Bus_2": FakeNode(self.pf_results["v_bus2"].values[-1]),
        })
        table = validate_dynamic_initial_voltages(
            self.reader, system, FakeDPSim, self.pf_results
        )
        self.assertFalse(bool(table.loc[1, "Pass"]))
        self.assertTrue(bool(table.loc[2, "Pass"]))

    def test_time_settings_accept_valid_values(self):
        validate_time_settings(1e-3, 10.0, "SP")

    def test_time_settings_reject_non_positive_timestep(self):
        with self.assertRaises(ValueError):
            validate_time_settings(0.0, 10.0, "SP")

    def test_fault_configuration_accepts_valid_balanced_fault(self):
        validate_fault_configuration(
            [1, 2], True, 2, 0.5, 0.6, 1.0, 1e9, 1e-2
        )

    def test_fault_configuration_rejects_non_integer_bus(self):
        with self.assertRaises(ValueError):
            validate_fault_configuration(
                [1, 2], True, 2.5, 0.5, 0.6, 1.0, 1e9, 1e-2  # type: ignore
            )

    def test_fault_configuration_rejects_invalid_time_order(self):
        with self.assertRaises(ValueError):
            validate_fault_configuration(
                [1, 2], True, 2, 0.6, 0.5, 1.0, 1e9, 1e-2
            )

    def test_topology_inventory_handles_empty_topology(self):
        table = topology_inventory(FakeSystem({}, []))
        self.assertEqual(table.iloc[0]["Count"], 0)

    def test_signal_token_and_extended_logger(self):
        self.assertEqual(safe_signal_token("1 "), "1")
        self.assertNotEqual(
            safe_signal_token("A-B"), safe_signal_token("A_B")
        )
        self.assertEqual(generator_signal_key(30, "1"), "30_1")
        self.assertEqual(branch_signal_key(1, 2, "1"), "1_2_1")

        system = FakeSystem(
            {"Bus_1": FakeNode(230e3 + 0j), "Bus_2": FakeNode(115e3 + 0j)},
            components=[
                FakeComponent("PSSE_GEN_1_1"),
                FakeComponent("PSSE_GEN_2_1"),
                FakeComponent("PSSE_BRANCH_1_2_1"),
            ],
        )
        logger = FakeLogger()
        fault_sw = FakeComponent("PSSERDR_Fault_Bus2")
        logged = attach_dynamic_logs(
            logger, self.reader, system, FakeDPSim, fault_switch=fault_sw
        )
        self.assertEqual(len(logged["buses"]), 2)
        self.assertEqual(len(logged["generators"]), 2)
        self.assertEqual(len(logged["branches"]), 1)
        self.assertEqual(logged["fault"], ["i_fault"])

    def test_run_metadata_roundtrip(self):
        with tempfile.TemporaryDirectory() as tmp:
            save_run_metadata(
                tmp,
                case_name="TEST",
                domain="SP",
                simulation_name="TEST_FAULT_SP",
                time_step=1e-3,
                final_time=2.0,
                run_fault=True,
                fault_bus=2,
                t_fault_on=0.5,
                t_fault_clear=0.6,
            )
            loaded = load_run_metadata(tmp)
            self.assertIsNotNone(loaded)
            assert loaded is not None
            self.assertEqual(loaded["case_name"], "TEST")
            self.assertEqual(loaded["fault_bus"], 2)
            self.assertTrue(loaded["run_fault"])

    def test_distinct_colors_scales_beyond_100_buses(self):
        colors = distinct_colors(150)
        self.assertEqual(len(colors), 150)
        self.assertGreater(len(set(colors)), 140)

    def test_plot_helpers_consistency_and_rendering(self):
        t = np.linspace(0.0, 0.1, 101)
        omega = 2.0 * np.pi * 60.0
        v1_ll = 230e3
        v2_ll = 115e3
        i_3ph = 500.0  # A (3-phase equivalent = sqrt(3) * I_phase_rms)
        scale = np.sqrt(2.0 / 3.0)

        sp_ts = {
            "v_bus1": FakeSeries(np.full_like(t, v1_ll, dtype=complex), t),
            "v_bus2": FakeSeries(np.full_like(t, v2_ll, dtype=complex), t),
            "v_gen_1_1": FakeSeries(np.full_like(t, v1_ll, dtype=complex), t),
            "v_gen_2_1": FakeSeries(np.full_like(t, v2_ll, dtype=complex), t),
            "i_gen_1_1": FakeSeries(np.full_like(t, i_3ph, dtype=complex), t),
            "i_gen_2_1": FakeSeries(np.full_like(t, i_3ph, dtype=complex), t),
            "i_br_1_2_1": FakeSeries(
                np.full_like(t, 200.0, dtype=complex), t
            ),
            "i_fault": FakeSeries(np.full_like(t, 1000.0, dtype=complex), t),
            "wr_gen_1_1": FakeSeries(np.ones_like(t), t),
            "wr_gen_2_1": FakeSeries(np.ones_like(t) * 1.001, t),
            "Te_gen_1_1": FakeSeries(np.full_like(t, 0.8), t),
            "Te_gen_2_1": FakeSeries(np.full_like(t, 0.7), t),
            "Tm_gen_1_1": FakeSeries(np.full_like(t, 0.8), t),
            "Tm_gen_2_1": FakeSeries(np.full_like(t, 0.7), t),
            "Ef_gen_1_1": FakeSeries(np.full_like(t, 1.5), t),
            "Ef_gen_2_1": FakeSeries(np.full_like(t, 1.4), t),
            "dl_gen_1_1": FakeSeries(np.full_like(t, 0.4), t),
            "dl_gen_2_1": FakeSeries(np.full_like(t, 0.2), t),
        }
        emt_ts = {}
        for ph in range(3):
            wave = np.cos(omega * t - ph * 2.0 * np.pi / 3.0)
            emt_ts[f"v_bus1_{ph}"] = FakeSeries(v1_ll * scale * wave, t)
            emt_ts[f"v_bus2_{ph}"] = FakeSeries(v2_ll * scale * wave, t)
            emt_ts[f"i_gen_1_1_{ph}"] = FakeSeries(i_3ph * scale * wave, t)
            emt_ts[f"i_gen_2_1_{ph}"] = FakeSeries(i_3ph * scale * wave, t)
            emt_ts[f"i_br_1_2_1_{ph}"] = FakeSeries(200.0 * scale * wave, t)
        emt_ts["i_fault"] = FakeSeries(1000.0 * scale * np.cos(omega * t), t)
        scalar_keys = (
            "wr_gen_1_1",
            "wr_gen_2_1",
            "Te_gen_1_1",
            "Te_gen_2_1",
            "Tm_gen_1_1",
            "Tm_gen_2_1",
            "Ef_gen_1_1",
            "Ef_gen_2_1",
            "dl_gen_1_1",
            "dl_gen_2_1",
        )
        for key in scalar_keys:
            emt_ts[key] = sp_ts[key]

        _, v_sp = bus_voltage_pu(sp_ts, "SP", self.reader, 1)
        _, v_emt = bus_voltage_pu(emt_ts, "EMT", self.reader, 1)
        self.assertTrue(np.allclose(v_sp, v_emt, rtol=1e-12))

        gen0 = self.reader.generators[0]
        _, i_sp = generator_current_ka_rms(sp_ts, "SP", gen0)
        _, i_emt = generator_current_ka_rms(emt_ts, "EMT", gen0)
        self.assertTrue(np.allclose(i_sp, i_emt, rtol=1e-12))

        _, ipu_sp = generator_current_pu(sp_ts, "SP", self.reader, gen0)
        _, ipu_emt = generator_current_pu(emt_ts, "EMT", self.reader, gen0)
        self.assertTrue(np.allclose(ipu_sp, ipu_emt, rtol=1e-12))

        ref = select_reference_generator(self.reader, self.reader.generators)
        self.assertIsNotNone(ref)
        assert ref is not None
        self.assertEqual(ref.bus, 2)  # larger H * MBASE (10*400 vs 6*200)

        coi = coi_frequency_hz(sp_ts, self.reader, self.reader.generators)
        self.assertIsNotNone(coi)

        fault_info = {
            "run_fault": True,
            "fault_bus": 2,
            "t_fault_on": 0.02,
            "t_fault_clear": 0.05,
        }
        domain_pair = [("SP", sp_ts), ("EMT", emt_ts)]
        summary = stability_summary_table(
            self.reader, domain_pair, fault_info=fault_info
        )
        self.assertEqual(list(summary.index), ["SP", "EMT"])
        err = domain_frequency_error_table(self.reader, domain_pair)
        self.assertEqual(len(err), 2)

        pf_tbl = pf_voltage_table(self.reader, self.pf_results)
        plot_powerflow_summary(self.reader, pf_tbl)
        plot_domain_suite(self.reader, "SP", sp_ts, fault_info=fault_info)
        plot_domain_comparison_suite(
            self.reader, domain_pair, fault_info=fault_info
        )

    def test_unconnected_active_bus_is_skipped_gracefully(self):
        orphan = SimpleNamespace(
            number=99, name="Orphan", type=1, vm_pu=1.0, va_deg=0.0
        )
        reader_with_orphan = SimpleNamespace(
            **{
                **self.reader.__dict__,
                "buses": list(self.reader.buses) + [orphan],
            }
        )
        system = FakeSystem(
            {
                "Bus_1": FakeNode(self.pf_results["v_bus1"].values[-1]),
                "Bus_2": FakeNode(self.pf_results["v_bus2"].values[-1]),
            },
            components=[
                FakeComponent("PSSE_GEN_1_1"),
                FakeComponent("PSSE_GEN_2_1"),
            ],
        )
        self.assertEqual(
            connected_bus_numbers(reader_with_orphan, system, FakeDPSim),
            [1, 2],
        )

        pf_logger = FakeLogger()
        logged_pf = attach_bus_voltage_logs(
            pf_logger, reader_with_orphan, system, FakeDPSim
        )
        self.assertEqual(logged_pf, [1, 2])

        pf_tbl = pf_voltage_table(
            reader_with_orphan,
            self.pf_results,
            system=system,
            dpsimpy=FakeDPSim,
        )
        self.assertEqual(list(pf_tbl.index), [1, 2])

        init_tbl = validate_dynamic_initial_voltages(
            reader_with_orphan, system, FakeDPSim, self.pf_results
        )
        self.assertEqual(list(init_tbl.index), [1, 2])
        self.assertTrue(bool(init_tbl["Pass"].all()))

        dyn_logger = FakeLogger()
        logged_dyn = attach_dynamic_logs(
            dyn_logger,
            reader_with_orphan,
            system,
            FakeDPSim,
            log_buses=[2, 99],
        )
        self.assertEqual(logged_dyn["buses"], ["v_bus2"])

    def test_print_reader_diagnostics_bounds_large_reports(self):
        entries = [
            SimpleNamespace(
                category="source",
                bus=i,
                element_id="",
                parameter="BASKV",
                value="230.0",
                origin="RAW",
                note="",
            )
            for i in range(1, 1001)
        ] + [
            SimpleNamespace(
                category="override",
                bus=i,
                element_id="1",
                parameter="L0",
                value="FromXl",
                origin="policy",
                note="test override",
            )
            for i in range(1, 31)
        ]
        fake_reader = SimpleNamespace(
            summary=lambda: "1000 buses",
            report=entries,
            report_text=lambda: "should not dump all 1000 lines",
            warnings=lambda: [f"warn {i}" for i in range(25)],
            validate_voltage_bases=lambda: [],
        )
        buf = io.StringIO()
        with redirect_stdout(buf):
            print_reader_diagnostics(fake_reader, max_entries=10)
        out = buf.getvalue()
        self.assertIn("Total report entries: 1030", out)
        self.assertIn("+20 more entries omitted", out)
        self.assertIn("+15 more warnings omitted", out)
        self.assertLess(len(out.splitlines()), 40)

    def test_auto_branch_log_cap_prioritizes_fault_bus(self):
        branches = [
            SimpleNamespace(from_bus=i, to_bus=i + 1, id="1", status=1)
            for i in range(1, 101)
        ]
        components = [
            FakeComponent(f"PSSE_BRANCH_{b.from_bus}_{b.to_bus}_{b.id}")
            for b in branches
        ]
        nodes = {f"Bus_{i}": FakeNode(230e3 + 0j) for i in range(1, 102)}
        big_reader = SimpleNamespace(
            buses=[
                SimpleNamespace(
                    number=i, name=f"B{i}", type=1, vm_pu=1.0, va_deg=0.0
                )
                for i in range(1, 102)
            ],
            generators=[],
            branches=branches,
            transformers=[],
        )
        system = FakeSystem(nodes, components=components)
        logger = FakeLogger()
        buf = io.StringIO()
        with redirect_stdout(buf):
            logged = attach_dynamic_logs(
                logger,
                big_reader,
                system,
                FakeDPSim,
                max_branch_logs="auto",
                fault_bus=95,
            )
        self.assertEqual(
            len(logged["branches"]), DEFAULT_AUTO_MAX_BRANCH_LOGS
        )
        self.assertIn("94_95_1", logged["branches"])
        self.assertIn("95_96_1", logged["branches"])
        self.assertIn("prioritizing Bus 95", buf.getvalue())

    def test_auto_bus_and_gen_log_caps_scale_for_large_grids(self):
        n_buses = 200
        n_gens = 70
        buses = [
            SimpleNamespace(
                number=i, name=f"B{i}", type=1, vm_pu=1.0, va_deg=0.0
            )
            for i in range(1, n_buses + 1)
        ]
        gens = [
            SimpleNamespace(bus=i, id="1", status=1, mbase_mva=100.0 + i)
            for i in range(1, n_gens + 1)
        ]
        branches = [
            SimpleNamespace(from_bus=i, to_bus=i + 1, id="1", status=1)
            for i in range(1, n_buses)
        ]
        nodes = {
            f"Bus_{i}": FakeNode(230e3 + 0j) for i in range(1, n_buses + 1)
        }
        components = [FakeComponent(f"PSSE_GEN_{g.bus}_1") for g in gens] + [
            FakeComponent(f"PSSE_BRANCH_{b.from_bus}_{b.to_bus}_1")
            for b in branches
        ]
        big_reader = SimpleNamespace(
            buses=buses, generators=gens, branches=branches, transformers=[]
        )
        system = FakeSystem(nodes, components=components)
        logger = FakeLogger()
        buf = io.StringIO()
        with redirect_stdout(buf):
            logged = attach_dynamic_logs(
                logger,
                big_reader,
                system,
                FakeDPSim,
                max_bus_logs="auto",
                max_gen_logs="auto",
                max_branch_logs="auto",
                fault_bus=150,
            )
        self.assertEqual(len(logged["buses"]), DEFAULT_AUTO_MAX_BUS_LOGS)
        self.assertIn("v_bus150", logged["buses"])
        self.assertIn("v_bus149", logged["buses"])
        self.assertIn("v_bus151", logged["buses"])
        self.assertEqual(len(logged["generators"]), DEFAULT_AUTO_MAX_GEN_LOGS)
        self.assertIn("70_1", logged["generators"])  # largest MVA retained

    def test_apply_machine_model_selection(self):
        state = {"model": None, "reason": None, "cleared": 0}

        def set_default(model, reason):
            state["model"] = model
            state["reason"] = reason

        def clear_default():
            state["model"] = None
            state["cleared"] += 1

        fake_reader = SimpleNamespace(
            set_default_generator_model=set_default,
            clear_default_generator_model=clear_default,
        )
        self.assertEqual(
            apply_machine_model_selection(fake_reader, FakeDPSim, "VBR4"),
            "VBR4",
        )
        self.assertEqual(state["model"], "VBR4")
        self.assertIn("VBR4", state["reason"])

        self.assertEqual(
            apply_machine_model_selection(fake_reader, FakeDPSim, "vbr6a"),
            "VBR6a",
        )
        self.assertEqual(state["model"], "VBR6a")

        self.assertEqual(
            apply_machine_model_selection(fake_reader, FakeDPSim, "auto"),
            "auto",
        )
        self.assertIsNone(state["model"])
        self.assertEqual(state["cleared"], 1)

        with self.assertRaises(ValueError):
            apply_machine_model_selection(fake_reader, FakeDPSim, "VBR99")

    def test_helpers_avoid_linear_node_and_component_lookups(self):
        class CountingSystem(FakeSystem):
            def __init__(self, nodes, components):
                super().__init__(nodes, components)
                self.node_lookups = 0
                self.component_lookups = 0

            def node(self, name):
                self.node_lookups += 1
                return super().node(name)

            def component(self, name):
                self.component_lookups += 1
                for comp in self.components:
                    if comp.name() == name:
                        return comp
                return None

        system = CountingSystem(
            {
                "Bus_1": FakeNode(self.pf_results["v_bus1"].values[-1]),
                "Bus_2": FakeNode(self.pf_results["v_bus2"].values[-1]),
            },
            components=[
                FakeComponent("PSSE_GEN_1_1"),
                FakeComponent("PSSE_GEN_2_1"),
                FakeComponent("PSSE_BRANCH_1_2_1"),
            ],
        )
        attach_bus_voltage_logs(FakeLogger(), self.reader, system, FakeDPSim)
        attach_dynamic_logs(FakeLogger(), self.reader, system, FakeDPSim)
        validate_dynamic_initial_voltages(
            self.reader, system, FakeDPSim, self.pf_results
        )
        self.assertEqual(system.node_lookups, 0)
        self.assertEqual(system.component_lookups, 0)


if __name__ == "__main__":
    unittest.main()
