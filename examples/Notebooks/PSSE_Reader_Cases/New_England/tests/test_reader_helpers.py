"""Unit tests for helper logic that does not require the DPSim runtime."""

import unittest
from types import SimpleNamespace

import numpy as np

from common.reader_helpers import (
    last_complex_value,
    pf_voltage_table,
    validate_dynamic_initial_voltages,
    validate_fault_configuration,
    validate_time_settings,
    topology_inventory,
)


class FakeSeries:
    def __init__(self, values):
        self.values = np.asarray(values)


class FakeNode:
    def __init__(self, voltage):
        self.voltage = voltage

    def initial_single_voltage(self):
        return self.voltage


class FakeSystem:
    def __init__(self, nodes, components=None):
        self._nodes = nodes
        self.nodes = list(nodes.values())
        self.components = components or []

    def node(self, name):
        return self._nodes[name]


class FakePSSEReader:
    @staticmethod
    def node_name(bus):
        return f"Bus_{bus}"


class FakeDPSim:
    PSSEReader = FakePSSEReader


class ReaderHelperTests(unittest.TestCase):
    def setUp(self):
        self.reader = SimpleNamespace(
            buses=[
                SimpleNamespace(number=1, name="Bus 1"),
                SimpleNamespace(number=2, name="Bus 2"),
            ],
            effective_base_kv=lambda bus: 230.0 if bus == 1 else 115.0,
            bus_numbers=lambda: [1, 2],
        )
        self.pf_results = {
            "v_bus1": FakeSeries([230e3 * np.exp(1j * 0.1)]),
            "v_bus2": FakeSeries([115e3 * np.exp(-1j * 0.2)]),
        }

    def test_last_complex_value_supports_vector_and_matrix_series(self):
        self.assertAlmostEqual(last_complex_value(FakeSeries([1 + 2j, 3 + 4j])), 3 + 4j)
        self.assertAlmostEqual(last_complex_value(FakeSeries([[1 + 2j], [5 + 6j]])), 5 + 6j)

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
        validate_fault_configuration([1, 2], True, 2, 0.5, 0.6, 1.0, 1e9, 1e-2)

    def test_fault_configuration_rejects_non_integer_bus(self):
        with self.assertRaises(ValueError):
            validate_fault_configuration([1, 2], True, 2.5, 0.5, 0.6, 1.0, 1e9, 1e-2)

    def test_fault_configuration_rejects_invalid_time_order(self):
        with self.assertRaises(ValueError):
            validate_fault_configuration([1, 2], True, 2, 0.6, 0.5, 1.0, 1e9, 1e-2)

    def test_topology_inventory_handles_empty_topology(self):
        table = topology_inventory(FakeSystem({}, []))
        self.assertEqual(table.iloc[0]["Count"], 0)


if __name__ == "__main__":
    unittest.main()
