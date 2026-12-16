"""Shared helpers for the DPSim PSS/E Reader notebook templates.

These helpers deliberately do not invent missing network/model data. They
validate paths, expose Reader diagnostics, create optional bus-fault switches,
and compare dynamic initial bus phasors with the solved PF phasors.
"""

from __future__ import annotations

from collections import Counter
from pathlib import Path
from typing import Any, Iterable

import numpy as np
import pandas as pd


def validate_input_paths(raw_file: str | Path,
                         dyr_file: str | Path | None = None,
                         dyd_file: str | Path | None = None) -> None:
    """Fail early when a configured input file does not exist."""
    raw_path = Path(raw_file).expanduser()
    if not raw_path.is_file():
        raise FileNotFoundError(f"PSS/E RAW file not found: {raw_path}")

    for label, value in (("DYR", dyr_file), ("DYD", dyd_file)):
        if value is None or str(value).strip() == "":
            continue
        path = Path(value).expanduser()
        if not path.is_file():
            raise FileNotFoundError(f"PSS/E {label} file not found: {path}")


def print_reader_diagnostics(reader: Any) -> None:
    """Print the Reader summary, structured report and warnings."""
    print("=== Reader summary ===")
    print(reader.summary())

    print("\n=== Reader report ===")
    report = reader.report_text()
    print(report if report else "No report entries.")

    warnings = list(reader.warnings())
    print("\n=== Reader warnings ===")
    if warnings:
        for warning in warnings:
            print(f"- {warning}")
    else:
        print("No Reader warnings.")

    voltage_base_warnings = list(reader.validate_voltage_bases())
    print("\n=== Voltage-base diagnostics ===")
    if voltage_base_warnings:
        for warning in voltage_base_warnings:
            print(f"- {warning}")
    else:
        print("No voltage-base diagnostics reported by the Reader.")


def _describe_record(record: Any, source: str) -> str:
    bus = getattr(record, "bus", "?")
    model = getattr(record, "model", "?")
    machine_id = getattr(record, "id", None)
    if machine_id is None:
        machine_id = getattr(record, "machine_name", "?")
    source_line = getattr(record, "source_line", "?")
    return (f"{source}: model={model}, bus={bus}, id/name={machine_id}, "
            f"source_line={source_line}")


def assert_no_unassigned_dynamic_models(reader: Any) -> None:
    """Raise with source-aware detail for active dynamic records not resolved."""
    unassigned_dyr = list(reader.unassigned_dynamic_models)
    unassigned_dyd = [
        item for item in reader.unassigned_dyd_models
        if bool(getattr(item, "in_service", True))
    ]
    if not unassigned_dyr and not unassigned_dyd:
        return

    lines = [
        "The Reader contains unassigned dynamic model records. Do not proceed "
        "with a dynamic topology until each record has been mapped, explicitly "
        "excluded by an implemented policy, or supported in the Reader."
    ]
    lines.extend(_describe_record(item, "DYR") for item in unassigned_dyr)
    lines.extend(_describe_record(item, "DYD") for item in unassigned_dyd)
    raise RuntimeError("\n".join(lines))


def topology_inventory(system: Any) -> pd.DataFrame:
    """Return component counts by Python-bound DPSim component type."""
    components = list(system.components)
    counts = Counter(type(component).__name__ for component in components)
    rows = [{"Component type": name, "Count": count}
            for name, count in sorted(counts.items())]
    if not rows:
        rows = [{"Component type": "(none)", "Count": 0}]
    return pd.DataFrame(rows)


def topology_summary(system: Any) -> dict[str, int]:
    """Return basic topology sizes without assuming a specific network model."""
    return {
        "nodes": len(system.nodes),
        "components": len(system.components),
    }


def _node_name(dpsimpy: Any, bus_number: int) -> str:
    return dpsimpy.PSSEReader.node_name(int(bus_number))


def attach_bus_voltage_logs(logger: Any, reader: Any,
                            system: Any, dpsimpy: Any) -> None:
    """Log the voltage attribute of every RAW bus under a stable column name."""
    for bus in reader.buses:
        node = system.node(_node_name(dpsimpy, bus.number))
        logger.log_attribute(f"v_bus{int(bus.number)}", "v", node)


def last_complex_value(series: Any) -> complex:
    """Read the final scalar value from a VILLAS/DPSim TimeSeries object."""
    values = getattr(series, "values", series)
    array = np.asarray(values)
    if array.size == 0:
        raise ValueError("Cannot extract a value from an empty time series.")
    if array.ndim == 0:
        value = array.item()
    elif array.ndim == 1:
        value = array[-1]
    else:
        value = array.reshape(array.shape[0], -1)[-1, 0]
    return complex(value)


def pf_voltage_table(reader: Any, pf_results: Any) -> pd.DataFrame:
    """Build a bus-voltage table from the final logged PF phasors."""
    rows = []
    for bus in reader.buses:
        number = int(bus.number)
        key = f"v_bus{number}"
        if key not in pf_results:
            raise KeyError(
                f"PF result does not contain '{key}'. Check the bus-voltage logger."
            )
        voltage = last_complex_value(pf_results[key])
        base_voltage_v = float(reader.effective_base_kv(number)) * 1e3
        if not np.isfinite(base_voltage_v) or base_voltage_v <= 0.0:
            raise ValueError(
                f"Bus {number} has an invalid effective voltage base "
                f"({base_voltage_v / 1e3} kV). Review the Reader diagnostics "
                "or register a justified voltage-base override."
            )
        rows.append({
            "Bus": number,
            "Name": str(bus.name),
            "Base voltage [kV]": base_voltage_v / 1e3,
            "V [V]": abs(voltage),
            "V [pu]": abs(voltage) / base_voltage_v if base_voltage_v > 0 else np.nan,
            "Angle [deg]": float(np.degrees(np.angle(voltage))),
            "Finite": bool(np.isfinite(voltage.real) and np.isfinite(voltage.imag)),
        })
    return pd.DataFrame(rows).set_index("Bus")


def validate_dynamic_initial_voltages(reader: Any, system_dynamic: Any,
                                      dpsimpy: Any, pf_results: Any,
                                      rtol: float = 1e-7,
                                      atol_v: float = 1e-3) -> pd.DataFrame:
    """Compare Reader-created dynamic initial bus phasors against solved PF.

    This checks the initial phasor seed transferred by build_dynamic_topology.
    For EMT, it validates the phasor initial condition stored on each topology
    node; it does not compare an instantaneous EMT waveform sample to an RMS
    phasor.
    """
    rows = []
    for bus in reader.buses:
        number = int(bus.number)
        key = f"v_bus{number}"
        if key not in pf_results:
            raise KeyError(
                f"PF result does not contain '{key}'. Check the PF voltage logger."
            )

        v_pf = last_complex_value(pf_results[key])
        node = system_dynamic.node(_node_name(dpsimpy, number))
        try:
            v_initial = complex(node.initial_single_voltage())
        except Exception as exc:
            raise RuntimeError(
                f"Could not read the initial phasor for bus {number} from the "
                "dynamic topology."
            ) from exc

        error = v_initial - v_pf
        abs_error = abs(error)
        denominator = max(abs(v_pf), np.finfo(float).tiny)
        rel_error = abs_error / denominator
        angle_error = float(np.degrees(np.angle(v_initial) - np.angle(v_pf)))
        angle_error = (angle_error + 180.0) % 360.0 - 180.0
        finite = all(np.isfinite(x) for x in
                     (v_pf.real, v_pf.imag, v_initial.real, v_initial.imag))
        passed = bool(finite and np.isclose(v_initial, v_pf,
                                            rtol=rtol, atol=atol_v))
        rows.append({
            "Bus": number,
            "V_PF [V]": abs(v_pf),
            "V_initial [V]": abs(v_initial),
            "Angle PF [deg]": float(np.degrees(np.angle(v_pf))),
            "Angle initial [deg]": float(np.degrees(np.angle(v_initial))),
            "Absolute phasor error [V]": abs_error,
            "Relative phasor error": rel_error,
            "Angle error [deg]": angle_error,
            "Pass": passed,
        })

    return pd.DataFrame(rows).set_index("Bus")



def validate_time_settings(time_step: float, final_time: float, label: str = "simulation") -> None:
    """Validate a positive, finite simulation timestep and time horizon."""
    if not np.isfinite(float(time_step)) or float(time_step) <= 0.0:
        raise ValueError(f"{label}: time_step must be a positive finite number.")
    if not np.isfinite(float(final_time)) or float(final_time) <= 0.0:
        raise ValueError(f"{label}: final_time must be a positive finite number.")
    if float(time_step) > float(final_time):
        raise ValueError(f"{label}: time_step must not exceed final_time.")

def validate_fault_configuration(bus_numbers: Iterable[int], run_fault: bool,
                                 fault_bus: int | None,
                                 t_fault_on: float,
                                 t_fault_clear: float,
                                 final_time: float,
                                 r_open: float,
                                 r_closed: float) -> None:
    """Validate the optional balanced three-phase bus-to-ground fault setup."""
    if not isinstance(run_fault, (bool, np.bool_)):
        raise TypeError("RUN_FAULT must be a boolean.")
    if not run_fault:
        return
    if (fault_bus is None or isinstance(fault_bus, (bool, np.bool_))
            or not isinstance(fault_bus, (int, np.integer))):
        raise ValueError("RUN_FAULT=True requires FAULT_BUS to be an integer bus.")
    if int(fault_bus) not in {int(number) for number in bus_numbers}:
        raise ValueError(f"FAULT_BUS={fault_bus} is not present in the RAW case.")
    numeric = (t_fault_on, t_fault_clear, final_time, r_open, r_closed)
    if not all(np.isfinite(float(value)) for value in numeric):
        raise ValueError("Fault times, simulation final time and resistances must be finite.")
    if not (0.0 <= t_fault_on < t_fault_clear < final_time):
        raise ValueError("Require 0 <= T_FAULT_ON < T_FAULT_CLEAR < FINAL_TIME.")
    if r_closed <= 0.0 or r_open <= r_closed:
        raise ValueError("Require R_FAULT_CLOSED > 0 and R_FAULT_OPEN > R_FAULT_CLOSED.")


def add_balanced_bus_fault(system: Any, dpsimpy: Any, domain: str,
                           fault_bus: int, r_open: float,
                           r_closed: float) -> Any:
    """Add a balanced three-phase bus-to-ground fault switch to a dynamic system.

    SP/DP use the native single-phase switch representation connected from
    ground to the bus node. EMT uses the native three-phase switch and converts
    each scalar resistance to a balanced three-phase parameter.
    """
    domain = str(domain).upper()
    node = system.node(_node_name(dpsimpy, fault_bus))
    name = f"PSSERDR_Fault_Bus{int(fault_bus)}"

    if domain == "SP":
        fault = dpsimpy.sp.ph1.Switch(name, dpsimpy.LogLevel.off)
        fault.set_parameters(float(r_open), float(r_closed), False)
        fault.open()
        fault.connect([dpsimpy.sp.SimNode.gnd, node])
    elif domain == "DP":
        fault = dpsimpy.dp.ph1.Switch(name, dpsimpy.LogLevel.off)
        fault.set_parameters(float(r_open), float(r_closed), False)
        fault.open()
        fault.connect([dpsimpy.dp.SimNode.gnd, node])
    elif domain == "EMT":
        to_three_phase = dpsimpy.Math.single_phase_parameter_to_three_phase
        fault = dpsimpy.emt.ph3.Switch(name, dpsimpy.LogLevel.off)
        fault.set_parameters(to_three_phase(float(r_open)),
                             to_three_phase(float(r_closed)), False)
        fault.open()
        fault.connect([dpsimpy.emt.SimNode.gnd, node])
    else:
        raise ValueError(f"Unsupported fault domain '{domain}'. Use SP, DP or EMT.")

    system.add_component(fault)
    return fault


def add_fault_events(simulation: Any, dpsimpy: Any, domain: str,
                     fault_switch: Any, t_fault_on: float,
                     t_fault_clear: float) -> None:
    """Register fault application and clearing events on the simulation."""
    domain = str(domain).upper()
    if domain == "EMT":
        event_type = dpsimpy.event.SwitchEvent3Ph
    elif domain in {"SP", "DP"}:
        event_type = dpsimpy.event.SwitchEvent
    else:
        raise ValueError(f"Unsupported event domain '{domain}'.")

    simulation.add_event(event_type(float(t_fault_on), fault_switch, True))
    simulation.add_event(event_type(float(t_fault_clear), fault_switch, False))


def dpsim_csv_path(log_root: str | Path, simulation_name: str) -> Path:
    """Return the standard DPSim CSV path for the configured log directory."""
    return Path(log_root) / simulation_name / f"{simulation_name}.csv"
