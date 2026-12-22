"""Shared helpers for the DPSim PSS/E Reader notebook templates.

These helpers deliberately do not invent missing network/model data. They
validate paths, expose Reader diagnostics, attach comprehensive simulation
loggers (buses, dynamic machines, branches, transformers, and optional faults),
create optional balanced bus-fault switches, persist lightweight run metadata
for multi-domain comparison notebooks, and compare dynamic initial bus phasors
with the solved PF phasors.
"""

from __future__ import annotations

from collections import Counter
import json
from pathlib import Path
from typing import Any, Iterable

import numpy as np
import pandas as pd


DEFAULT_AUTO_MAX_BUS_LOGS = 100
DEFAULT_AUTO_MAX_GEN_LOGS = 50
DEFAULT_AUTO_MAX_BRANCH_LOGS = 60


def _resolve_auto_cap(
    value: int | str | None, default_cap: int, param_name: str
) -> int | None:
    if isinstance(value, str):
        if value.strip().lower() == "auto":
            return default_cap
        raise ValueError(
            f"Invalid {param_name}={value!r}. "
            "Use 'auto', None, or a non-negative integer."
        )
    if value is None:
        return None
    return max(0, int(value))


def validate_input_paths(
    raw_file: str | Path,
    dyr_file: str | Path | None = None,
    dyd_file: str | Path | None = None,
) -> None:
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


def _format_report_entry(entry: Any) -> str:
    cat = getattr(entry, "category", "?")
    bus = getattr(entry, "bus", 0)
    elem = str(getattr(entry, "element_id", "") or "").strip()
    param = str(getattr(entry, "parameter", "") or "").strip()
    val = str(getattr(entry, "value", "") or "").strip()
    origin = str(getattr(entry, "origin", "") or "").strip()
    note = str(getattr(entry, "note", "") or "").strip()

    parts = [f"[{cat}]"]
    if bus:
        parts.append(f"bus={bus}")
    if elem:
        parts.append(f"id={elem}")
    if param and val:
        parts.append(f"{param}={val}")
    elif param:
        parts.append(param)
    elif val:
        parts.append(val)
    if origin:
        parts.append(f"({origin})")
    line = " ".join(parts)
    if note:
        line += f" — {note}"
    return line


def _entry_limit(total: int, max_entries: int | None) -> int:
    if max_entries is None:
        return total
    return max(0, int(max_entries))


def print_reader_diagnostics(
    reader: Any,
    max_entries: int | None = 50,
    include_source: bool = False,
) -> None:
    """Print the Reader summary, bounded structured report, and warnings.

    On large grids (100-2000+ buses), `reader.report_text()` can contain tens
    of thousands of per-element `[source]` rows. By default this helper prints
    the category counts and up to `max_entries` non-source entries (`override`,
    `regularization`, `warning`, etc.) so Jupyter output stays responsive.
    """
    print("=== Reader summary ===")
    print(reader.summary())

    print("\n=== Reader report ===")
    raw_report = getattr(reader, "report", None)
    if raw_report is not None:
        entries = list(raw_report)
        if not entries:
            print("No report entries.")
        else:
            counts = Counter(
                str(getattr(e, "category", "unknown")) for e in entries
            )
            breakdown = ", ".join(
                f"{cat}: {cnt}" for cat, cnt in sorted(counts.items())
            )
            print(f"Total report entries: {len(entries)} ({breakdown})")
            if include_source:
                shown = entries
            else:
                shown = [
                    e for e in entries
                    if str(getattr(e, "category", "")).lower() != "source"
                ]
            if not shown:
                print(
                    "No non-source report entries "
                    "(pass include_source=True to display raw source entries)."
                )
            else:
                limit = _entry_limit(len(shown), max_entries)
                for entry in shown[:limit]:
                    print(f"- {_format_report_entry(entry)}")
                if len(shown) > limit:
                    print(
                        f"... (+{len(shown) - limit} more entries omitted; "
                        "increase max_entries or inspect reader.report)"
                    )
    else:
        report = reader.report_text()
        if not report:
            print("No report entries.")
        else:
            lines = report.splitlines()
            limit = _entry_limit(len(lines), max_entries)
            print("\n".join(lines[:limit]))
            if len(lines) > limit:
                print(f"... (+{len(lines) - limit} more lines omitted)")

    warnings = list(reader.warnings())
    print("\n=== Reader warnings ===")
    if warnings:
        limit = _entry_limit(len(warnings), max_entries)
        for warning in warnings[:limit]:
            print(f"- {warning}")
        if len(warnings) > limit:
            print(f"... (+{len(warnings) - limit} more warnings omitted)")
    else:
        print("No Reader warnings.")

    voltage_base_warnings = list(reader.validate_voltage_bases())
    print("\n=== Voltage-base diagnostics ===")
    if voltage_base_warnings:
        limit = _entry_limit(len(voltage_base_warnings), max_entries)
        for warning in voltage_base_warnings[:limit]:
            print(f"- {warning}")
        if len(voltage_base_warnings) > limit:
            print(
                f"... (+{len(voltage_base_warnings) - limit} more "
                "voltage-base diagnostics omitted)"
            )
    else:
        print("No voltage-base diagnostics reported by the Reader.")


def _describe_record(record: Any, source: str) -> str:
    bus = getattr(record, "bus", "?")
    model = getattr(record, "model", "?")
    machine_id = getattr(record, "id", None)
    if machine_id is None:
        machine_id = getattr(record, "machine_name", "?")
    source_line = getattr(record, "source_line", "?")
    return (
        f"{source}: model={model}, bus={bus}, id/name={machine_id}, "
        f"source_line={source_line}"
    )


def assert_no_unassigned_dynamic_models(reader: Any) -> None:
    """Raise with source-aware detail for unresolved active dynamic records."""
    unassigned_dyr = list(reader.unassigned_dynamic_models)
    unassigned_dyd = [
        item for item in reader.unassigned_dyd_models
        if bool(getattr(item, "in_service", True))
    ]
    if not unassigned_dyr and not unassigned_dyd:
        return

    lines = [
        "The Reader contains unassigned dynamic model records. Do not proceed "
        "with a dynamic topology until each record has been mapped, "
        "explicitly excluded by an implemented policy, or supported in the "
        "Reader."
    ]
    lines.extend(_describe_record(item, "DYR") for item in unassigned_dyr)
    lines.extend(_describe_record(item, "DYD") for item in unassigned_dyd)
    raise RuntimeError("\n".join(lines))


def topology_inventory(system: Any) -> pd.DataFrame:
    """Return component counts by Python-bound DPSim component type."""
    components = list(system.components)
    counts = Counter(type(component).__name__ for component in components)
    rows = [
        {"Component type": name, "Count": count}
        for name, count in sorted(counts.items())
    ]
    if not rows:
        rows = [{"Component type": "(none)", "Count": 0}]
    return pd.DataFrame(rows)


def topology_summary(system: Any) -> dict[str, int]:
    """Return basic topology sizes without assuming a network model."""
    return {
        "nodes": len(system.nodes),
        "components": len(system.components),
    }


def _node_name(dpsimpy: Any, bus_number: int) -> str:
    return dpsimpy.PSSEReader.node_name(int(bus_number))


def safe_signal_token(value: str) -> str:
    """Convert an arbitrary PSS/E device ID into a CSV-safe token."""
    cleaned = str(value).strip().upper()
    out: list[str] = []
    for ch in cleaned:
        if ("A" <= ch <= "Z") or ("0" <= ch <= "9"):
            out.append(ch)
        else:
            out.append(f"_{ord(ch):02X}")
    return "".join(out) if out else "_00"


def generator_signal_key(bus: int, machine_id: str) -> str:
    """Stable CSV signal suffix for a generator `(bus, machine_id)`."""
    return f"{int(bus)}_{safe_signal_token(machine_id)}"


def branch_signal_key(from_bus: int, to_bus: int, branch_id: str) -> str:
    """Stable CSV signal suffix for a branch/transformer `(from, to, id)`."""
    return f"{int(from_bus)}_{int(to_bus)}_{safe_signal_token(branch_id)}"


def _nodes_by_name(system: Any) -> dict[str, Any] | None:
    """Index `system.nodes` by name in one O(N) pass when `.name()` exists."""
    nodes = list(system.nodes)
    if nodes and hasattr(nodes[0], "name"):
        return {node.name(): node for node in nodes}
    if not nodes:
        return {}
    return None


def _lookup_node(
    system: Any, name: str, nodes_by_name: dict[str, Any] | None
) -> Any:
    if nodes_by_name is not None:
        if name in nodes_by_name:
            return nodes_by_name[name]
        raise KeyError(f"Node '{name}' not found in system topology.")
    return system.node(name)


def connected_bus_numbers(
    reader: Any,
    system: Any,
    dpsimpy: Any,
    nodes_by_name: dict[str, Any] | None = None,
) -> list[int]:
    """Return sorted active RAW bus numbers that actually exist in `system`.

    Filters out isolated (`IDE=4`) buses and any active bus omitted from
    `system` (e.g., an unconnected `IDE=1` bus with no incident elements).
    """
    if nodes_by_name is None:
        nodes_by_name = _nodes_by_name(system)
    if nodes_by_name is not None:
        return sorted(
            int(bus.number)
            for bus in reader.buses
            if getattr(bus, "type", 1) != 4
            and _node_name(dpsimpy, bus.number) in nodes_by_name
        )

    connected: list[int] = []
    for bus in reader.buses:
        if getattr(bus, "type", 1) == 4:
            continue
        try:
            system.node(_node_name(dpsimpy, bus.number))
        except Exception:
            continue
        connected.append(int(bus.number))
    return sorted(connected)


def attach_bus_voltage_logs(
    logger: Any,
    reader: Any,
    system: Any,
    dpsimpy: Any,
    log_buses: Iterable[int] | None = None,
) -> list[int]:
    """Log the voltage attribute of connected active RAW buses."""
    nodes_by_name = _nodes_by_name(system)
    connected = connected_bus_numbers(
        reader, system, dpsimpy, nodes_by_name=nodes_by_name
    )
    if log_buses is not None:
        requested = {int(b) for b in log_buses}
        target = [b for b in connected if b in requested]
    else:
        target = connected
    logged_buses: list[int] = []
    for number in target:
        node = _lookup_node(
            system, _node_name(dpsimpy, number), nodes_by_name
        )
        logger.log_attribute(f"v_bus{number}", "v", node)
        logged_buses.append(number)
    return logged_buses


def dynamic_generators(
    reader: Any,
    system: Any,
    dpsimpy: Any,
    comps_by_name: dict[str, Any] | None = None,
) -> list[tuple[Any, Any]]:
    """Return `(generator_record, component)` pairs for dynamic machines."""
    if comps_by_name is None:
        comps_by_name = {comp.name(): comp for comp in system.components}
    pairs: list[tuple[Any, Any]] = []
    for gen in sorted(
        reader.generators,
        key=lambda g: (int(g.bus), safe_signal_token(g.id)),
    ):
        if getattr(gen, "status", 1) != 1:
            continue
        comp_name = dpsimpy.PSSEReader.generator_name(
            int(gen.bus), str(gen.id)
        )
        comp = comps_by_name.get(comp_name)
        if comp is not None:
            pairs.append((gen, comp))
    return pairs


def _select_bus_subset(
    reader: Any,
    connected_buses: list[int],
    cap: int,
    fault_bus: int | None,
) -> list[int]:
    """Select up to `cap` buses prioritizing fault area + generators."""
    if cap <= 0:
        return []
    connected_set = set(connected_buses)
    chosen: list[int] = []
    seen: set[int] = set()

    def _add(bus_no: int) -> None:
        if (
            bus_no in connected_set
            and bus_no not in seen
            and len(chosen) < cap
        ):
            seen.add(bus_no)
            chosen.append(bus_no)

    if fault_bus is not None:
        fb = int(fault_bus)
        _add(fb)
        for br in getattr(reader, "branches", ()):
            if getattr(br, "status", 1) != 1:
                continue
            u, v = int(br.from_bus), int(br.to_bus)
            if u == fb:
                _add(v)
            elif v == fb:
                _add(u)
        for tr in getattr(reader, "transformers", ()):
            if getattr(tr, "status", 1) != 1:
                continue
            u, v = int(tr.from_bus), int(tr.to_bus)
            if u == fb:
                _add(v)
            elif v == fb:
                _add(u)

    for gen in sorted(
        getattr(reader, "generators", ()),
        key=lambda g: (
            -float(getattr(g, "mbase_mva", 0.0)),
            int(g.bus),
        ),
    ):
        if getattr(gen, "status", 1) == 1:
            _add(int(gen.bus))

    remaining = [b for b in connected_buses if b not in seen]
    slots = cap - len(chosen)
    if slots > 0 and remaining:
        idx = np.linspace(0, len(remaining) - 1, min(slots, len(remaining)))
        for pos in np.unique(np.round(idx).astype(int)):
            _add(remaining[int(pos)])

    return sorted(chosen)


def attach_dynamic_logs(
    logger: Any,
    reader: Any,
    system: Any,
    dpsimpy: Any,
    fault_switch: Any | None = None,
    log_branches: bool = True,
    log_transformers: bool = True,
    max_branch_logs: int | str | None = "auto",
    log_buses: Iterable[int] | None = None,
    fault_bus: int | None = None,
    max_bus_logs: int | str | None = "auto",
    max_gen_logs: int | str | None = "auto",
) -> dict[str, list[str]]:
    """Log bus voltages, machine states/currents, branches, and fault current.

    Designed to scale cleanly from small benchmarks (3MIB, Itaipu, Four
    Generator, IEEE 39-Bus) to very large grids (10k-70k+ buses):
    - Only connected active buses present in `system` are logged (unconnected
      `IDE=1` buses are skipped safely).
    - `max_bus_logs="auto"` logs all buses up to 100 and caps larger grids
      (prioritizing `fault_bus`, neighbors, and generator buses). Pass
      `log_buses=[...]` to select an exact subset or `max_bus_logs=None` for
      all buses unconditionally.
    - `max_gen_logs="auto"` logs all dynamic machines up to 50 and caps larger
      grids (prioritizing machines near `fault_bus` and largest `mbase_mva`).
    - `max_branch_logs="auto"` logs all branches and transformers when their
      combined count is `<= 60`, and caps larger grids to `60` (prioritizing
      elements incident to `fault_bus`).
    """
    logged: dict[str, list[str]] = {
        "buses": [],
        "generators": [],
        "branches": [],
        "transformers": [],
        "fault": [],
    }

    # 1) Connected active bus voltages (explicit subset or auto-capped)
    nodes_by_name = _nodes_by_name(system)
    connected_buses = connected_bus_numbers(
        reader, system, dpsimpy, nodes_by_name=nodes_by_name
    )
    if log_buses is not None:
        requested = {int(b) for b in log_buses}
        target_buses = [b for b in connected_buses if b in requested]
    else:
        bus_cap = _resolve_auto_cap(
            max_bus_logs, DEFAULT_AUTO_MAX_BUS_LOGS, "max_bus_logs"
        )
        if bus_cap is not None and len(connected_buses) > bus_cap:
            target_buses = _select_bus_subset(
                reader, connected_buses, bus_cap, fault_bus
            )
            fb_note = (
                f" (prioritizing Bus {int(fault_bus)} + generators)."
                if fault_bus is not None
                else " (prioritizing generator buses)."
            )
            print(
                f"attach_dynamic_logs: capping bus-voltage logs to "
                f"{len(target_buses)} of {len(connected_buses)} connected "
                f"buses{fb_note}"
            )
        else:
            target_buses = connected_buses

    for number in target_buses:
        node = _lookup_node(
            system, _node_name(dpsimpy, number), nodes_by_name
        )
        col = f"v_bus{number}"
        logger.log_attribute(col, "v", node)
        logged["buses"].append(col)

    comps_by_name: dict[str, Any] | None = None

    def _get_comps_by_name() -> dict[str, Any]:
        nonlocal comps_by_name
        if comps_by_name is None:
            comps_by_name = {comp.name(): comp for comp in system.components}
        return comps_by_name

    # 2) Dynamic synchronous machines: terminal V/I and internal states
    machine_attrs = (
        ("v_gen", "v_intf"),
        ("i_gen", "i_intf"),
        ("wr_gen", "w_r"),
        ("Te_gen", "Te"),
        ("Tm_gen", "Tm"),
        ("Ef_gen", "Ef"),
        ("dl_gen", "delta"),
    )
    gen_cap = _resolve_auto_cap(
        max_gen_logs, DEFAULT_AUTO_MAX_GEN_LOGS, "max_gen_logs"
    )
    fb = int(fault_bus) if fault_bus is not None else None
    dyn_gens = dynamic_generators(
        reader, system, dpsimpy, comps_by_name=_get_comps_by_name()
    )

    if gen_cap is not None and len(dyn_gens) > gen_cap:
        ranked = sorted(
            dyn_gens,
            key=lambda pair: (
                0 if (fb is not None and int(pair[0].bus) == fb) else 1,
                -float(getattr(pair[0], "mbase_mva", 0.0)),
                int(pair[0].bus),
                safe_signal_token(pair[0].id),
            ),
        )[:gen_cap]
        ranked.sort(
            key=lambda pair: (
                int(pair[0].bus), safe_signal_token(pair[0].id)
            )
        )
        print(
            f"attach_dynamic_logs: capping dynamic-generator logs to "
            f"{len(ranked)} of {len(dyn_gens)} machines."
        )
        dyn_gens = ranked

    trstab_attrs = (
        ("v_gen", "v_intf"),
        ("i_gen", "i_intf"),
        ("wr_gen", "w_r"),
        ("Pe_gen", "P_elec"),
        ("Pm_gen", "P_mech"),
        ("dl_gen", "delta_r"),
    )
    for gen, comp in dyn_gens:
        key = generator_signal_key(gen.bus, gen.id)
        is_trstab = "TrStab" in type(comp).__name__
        attrs = trstab_attrs if is_trstab else machine_attrs
        for prefix, attr in attrs:
            logger.log_attribute(f"{prefix}_{key}", attr, comp)
        logged["generators"].append(key)

    # 3 & 4) Branches and two-winding transformers with auto-capping
    branch_candidates: list[tuple[str, str, str, str, tuple[int, int]]] = []
    if log_branches:
        for br in sorted(
            reader.branches,
            key=lambda b: (
                int(b.from_bus), int(b.to_bus), safe_signal_token(b.id)
            ),
        ):
            if getattr(br, "status", 1) != 1:
                continue
            comp_name = dpsimpy.PSSEReader.branch_name(
                int(br.from_bus), int(br.to_bus), str(br.id)
            )
            key = branch_signal_key(br.from_bus, br.to_bus, br.id)
            ends = (int(br.from_bus), int(br.to_bus))
            branch_candidates.append(
                ("branches", f"i_br_{key}", key, comp_name, ends)
            )

    if log_transformers:
        for tr in sorted(
            reader.transformers,
            key=lambda t: (
                int(t.from_bus), int(t.to_bus), safe_signal_token(t.id)
            ),
        ):
            if getattr(tr, "status", 1) != 1:
                continue
            comp_name = dpsimpy.PSSEReader.transformer_name(
                int(tr.from_bus), int(tr.to_bus), str(tr.id)
            )
            key = branch_signal_key(tr.from_bus, tr.to_bus, tr.id)
            ends = (int(tr.from_bus), int(tr.to_bus))
            branch_candidates.append(
                ("transformers", f"i_tr_{key}", key, comp_name, ends)
            )

    cap = _resolve_auto_cap(
        max_branch_logs, DEFAULT_AUTO_MAX_BRANCH_LOGS, "max_branch_logs"
    )
    branch_items: list[tuple[str, str, str, Any, tuple[int, int]]] = []
    if branch_candidates:
        comp_map = _get_comps_by_name()
        for bucket, col_name, key, comp_name, ends in branch_candidates:
            comp = comp_map.get(comp_name)
            if comp is not None:
                branch_items.append((bucket, col_name, key, comp, ends))
        if cap is not None and len(branch_items) > cap:
            if fb is not None:
                branch_items.sort(key=lambda item: 0 if fb in item[4] else 1)
            suffix = (
                f" (prioritizing Bus {fb})." if fb is not None else "."
            )
            print(
                f"attach_dynamic_logs: capping branch/transformer current "
                f"logs to {cap} of {len(branch_items)} active elements{suffix}"
            )
            branch_items = branch_items[:cap]

    for bucket, col_name, key, comp, _ in branch_items:
        logger.log_attribute(col_name, "i_intf", comp)
        logged[bucket].append(key)

    # 5) Optional fault switch current
    if fault_switch is not None:
        logger.log_attribute("i_fault", "i_intf", fault_switch)
        logged["fault"].append("i_fault")

    return logged


def save_run_metadata(
    log_dir: str | Path,
    *,
    case_name: str,
    domain: str,
    simulation_name: str,
    time_step: float,
    final_time: float,
    run_fault: bool = False,
    fault_bus: int | None = None,
    t_fault_on: float | None = None,
    t_fault_clear: float | None = None,
    machine_model: str | None = None,
) -> Path:
    """Write lightweight run metadata next to the DPSim CSV."""
    target = Path(log_dir) / "run_metadata.json"
    target.parent.mkdir(parents=True, exist_ok=True)
    has_fault = bool(run_fault)
    payload = {
        "case_name": str(case_name),
        "domain": str(domain).upper(),
        "simulation_name": str(simulation_name),
        "time_step": float(time_step),
        "final_time": float(final_time),
        "run_fault": has_fault,
        "fault_bus": (
            int(fault_bus) if (has_fault and fault_bus is not None) else None
        ),
        "t_fault_on": (
            float(t_fault_on)
            if (has_fault and t_fault_on is not None)
            else None
        ),
        "t_fault_clear": (
            float(t_fault_clear)
            if (has_fault and t_fault_clear is not None)
            else None
        ),
        "machine_model": (
            str(machine_model) if machine_model is not None else None
        ),
    }
    target.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return target


def load_run_metadata(log_dir: str | Path) -> dict[str, Any] | None:
    """Read `run_metadata.json` from a simulation log directory if present."""
    target = Path(log_dir) / "run_metadata.json"
    if not target.is_file():
        return None
    return json.loads(target.read_text(encoding="utf-8"))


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


def pf_voltage_table(
    reader: Any,
    pf_results: Any,
    system: Any | None = None,
    dpsimpy: Any | None = None,
) -> pd.DataFrame:
    """Build a bus-voltage table from the final logged PF phasors.

    Handles unconnected `IDE=1` buses gracefully (skips active buses absent
    from the PF topology/CSV unless `system` and `dpsimpy` confirm they are
    present).
    """
    bus_by_num = {int(bus.number): bus for bus in reader.buses}
    if system is not None and dpsimpy is not None:
        bus_numbers = connected_bus_numbers(reader, system, dpsimpy)
        strict_keys = True
    else:
        bus_numbers = [
            int(bus.number)
            for bus in reader.buses
            if getattr(bus, "type", 1) != 4
        ]
        strict_keys = False

    rows = []
    for number in bus_numbers:
        bus = bus_by_num[number]
        key = f"v_bus{number}"
        if key not in pf_results:
            if strict_keys:
                raise KeyError(
                    f"PF result does not contain '{key}'. "
                    "Check the bus-voltage logger."
                )
            continue
        voltage = last_complex_value(pf_results[key])
        base_voltage_v = float(reader.effective_base_kv(number)) * 1e3
        if not np.isfinite(base_voltage_v) or base_voltage_v <= 0.0:
            raise ValueError(
                f"Bus {number} has an invalid effective voltage base "
                f"({base_voltage_v / 1e3} kV). Review the Reader diagnostics "
                "or register a justified voltage-base override."
            )
        v_pu = (
            abs(voltage) / base_voltage_v if base_voltage_v > 0 else np.nan
        )
        is_finite = bool(
            np.isfinite(voltage.real) and np.isfinite(voltage.imag)
        )
        rows.append({
            "Bus": number,
            "Name": str(bus.name),
            "Base voltage [kV]": base_voltage_v / 1e3,
            "V [V]": abs(voltage),
            "V [pu]": v_pu,
            "Angle [deg]": float(np.degrees(np.angle(voltage))),
            "Finite": is_finite,
        })
    if not rows:
        raise KeyError(
            "PF result does not contain any 'v_bus<n>' bus-voltage channels "
            "for this case."
        )
    return pd.DataFrame(rows).set_index("Bus")


def validate_dynamic_initial_voltages(
    reader: Any,
    system_dynamic: Any,
    dpsimpy: Any,
    pf_results: Any,
    rtol: float = 1e-7,
    atol_v: float = 1e-3,
) -> pd.DataFrame:
    """Compare Reader-created dynamic initial bus phasors against solved PF.

    This checks the initial phasor seed transferred by build_dynamic_topology.
    For EMT, it validates the phasor initial condition stored on each topology
    node; it does not compare an instantaneous EMT waveform sample to an RMS
    phasor.
    """
    nodes_by_name = _nodes_by_name(system_dynamic)
    rows = []
    for number in connected_bus_numbers(
        reader, system_dynamic, dpsimpy, nodes_by_name=nodes_by_name
    ):
        key = f"v_bus{number}"
        if key not in pf_results:
            raise KeyError(
                f"PF result does not contain '{key}'. "
                "Check the PF voltage logger."
            )

        v_pf = last_complex_value(pf_results[key])
        node = _lookup_node(
            system_dynamic, _node_name(dpsimpy, number), nodes_by_name
        )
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
        finite = all(
            np.isfinite(x)
            for x in (v_pf.real, v_pf.imag, v_initial.real, v_initial.imag)
        )
        passed = bool(
            finite and np.isclose(v_initial, v_pf, rtol=rtol, atol=atol_v)
        )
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


_MACHINE_MODEL_ATTRS = {
    "vbr3": "VBR3",
    "vbr4": "VBR4",
    "vbr5": "VBR5",
    "vbr6a": "VBR6a",
    "vbr6b": "VBR6b",
}


def apply_machine_model_selection(
    reader: Any,
    dpsimpy: Any,
    machine_model: Any = "auto",
    reason: str | None = None,
) -> str:
    """Apply the user-selected DPSim VBR machine order on `reader`.

    Parameters
    ----------
    machine_model:
        ``"auto"`` or ``None`` uses the Reader's DYR-derived default
        (``GENSAE``/``GENSAL`` -> ``VBR5``, ``GENROU``/``GENROE`` -> ``VBR6b``).
        Otherwise pass ``"VBR3"``, ``"VBR4"``, ``"VBR5"``, ``"VBR6a"``,
        ``"VBR6b"``, or a ``dpsimpy.PSSEGeneratorModelKind`` value.
    """
    if machine_model is None:
        reader.clear_default_generator_model()
        return "auto"

    if isinstance(machine_model, str):
        cleaned = machine_model.strip()
        if cleaned == "" or cleaned.lower() == "auto":
            reader.clear_default_generator_model()
            return "auto"
        attr = _MACHINE_MODEL_ATTRS.get(cleaned.lower())
        if attr is None:
            valid = ", ".join(["'auto'"] + [f"'{v}'" for v in _MACHINE_MODEL_ATTRS.values()])
            raise ValueError(
                f"Invalid MACHINE_MODEL={machine_model!r}. Choose one of: {valid}."
            )
        kind = getattr(dpsimpy.PSSEGeneratorModelKind, attr)
        label = attr
    else:
        kind = machine_model
        label = getattr(kind, "name", str(kind))

    note = (
        reason
        if reason
        else f"User-selected study-wide VBR machine order ({label})."
    )
    reader.set_default_generator_model(kind, note)
    return label


def validate_time_settings(
    time_step: float, final_time: float, label: str = "simulation"
) -> None:
    """Validate a positive, finite simulation timestep and time horizon."""
    if not np.isfinite(float(time_step)) or float(time_step) <= 0.0:
        raise ValueError(
            f"{label}: time_step must be a positive finite number."
        )
    if not np.isfinite(float(final_time)) or float(final_time) <= 0.0:
        raise ValueError(
            f"{label}: final_time must be a positive finite number."
        )
    if float(time_step) > float(final_time):
        raise ValueError(f"{label}: time_step must not exceed final_time.")


def validate_fault_configuration(
    bus_numbers: Iterable[int],
    run_fault: bool,
    fault_bus: int | None,
    t_fault_on: float,
    t_fault_clear: float,
    final_time: float,
    r_open: float,
    r_closed: float,
) -> None:
    """Validate the optional balanced three-phase bus-to-ground fault setup."""
    if not isinstance(run_fault, (bool, np.bool_)):
        raise TypeError("RUN_FAULT must be a boolean.")
    if not run_fault:
        return
    if (
        fault_bus is None
        or isinstance(fault_bus, (bool, np.bool_))
        or not isinstance(fault_bus, (int, np.integer))
    ):
        raise ValueError(
            "RUN_FAULT=True requires FAULT_BUS to be an integer bus."
        )
    if int(fault_bus) not in {int(number) for number in bus_numbers}:
        raise ValueError(
            f"FAULT_BUS={fault_bus} is not present in the RAW case."
        )
    numeric = (t_fault_on, t_fault_clear, final_time, r_open, r_closed)
    if not all(np.isfinite(float(value)) for value in numeric):
        raise ValueError(
            "Fault times, simulation final time and resistances must be "
            "finite."
        )
    if not (0.0 <= t_fault_on < t_fault_clear < final_time):
        raise ValueError(
            "Require 0 <= T_FAULT_ON < T_FAULT_CLEAR < FINAL_TIME."
        )
    if r_closed <= 0.0 or r_open <= r_closed:
        raise ValueError(
            "Require R_FAULT_CLOSED > 0 and R_FAULT_OPEN > R_FAULT_CLOSED."
        )


def add_balanced_bus_fault(
    system: Any,
    dpsimpy: Any,
    domain: str,
    fault_bus: int,
    r_open: float,
    r_closed: float,
) -> Any:
    """Add a balanced three-phase bus-to-ground fault switch to a system.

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
        fault.set_parameters(
            to_three_phase(float(r_open)),
            to_three_phase(float(r_closed)),
            False,
        )
        fault.open()
        fault.connect([dpsimpy.emt.SimNode.gnd, node])
    else:
        raise ValueError(
            f"Unsupported fault domain '{domain}'. Use SP, DP or EMT."
        )

    system.add_component(fault)
    return fault


def add_fault_events(
    simulation: Any,
    dpsimpy: Any,
    domain: str,
    fault_switch: Any,
    t_fault_on: float,
    t_fault_clear: float,
) -> None:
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
