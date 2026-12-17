"""Centralized, scalable plotting helpers for PSS/E Reader cases.

Visual conventions follow the New England multi-domain style:
- One panel per domain (`SP`, `DP`, `EMT`), stacked vertically when comparing
  multiple domains and single-panel inside individual domain notebooks.
- Every bus, generator, or branch is plotted in its own distinct color with a
  side legend and thickened legend lines.
- Scales automatically from small benchmarks (6-11 buses) to medium and large
  grids (39 buses, 100+ buses): color palettes extend smoothly beyond 36
  series, EMT waveforms are downsampled for rendering speed, legends stay
  bounded on very large networks, and branch current plots highlight
  fault-adjacent + top-N branches when the branch count is large.
"""

from __future__ import annotations

import colorsys
from pathlib import Path
from typing import Any, Callable, Sequence

import matplotlib
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from .reader_helpers import (
    branch_signal_key,
    dpsim_csv_path,
    generator_signal_key,
    load_run_metadata,
    safe_signal_token,
)

MAX_PLOT_POINTS = 20_000

DOMAIN_STYLES: dict[str, dict[str, Any]] = {
    "EMT": dict(color="tab:blue", ls="-", lw=1.5),
    "DP": dict(color="tab:orange", ls="-.", lw=1.4),
    "SP": dict(color="tab:green", ls="--", lw=1.2),
}

_SQRT_2_OVER_3 = float(np.sqrt(2.0 / 3.0))
_SQRT_3 = float(np.sqrt(3.0))


def _palette_colors(name: str, stride: int = 1) -> list[Any]:
    cmap = matplotlib.colormaps[name]
    raw = list(getattr(cmap, "colors"))
    return raw[0::stride]


def distinct_colors(count: int) -> list[tuple[float, float, float]]:
    """Return `count` visually distinct RGB colors (saturated first)."""
    base = (
        _palette_colors("tab10")
        + _palette_colors("Set1")
        + _palette_colors("Dark2")
        + _palette_colors("tab20", stride=2)
        + _palette_colors("tab20b", stride=2)
        + _palette_colors("tab20c", stride=2)
    )
    seen: set[tuple[int, int, int]] = set()
    colors: list[tuple[float, float, float]] = []
    for c in base:
        rgb = (float(c[0]), float(c[1]), float(c[2]))
        key = (round(rgb[0] * 255), round(rgb[1] * 255), round(rgb[2] * 255))
        if key not in seen:
            seen.add(key)
            colors.append(rgb)
    if count <= len(colors):
        return colors[:count]

    # Golden-ratio hue walk for arbitrarily large networks (100+ buses).
    golden_ratio = 0.618033988749895
    hue = 0.13
    while len(colors) < count:
        idx = len(colors)
        sat = 0.85 if (idx % 2 == 0) else 0.62
        val = 0.82 if (idx % 3 != 0) else 0.65
        colors.append(colorsys.hsv_to_rgb(hue % 1.0, sat, val))
        hue += golden_ratio
    return colors


# ---------------------------------------------------------------------------
# Signal extraction utilities (domain-consistent across SP, DP, and EMT)
# ---------------------------------------------------------------------------

def real_1d(values: Any, n: int | None = None) -> np.ndarray:
    """Coerce a VILLAS/DPSim TimeSeries value array to a 1-D float array."""
    arr = np.real(np.asarray(values))
    if n is None:
        n = arr.shape[0]
    if arr.ndim > 1:
        arr = arr.reshape(n, -1)[:, 0]
    return np.asarray(arr, dtype=float)


def _complex_1d(values: Any, n: int | None = None) -> np.ndarray:
    arr = np.asarray(values)
    if n is None:
        n = arr.shape[0]
    if arr.ndim > 1:
        arr = arr.reshape(n, -1)[:, 0]
    return np.asarray(arr, dtype=np.complex128)


def _three_phase_rms_equiv(
    ts_data: Any, prefix: str
) -> tuple[np.ndarray, np.ndarray]:
    """Return `(t, sqrt(a^2 + b^2 + c^2))` for a 3-phase EMT channel."""
    s0 = ts_data[f"{prefix}_0"]
    t = np.asarray(s0.time, dtype=float)
    phases = [
        real_1d(ts_data[f"{prefix}_{ph}"].values, len(t)) for ph in range(3)
    ]
    mag_3ph = np.sqrt(sum(v * v for v in phases))
    return t, mag_3ph


def has_signal(ts_data: Any, domain: str, prefix: str) -> bool:
    """Return True if `prefix` (or EMT 3-phase channels) exists."""
    if domain.upper() == "EMT":
        return f"{prefix}_0" in ts_data or prefix in ts_data
    return prefix in ts_data


def active_bus_numbers(reader: Any) -> list[int]:
    """Return sorted active (non-isolated) bus numbers from `reader`."""
    return sorted(
        int(b.number) for b in reader.buses if getattr(b, "type", 1) != 4
    )


def logged_dynamic_generators(reader: Any, ts_data: Any) -> list[Any]:
    """Return active RAW generators that have logged machine channels."""
    gens = []
    for gen in sorted(
        reader.generators,
        key=lambda g: (int(g.bus), safe_signal_token(g.id)),
    ):
        if getattr(gen, "status", 1) != 1:
            continue
        key = generator_signal_key(gen.bus, gen.id)
        if f"wr_gen_{key}" in ts_data or f"Te_gen_{key}" in ts_data:
            gens.append(gen)
    return gens


def generator_label(
    gen: Any, multi_id_buses: set[int] | None = None
) -> str:
    """Compact label `G<bus>` (or `G<bus>/<id>` for multi-machine buses)."""
    bus = int(gen.bus)
    gid = str(gen.id).strip()
    if multi_id_buses and bus in multi_id_buses:
        return f"G{bus}/{gid}"
    return f"G{bus}"


def _multi_id_generator_buses(gens: Sequence[Any]) -> set[int]:
    counts: dict[int, int] = {}
    for g in gens:
        counts[int(g.bus)] = counts.get(int(g.bus), 0) + 1
    return {b for b, c in counts.items() if c > 1}


def _machine_inertia_and_mva(
    reader: Any, gen: Any
) -> tuple[float | None, float]:
    """Extract `(H [s], base_MVA)` from resolved DYR/DYD + RAW records."""
    mbase = float(getattr(gen, "mbase_mva", 0.0))
    try:
        models = reader.dynamic_models_for_generator(
            int(gen.bus), str(gen.id)
        )
    except Exception:
        return None, mbase

    for model in models:
        name = str(model.model).upper()
        params = list(model.parameters)
        model_mva = float(getattr(model, "model_base_mva", 0.0))
        if model_mva > 0.0:
            mbase = model_mva
        if name in {"GENSAE", "GENSAL"} and len(params) > 3:
            return float(params[3]), mbase
        if name in {"GENROU", "GENROE"} and len(params) > 4:
            return float(params[4]), mbase
    return None, mbase


def select_reference_generator(
    reader: Any,
    gens: Sequence[Any],
    ref_bus: int | None = None,
) -> Any | None:
    """Choose a reference generator for relative rotor angle plots.

    If `ref_bus` is given and matches a logged generator, use it. Otherwise
    select the dynamic machine with the largest inertia energy `H * S_base`
    (falling back to the first generator if inertia cannot be resolved).
    """
    if not gens:
        return None
    if ref_bus is not None:
        for g in gens:
            if int(g.bus) == int(ref_bus):
                return g
    best = None
    best_energy = -1.0
    for g in gens:
        h_s, mva = _machine_inertia_and_mva(reader, g)
        if h_s is not None and h_s > 0.0 and mva > 0.0:
            energy = h_s * mva
            if energy > best_energy:
                best_energy = energy
                best = g
    return best if best is not None else gens[0]


def bus_voltage_pu(
    ts_data: Any, domain: str, reader: Any, bus: int
) -> tuple[np.ndarray, np.ndarray]:
    """Return `(t, |V|_LL_RMS / V_base)` in p.u. across SP, DP, EMT."""
    base_v = float(reader.effective_base_kv(int(bus))) * 1e3
    prefix = f"v_bus{int(bus)}"
    if domain.upper() == "EMT":
        t, vll_rms = _three_phase_rms_equiv(ts_data, prefix)
        return t, vll_rms / base_v
    series = ts_data[prefix]
    t = np.asarray(series.time, dtype=float)
    vals = _complex_1d(series.values, len(t))
    return t, np.abs(vals) / base_v


def bus_voltage_angle_deg(
    ts_data: Any, domain: str, bus: int
) -> tuple[np.ndarray, np.ndarray]:
    """Return `(t, angle_deg)` for phasor domains SP/DP."""
    if domain.upper() == "EMT":
        raise ValueError(
            "Nodal phasor angle is only defined for SP/DP domains."
        )
    series = ts_data[f"v_bus{int(bus)}"]
    t = np.asarray(series.time, dtype=float)
    vals = _complex_1d(series.values, len(t))
    return t, np.degrees(np.angle(vals))


def bus_phase_a_waveform_kv(
    ts_data: Any,
    domain: str,
    bus: int,
    f_nom: float = 60.0,
    dt_wave: float = 50e-6,
) -> tuple[np.ndarray, np.ndarray]:
    """Return phase-A instantaneous voltage waveform in kV peak.

    EMT uses `v_bus<bus>_0` directly; SP/DP backshift the complex L-L RMS
    phasor by `f_nom` and scale by `sqrt(2/3)` to phase-A peak.
    """
    domain_u = domain.upper()
    if domain_u == "EMT":
        series = ts_data[f"v_bus{int(bus)}_0"]
        t = np.asarray(series.time, dtype=float)
        return t, real_1d(series.values, len(t)) / 1e3
    wave = (
        ts_data[f"v_bus{int(bus)}"]
        .interpolate(float(dt_wave))
        .frequency_shift(float(f_nom))
    )
    t = np.asarray(wave.time, dtype=float)
    return t, real_1d(wave.values, len(t)) * _SQRT_2_OVER_3 / 1e3


def generator_scalar(
    ts_data: Any, prefix: str, gen: Any
) -> tuple[np.ndarray, np.ndarray]:
    """Read a real scalar generator signal (`wr_gen`, `Te_gen`, etc.)."""
    key = generator_signal_key(gen.bus, gen.id)
    series = ts_data[f"{prefix}_{key}"]
    t = np.asarray(series.time, dtype=float)
    return t, real_1d(series.values, len(t))


def generator_frequency_hz(
    ts_data: Any, reader: Any, gen: Any
) -> tuple[np.ndarray, np.ndarray]:
    """Return `(t, rotor_frequency_Hz)`."""
    t, wr = generator_scalar(ts_data, "wr_gen", gen)
    return t, wr * float(reader.frequency_hz)


def relative_rotor_angle_deg(
    ts_data: Any, gen: Any, ref_gen: Any | None
) -> tuple[np.ndarray, np.ndarray]:
    """Return unwrapped rotor angle in degrees (relative to `ref_gen`)."""
    t, delta = generator_scalar(ts_data, "dl_gen", gen)
    if ref_gen is None:
        return t, np.degrees(np.unwrap(delta))
    _, delta_ref = generator_scalar(ts_data, "dl_gen", ref_gen)
    return t, np.degrees(np.unwrap(delta) - np.unwrap(delta_ref))


def coi_frequency_hz(
    ts_data: Any,
    reader: Any,
    gens: Sequence[Any],
) -> tuple[np.ndarray, np.ndarray] | None:
    """Compute inertia-weighted Center-of-Inertia (COI) frequency in Hz."""
    weights: list[tuple[Any, float]] = []
    for g in gens:
        h_s, mva = _machine_inertia_and_mva(reader, g)
        if h_s is not None and h_s > 0.0 and mva > 0.0:
            weights.append((g, h_s * mva))
    if not weights:
        return None
    total_w = sum(w for _, w in weights)
    t_ref, f0 = generator_frequency_hz(ts_data, reader, weights[0][0])
    coi = weights[0][1] * f0
    for g, w in weights[1:]:
        _, fg = generator_frequency_hz(ts_data, reader, g)
        coi = coi + w * fg
    return t_ref, coi / total_w


def _three_phase_current_3ph_amp(
    ts_data: Any, domain: str, col_prefix: str
) -> tuple[np.ndarray, np.ndarray]:
    """Return `(t, |I|_3ph_equiv)` in A (`|I_ph1|` SP/DP; 3-ph norm EMT)."""
    if domain.upper() == "EMT":
        return _three_phase_rms_equiv(ts_data, col_prefix)
    series = ts_data[col_prefix]
    t = np.asarray(series.time, dtype=float)
    vals = _complex_1d(series.values, len(t))
    return t, np.abs(vals)


def generator_current_ka_rms(
    ts_data: Any, domain: str, gen: Any
) -> tuple[np.ndarray, np.ndarray]:
    """Return generator physical phase RMS current magnitude in kA."""
    key = generator_signal_key(gen.bus, gen.id)
    t, i_3ph = _three_phase_current_3ph_amp(ts_data, domain, f"i_gen_{key}")
    return t, (i_3ph / _SQRT_3) / 1e3


def generator_current_pu(
    ts_data: Any, domain: str, reader: Any, gen: Any
) -> tuple[np.ndarray, np.ndarray]:
    """Return generator current magnitude in p.u. on machine base."""
    key = generator_signal_key(gen.bus, gen.id)
    t, i_3ph = _three_phase_current_3ph_amp(ts_data, domain, f"i_gen_{key}")
    _, mva = _machine_inertia_and_mva(reader, gen)
    s_base_va = (mva if mva > 0.0 else float(reader.base_mva)) * 1e6
    v_base = float(reader.effective_base_kv(int(gen.bus))) * 1e3
    i_base_3ph = s_base_va / v_base
    return t, i_3ph / i_base_3ph


def branch_current_ka_rms(
    ts_data: Any, domain: str, prefix: str, key: str
) -> tuple[np.ndarray, np.ndarray]:
    """Return branch/transformer physical phase RMS current in kA."""
    t, i_3ph = _three_phase_current_3ph_amp(
        ts_data, domain, f"{prefix}_{key}"
    )
    return t, (i_3ph / _SQRT_3) / 1e3


def fault_current_phase_a_ka(
    ts_data: Any,
    domain: str,
    f_nom: float = 60.0,
    dt_wave: float = 50e-6,
) -> tuple[np.ndarray, np.ndarray] | None:
    """Return phase-A instantaneous fault current in kA peak."""
    domain_u = domain.upper()
    if domain_u == "EMT":
        if "i_fault_0" in ts_data:
            key = "i_fault_0"
        elif "i_fault" in ts_data:
            key = "i_fault"
        else:
            return None
        series = ts_data[key]
        t = np.asarray(series.time, dtype=float)
        return t, real_1d(series.values, len(t)) / 1e3
    if "i_fault" not in ts_data:
        return None
    wave = (
        ts_data["i_fault"]
        .interpolate(float(dt_wave))
        .frequency_shift(float(f_nom))
    )
    t = np.asarray(wave.time, dtype=float)
    return t, real_1d(wave.values, len(t)) * _SQRT_2_OVER_3 / 1e3


def fault_current_rms_ka(
    ts_data: Any, domain: str
) -> tuple[np.ndarray, np.ndarray] | None:
    """Return phase RMS fault current in kA."""
    domain_u = domain.upper()
    if domain_u == "EMT":
        has_3ph = all(f"i_fault_{ph}" in ts_data for ph in range(3))
        if has_3ph:
            t, i_3ph = _three_phase_rms_equiv(ts_data, "i_fault")
            return t, (i_3ph / _SQRT_3) / 1e3
        if "i_fault" in ts_data:
            series = ts_data["i_fault"]
            t = np.asarray(series.time, dtype=float)
            vals = real_1d(series.values, len(t))
            return t, np.abs(vals) / (np.sqrt(2.0) * 1e3)
        return None
    if "i_fault" not in ts_data:
        return None
    series = ts_data["i_fault"]
    t = np.asarray(series.time, dtype=float)
    vals = _complex_1d(series.values, len(t))
    return t, (np.abs(vals) / _SQRT_3) / 1e3


# ---------------------------------------------------------------------------
# Multi-domain result discovery & quantitative diagnostic tables
# ---------------------------------------------------------------------------

def discover_domain_results(
    log_root: str | Path,
    case_name: str,
    run_fault: bool,
    readtools_module: Any,
    domains: Sequence[str] = ("SP", "DP", "EMT"),
) -> tuple[list[tuple[str, Any]], dict[str, dict[str, Any]]]:
    """Load available SP/DP/EMT CSV results from `log_root`."""
    tag = "FAULT" if run_fault else "NOFAULT"
    domain_data: list[tuple[str, Any]] = []
    metadata_by_domain: dict[str, dict[str, Any]] = {}

    for domain in domains:
        dom = str(domain).upper()
        sim_name = f"{case_name}_{tag}_{dom}"
        csv_path = dpsim_csv_path(log_root, sim_name)
        if not csv_path.is_file():
            continue
        ts_data = readtools_module.read_timeseries_dpsim(str(csv_path))
        domain_data.append((dom, ts_data))
        meta = load_run_metadata(csv_path.parent)
        if meta is not None:
            metadata_by_domain[dom] = meta

    return domain_data, metadata_by_domain


def resolve_fault_info(
    metadata_by_domain: dict[str, dict[str, Any]],
    *,
    run_fault: bool = False,
    fault_bus: int | None = None,
    t_fault_on: float | None = None,
    t_fault_clear: float | None = None,
) -> dict[str, Any]:
    """Build a unified fault-info dict from explicit args and run metadata."""
    info = {
        "run_fault": bool(run_fault),
        "fault_bus": fault_bus,
        "t_fault_on": t_fault_on,
        "t_fault_clear": t_fault_clear,
    }
    if not info["run_fault"]:
        return info
    for meta in metadata_by_domain.values():
        if not meta.get("run_fault"):
            continue
        if info["fault_bus"] is None:
            info["fault_bus"] = meta.get("fault_bus")
        if info["t_fault_on"] is None:
            info["t_fault_on"] = meta.get("t_fault_on")
        if info["t_fault_clear"] is None:
            info["t_fault_clear"] = meta.get("t_fault_clear")
    return info


def stability_summary_table(
    reader: Any,
    domain_data: Sequence[tuple[str, Any]],
    fault_info: dict[str, Any] | None = None,
) -> pd.DataFrame:
    """Summarize finite checks, voltage range, and rotor frequency spread."""
    f_nom = float(reader.frequency_hz)
    buses = active_bus_numbers(reader)
    rows = []
    for domain, ts_data in domain_data:
        v_mins, v_maxs, all_finite = [], [], True
        t_end = 0.0
        for b in buses:
            if not has_signal(ts_data, domain, f"v_bus{b}"):
                continue
            t, v_pu = bus_voltage_pu(ts_data, domain, reader, b)
            t_end = max(t_end, float(t[-1]))
            if not np.all(np.isfinite(v_pu)):
                all_finite = False
            v_mins.append(float(np.nanmin(v_pu)))
            v_maxs.append(float(np.nanmax(v_pu)))

        gens = logged_dynamic_generators(reader, ts_data)
        f_devs = []
        for g in gens:
            _, f_hz = generator_frequency_hz(ts_data, reader, g)
            if not np.all(np.isfinite(f_hz)):
                all_finite = False
            f_devs.append(float(np.nanmax(np.abs(f_hz - f_nom))))

        row: dict[str, Any] = {
            "Domain": domain,
            "Horizon [s]": t_end,
            "Finite": all_finite,
            "Min |V| [pu]": min(v_mins) if v_mins else np.nan,
            "Max |V| [pu]": max(v_maxs) if v_maxs else np.nan,
            "Max |f - f0| [Hz]": max(f_devs) if f_devs else np.nan,
            "Generators logged": len(gens),
        }
        if fault_info and fault_info.get("run_fault"):
            fc = fault_current_rms_ka(ts_data, domain)
            row["Peak fault |I| [kA RMS]"] = (
                float(np.nanmax(fc[1])) if fc is not None else np.nan
            )
        rows.append(row)
    return pd.DataFrame(rows).set_index("Domain") if rows else pd.DataFrame()


def domain_frequency_error_table(
    reader: Any,
    domain_data: Sequence[tuple[str, Any]],
    dt_grid: float = 1e-3,
) -> pd.DataFrame:
    """Compute max and RMS rotor-frequency differences between domains."""
    by_dom = dict(domain_data)
    pairs = [
        ("SP", "DP"),
        ("EMT", "DP"),
        ("EMT", "SP"),
    ]
    rows = []
    for ref_dom, other_dom in pairs:
        if ref_dom not in by_dom or other_dom not in by_dom:
            continue
        ts_ref, ts_other = by_dom[ref_dom], by_dom[other_dom]
        gens = logged_dynamic_generators(reader, ts_ref)
        other_keys = {
            generator_signal_key(g.bus, g.id)
            for g in logged_dynamic_generators(reader, ts_other)
        }
        gens = [
            g for g in gens
            if generator_signal_key(g.bus, g.id) in other_keys
        ]
        if not gens:
            continue
        t_ref0, _ = generator_frequency_hz(ts_ref, reader, gens[0])
        t_oth0, _ = generator_frequency_hz(ts_other, reader, gens[0])
        t_max = min(float(t_ref0[-1]), float(t_oth0[-1]))
        if t_max <= 0.0:
            continue
        t_grid = np.arange(0.0, t_max + 0.5 * dt_grid, dt_grid)
        multi = _multi_id_generator_buses(gens)
        for g in gens:
            tr, fr = generator_frequency_hz(ts_ref, reader, g)
            to, fo = generator_frequency_hz(ts_other, reader, g)
            diff = np.interp(t_grid, to, fo) - np.interp(t_grid, tr, fr)
            rows.append({
                "Comparison": f"{other_dom} vs {ref_dom}",
                "Generator": generator_label(g, multi),
                "Window [s]": t_max,
                "Max |Δf| [mHz]": float(np.max(np.abs(diff)) * 1e3),
                "RMS Δf [mHz]": float(np.sqrt(np.mean(diff * diff)) * 1e3),
            })
    return pd.DataFrame(rows)


# ---------------------------------------------------------------------------
# Core New-England-style overlay plotter
# ---------------------------------------------------------------------------

def _apply_fault_markers(ax: Any, fault_info: dict[str, Any] | None) -> None:
    if not fault_info or not fault_info.get("run_fault"):
        return
    t_on = fault_info.get("t_fault_on")
    t_cl = fault_info.get("t_fault_clear")
    if t_on is not None:
        ax.axvline(float(t_on), color="k", ls=":", lw=0.9)
    if t_cl is not None:
        ax.axvline(float(t_cl), color="k", ls="--", lw=0.9)


def overlay_by_domain(
    title: str,
    ylabel: str,
    series_fn: Callable[[Any, str, Any], tuple[np.ndarray, np.ndarray]],
    keys: Sequence[Any],
    label_fn: Callable[[Any], str],
    domain_data: Sequence[tuple[str, Any]],
    *,
    domains: Sequence[str] = ("SP", "DP", "EMT"),
    fault_info: dict[str, Any] | None = None,
    ref_line: float | None = None,
    legend_title: str | None = None,
    xlim: tuple[float, float] | None = None,
    max_points: int = MAX_PLOT_POINTS,
    max_legend_items: int = 45,
) -> Any:
    """Plot one panel per domain; every item in `keys` gets its own color."""
    allowed = {d.upper() for d in domains}
    selected = [
        (d.upper(), ts) for d, ts in domain_data if d.upper() in allowed
    ]
    if not selected or not keys:
        return None

    colors = distinct_colors(len(keys))
    n_panels = len(selected)
    fig, axes = plt.subplots(
        n_panels,
        1,
        figsize=(15, 3.8 * n_panels + 0.9),
        sharex=True,
        squeeze=False,
    )

    lw = 0.75 if len(keys) > 60 else 0.95
    alpha = 0.85 if len(keys) > 60 else 1.0
    t_max_global = 0.0
    for ax, (domain, ts_data) in zip(axes[:, 0], selected):
        for i, key in enumerate(keys):
            t, y = series_fn(ts_data, domain, key)
            t = np.asarray(t, dtype=float)
            y = np.asarray(y, dtype=float)
            if len(t) == 0:
                continue
            t_max_global = max(t_max_global, float(t[-1]))
            step = max(1, len(t) // max_points)
            lbl = label_fn(key) if i < max_legend_items else None
            ax.plot(
                t[::step],
                y[::step],
                color=colors[i],
                lw=lw,
                alpha=alpha,
                label=lbl,
            )
        _apply_fault_markers(ax, fault_info)
        if ref_line is not None:
            ax.axhline(float(ref_line), color="gray", ls=":", lw=0.9)
        ax.set_title(f"{domain}")
        ax.set_ylabel(ylabel)
        if xlim is not None:
            ax.set_xlim(*xlim)
        elif t_max_global > 0.0:
            ax.set_xlim(0.0, t_max_global)
        ax.grid(True, alpha=0.3)

    axes[-1, 0].set_xlabel("Time (s)")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    if len(keys) > max_legend_items:
        hidden = len(keys) - max_legend_items
        hdr_base = legend_title or "Series"
        legend_hdr = f"{hdr_base} (first {max_legend_items}; +{hidden} more)"
    else:
        legend_hdr = legend_title or (
            "Bus" if len(keys) > 12 else "Generator"
        )

    if handles:
        ncol = 3 if len(handles) > 28 else (2 if len(handles) > 12 else 1)
        legend = fig.legend(
            handles,
            labels,
            loc="center left",
            bbox_to_anchor=(1.0, 0.5),
            ncol=ncol,
            fontsize=8,
            title=legend_hdr,
        )
        for line in legend.get_lines():
            line.set_linewidth(2.8)

    fig.suptitle(title, y=1.0)
    fig.tight_layout()
    plt.show()
    return fig


# ---------------------------------------------------------------------------
# High-level plotting suites
# ---------------------------------------------------------------------------

def plot_powerflow_summary(
    reader: Any, pf_voltage_results: pd.DataFrame
) -> Any:
    """Plot solved PF voltage magnitudes and angles vs. RAW values."""
    if pf_voltage_results.empty:
        print("No PF bus voltage results available to plot.")
        return None
    buses = list(pf_voltage_results.index)
    raw_by_bus = {int(b.number): b for b in reader.buses}
    v_pf = pf_voltage_results["V [pu]"].to_numpy(dtype=float)
    a_pf = pf_voltage_results["Angle [deg]"].to_numpy(dtype=float)
    v_raw = np.array(
        [float(raw_by_bus[b].vm_pu) for b in buses], dtype=float
    )
    a_raw = np.array(
        [float(raw_by_bus[b].va_deg) for b in buses], dtype=float
    )

    x = np.arange(len(buses))
    ms_pf = 2.0 if len(buses) > 80 else 4.5
    ms_raw = 2.5 if len(buses) > 80 else 5.5
    width = max(11, min(18, 0.45 * len(buses) + 5))
    fig, axes = plt.subplots(2, 1, figsize=(width, 7.2), sharex=True)

    dv = np.abs(v_pf - v_raw)
    axes[0].plot(
        x, v_pf, "o-", color="tab:blue", lw=1.2, ms=ms_pf, label="DPSim NRP"
    )
    axes[0].plot(
        x, v_raw, "x--", color="tab:orange", lw=1.0, ms=ms_raw,
        label="PSS/E RAW",
    )
    axes[0].set_ylabel("|V| (pu)")
    axes[0].set_title(
        f"Power-Flow Bus Voltage Profile ({len(buses)} buses, "
        f"max |ΔV| = {np.max(dv):.2e} pu)"
    )
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(loc="best")

    angle_diff = (a_pf - a_raw + 180.0) % 360.0 - 180.0
    axes[1].plot(
        x, a_pf, "o-", color="tab:green", lw=1.2, ms=ms_pf, label="DPSim NRP"
    )
    axes[1].plot(
        x, a_raw, "x--", color="tab:red", lw=1.0, ms=ms_raw,
        label="PSS/E RAW",
    )
    axes[1].set_ylabel("Angle (deg)")
    axes[1].set_xlabel("Bus" if len(buses) <= 50 else "Bus index (sorted)")
    axes[1].set_title(
        f"Power-Flow Bus Voltage Angles "
        f"(max |Δθ| = {np.max(np.abs(angle_diff)):.2e} deg)"
    )
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(loc="best")

    if len(buses) <= 50:
        axes[1].set_xticks(x)
        rot = 45 if len(buses) > 15 else 0
        axes[1].set_xticklabels(
            [str(b) for b in buses], rotation=rot, fontsize=8
        )
    else:
        top_idx = np.argsort(dv)[::-1][:5]
        top_summary = ", ".join(
            f"Bus {buses[i]} ({dv[i]:.2e} pu, {abs(angle_diff[i]):.2e} deg)"
            for i in top_idx
        )
        print(f"Top 5 PF vs RAW mismatches: {top_summary}")

    fig.tight_layout()
    plt.show()
    return fig


def _select_branch_entries(
    reader: Any,
    domain_data: Sequence[tuple[str, Any]],
    *,
    fault_bus: int | None = None,
    max_branch_curves: int = 12,
) -> list[tuple[str, str, str]]:
    """Return `(prefix, key, label)` for logged lines and transformers.

    If total logged branches exceed `max_branch_curves`, prioritizes branches
    incident to `fault_bus` followed by highest peak phase RMS current so plots
    stay legible on 39-bus and 100+ bus grids.
    """
    candidates: list[tuple[str, str, str, tuple[int, int]]] = []
    for br in sorted(
        reader.branches,
        key=lambda b: (
            int(b.from_bus), int(b.to_bus), safe_signal_token(b.id)
        ),
    ):
        if getattr(br, "status", 1) != 1:
            continue
        key = branch_signal_key(br.from_bus, br.to_bus, br.id)
        if all(has_signal(ts, dom, f"i_br_{key}") for dom, ts in domain_data):
            fb, tb = int(br.from_bus), int(br.to_bus)
            lbl = f"L{fb}-{tb} ({str(br.id).strip()})"
            candidates.append(("i_br", key, lbl, (fb, tb)))

    for tr in sorted(
        reader.transformers,
        key=lambda t: (
            int(t.from_bus), int(t.to_bus), safe_signal_token(t.id)
        ),
    ):
        if getattr(tr, "status", 1) != 1:
            continue
        key = branch_signal_key(tr.from_bus, tr.to_bus, tr.id)
        if all(has_signal(ts, dom, f"i_tr_{key}") for dom, ts in domain_data):
            fb, tb = int(tr.from_bus), int(tr.to_bus)
            lbl = f"T{fb}-{tb} ({str(tr.id).strip()})"
            candidates.append(("i_tr", key, lbl, (fb, tb)))

    if len(candidates) <= max_branch_curves:
        return [(p, k, lbl) for p, k, lbl, _ in candidates]

    # Rank by (adjacent to fault_bus, peak current in first available domain)
    ref_dom, ref_ts = domain_data[0]
    scored = []
    for p, k, lbl, ends in candidates:
        _, i_ka = branch_current_ka_rms(ref_ts, ref_dom, p, k)
        peak = float(np.nanmax(i_ka)) if len(i_ka) else 0.0
        touches_fault = fault_bus is not None and int(fault_bus) in ends
        scored.append((1 if touches_fault else 0, peak, p, k, lbl))
    scored.sort(key=lambda item: (item[0], item[1]), reverse=True)
    return [(p, k, lbl) for _, _, p, k, lbl in scored[:max_branch_curves]]


def _plot_coi_comparison(
    reader: Any,
    domain_data: Sequence[tuple[str, Any]],
    gens: Sequence[Any],
    fault_info: dict[str, Any] | None = None,
) -> Any:
    """Plot Center-of-Inertia (COI) frequency across all available domains."""
    plotted = False
    fig, ax = plt.subplots(figsize=(14, 4.0))
    for domain, ts_data in domain_data:
        coi = coi_frequency_hz(ts_data, reader, gens)
        if coi is None:
            continue
        t, f_coi = coi
        step = max(1, len(t) // MAX_PLOT_POINTS)
        style = DOMAIN_STYLES.get(domain.upper(), {})
        ax.plot(t[::step], f_coi[::step], label=domain.upper(), **style)
        plotted = True
    if not plotted:
        plt.close(fig)
        return None
    ax.axhline(float(reader.frequency_hz), color="gray", ls=":", lw=0.9)
    _apply_fault_markers(ax, fault_info)
    ax.set_title("Center of Inertia (COI) Frequency")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("COI frequency (Hz)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="best")
    fig.tight_layout()
    plt.show()
    return fig


def _plot_fault_diagnostics(
    reader: Any,
    domain_data: Sequence[tuple[str, Any]],
    fault_info: dict[str, Any],
    dt_wave: float = 50e-6,
) -> None:
    """Plot fault-bus phase-A voltage and fault current (full + zoom)."""
    if not fault_info.get("run_fault") or fault_info.get("fault_bus") is None:
        return

    fault_bus = int(fault_info["fault_bus"])
    t_on = fault_info.get("t_fault_on")
    t_cl = fault_info.get("t_fault_clear")
    f_nom = float(reader.frequency_hz)

    horizons = []
    for dom, ts in domain_data:
        if has_signal(ts, dom, f"v_bus{fault_bus}"):
            t_b, _ = bus_voltage_pu(ts, dom, reader, fault_bus)
            horizons.append(float(t_b[-1]))
    if not horizons:
        return
    t_max = min(horizons)

    windows: list[tuple[str, tuple[float, float]]] = [
        ("Full horizon", (0.0, t_max))
    ]
    if t_on is not None and t_cl is not None:
        z0 = max(0.0, float(t_on) - 0.05)
        z1 = min(t_max, float(t_cl) + 0.20)
        if z1 > z0:
            windows.append(("Fault zoom", (z0, z1)))

    order_map = {"EMT": 0, "DP": 1, "SP": 2}
    ordered = sorted(
        domain_data, key=lambda x: order_map.get(x[0].upper(), 9)
    )

    for win_label, xlim in windows:
        fig, axes = plt.subplots(2, 1, figsize=(14, 7.6), sharex=True)
        has_ifault = False
        for dom, ts in ordered:
            dom_u = dom.upper()
            style = dict(DOMAIN_STYLES.get(dom_u, {}))
            if dom_u == "EMT":
                style["lw"] = 0.9
            lbl = (
                "EMT phase A"
                if dom_u == "EMT"
                else f"{dom_u} backshift ({f_nom:g} Hz)"
            )
            t_v, v_kv = bus_phase_a_waveform_kv(
                ts, dom_u, fault_bus, f_nom=f_nom, dt_wave=dt_wave
            )
            mask_v = (t_v >= xlim[0]) & (t_v <= xlim[1])
            tv_m, vv_m = t_v[mask_v], v_kv[mask_v]
            step_v = max(1, len(tv_m) // MAX_PLOT_POINTS)
            axes[0].plot(tv_m[::step_v], vv_m[::step_v], label=lbl, **style)

            fc = fault_current_phase_a_ka(
                ts, dom_u, f_nom=f_nom, dt_wave=dt_wave
            )
            if fc is not None:
                has_ifault = True
                t_i, i_ka = fc
                mask_i = (t_i >= xlim[0]) & (t_i <= xlim[1])
                ti_m, ii_m = t_i[mask_i], i_ka[mask_i]
                step_i = max(1, len(ti_m) // MAX_PLOT_POINTS)
                axes[1].plot(
                    ti_m[::step_i], ii_m[::step_i], label=lbl, **style
                )

        axes[0].set_ylabel(f"Bus {fault_bus} phase-A voltage (kV peak)")
        axes[0].set_title(
            f"Bus {fault_bus} — Fault-bus voltage waveform ({win_label})"
        )
        axes[1].set_ylabel("Fault current phase A (kA peak)")
        axes[1].set_xlabel("Time (s)")
        axes[1].set_title(
            f"Fault-branch current at Bus {fault_bus} ({win_label})"
            if has_ifault
            else f"Fault-branch current not logged at Bus {fault_bus}"
        )
        for ax in axes:
            _apply_fault_markers(ax, fault_info)
            ax.set_xlim(*xlim)
            ax.grid(True, alpha=0.3)
            if ax.get_legend_handles_labels()[0]:
                ax.legend(loc="upper right", fontsize=8)
        fig.tight_layout()
        plt.show()


def plot_domain_suite(
    reader: Any,
    domain: str,
    ts_data: Any,
    *,
    fault_info: dict[str, Any] | None = None,
    ref_gen_bus: int | None = None,
    max_branch_curves: int = 12,
    dt_backshift: float = 50e-6,
    show_backshift: bool = False,
) -> None:
    """Standard single-domain Stage 4 plot suite for SP, DP, or EMT.

    Plots all buses/generators in distinct colors on one panel for `domain`:
    voltages, angles/waveforms, rotor frequencies + COI, relative rotor angles,
    generator currents (pu and kA), branch/transformer currents, torques
    (Te, Tm), field voltage (Efd), and fault diagnostics when `run_fault=True`.
    """
    dom = str(domain).upper()
    domain_data = [(dom, ts_data)]
    buses = active_bus_numbers(reader)
    gens = logged_dynamic_generators(reader, ts_data)
    multi = _multi_id_generator_buses(gens)

    def gen_lbl(g: Any) -> str:
        return generator_label(g, multi)

    f_nom = float(reader.frequency_hz)

    # 1) Bus voltage magnitudes (all buses, distinct colors)
    logged_buses = [b for b in buses if has_signal(ts_data, dom, f"v_bus{b}")]
    overlay_by_domain(
        f"Bus voltage magnitudes — {dom}",
        "|V| (pu, L-L RMS)",
        lambda ts, d, b: bus_voltage_pu(ts, d, reader, b),
        logged_buses,
        lambda b: f"Bus {b}",
        domain_data,
        domains=(dom,),
        fault_info=fault_info,
        ref_line=1.0,
        legend_title="Bus",
    )

    # 2) Nodal voltage angles (SP/DP) or Phase-A voltage waveforms (EMT)
    if dom in {"SP", "DP"}:
        overlay_by_domain(
            f"Bus voltage angles — {dom}",
            "Angle (deg)",
            lambda ts, d, b: bus_voltage_angle_deg(ts, d, b),
            logged_buses,
            lambda b: f"Bus {b}",
            domain_data,
            domains=(dom,),
            fault_info=fault_info,
            legend_title="Bus",
        )
    elif dom == "EMT" and logged_buses:
        overlay_by_domain(
            "Phase-A instantaneous bus voltages — EMT",
            "v_a (kV peak)",
            lambda ts, d, b: bus_phase_a_waveform_kv(ts, d, b, f_nom=f_nom),
            logged_buses,
            lambda b: f"Bus {b}",
            domain_data,
            domains=("EMT",),
            fault_info=fault_info,
            legend_title="Bus",
        )

    if gens:
        # 3) Generator rotor frequencies + COI
        overlay_by_domain(
            f"Generator rotor frequencies — {dom}",
            "Frequency (Hz)",
            lambda ts, d, g: generator_frequency_hz(ts, reader, g),
            gens,
            gen_lbl,
            domain_data,
            domains=(dom,),
            fault_info=fault_info,
            ref_line=f_nom,
            legend_title="Generator",
        )
        _plot_coi_comparison(reader, domain_data, gens, fault_info=fault_info)

        # 4) Rotor angles (relative to reference machine when >= 2 generators)
        if len(gens) >= 2:
            ref_gen = select_reference_generator(
                reader, gens, ref_bus=ref_gen_bus
            )
            assert ref_gen is not None
            ref_key = generator_signal_key(ref_gen.bus, ref_gen.id)
            other_gens = [
                g for g in gens
                if generator_signal_key(g.bus, g.id) != ref_key
            ]
            overlay_by_domain(
                f"Rotor angles relative to {gen_lbl(ref_gen)} — {dom}",
                "Angle (deg)",
                lambda ts, d, g: relative_rotor_angle_deg(ts, g, ref_gen),
                other_gens,
                gen_lbl,
                domain_data,
                domains=(dom,),
                fault_info=fault_info,
                legend_title="Generator",
            )
        else:
            overlay_by_domain(
                f"Generator rotor angle — {dom}",
                "Angle (deg)",
                lambda ts, d, g: relative_rotor_angle_deg(ts, g, None),
                gens,
                gen_lbl,
                domain_data,
                domains=(dom,),
                fault_info=fault_info,
                legend_title="Generator",
            )

        # 5) Generator currents (p.u. on machine base + kA phase RMS)
        gens_with_i = [
            g for g in gens
            if has_signal(
                ts_data, dom, f"i_gen_{generator_signal_key(g.bus, g.id)}"
            )
        ]
        if gens_with_i:
            overlay_by_domain(
                f"Generator terminal currents (p.u. on machine base) — {dom}",
                "|I| (pu)",
                lambda ts, d, g: generator_current_pu(ts, d, reader, g),
                gens_with_i,
                gen_lbl,
                domain_data,
                domains=(dom,),
                fault_info=fault_info,
                legend_title="Generator",
            )
            overlay_by_domain(
                f"Generator terminal currents (phase RMS) — {dom}",
                "|I| (kA phase RMS)",
                lambda ts, d, g: generator_current_ka_rms(ts, d, g),
                gens_with_i,
                gen_lbl,
                domain_data,
                domains=(dom,),
                fault_info=fault_info,
                legend_title="Generator",
            )

        # 6) Torques (Te, Tm) and Field voltage (Efd)
        overlay_by_domain(
            f"Electrical torque — {dom}",
            "Te (pu)",
            lambda ts, d, g: generator_scalar(ts, "Te_gen", g),
            gens,
            gen_lbl,
            domain_data,
            domains=(dom,),
            fault_info=fault_info,
            legend_title="Generator",
        )
        overlay_by_domain(
            f"Mechanical torque — {dom}",
            "Tm (pu)",
            lambda ts, d, g: generator_scalar(ts, "Tm_gen", g),
            gens,
            gen_lbl,
            domain_data,
            domains=(dom,),
            fault_info=fault_info,
            legend_title="Generator",
        )
        overlay_by_domain(
            f"Field voltage — {dom}",
            "Efd (pu)",
            lambda ts, d, g: generator_scalar(ts, "Ef_gen", g),
            gens,
            gen_lbl,
            domain_data,
            domains=(dom,),
            fault_info=fault_info,
            legend_title="Generator",
        )

        # Optional 60 Hz backshift waveforms for SP/DP generator terminals
        if show_backshift and dom in {"SP", "DP"} and gens_with_i:
            def _backshift(prefix: str, scale: float):
                def _fn(
                    ts: Any, _d: str, g: Any
                ) -> tuple[np.ndarray, np.ndarray]:
                    key = generator_signal_key(g.bus, g.id)
                    wave = (
                        ts[f"{prefix}_{key}"]
                        .interpolate(dt_backshift)
                        .frequency_shift(f_nom)
                    )
                    t = np.asarray(wave.time, dtype=float)
                    return t, real_1d(wave.values, len(t)) * scale
                return _fn

            overlay_by_domain(
                f"Generator terminal-voltage fundamental (phase A) — {dom}",
                "Voltage (kV peak)",
                _backshift("v_gen", _SQRT_2_OVER_3 / 1e3),
                gens_with_i,
                gen_lbl,
                domain_data,
                domains=(dom,),
                fault_info=fault_info,
                legend_title="Generator",
            )
            overlay_by_domain(
                f"Generator terminal-current fundamental (phase A) — {dom}",
                "Current (kA peak)",
                _backshift("i_gen", _SQRT_2_OVER_3 / 1e3),
                gens_with_i,
                gen_lbl,
                domain_data,
                domains=(dom,),
                fault_info=fault_info,
                legend_title="Generator",
            )

    # 7) Branch & transformer currents (fault-adjacent + top-N on large grids)
    fault_bus = (
        fault_info.get("fault_bus")
        if (fault_info and fault_info.get("run_fault"))
        else None
    )
    branch_entries = _select_branch_entries(
        reader,
        domain_data,
        fault_bus=fault_bus,
        max_branch_curves=max_branch_curves,
    )
    if branch_entries:
        total_branches = sum(
            1 for b in reader.branches if getattr(b, "status", 1) == 1
        ) + sum(
            1 for t in reader.transformers if getattr(t, "status", 1) == 1
        )
        suffix = (
            f" (top {len(branch_entries)} of {total_branches})"
            if len(branch_entries) < total_branches
            else ""
        )
        overlay_by_domain(
            f"Branch & transformer currents{suffix} — {dom}",
            "|I| (kA phase RMS)",
            lambda ts, d, item: branch_current_ka_rms(ts, d, item[0], item[1]),
            branch_entries,
            lambda item: item[2],
            domain_data,
            domains=(dom,),
            fault_info=fault_info,
            legend_title="Branch / Trafo",
        )

    # 8) Fault diagnostics (voltage + fault current, full horizon and zoom)
    if fault_info and fault_info.get("run_fault"):
        _plot_fault_diagnostics(
            reader, domain_data, fault_info, dt_wave=dt_backshift
        )


def plot_domain_comparison_suite(
    reader: Any,
    domain_data: Sequence[tuple[str, Any]],
    *,
    fault_info: dict[str, Any] | None = None,
    ref_gen_bus: int | None = None,
    max_branch_curves: int = 12,
    dt_wave: float = 50e-6,
    show_backshift: bool = True,
) -> None:
    """Multi-domain comparison suite (1 panel per domain, color per bus/gen).

    Works with any non-empty subset of `("SP", "DP", "EMT")`.
    """
    if not domain_data:
        print("No domain results available to plot.")
        return

    avail_domains = tuple(d.upper() for d, _ in domain_data)
    buses = active_bus_numbers(reader)
    logged_buses = [
        b for b in buses
        if all(has_signal(ts, dom, f"v_bus{b}") for dom, ts in domain_data)
    ]

    # Intersect logged dynamic generators across loaded domains
    gens = logged_dynamic_generators(reader, domain_data[0][1])
    for _, ts in domain_data[1:]:
        keys_here = {
            generator_signal_key(g.bus, g.id)
            for g in logged_dynamic_generators(reader, ts)
        }
        gens = [
            g for g in gens
            if generator_signal_key(g.bus, g.id) in keys_here
        ]
    multi = _multi_id_generator_buses(gens)

    def gen_lbl(g: Any) -> str:
        return generator_label(g, multi)

    f_nom = float(reader.frequency_hz)

    # 1) Bus voltage magnitudes (SP / DP / EMT stacked panels)
    overlay_by_domain(
        "Bus voltage magnitudes",
        "|V| (pu, L-L RMS)",
        lambda ts, d, b: bus_voltage_pu(ts, d, reader, b),
        logged_buses,
        lambda b: f"Bus {b}",
        domain_data,
        domains=avail_domains,
        fault_info=fault_info,
        ref_line=1.0,
        legend_title="Bus",
    )

    # 2) Nodal voltage angles (SP / DP)
    phasor_domains = tuple(d for d in avail_domains if d in {"SP", "DP"})
    if phasor_domains:
        overlay_by_domain(
            "Bus voltage angles (SP / DP)",
            "Angle (deg)",
            lambda ts, d, b: bus_voltage_angle_deg(ts, d, b),
            logged_buses,
            lambda b: f"Bus {b}",
            domain_data,
            domains=phasor_domains,
            fault_info=fault_info,
            legend_title="Bus",
        )

    if gens:
        # 3) Generator rotor frequencies + COI overlay
        overlay_by_domain(
            "Generator rotor frequencies",
            "Frequency (Hz)",
            lambda ts, d, g: generator_frequency_hz(ts, reader, g),
            gens,
            gen_lbl,
            domain_data,
            domains=avail_domains,
            fault_info=fault_info,
            ref_line=f_nom,
            legend_title="Generator",
        )
        _plot_coi_comparison(reader, domain_data, gens, fault_info=fault_info)

        # 4) Relative rotor angles (SP / DP / EMT)
        if len(gens) >= 2:
            ref_gen = select_reference_generator(
                reader, gens, ref_bus=ref_gen_bus
            )
            assert ref_gen is not None
            ref_key = generator_signal_key(ref_gen.bus, ref_gen.id)
            other_gens = [
                g for g in gens
                if generator_signal_key(g.bus, g.id) != ref_key
            ]
            overlay_by_domain(
                f"Rotor angles relative to {gen_lbl(ref_gen)}",
                "Angle (deg)",
                lambda ts, d, g: relative_rotor_angle_deg(ts, g, ref_gen),
                other_gens,
                gen_lbl,
                domain_data,
                domains=avail_domains,
                fault_info=fault_info,
                legend_title="Generator",
            )
        else:
            overlay_by_domain(
                "Generator rotor angle",
                "Angle (deg)",
                lambda ts, d, g: relative_rotor_angle_deg(ts, g, None),
                gens,
                gen_lbl,
                domain_data,
                domains=avail_domains,
                fault_info=fault_info,
                legend_title="Generator",
            )

        # 5) Generator currents (p.u. and kA phase RMS)
        gens_with_i = [
            g for g in gens
            if all(
                has_signal(
                    ts, dom, f"i_gen_{generator_signal_key(g.bus, g.id)}"
                )
                for dom, ts in domain_data
            )
        ]
        if gens_with_i:
            overlay_by_domain(
                "Generator terminal currents (p.u. on machine base)",
                "|I| (pu)",
                lambda ts, d, g: generator_current_pu(ts, d, reader, g),
                gens_with_i,
                gen_lbl,
                domain_data,
                domains=avail_domains,
                fault_info=fault_info,
                legend_title="Generator",
            )
            overlay_by_domain(
                "Generator terminal currents (phase RMS)",
                "|I| (kA phase RMS)",
                lambda ts, d, g: generator_current_ka_rms(ts, d, g),
                gens_with_i,
                gen_lbl,
                domain_data,
                domains=avail_domains,
                fault_info=fault_info,
                legend_title="Generator",
            )

        # 6) Torques and Field voltage
        overlay_by_domain(
            "Electrical torque",
            "Te (pu)",
            lambda ts, d, g: generator_scalar(ts, "Te_gen", g),
            gens,
            gen_lbl,
            domain_data,
            domains=avail_domains,
            fault_info=fault_info,
            legend_title="Generator",
        )
        overlay_by_domain(
            "Mechanical torque",
            "Tm (pu)",
            lambda ts, d, g: generator_scalar(ts, "Tm_gen", g),
            gens,
            gen_lbl,
            domain_data,
            domains=avail_domains,
            fault_info=fault_info,
            legend_title="Generator",
        )
        overlay_by_domain(
            "Field voltage",
            "Efd (pu)",
            lambda ts, d, g: generator_scalar(ts, "Ef_gen", g),
            gens,
            gen_lbl,
            domain_data,
            domains=avail_domains,
            fault_info=fault_info,
            legend_title="Generator",
        )

        # 7) SP vs DP backshift for generator terminal V and I
        if show_backshift and phasor_domains and gens_with_i:
            def _backshift(prefix: str, scale: float):
                def _fn(
                    ts: Any, _d: str, g: Any
                ) -> tuple[np.ndarray, np.ndarray]:
                    key = generator_signal_key(g.bus, g.id)
                    wave = (
                        ts[f"{prefix}_{key}"]
                        .interpolate(dt_wave)
                        .frequency_shift(f_nom)
                    )
                    t = np.asarray(wave.time, dtype=float)
                    return t, real_1d(wave.values, len(t)) * scale
                return _fn

            overlay_by_domain(
                "Generator terminal-voltage fundamental (SP / DP backshift)",
                "Voltage (kV peak)",
                _backshift("v_gen", _SQRT_2_OVER_3 / 1e3),
                gens_with_i,
                gen_lbl,
                domain_data,
                domains=phasor_domains,
                fault_info=fault_info,
                legend_title="Generator",
            )
            overlay_by_domain(
                "Generator terminal-current fundamental (SP / DP backshift)",
                "Current (kA peak)",
                _backshift("i_gen", _SQRT_2_OVER_3 / 1e3),
                gens_with_i,
                gen_lbl,
                domain_data,
                domains=phasor_domains,
                fault_info=fault_info,
                legend_title="Generator",
            )

    # 8) Branch & transformer currents across domains
    fault_bus = (
        fault_info.get("fault_bus")
        if (fault_info and fault_info.get("run_fault"))
        else None
    )
    branch_entries = _select_branch_entries(
        reader,
        domain_data,
        fault_bus=fault_bus,
        max_branch_curves=max_branch_curves,
    )
    if branch_entries:
        total_branches = sum(
            1 for b in reader.branches if getattr(b, "status", 1) == 1
        ) + sum(
            1 for t in reader.transformers if getattr(t, "status", 1) == 1
        )
        suffix = (
            f" (top {len(branch_entries)} of {total_branches})"
            if len(branch_entries) < total_branches
            else ""
        )
        overlay_by_domain(
            f"Branch & transformer currents{suffix}",
            "|I| (kA phase RMS)",
            lambda ts, d, item: branch_current_ka_rms(ts, d, item[0], item[1]),
            branch_entries,
            lambda item: item[2],
            domain_data,
            domains=avail_domains,
            fault_info=fault_info,
            legend_title="Branch / Trafo",
        )

    # 9) Fault waveform overlay (EMT phase A + SP/DP backshift)
    if fault_info and fault_info.get("run_fault"):
        _plot_fault_diagnostics(
            reader, domain_data, fault_info, dt_wave=dt_wave
        )
        )
        _plot_coi_comparison(reader, domain_data, gens, fault_info=fault_info)

        # 4) Relative rotor angles (SP / DP / EMT)
        if len(gens) >= 2:
            ref_gen = select_reference_generator(
                reader, gens, ref_bus=ref_gen_bus
            )
            assert ref_gen is not None
            ref_key = generator_signal_key(ref_gen.bus, ref_gen.id)
            other_gens = [
                g for g in gens
                if generator_signal_key(g.bus, g.id) != ref_key
            ]
            overlay_by_domain(
                f"Rotor angles relative to {gen_lbl(ref_gen)}",
                "Angle (deg)",
                lambda ts, d, g: relative_rotor_angle_deg(ts, g, ref_gen),
                other_gens,
                gen_lbl,
                domain_data,
                domains=avail_domains,
                fault_info=fault_info,
                legend_title="Generator",
            )
        else:
            overlay_by_domain(
                "Generator rotor angle",
                "Angle (deg)",
                lambda ts, d, g: relative_rotor_angle_deg(ts, g, None),
                gens,
                gen_lbl,
                domain_data,
                domains=avail_domains,
                fault_info=fault_info,
                legend_title="Generator",
            )

        # 5) Generator currents (p.u. and kA phase RMS)
        gens_with_i = [
            g for g in gens
            if all(
                has_signal(
                    ts, dom, f"i_gen_{generator_signal_key(g.bus, g.id)}"
                )
                for dom, ts in domain_data
            )
        ]
        if gens_with_i:
            overlay_by_domain(
                "Generator terminal currents (p.u. on machine base)",
                "|I| (pu)",
                lambda ts, d, g: generator_current_pu(ts, d, reader, g),
                gens_with_i,
                gen_lbl,
                domain_data,
                domains=avail_domains,
                fault_info=fault_info,
                legend_title="Generator",
            )
            overlay_by_domain(
                "Generator terminal currents (phase RMS)",
                "|I| (kA phase RMS)",
                lambda ts, d, g: generator_current_ka_rms(ts, d, g),
                gens_with_i,
                gen_lbl,
                domain_data,
                domains=avail_domains,
                fault_info=fault_info,
                legend_title="Generator",
            )

        # 6) Torques and Field voltage
        overlay_by_domain(
            "Electrical torque",
            "Te (pu)",
            lambda ts, d, g: generator_scalar(ts, "Te_gen", g),
            gens,
            gen_lbl,
            domain_data,
            domains=avail_domains,
            fault_info=fault_info,
            legend_title="Generator",
        )
        overlay_by_domain(
            "Mechanical torque",
            "Tm (pu)",
            lambda ts, d, g: generator_scalar(ts, "Tm_gen", g),
            gens,
            gen_lbl,
            domain_data,
            domains=avail_domains,
            fault_info=fault_info,
            legend_title="Generator",
        )
        overlay_by_domain(
            "Field voltage",
            "Efd (pu)",
            lambda ts, d, g: generator_scalar(ts, "Ef_gen", g),
            gens,
            gen_lbl,
            domain_data,
            domains=avail_domains,
            fault_info=fault_info,
            legend_title="Generator",
        )

        # 7) SP vs DP backshift for generator terminal V and I
        if show_backshift and phasor_domains and gens_with_i:
            def _backshift(prefix: str, scale: float):
                def _fn(
                    ts: Any, _d: str, g: Any
                ) -> tuple[np.ndarray, np.ndarray]:
                    key = generator_signal_key(g.bus, g.id)
                    wave = (
                        ts[f"{prefix}_{key}"]
                        .interpolate(dt_wave)
                        .frequency_shift(f_nom)
                    )
                    t = np.asarray(wave.time, dtype=float)
                    return t, real_1d(wave.values, len(t)) * scale
                return _fn

            overlay_by_domain(
                "Generator terminal-voltage fundamental (SP / DP backshift)",
                "Voltage (kV peak)",
                _backshift("v_gen", _SQRT_2_OVER_3 / 1e3),
                gens_with_i,
                gen_lbl,
                domain_data,
                domains=phasor_domains,
                fault_info=fault_info,
                legend_title="Generator",
            )
            overlay_by_domain(
                "Generator terminal-current fundamental (SP / DP backshift)",
                "Current (kA peak)",
                _backshift("i_gen", _SQRT_2_OVER_3 / 1e3),
                gens_with_i,
                gen_lbl,
                domain_data,
                domains=phasor_domains,
                fault_info=fault_info,
                legend_title="Generator",
            )

    # 8) Branch & transformer currents across domains
    fault_bus = (
        fault_info.get("fault_bus")
        if (fault_info and fault_info.get("run_fault"))
        else None
    )
    branch_entries = _select_branch_entries(
        reader,
        domain_data,
        fault_bus=fault_bus,
        max_branch_curves=max_branch_curves,
    )
    if branch_entries:
        total_branches = sum(
            1 for b in reader.branches if getattr(b, "status", 1) == 1
        ) + sum(
            1 for t in reader.transformers if getattr(t, "status", 1) == 1
        )
        suffix = (
            f" (top {len(branch_entries)} of {total_branches})"
            if len(branch_entries) < total_branches
            else ""
        )
        overlay_by_domain(
            f"Branch & transformer currents{suffix}",
            "|I| (kA phase RMS)",
            lambda ts, d, item: branch_current_ka_rms(ts, d, item[0], item[1]),
            branch_entries,
            lambda item: item[2],
            domain_data,
            domains=avail_domains,
            fault_info=fault_info,
            legend_title="Branch / Trafo",
        )

    # 9) Fault waveform overlay (EMT phase A + SP/DP backshift)
    if fault_info and fault_info.get("run_fault"):
        _plot_fault_diagnostics(
            reader, domain_data, fault_info, dt_wave=dt_wave
        )
