# DPSim PSS/E Reader — Notebook Templates

This folder provides a standard, reusable notebook workflow for cases supported
by the native DPSim PSS/E Reader.

## Fixed workflow

1. **Imports and case definition** — identify the case and set the RAW/DYR/DYD paths.
2. **Reader** — load the input files, inspect diagnostics, and apply only justified,
   explicit case-level modelling policies.
3. **Topology** — build and inspect the PF topology through the Reader.
4. **Stage 1: Power Flow** — run NRP, log all bus voltages, and retain the solved PF
   phasors.
5. **Stage 2: Dynamic simulation** — in the SP, DP, or EMT template, build the chosen
   domain from the solved PF topology, optionally add the balanced bus-fault event,
   and run the simulation.
6. **Stage 3: PF consistency** — compare the initial bus phasors carried into the
   dynamic topology with the solved PF phasors.
7. **Stage 4: Plots** — add only the plots required by the individual study.

The dynamic templates repeat Stage 1 deliberately. Each notebook is independently
executable and does not depend on running another notebook first.

## Files

- `00_PF_Template.ipynb` — Stage 1 plus PF voltage/angle summary plots.
- `01_SP_Template.ipynb` — Stage 1 plus SP simulation (extended logging for buses, machines, branches, and optional fault), PF consistency, and centralized Stage 4 plots.
- `02_DP_Template.ipynb` — Stage 1 plus DP simulation (extended logging), PF consistency, and centralized Stage 4 plots.
- `03_EMT_Template.ipynb` — Stage 1 plus EMT simulation (extended logging), PF consistency, and centralized Stage 4 plots.
- `04_Comparison_Template.ipynb` — Reads the CSV outputs produced by the SP, DP, and EMT notebooks in `logs/` and renders stacked multi-domain comparison plots (one panel per domain, distinct color per bus/generator), COI comparison, cross-domain frequency errors, and fault waveform overlays.
- `case_reader_options.py` — intentionally empty policy hook for justified, case-specific Reader options.
- `common/reader_helpers.py` — shared diagnostics, topology summaries, extended dynamic loggers, fault-event creation, run metadata persistence, PF result extraction, and initial-voltage validation.
- `common/plot_helpers.py` — centralized, case-agnostic plotting and post-processing helpers (scalable distinct color palettes, single-domain and multi-domain overlay suites, COI frequency, fault diagnostics).

## How to start a new case

1. Copy this entire folder (not just one notebook) to a new case-specific folder.
2. Open the notebook for the required domain. For a study requiring two or three
   domains, use one domain notebook as the base and copy the corresponding Stage 2
   block from the other domain notebook(s), keeping one shared Stage 1.
3. Change `CASE_NAME`, `RAW_FILE`, `DYR_FILE`, and `DYD_FILE` in the case-definition cell.
4. Run the Reader diagnostics. Review the report and warnings before building the
   topology. If a datum/model is missing or unsupported, do not invent a value: either
   implement the required support in the Reader or add a documented explicit policy
   in `case_reader_options.py` when the Reader provides an appropriate override API.
5. Run Stage 1. Do not proceed to a dynamic stage unless the PF has produced valid,
   finite bus-voltage results.
6. Select the domain timestep, final time, synchronous machine VBR order (`MACHINE_MODEL`),
   and optional fault scenario (`RUN_FAULT`) in that domain's configuration cell.
7. Run Stage 2 and Stage 3. Add case-specific plots in Stage 4.

## Reader responsibilities and notebook responsibilities

The Reader owns parsing, source-data interpretation, component construction,
network topology construction, dynamic-model mapping, and transfer of the PF
operating point to SP/DP/EMT. The notebooks must not manually reconstruct
machines, loads, lines, transformers, exciters, PSSs, governors, or network nodes
that belong to the imported case.

The notebooks own experiment-level choices: simulation timestep, final time,
synchronous machine VBR order (`MACHINE_MODEL`), solver options exposed by DPSim,
logging, optional fault location/timing/resistance, and result inspection/plots.

`case_reader_options.py` is a no-op by default. It contains examples of explicit
Reader options, all commented out. In particular, zero-sequence `L0`, dynamic-load
representation, generator representation/order, absent machine parameters, source
controller reductions, and ignored saturation are modelling decisions and must not
be silently assigned.

`set_unsupported_section_policy()` must be called before `load_case()` if a study
intentionally changes the Reader's default unsupported-section handling. The
recommended default is to keep unsupported data as an error until support or a
well-documented policy is available.

## Synchronous machine order selection (`MACHINE_MODEL`)

Each dynamic template (`01_SP_Template.ipynb`, `02_DP_Template.ipynb`,
`03_EMT_Template.ipynb`) exposes a `MACHINE_MODEL` setting right alongside
`RUN_FAULT`, applied via `apply_machine_model_selection(reader, dpsimpy, MACHINE_MODEL)`:

- `"auto"` (or `None`): uses the Reader's source-derived default (`GENSAE`/`GENSAL` -> `VBR5`; `GENROU`/`GENROE` -> `VBR6b`).
- `"VBR3"`, `"VBR4"`, `"VBR5"`, `"VBR6a"`, `"VBR6b"` (or a `dpsimpy.PSSEGeneratorModelKind` enum value): registers a study-wide default VBR order via `reader.set_default_generator_model(kind, reason)`. Per-generator overrides set in `case_reader_options.py` still take precedence, and classical `GENCLS` machines always remain mapped to `SynchronGeneratorTrStab`.

The chosen `MACHINE_MODEL` is persisted in `run_metadata.json`. When comparing
domains in `04_Comparison_Template.ipynb`, use the same `MACHINE_MODEL` across SP,
DP, and EMT.

## Fault model scope

The supplied event helper supports a **balanced three-phase bus-to-ground fault**:
SP and DP use the native single-phase phasor switch representation; EMT uses the
native three-phase switch. The fault is added only after the dynamic topology is
built and is never inserted into the PF topology. Line trips, branch switching,
single-line-to-ground faults, line-to-line faults, and unbalanced faults require
separate event/component implementations and are intentionally not implied by this
helper.

## Stage 3 validation scope

The automatic validation compares the complex initial bus phasors stored in the
Reader-built dynamic topology with the final solved PF phasors logged in Stage 1.
For EMT, this checks the phasor initial condition stored on the topology nodes; it
does not compare a single instantaneous EMT waveform sample directly with an RMS
phasor. Additional study-specific checks of machine states, controller states,
load powers, and post-disturbance behaviour can be added when the relevant
quantities and acceptance criteria are defined for that case.

Manual-reference notebook comparisons are intentionally excluded from these
standard templates. They remain a separate user-driven validation activity.

## Dependencies and execution

Run these notebooks in the DPSim Dev Container/environment where the current
`dpsimpy` module is built and importable. The templates use the same VILLAS time-series
reader used by the existing DPSim examples (`villas.dataprocessing.readtools`).

The templates, shared helpers (`common/`), unit tests (`tests/`), and the four
reference cases in `examples/Notebooks/PSSE_Reader_Cases/` (`3MIB`, `Itaipu`,
`Four_Generator`, `New_England`) have been validated end-to-end against the
compiled `dpsimpy` build (PF, SP, DP, EMT, and Comparison notebooks, both with
and without balanced bus faults).

## Scalability for large grids (100–70,000+ buses)

The Reader, templates, and helpers include built-in safeguards for extreme networks while keeping small benchmarks (6–39 buses) 100% unchanged:

- **Compact report mode (C++ Reader):** Call `reader.set_report_verbosity(dpsimpy.PSSEReportVerbosity.Compact)` before `load_case()` on 10k–70k+ bus grids to omit per-element `[source]` report entries (~150–300 MB saved) while keeping all warnings, overrides, and regularizations.
- **Three-winding transformers & multi-island grids:** Active three-winding transformers are expanded into their exact PSS/E star (T/Y) equivalent by default (`ThreeWindingTransformerPolicy.StarEquivalent`), and connected electrical islands are validated independently (one slack per island). Opt-in policies are also available for zero-impedance branches (`minimum_branch_reactance_pu`), ZIP loads (`set_zip_load_policy`), remote voltage regulation / `RMPCT` (`set_generator_voltage_control_policy`), and frozen tap snapshots (`set_transformer_control_policy`).
- **Bounded diagnostics:** `print_reader_diagnostics(reader, max_entries=50, include_source=False)` prints the category counts of `reader.report` and caps displayed non-source entries and warnings so Jupyter never stalls.
- **Graphviz guard & sparse PF:** `display(system_pf)` runs automatically up to `MAX_GRAPHVIZ_BUSES = 50`; Stage 1 enables `sim_pf.set_pf_solver_use_sparse(len(system_pf.nodes) > 50)` automatically on larger grids.
- **Auto-capped logging & plots:** `MAX_BUS_LOGS = "auto"` (100), `MAX_GEN_LOGS = "auto"` (50), and `MAX_BRANCH_LOGS = "auto"` (60) log 100% of channels on small/medium cases and cap larger grids prioritizing `FAULT_BUS` + largest machines. Use `LOG_BUSES = [...]` and `LOG_DOWNSAMPLING` to tune CSV size on very large EMT runs.
- **Unconnected `IDE=1` buses:** `connected_bus_numbers()` filters loggers, PF tables, and fault validation to buses actually present in the built `SystemTopology`.
- **Single-step PF:** `PF_TIME_STEP = 1.0`, `PF_FINAL_TIME = 1.0` avoids redundant NRP passes.
- **Direct MNA components & $O(1)$ lookups:** The dynamic builder instantiates validated DP/EMT components in direct MNA mode (`useSubcomponents = false`, avoiding child R/L/C subcomponents), and `common/reader_helpers.py` indexes nodes and components in a single $O(N + M)$ pass instead of calling linear `system.node()`/`system.component()` lookups inside loops.

## Local helper tests

From this folder, run:

```bash
python -m unittest discover -s tests -v
```

These tests cover helper logic with lightweight fakes. They do not replace
running the notebooks against the compiled DPSim/PSS/E Reader and real benchmark
files.
