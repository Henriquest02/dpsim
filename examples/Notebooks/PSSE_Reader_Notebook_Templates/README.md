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

- `00_PF_Template.ipynb` — Stage 1 only.
- `01_SP_Template.ipynb` — Stage 1 plus SP, PF consistency, and a free-form plotting section.
- `02_DP_Template.ipynb` — Stage 1 plus DP, PF consistency, and a free-form plotting section.
- `03_EMT_Template.ipynb` — Stage 1 plus EMT, PF consistency, and a free-form plotting section.
- `case_reader_options.py` — intentionally empty policy hook for justified, case-specific Reader options.
- `common/reader_helpers.py` — shared diagnostics, topology summaries, fault-event creation,
  PF result extraction, and initial-voltage validation.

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
6. Select the domain timestep, final time, and optional fault scenario in that
   domain's configuration cell.
7. Run Stage 2 and Stage 3. Add case-specific plots in Stage 4.

## Reader responsibilities and notebook responsibilities

The Reader owns parsing, source-data interpretation, component construction,
network topology construction, dynamic-model mapping, and transfer of the PF
operating point to SP/DP/EMT. The notebooks must not manually reconstruct
machines, loads, lines, transformers, exciters, PSSs, governors, or network nodes
that belong to the imported case.

The notebooks own experiment-level choices: simulation timestep, final time,
solver options exposed by DPSim, logging, optional fault location/timing/resistance,
and result inspection/plots.

`case_reader_options.py` is a no-op by default. It contains examples of explicit
Reader options, all commented out. In particular, zero-sequence `L0`, dynamic-load
representation, generator representation/order, absent machine parameters, source
controller reductions, and ignored saturation are modelling decisions and must not
be silently assigned.

`set_unsupported_section_policy()` must be called before `load_case()` if a study
intentionally changes the Reader's default unsupported-section handling. The
recommended default is to keep unsupported data as an error until support or a
well-documented policy is available.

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

The templates were checked for valid notebook JSON, Python syntax in code cells,
and consistency with the Python binding names present on the inspected
`feat/Reader` branch. They have **not** been executed against your local C++ build
or case files; runtime validation must be done in the Dev Container after copying
these files into the repository.

## Local helper tests

From this folder, run:

```bash
python -m unittest discover -s tests -v
```

These tests cover helper logic with lightweight fakes. They do not replace
running the notebooks against the compiled DPSim/PSS/E Reader and real benchmark
files.
