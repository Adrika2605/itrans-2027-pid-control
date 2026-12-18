# Energy-aware PID control for a two-wheeled self-balancing vehicle

**iTRANS 2027 · V4 revision files**
[Editable Word manuscript](manuscript/iTRANS_2027_V4_Final.docm) · [16-page PDF](manuscript/paper.pdf) · [Eight editable tables](manuscript/tables) · [Figures](research/figures) · [Revision checklist](REVISION.md)

Use **Code → Download ZIP** for a working copy, or clone this private repository. Save a new Word copy for edits and use the PDF as a layout reference. The supplied DOCM contains no embedded VBA project. Word can save a working copy as DOCX. Keep each table's fractions as text when importing CSVs into Excel to prevent date conversion.

## Where each result comes from

| Paper item | Source files under [research](research) |
| --- | --- |
| Tables 1–2 · model and tuning | [Vehicle model](research/original/SegwayFitness.m), [optimizer settings](research/original/V1_3_5_FinalComparison.m), [initial population](research/original/SegwayInit.m) |
| Table 3 · 134 scenarios | [Design](research/results/scenarios.csv), [runner](research/run_robust.m) |
| Table 4 · gains and nominal metrics | [Full-precision gains](research/original/SelectedControllers.csv), [nominal checks](research/results/nominal_regression.csv) |
| Tables 5–7 · tilt, motor and push | [Summary](research/results/robustness_summary.csv), families **1, 3, 2** respectively. [All 536 evaluations](research/results/robustness.csv) include unsuccessful runs. |
| Table 8 · paired energy | [Paired contrasts and intervals](research/results/paired_uncertainty.csv), family **4** in the [summary](research/results/robustness_summary.csv) |
| Figure 1 · nominal fronts and hypervolume | [PNG](research/figures/nominal_pareto.png) · [Vector PDF](research/figures/nominal_pareto.pdf) · [Pareto points](research/results/pareto_points.csv) · [15 runs](research/original/FinalSummary.csv) · [Tests](research/results/hv_tests.csv) |
| Figure 2 · +100 N push, 20 kg | [PNG](research/figures/push_response.png) · [Vector PDF](research/figures/push_response.pdf) · Scenario 26 in the four `push_trace_*.csv` files under [results](research/results) |
| Figure 3 · feasibility and paired savings | [PNG](research/figures/robustness_comparison.png) · [Vector PDF](research/figures/robustness_comparison.pdf) · Same inputs as Tables 5–8 |
| Numerical checks | [20 solver refinements](research/results/convergence.csv) and the `EnergyResidual_J` column in [robustness.csv](research/results/robustness.csv) |

The [tilt envelope](research/figures/tilt_envelope.png) and the [earlier MATLAB FIG and per-seed files](optimization-archive) are supplementary. Use the three figure links above to match the manuscript. The PNGs match the embedded Word images pixel for pixel.

## Rebuild the figures or rerun the model

Use a **separate working copy**. The scripts write over outputs in their own folders. Open MATLAB in `research/` and run `analyze_results` to rebuild plots and summaries directly from the archived data. To repeat the fixed-controller simulations first, run these commands in order.

```matlab
run_robust
analyze_results
```

The archived run used MATLAB R2025b Update 7. Analysis calls `prctile`. The runner executes 536 simulations plus 20 solver checks. The [methods notes](research/README.md) explain the physical assumptions and metrics. The [log](research/results/execution.log) records an earlier failed attempt followed by the completed run.

**Optional full time histories** can be generated with `run_robust`. It creates `research/results/robustness.mat` (about 535 MB). The repository and [V4 download](https://github.com/Adrika2605/itrans-2027-pid-control/releases/tag/v4-data) contain all 536 rows of metrics and the four complete Figure 2 time histories. The original full MAT file is stored separately by the authors. Its checksum in the archive manifest identifies that original file only. A new run may produce a different checksum.

For a quick archive check, run `python verify_archive.py` from the repository root before regenerating any files. This uses the Python standard library to check the original research file hashes, scenario and run counts, selected table values and refinement agreement. It skips the optional MAT file when absent.

## Repeat the optimizer runs only if needed

The [archived combined run data](research/original/FinalComparison.mat) and [controller selections](research/original/SelectedControllers.mat) already supply the inputs to analysis and robustness testing. Fresh optimization requires [PlatEMO](https://github.com/BIMK/PlatEMO/tree/d25e65d1ffba58dbf4d7e1b5259786187d12968a). The link pins the local checkout found with the project. The archive does not independently record the exact commit used during tuning.

1. Add the PlatEMO folder containing `platemo.m` and its subfolders to the MATLAB path. Use a clean copy to avoid conflicts with project scripts of the same name.
2. In a working copy of `research/original/`, run `V1_3_5_FinalComparison`, then `V1_3_6_SelectControllers`. For selection alone, create `V1_3_5_Results/` there and copy the archived `FinalComparison.mat` into it before running the second script.
3. The scripts save new files in `V1_3_5_Results/`. To test the new selection, copy its `FinalComparison.mat` and `SelectedControllers.mat` into the working copy of `research/original/`, update the corresponding CSVs and repeat the robustness and analysis steps. Keep new results separate from the V4 archive.
