# Energy-aware PID control for a two-wheeled self-balancing vehicle

## Paper 517 | Revised analysis

The [MATLAB model](research/original/SegwayFitness.m), [robustness model](research/RobustFitness.m), [15 optimization runs](optimization-archive), [selected gains](research/original/SelectedControllers.csv), [134 scenarios](research/results/scenarios.csv) and [536 controller evaluations](research/results/robustness.csv) support the revised manuscript. Use the reproduction instructions below in a working copy.

- Section 9: [Sensitivity correlations](analysis517/517_sensitivity.csv) for the 100 shared random scenarios.
- Section 10: [Energy components and recovery records](analysis517/energy517.csv) for the same scenarios, one row per controller per draw. ExternalWork_J_x and ExternalWork_J_y represent the trace and metrics exports respectively.

Use Family 4. Correlate absolute tilt, absolute push and the other five raw inputs separately with Feasible (1 = pass). For energy, restrict to CommonFeasible and compute mean Copper_J and Battery_J by controller. Divide each copper mean difference from PD by the corresponding battery mean difference. For recovery, keep scenarios with finite Recovery_s for all four controllers. Energy records come from the saved MATLAB traces. No optimizer reruns.

The manuscript, revision checklist, table numbers and figure references below describe the earlier V4 draft. Use the data links above for the revised analysis.

## Earlier V4 archive



For the **iTRANS 2027 V4 revision**, use **Code → Download ZIP** and extract the folder. You can revise the paper and check the reported results without running MATLAB.

1. **Read [REVISION.md](REVISION.md)** for the page-by-page checklist. Start with the motor uncertainty ranges on pages 5–6 and the equation reference on page 6.
2. **Edit a copy of [iTRANS_2027_V4_Final.docm](manuscript/iTRANS_2027_V4_Final.docm)** in Word. Save it as a new DOCX to preserve the original.
3. **Compare with [paper.pdf](manuscript/paper.pdf)** for the original page numbers, equations, table breaks and figure placement.

| If you need to… | Open |
| --- | --- |
| Replace a graph or edit a table | [Figures](research/figures) for PNGs and vector PDFs · [Tables 1–8](manuscript/tables) for editable CSVs |
| Check the PID gains and baseline | [SelectedControllers.csv](research/original/SelectedControllers.csv) and [nominal_regression.csv](research/results/nominal_regression.csv) |
| Check how often each controller passed | [robustness_summary.csv](research/results/robustness_summary.csv) for counts · [robustness.csv](research/results/robustness.csv) for individual cases |
| Check the energy claim in the abstract and Table 8 | [paired_uncertainty.csv](research/results/paired_uncertainty.csv) for the 45 jointly feasible cases. Negative savings mean higher energy use than PD. |
| Review the model and test conditions | [RobustFitness.m](research/RobustFitness.m) for equations and limits · [run_robust.m](research/run_robust.m) for the 134 scenarios |
| Regenerate the graphs from saved results | [analyze_results.m](research/analyze_results.m) in a separate working copy. It overwrites the plots and summary files. |

**Excel tip** · Import fractions such as `10/18` as text to prevent Excel from turning them into dates.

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
