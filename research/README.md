# V1.4 and V1.5 research package

## Reproduce the robustness study

Open this folder in MATLAB R2025b and run:

```matlab
run_robust
analyze_results
```

No PlatEMO installation is required to rerun the frozen-controller robustness tests. `run_robust` changes MATLAB's current folder to this package and saves results beneath `results/`; rerunning replaces those generated results. It leaves the original project and the `original/` snapshots unchanged. The complete suite can take several minutes. `analyze_results` recreates summary CSVs and PNG/vector-PDF figures. Percentile calculations in analysis use MATLAB's `prctile` facility.

## Contents and provenance

- `original/SegwayFitness.m`: unchanged source copied from the existing project, including the original nominal parameters and constraint definitions.
- `original/SelectedControllers.mat` and CSV: user-saved V1.3.6 selections; full precision is used by the runner.
- `original/FinalComparison.mat` and `FinalSummary.csv`: user-saved 15 optimization experiments, five seeds per algorithm, 300 evaluations per run. These optimization runs were not repeated in this session.
- Original optimization/selection scripts and evaluator/initializer: provenance and a starting point for reproducing optimization with the user's existing PlatEMO installation. The original scripts expect their original directory structure and result-folder names; they are preserved rather than silently rewritten.
- `RobustFitness.m`: isolated extension of the original model. Adds push force/moment/work and fixed-nominal-controller motor uncertainty; preserves baseline behavior.
- `run_robust.m`: deterministic scenario matrix, common random draws, nominal regression, 536 robustness trajectories and 20 numerical-refinement trajectories.
- `results/nominal_regression.csv`: new original-versus-extension numerical comparison for all four controllers.
- `results/scenarios.csv` and `design.mat`: exact scenario design, gains and random draws. Families 1–4 are tilt/payload, push, motor, and joint random uncertainty.
- `results/robustness.csv`: one row per controller/scenario, including failures and truncated trajectories.
- `results/robustness.mat`: full adaptive time grids, states, voltages, model parameters and metrics for every trajectory.
- `results/convergence.csv`: independent solver-refinement comparisons.
- `results/push_trace_*.csv`: full portable time histories for the prescribed severe push example.
- `results/pareto_points.csv`: archived per-run nondominated objective points, exported from the actual MAT file. Pooled points are not necessarily globally nondominated.
- Summary and statistical CSVs: produced from actual result files, not manually entered results.
- `figures/`: original plots in PNG and vector PDF.
- `execution.log`: actual MATLAB output. Earlier failed development attempts may be present before the successful full execution; they do not count as completed simulations.

## Physical and numerical definitions

Coordinates: x increases forward; pitch is measured from upright and positive toward positive x. Wheel mass and inertia parameters are aggregate equivalents. The two identical effective motors have speed xdot/r minus pitch rate, total torque 2*Kt*i, and terminal power 2*V*i.

A rigid payload is placed 0.80 m along the body. Centre of mass and centroidal inertia are recomputed by the parallel-axis theorem. Pushes act horizontally at a body-fixed distance 0.80 m and therefore enter generalized forces as [F; F*h*cos(theta)]. Push work is integrated as F*(xdot+h*cos(theta)*thetadot). The pulse is sin-squared from 2.0 to 2.2 s; impulse is peak force times 0.1 s.

Motor uncertainty changes physical R, L, supply voltage ceiling, and a shared Kt/Ke factor. Controller current conversion and feedforward remain nominal. Keeping Kt and Ke equal in SI preserves electromechanical energy conversion. The existing idealized current-protection rule is retained and is a limitation, not a validated hardware drive.

Battery demand integrates positive terminal power divided by 0.9. Negative terminal power is dissipated. Auxiliary loads, battery internal resistance and regeneration are absent. Stored-energy change equals battery input minus copper, drive, dump and viscous losses plus push work; the residual is recorded for every trajectory.

`Completed` requires the full eight-second horizon. `Safe` additionally requires peak pitch, position, speed, current and voltage limits. `Feasible` additionally requires the final-state tolerances. `Recovery_s` requires the complete trajectory to remain inside all three final-state tolerances after the reported time for the remainder of the horizon, with at least one second of observation. It is measured from pulse end, or time zero for unforced cases. NaN means recovery was not observed; it is not zero and must not be dropped without reporting its denominator. Recovery alone does not imply transient safety.

Loose stop events (35 degrees, 5 m, 5 m/s) are numerical safeguards, not acceptable operating limits. Energy/ITAE for a stopped trajectory are partial integrals, excluded from successful-case comparison. Strict limits remain 15 degrees, 1 m, 1 m/s, 12 A, applicable voltage ceiling, and final 0.02 m, 0.005 m/s, 0.1 degree. Normalized constraint tolerance is 1e-6.

## Statistics and interpretation

The 18+8+8 deterministic scenarios are a stress grid; their pass fractions are descriptive. The 100 common random draws are independent uniform inputs over the explicit ranges saved in the design. Wilson intervals describe uncertainty conditional on this artificial distribution, not field reliability.

Paired energy effects use only scenarios feasible for both PD and the optimized controller; the analysis also reports discordant feasibility counts. Bootstrap confidence intervals use 10,000 paired resamples and seed 20261105. Conditioning on success can create selection bias; always show pass rates alongside energy results. These are fixed-controller comparisons, not independent optimizer runs.

Hypervolume statistics use the five archived seed blocks. Exact two-sided paired sign-flip tests enumerate all 32 sign patterns; Holm correction covers three algorithm contrasts. Five blocks cannot provide a two-sided exact p-value below 0.0625. No claim of statistical superiority should be made at 0.05 from these tests. Raw HV is in rad*s^2*J with reference [0.06,30]; it is not normalized and can exceed one.

## Remaining author responsibilities

The manuscript is simulation-only. Confirm corresponding author, funding and competing-interest declarations, approve scientific interpretations and AI-tool disclosure, and complete the conference's originality/similarity and submission checks. No manuscript has been submitted or sent to anyone.
