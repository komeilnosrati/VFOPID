# Table 1 in Simulink with the VFOPID block

This folder builds the microgrid case study of the paper (Fig. 4) as a
Simulink model and runs it with the VFOPID Simulink block. Table 1 and
Figs. 5 and 6 of the paper come from this model (`run_all.m` calls it).

## Files

| File | What it does |
|---|---|
| `mg_simulink_run.m` | Builds the model, runs the 11 cases (7 scenarios, outage at 200/100/50/25 % inertia) and prints Simulink, script and paper values side by side |
| `mg_simulink_build.m` | Builds `mg_vfopid_simulink.slx` (four copies of the Fig. 4 loop, one per controller) |
| `mg_tuner_sys.m` | Two-stage NN tuner as a MATLAB System block (calls `paper_sched`, every 0.1 s) |
| `mg_pid_sys.m` | Classical PID with conditional integration, used in the two PID rows |

## The model

- **Plant, all Simulink blocks:** swing equation with `1/(2H)` and an
  Integrator, droop `1/R`, secondary integral `Kt`, governor
  `1/(Tg s+1)`, dead band, governor limit, turbine `1/(Tt s+1)`, RES1 and
  RES2 lags, ESS `1/(Tvi s+1)` with the `+-EssMax` limit (0.25 p.u.).
- **Scenario:** one From Workspace block (`mgScen`: load, RES1, RES2, H,
  EssMax), made by `paper_mg_case` with the same seeds as the paper.
- **Controllers:**
  - Loop 2 (fixed FOPID) is the VFOPID block with constant inputs.
  - Loop 4 (tuned VFOPID) is the VFOPID block with all five parameter
    ports driven by the NN tuner block.
  - Loops 1 and 3 are the classical PID (`mg_pid_sys`), as in the paper.
- **Settings:** h = 0.02 s, GL memory L = 2000, controller output limit
  [-1, 1], fixed-step ode4 (RK4) with step h, stop time 1000 s.

The VFOPID block is FOMCON's "Variable-order FOPID controller" block when
FOMCON is on the path and `vfopid_add_to_fomcon` has been run. Otherwise
the toolbox's own block (`vfopid_lib/VFOPID`, or the `vfopid_sys_in`
engine) is used. The run prints which one it used.

## Run it

```matlab
cd <VFOPID>              % toolbox root
vfopid_install           % toolbox on the path
% optional, to use FOMCON's library block:
%   addpath(genpath('<fomcon folder>')); vfopid_add_to_fomcon
cd paper/icfda2027/simulink   % or the simulink folder of the paper package
mg_simulink_run(1)       % Base scenario only, about 20 s
mg_simulink_run          % all 11 cases
```

Each case takes about 20 s. The comparison is written to
`out/simulink_table1.csv`. After all 11 cases, `data/` holds the Simulink
results in the same format as `microgrid/data`, so Table 1 and Figs. 5
and 6 can be drawn from Simulink:

```matlab
mg_table1(fullfile(pwd, 'data'))     % Table 1 from the Simulink results
fig56_plot(fullfile(pwd, 'data'))    % Figs. 5 and 6 from them, into microgrid/out
```

`run_all.m` does all of this in one go.

## What to expect

The model uses the same equations, the same sample-and-hold order and the
same RK4 step as `paper_mg_sim_sched`. Simulink and the script should
therefore agree to round-off: frequency differences of about 1e-12 p.u.
and the same window IAE as Table 1 to every printed digit (checked in
MATLAB/Simulink: largest difference 3e-14).

## Fig. 3 in Simulink

`../fig3/fig3_simulink.m` runs the validation of Fig. 3(c)-(f) with the
VFOPID block (constant inputs) in a closed loop with 1/(s+1)^3 and in the
controller step test, writes `fig3/data_simulink/` and draws the panels
into `fig3/out_simulink/`:

```matlab
cd ..\fig3
fig3_simulink
```
