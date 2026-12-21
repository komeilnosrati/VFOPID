# Figures and Table 1 of "Variable Fractional-Order PID Control in the FOMCON Toolbox"

MATLAB code that reproduces the figures and Table 1 of the paper

> K. Nosrati, M. Ghorbani, A. Tepljakov, J. Belikov, E. Petlenkov,
> "Variable Fractional-Order PID Control in the FOMCON Toolbox",
> IFAC ICFDA 2027 (submitted).

The controller itself (the VFOPID Simulink block and functions for FOMCON) is
in the root of this repository; see its README for installing the block and
using it in your own models.

## Run

```matlab
cd <VFOPID folder>
vfopid_install            % toolbox on the path, builds the VFOPID Simulink library
vfopid_add_to_fomcon      % optional: use the VFOPID block from FOMCON's library
cd paper/icfda2027
run_all                   % about 5 minutes; needs Simulink
```

Every result is computed again by MATLAB and Simulink, with the VFOPID
Simulink block, and compared with the paper's values stored in `fig3/data`
and `microgrid/data`.

## What produces what

| Paper item | Code | How | Output |
|---|---|---|---|
| Fig. 1 (block, relation to FOMCON) | drawing | - | `diagrams/` (PDF, Visio) |
| Fig. 2(a)-(c) mechanism | `fig2/fig2_from_toolbox.m`, `fig2/fig2_plot.m` | toolbox functions `vfracpid`, `update`, `vfo_gl_weights`, `vfopid_sim` | `fig2/out/` |
| Fig. 2(d) steps of one sample | drawing | - | `diagrams/` |
| Fig. 3(a)-(f) validation | `fig3/fig3_from_toolbox.m` (exact FOPID references), `fig3/fig3_simulink.m`, `fig3/fig3_plot.m` | Simulink: VFOPID block, FOMCON's *Discrete fractional PID controller* block and the Oustaloup filter on the loop 1/(s+1)^3 | `fig3/out_simulink/` |
| Fig. 4 microgrid loop | drawing | - | `diagrams/` |
| Table 1 | `simulink/mg_simulink_run.m`, `microgrid/mg_table1.m` | Simulink model of Fig. 4 with the VFOPID block and the trained tuners | printed; `simulink/data/` |
| Fig. 5(a)-(e), Fig. 6(a)-(e) | `microgrid/fig56_plot.m` | the same Simulink runs | `microgrid/out/` |

Every plot script writes one PDF and one PNG per subfigure, with the file
names used in the paper (Fig2a.png ... Fig6e.png). The plots are drawn three
times larger than their size in the paper and scaled by LaTeX.

## Microgrid case study

`simulink/` builds the microgrid of Fig. 4 as a Simulink model
(`mg_vfopid_simulink.slx`, four loops: fixed PID, fixed FOPID, tuned PID,
tuned VFOPID). The fixed FOPID and the tuned VFOPID use the VFOPID block:
FOMCON's block after `vfopid_add_to_fomcon`, or the toolbox's own copy.
The tuners are MATLAB System blocks (`mg_tuner_sys.m`) that load the trained
networks in `microgrid/policies/`. See `simulink/README.md`.

`microgrid/code/` holds the model parameters and scenarios
(`vfopid_mg_params.m`, `vfopid_mg_scenario.m`, `paper_mg_case.m`), the
two-stage tuner (`paper_sched.m`) and its training (`paper_sched_train.m`,
`paper_sched_obj.m`, which simulate the same model in MATLAB code,
`paper_mg_sim_sched.m`, because training needs thousands of runs).
`mg_simulink_run` also runs this MATLAB version and prints both: they agree
to round-off.

Sample time 0.02 s, sliding window of 2000 samples (40 s), bounds
Kp in [0, 10], Ki and Kd in [0, 2], orders in [0.1, 1].

## Tested with

MATLAB and Simulink with FOMCON's library block: Table 1 matches the paper
in all 11 cases (largest frequency difference 3e-14), and Fig. 3 matches the
stored curves to 5e-9.

## Limits

- Figs. 1, 2(d) and 4 are drawings, not computed plots; they are provided as
  PDF and editable Visio files.
- The tuners were trained once; training again with another random seed can
  change the numbers.

## License

MIT, see `LICENSE` in the repository root.
