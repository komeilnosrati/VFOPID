# Changelog

All notable changes are listed here. Versions follow [Semantic Versioning](https://semver.org).

## [1.0.0] - 2026-12-18

First public release, accompanying the ICFDA 2027 paper.

### Added
- `vfracpid(Kp, Ki, lambda, Kd, mu, Ts)` with FOMCON's `fracpid` argument order, and the `vfopid`
  class (`update`, `control`, `orders`, `frozen`, `reset`); gains and orders may be numbers,
  `@(t)` or `@(t,e)`.
- Variable-order Grünwald–Letnikov operator (`vfo_gl`, `vfo_gl_weights`) with a sliding window.
- `vfopid_sim` (tf, ss, nonlinear and FOMCON `fotf` plants), `vfopid_tune`, `vfopid_cost`, `vfopid_plot`.
- Simulink block *Variable-order FOPID controller* with ports e, Kp, Ki, Kd, λ, μ (`vfopid_sys_in`),
  stand-alone library builder and demos (`vfopid_simulink_build`, `vfopid_simulink_check`).
- `vfopid_add_to_fomcon`: adds the block to FOMCON's library `fod.slx` in FOMCON's style, with
  backup and `'remove'`.
- `vfopid_install` with `'save'` and `'fomcon'` options.
- Tests (`run_all_tests`) including the equivalence with the fixed FOPID; GitHub Actions for MATLAB.
- `paper/icfda2027`: all figures and Table 1 of the paper, computed in Simulink with the VFOPID block
  (`run_all`), with the trained tuners, the diagrams (PDF and Visio) and the paper's values for checking.
