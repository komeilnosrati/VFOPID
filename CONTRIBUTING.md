# Contributing

Bug reports and pull requests are welcome.

- **Bug report:** open an issue with the MATLAB version, the FOMCON version (if used), a
  minimal script and the full error message.
- **Pull request:** keep the control law in plain MATLAB (no toolbox), add a check to
  `tests/run_all_tests.m` for new behaviour, and run `run_all_tests` before submitting.
- **Style:** one function per file, help text in the first comment block (`help <name>` must explain
  usage), FOMCON naming (`lambda` integral order, `mu` derivative order).
- Changes to FOMCON's own files belong in the FOMCON repository, not here.
