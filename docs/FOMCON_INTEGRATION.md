# Adding VFOPID to FOMCON

There are three ways to use VFOPID with FOMCON. They differ only in where the files live.

| Route | Who it is for | What changes in FOMCON |
|---|---|---|
| A. Side by side (recommended) | users | only `models/fod.slx` gets two extra blocks (backup kept) |
| B. Inside a FOMCON copy | shipping one folder to students or colleagues | a new folder `controllers/vfopid` + the block |
| C. Upstream pull request | the FOMCON maintainers | same as B, in the official repository |

In all three, the controller code itself does not depend on FOMCON. FOMCON is used for `frozen`
(returns a `fracpid` object), for `fotf` plants in `vfopid_sim`, and for the Simulink library.

---

## Route A: side by side (recommended)

1. **Install FOMCON** from https://github.com/AlekseiTepljakov/fomcon-matlab (or MATLAB Add-On
   Explorer, "FOMCON Toolbox for MATLAB") and check it is on the path:

   ```matlab
   which fracpid     % ...\fomcon\...\fracpid.m
   which fod         % ...\fomcon\models\fod.slx   (FOMCON's Simulink library)
   ```

2. **Get VFOPID** (clone or download this repository) and, from its folder, run:

   ```matlab
   vfopid_install('save', 'fomcon')
   ```

   This puts the VFOPID folders on the path, saves the path, builds the stand-alone library
   (first time only) and calls `vfopid_add_to_fomcon`, which

   - finds FOMCON's library through `which('fod')`,
   - saves the original as `models/fod_original.slx` (only the first time),
   - adds **Variable-order FOPID controller** (ports e, Kp, Ki, Kd, λ, μ → u) below FOMCON's
     fractional PID blocks, as a masked subsystem with TeX symbols in FOMCON's style,
   - saves the library and refreshes the Library Browser.

3. **Check:** open the Simulink Library Browser → **FOMCON Toolbox**. The new block is at the
   bottom. Drag the controller into a model, double-click it, set `Ts` and the window length `Memory`.

4. **Optional check of the whole chain:**

   ```matlab
   run_all_tests          % all checks pass
   ```

5. **Undo:** `vfopid_add_to_fomcon('remove')` copies `fod_original.slx` back.

Running `vfopid_add_to_fomcon` again (for example after updating VFOPID) replaces the block.

> The library block calls `vfopid_sys_in` by name, so the VFOPID folders must
> stay on the MATLAB path wherever the block is used (the `'save'` option takes care of that).

---

## Route B: inside a FOMCON copy (`controllers/vfopid`)

Use this to hand out one FOMCON folder that already contains VFOPID.

1. Copy the VFOPID repository folder into FOMCON so that you get

   ```
   <fomcon>/controllers/vfopid/vfracpid.m
   <fomcon>/controllers/vfopid/vfopid.m
   <fomcon>/controllers/vfopid/simulink/vfopid_sys_in.m
   <fomcon>/controllers/vfopid/fomcon/vfopid_add_to_fomcon.m
   ...
   ```

   (`paper/`, `docs/`, `.github/` are not needed inside FOMCON.)

2. Add it to the path together with FOMCON and add the block:

   ```matlab
   addpath(genpath('<fomcon>'))      % or FOMCON's own installer
   vfopid_install('save', 'fomcon')  % from <fomcon>/controllers/vfopid
   ```

3. Save the changed `models/fod.slx` with the copy. Users of the copy then only need step 2's
   `addpath(genpath(...))`.

Do not keep a second VFOPID folder on the path at the same time (MATLAB would use whichever comes
first).

---

## Route C: proposing VFOPID to the official FOMCON repository

Only after agreement with the FOMCON maintainers.

1. Fork https://github.com/AlekseiTepljakov/fomcon-matlab and create a branch, e.g. `vfopid`.
2. Add the folder as in Route B (`controllers/vfopid`), without `paper/`.
3. Open `models/fod.slx` in Simulink after running `vfopid_add_to_fomcon`, check the block positions,
   save, and commit `fod.slx` (do **not** commit `fod_original.slx`).
4. Add one line to FOMCON's README under the controller list, for example:
   "`vfracpid` – variable fractional-order PID (orders and gains may vary in time), see
   `controllers/vfopid/README.md`."
5. Open a pull request describing: new folder only, `fod.slx` gains one block, no existing FOMCON
   function was changed, tests: `run_all_tests`.

---

## Troubleshooting

| Message | Fix |
|---|---|
| `FOMCON's Simulink library fod.slx is not on the MATLAB path` | install FOMCON, then `addpath(genpath('<fomcon>'))` |
| `vfopid_sys_in.m is not on the path` | run `vfopid_install` first |
| Block shows red / "cannot find System object" | the VFOPID folders are not on the path in this MATLAB session: `vfopid_install('save')` |
| No write access to `fod.slx` or `pathdef.m` | FOMCON installed in a protected folder: start MATLAB as administrator once, or use Route B in a writable folder |
