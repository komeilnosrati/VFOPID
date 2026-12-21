# VFOPID: Variable Fractional-Order PID Control for MATLAB, Simulink and FOMCON

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![MATLAB](https://img.shields.io/badge/MATLAB-R2021b%2B-orange.svg)](#requirements)
[![Tests](https://github.com/komeilnosrati/VFOPID/actions/workflows/ci.yml/badge.svg)](.github/workflows/ci.yml)

VFOPID is a variable fractional-order PID controller for MATLAB and Simulink, built as an extension of
the [FOMCON toolbox](https://github.com/AlekseiTepljakov/fomcon-matlab). All five parameters of the controller,
the gains **Kp, Ki, Kd** and the orders **λ** (integral) and **μ** (derivative), can change while the
loop runs:

$$
u(t) = K_p(t)\,e(t) + K_i(t)\,D^{-\lambda(t)}e(t) + K_d(t)\,D^{\mu(t)}e(t)
$$

The fractional operators are computed with the variable-order Grünwald–Letnikov sum on a sliding window
of the last *L* samples, with the order taken at the current time:

$$
D^{q_k}e_k \approx h^{-q_k}\sum_{j=0}^{L} w_j(q_k)\,e_{k-j},\qquad
w_0 = 1,\quad w_j = w_{j-1}\Bigl(1-\frac{q_k+1}{j}\Bigr).
$$

With constant parameters the controller **is** the fractional PID `fracpid(Kp, Ki, λ, Kd, μ)` of FOMCON
(checked to 0.2 % against the exact FOPID response), so VFOPID is a strict extension of the fixed FOPID.

<p align="center"><img src="docs/images/fomcon_integration.png" width="640" alt="VFOPID block and its relation to FOMCON"></p>

## Contents

- [Features](#features)
- [Requirements](#requirements)
- [Installation](#installation)
- [Quick start](#quick-start)
- [Simulink block](#simulink-block)
- [Function reference](#function-reference)
- [Validation: constant orders give the FOPID](#validation-constant-orders-give-the-fopid)
- [Case study: microgrid frequency control](#case-study-microgrid-frequency-control)
- [Reproducing the paper](#reproducing-the-paper)
- [Tests](#tests)
- [Repository layout](#repository-layout)
- [Citation](#citation)
- [License and acknowledgements](#license-and-acknowledgements)

## Features

- **Same syntax as FOMCON:** `vfracpid(Kp, Ki, lambda, Kd, mu, Ts)` mirrors `fracpid(Kp, Ki, lambda, Kd, mu)`.
- **Any parameter can vary:** each of Kp, Ki, Kd, λ, μ may be a number, a function of time `@(t)`,
  a function of time and error `@(t,e)`, or (in Simulink) any signal.
- **Simulink block with five parameter ports** (e, Kp, Ki, Kd, λ, μ → u), ready for online tuners,
  lookup tables, fuzzy or learning-based schedulers.
- **Inside FOMCON's own library:** one command adds the block, drawn in FOMCON's style, to the
  "FOMCON Toolbox" entry of the Simulink Library Browser.
- **Analysis:** closed-loop simulation with transfer-function, state-space, nonlinear or FOMCON `fotf`
  plants (`vfopid_sim`), tuning of constant or scheduled orders (`vfopid_tune`), and `frozen(C, t)`
  to get the FOMCON controller at any instant.
- **Plain MATLAB:** the control law itself needs no other toolbox.
- **Reproducible:** tests, CI, and the scripts behind every data figure and Table 1 of the ICFDA 2027 paper.

## Requirements

| What | Needed for |
|---|---|
| MATLAB R2021b or later (earlier releases are likely to work) | everything |
| [FOMCON](https://github.com/AlekseiTepljakov/fomcon-matlab) | `frozen`, `fotf` plants, the FOMCON Simulink library (optional otherwise) |
| Simulink | the block and the Simulink demos |
| Control System Toolbox | only if you pass `tf`/`ss` objects as plants (`{num, den}` works without it) |

## Installation

```matlab
% 1) get the code
%    git clone https://github.com/komeilnosrati/VFOPID.git   (or download the ZIP and unzip it)
% 2) in MATLAB, from the repository folder:
vfopid_install            % add to the path for this session
vfopid_install('save')    % ... and keep it for every MATLAB session
```

With Simulink installed, the first call also builds the stand-alone block library
`simulink/vfopid_lib.slx`, shown as **VFOPID Toolbox** in the Library Browser.

**Add the block to FOMCON** (FOMCON must be installed and on the path):

```matlab
vfopid_install('save', 'fomcon')   % the block appears under "FOMCON Toolbox" in the Library Browser
vfopid_add_to_fomcon('remove')     % undo: restores FOMCON's original library
```

Step-by-step instructions, including how to ship VFOPID inside a FOMCON copy (`controllers/vfopid`)
or propose it upstream, are in **[docs/FOMCON_INTEGRATION.md](docs/FOMCON_INTEGRATION.md)**.

## Quick start

```matlab
G  = {1, [1 3 3 1]};                                  % plant 1/(s+1)^3
Ts = 0.02;

% fixed FOPID, written like FOMCON's fracpid plus the sample time
C1 = vfracpid(1.2, 0.6, 0.9, 0.8, 0.8, Ts);

% the same controller, but the integral order rises when the error is large
s   = @(e) min(abs(e)/0.3, 1);
C2  = vfracpid(1.2, 0.6, @(t,e) 0.9 + 0.2*s(e), 0.8, 0.8, Ts);

r1 = vfopid_sim(C1, G, 60, 'Disturbance', @(t) -0.5*(t >= 30));
r2 = vfopid_sim(C2, G, 60, 'Disturbance', @(t) -0.5*(t >= 30));

% inside your own real-time loop: one sample at a time
[C1, u] = update(C1, e_now, t_now);
```

`examples/vfopid_quickstart.m` runs this and draws the figure below: near the set-point both
controllers are identical; after the load step the variable-order controller cuts the dip from 0.21
to 0.14 (IAE 3.78 → 3.56).

<p align="center"><img src="docs/images/quickstart.png" width="520" alt="Quick start result"></p>

More: `examples/vfopid_example.m` (tuning constant, time-scheduled and error-scheduled orders).

## Simulink block

**Variable-order FOPID controller** (`vfopid_sys_in`, a MATLAB System block):

| Port | Signal |
|---|---|
| in 1 | `e`, control error r − y |
| in 2–4 | `Kp`, `Ki`, `Kd` |
| in 5 | `λ` (lambda), integral order |
| in 6 | `μ` (mu), derivative order |
| out 1 | `u`, control signal |

Dialog parameters: sample time `Ts`, window length `Memory` (*L* samples), output limits `UMin`, `UMax`.
Drive ports 2–6 with Constant blocks for a fixed FOPID, or with any signal for online tuning.

```matlab
vfopid_simulink_build    % library + demos vfopid_demo.slx and vfopid_demo_var.slx
vfopid_simulink_check    % compares the Simulink demos with vfopid_sim
```

How one sample is computed (Fig. 2 of the paper):

<p align="center"><img src="docs/images/mechanism.png" width="520" alt="Sliding window, weights and steps of one sample"></p>

### Use the VFOPID block in your own Simulink model

1. **Install once.** From the VFOPID folder in MATLAB:
   ```matlab
   vfopid_install('save')     % path saved for every session; builds simulink/vfopid_lib.slx
   vfopid_add_to_fomcon       % optional, with FOMCON installed: adds the block to FOMCON's fod library
   ```
   Without FOMCON, `vfopid_simulink_build` (called by `vfopid_install`) is enough.
2. **Drag the block** into your model from the Library Browser:
   *FOMCON Toolbox → Variable-order FOPID controller* (after `vfopid_add_to_fomcon`) or
   *VFOPID Toolbox → VFOPID*. Both run the same code (`vfopid_sys_in`).
3. **Wire it.** Port 1 is the error `e = r − y` (put a Sum block in front of it). Ports 2–6 are
   `Kp`, `Ki`, `Kd`, `λ`, `μ`:
   - fixed FOPID: a Constant block on each of ports 2–6;
   - variable orders or gains: any Simulink signal, e.g. a Clock → Fcn for `λ(t)`, a Fcn of `e` for
     `μ(e)`, a lookup table, or the outputs of your own tuner (for example the trained NN tuner of the paper,
     `paper/icfda2027/simulink/mg_tuner_sys.m`).
   The output `u` goes to your plant or actuator.
4. **Set the dialog** (double-click the block):
   - `Ts`: sample time in seconds. The block is discrete; use the sample time of your controller.
   - `L` (`Memory`): number of past error samples kept. The window covers `L·Ts` seconds; the
     integral acts as a fractional integrator above about `1/(L·Ts)` rad/s (see the paper,
     Section 2). Cost per sample grows with `L`, not with the simulation time.
   - `UMin`, `UMax`: output limits (`-Inf`, `Inf` = no limit).
5. **Run.** Any solver works, because the block keeps its own discrete sample time `Ts`
   (the demos use `ode45`, the paper models fixed-step `ode4`).

**Starting points.** `vfopid_simulink_build` writes two demo models next to the library:
`vfopid_demo.slx` (closed loop with constant gains and orders) and `vfopid_demo_var.slx`
(`λ(t)` from a Clock and `μ(e)` from the error). Open one with `open_system('vfopid_demo')`, then
replace the plant and the parameter sources with your own. `paper/icfda2027/simulink/mg_simulink_build.m` builds the full microgrid
model of the paper with the block.

To check your installation: `vfopid_simulink_check` compares the demos with `vfopid_sim`.

## Function reference

| Function | Purpose |
|---|---|
| `vfracpid(Kp,Ki,lambda,Kd,mu,Ts,...)` | create a controller, FOMCON argument order |
| `vfopid(Kp,Ki,Kd,lambda,mu,Ts,...)` | the controller class (options `'Memory'`, `'DerivativeOn'`) |
| `update(C,e,t)` | one online control step |
| `control(C,e,t)` | control signal for a whole error sequence |
| `frozen(C,t,e)` | FOMCON `fracpid` controller with parameters frozen at time t |
| `vfo_gl`, `vfo_gl_weights` | variable-order Grünwald–Letnikov operator and weights |
| `vfopid_sim` | closed-loop simulation (tf, ss, nonlinear, `fotf` plants; saturation, delay) |
| `vfopid_tune`, `vfopid_cost` | tune constant or scheduled parameters (ISE, IAE, ITAE, ...) |
| `vfopid_add_to_fomcon` | add / remove the block in FOMCON's `fod.slx` |
| `run_all_tests` | every automatic check |

`help <function>` gives the details. `doc Contents` lists everything.

## Validation: constant orders give the FOPID

With constant parameters, VFOPID is compared with the exact FOPID and with two fixed-order
implementations of it: the Oustaloup filter (`oustapp`, N = 5, band [10⁻³, 10³] rad/s, Tustin) and
FOMCON's own **Discrete fractional PID controller** block. All three run in Simulink on the loop
1/(s+1)³ with θ = [Kp Ki Kd λ μ] = [1.2 0.6 0.8 0.9 0.8] and Ts = 0.01 s (Fig. 3 of the paper):

| Error against the exact FOPID | VFOPID | FOMCON block | Oustaloup filter |
|---|---|---|---|
| frequency response below 1 rad/s (dB / deg) | 0.03 / 0.06 | 0.27 / 4.5 | 2.6 / 40 |
| frequency response up to 30 rad/s (dB / deg) | 0.07 / 6.6 | 0.27 / 4.5 | 2.6 / 40 |
| closed loop, max \|y − y_exact\| | 2.7·10⁻³ | 1.8·10⁻³ | 3.3·10⁻³ |
| step response, nine pairs λ ∈ {0.4, 0.7, 1}, μ ∈ {0.3, 0.6, 0.9} | 0.05–0.32 % | 0.12–1.9 % | 1.05–2.8 % |
| short memory (L = 500, ω_b = 1/(L·Ts)), max \|y − y_exact\| | 0.31 | 0.04 | 0.29 |

VFOPID is the most accurate at low frequency and in the step response for λ = 0.4 and 0.7. FOMCON's
block is better at λ = 1 (step error 0.12–0.19 % against 0.22–0.32 %), slightly better in the closed loop,
and much better with a short memory, because it realizes s^(−λ) as an exact integrator 1/s times a filter
of s^(1−λ). A short VFOPID window *L* leaks like an Oustaloup filter with low corner ω_b = 1/(L·Ts):
the two give almost the same response.

```matlab
cd paper/icfda2027/fig3
fig3_simulink     % runs the three controllers in Simulink, prints the table above, draws Fig. 3
```

<p align="center"><img src="docs/images/fopid_equivalence.png" width="600" alt="VFOPID, FOMCON block and Oustaloup filter against the exact FOPID"></p>

`tests/vfopid_fopid_equivalence.m` and `tests/vfopid_fopid_simple_plant.m` run the same comparison
without Simulink (VFOPID against the exact FOPID and the Oustaloup filter).

## Case study: microgrid frequency control

`paper/icfda2027/` holds the case study of the paper: load-frequency control of an isolated low-inertia
microgrid (thermal unit, wind and PV, energy storage), in which the controller drives the storage.
Four controllers are compared: fixed PID, fixed FOPID, and PID and VFOPID tuned online by the same
trained NN tuner. Over seven test scenarios (new load and renewable profiles, low inertia, load step,
volatile renewables, small storage), the tuned VFOPID lowers the window IAE by 20–36 % relative to the
fixed FOPID, and by 9–12 % during a renewable outage at four inertia levels (Table 1 of the paper).
Against the tuned PID it is better in four of the seven scenarios (by up to 46 %) and in every outage
case, and 4–6 % worse in the other three.

<p align="center"><img src="docs/images/microgrid_iae.png" width="560" alt="Window IAE of the four controllers in seven scenarios"></p>

```matlab
cd paper/icfda2027
run_all                                   % Table 1, Figs. 5 and 6 from the stored results
cd simulink; mg_simulink_run              % the same 11 cases in Simulink with the VFOPID block
```

## Reproducing the paper

`paper/icfda2027/` reproduces every figure and Table 1 of the ICFDA 2027 paper in MATLAB and
Simulink, with the VFOPID Simulink block:

```matlab
vfopid_install; vfopid_add_to_fomcon     % the second call only with FOMCON
cd paper/icfda2027
run_all                   % Figs. 2, 3, 5, 6 and Table 1 (about 5 min), PDF and PNG per subfigure
```

Fig. 3 runs the VFOPID block, FOMCON's FOPID block and the Oustaloup filter in Simulink; Table 1 and
Figs. 5 and 6 run the microgrid of Fig. 4 as a Simulink model with the VFOPID block and the trained
tuners. Every result is compared with the paper's values. Figs. 1, 2(d) and 4 are drawings (PDF and
Visio files in `paper/icfda2027/diagrams`). See [paper/icfda2027/README.md](paper/icfda2027/README.md).

## Tests

```matlab
run_all_tests
```

Runs the operator checks, the FOMCON-interface check, online-vs-batch consistency, the FOPID
equivalence, the Simulink block engine (MATLAB only) and a short microgrid run; it raises an error if
anything fails. GitHub Actions runs it in MATLAB on every push.

## Repository layout

```
vfracpid.m, vfopid.m, vfo_gl*.m, vfopid_sim.m, vfopid_tune.m, ...   core (plain MATLAB)
simulink/        block code (vfopid_sys_in), library and demo builder
fomcon/          vfopid_add_to_fomcon: put the block into FOMCON's library
examples/        quick start and tuning examples
tests/           run_all_tests and the FOPID equivalence studies
paper/icfda2027/ every figure and Table 1 of the paper, incl. the microgrid case study (run_all.m)
docs/            FOMCON integration guide, theory notes, images
```

## Citation

If you use VFOPID, please cite (see also [CITATION.cff](CITATION.cff)):

```bibtex
@inproceedings{Nosrati2027VFOPID,
  author    = {Nosrati, Komeil and Ghorbani, Majid and Tepljakov, Aleksei and
               Belikov, Juri and Petlenkov, Eduard},
  title     = {Variable Fractional-Order {PID} Control in the {FOMCON} Toolbox},
  booktitle = {IFAC Conference on Fractional Differentiation and its Applications (ICFDA 2027)},
  year      = {2027},
  note      = {Submitted}
}
```

and FOMCON:

```bibtex
@inproceedings{Tepljakov2011FOMCON,
  author    = {Tepljakov, Aleksei and Petlenkov, Eduard and Belikov, Juri},
  title     = {{FOMCON}: Fractional-order modeling and control toolbox for {MATLAB}},
  booktitle = {Proc. 18th Int. Conf. Mixed Design of Integrated Circuits and Systems (MIXDES)},
  pages     = {684--689},
  year      = {2011}
}
```

## License and acknowledgements

Released under the [MIT License](LICENSE), the same license as FOMCON. VFOPID builds on FOMCON by
Aleksei Tepljakov and co-authors. Developed at the Department of Computer Systems, Tallinn University
of Technology (TalTech), Estonia.
