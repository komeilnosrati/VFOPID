# Theory notes

## Control law

Parallel form with time-varying gains and orders (FOMCON names: λ integral, μ derivative order):

    u(t) = Kp(t) e(t) + Ki(t) D^(-λ(t)) e(t) + Kd(t) D^(μ(t)) e(t)

## Variable-order Grünwald–Letnikov operator

At sample k (time t_k = k h) with order q_k = q(t_k):

    D^(q_k) e_k ≈ h^(-q_k) Σ_{j=0..n} w_j(q_k) e_{k-j},   n = min(k-1, L)
    w_0 = 1,  w_j = w_{j-1} (1 - (q_k + 1)/j)

- The order is taken at the **current** time and applied to the whole stored history
  (one of several variable-order definitions; it is the one that lets the order change instantly).
- `q < 0` gives the integral (`D^(-λ)`), `q > 0` the derivative.
- `L` (the `Memory` option / block parameter) is the sliding window. `L = Inf` (or `L ≥ k`) is the full
  GL sum. A finite `L` is the short-memory principle: it bounds cost and makes the integral forget
  errors older than `L h` seconds.

## Relation to the fixed FOPID

With constant parameters and full memory the law is the GL discretisation of
`C(s) = Kp + Ki s^(-λ) + Kd s^μ`, i.e. FOMCON's `fracpid(Kp, Ki, λ, Kd, μ)`.
Checked in `tests/vfopid_fopid_equivalence.m`: 0.19 % step-response error against the exact FOPID
(Ts = 0.02 s), against 1.8 % for an Oustaloup filter of order 5 on [1e-3, 1e3] rad/s.

With a finite window the integral behaves like an Oustaloup filter whose low corner is
`ω_b ≈ 1 / (L h)`; `tests/vfopid_fopid_simple_plant.m` shows both side by side.

## Cost

One sample costs O(L) multiply-adds per fractional term. Weights are recomputed only when an order
changes; with constant orders they are computed once.
