# PID vs. LQR vs. Linear MPC: Constraint-Aware Control Benchmarking

## Problem
A benchmark 2nd-order process (10/(2s²+0.3s+0.5)) is controlled three ways —
PID, LQR, and linear MPC (CVXPY) — under two different types of hard
constraint, to isolate exactly when MPC provides a real advantage over
classical control.

## Method
- State-space realization + controllability/observability checks
- LQR designed via Q/R weighting, benchmarked against PID
- Linear MPC formulated as a QP (derived by hand, implemented in CVXPY)
  with a receding-horizon closed-loop simulation
- RGA computed for a benchmark multivariable process (Wood-Berry column)

## Result 1 — Input-constrained comparison (PID vs. LQR vs. MPC)
![Input-constrained comparison](plots/PIDvsLQRvsMPC.png)

With only an *input* constraint (|u| ≤ limit) active, PID, LQR, and MPC
behave similarly — PID is somewhat more oscillatory, but LQR and MPC track
closely, since clipping LQR's command at the limit is nearly identical to
MPC's optimal plan when there's no future state to anticipate.

## Result 2 — Output-constrained comparison (LQR vs. MPC)
![Output-constrained comparison](plots/Comparision_of_LQR_and_MPC.png.png)

With a *state* constraint (x1 ≥ x_min) instead, an aggressively-tuned LQR
controller — which has no awareness of the limit — overshoots to
-0.1805, violating the floor at x_min = -0.12 by -0.060. MPC, with
the same constraint built directly into its optimization, anticipates the
limit in advance and holds within it, bottoming out at -0.12.

## Takeaway
MPC's real advantage over LQR isn't automatic — it specifically comes from
constraints on *predicted future states/outputs* that a one-shot gain like
LQR cannot see coming. Input-only constraints can often be approximated by
simply clipping a classical controller; output/state constraints cannot,
which is exactly why real plants (temperature limits, purity limits) rely
on MPC rather than PID/LQR with saturation.

## What's next
Extending to a nonlinear CSTR with GEKKO/do-mpc (in progress).

## Tools
Python (NumPy, python-control, CVXPY)
