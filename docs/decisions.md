# Decisions

One short entry per decision, newest last. A decision that changes the plan names the plan section it changes.

## 1. The physics core is our own articulated solver, not Rapier (2026-12-10)

**Question.** Plan section 9 asked for a spike: Rapier 0.31, or our own articulated solver? The criteria were
stress from the solver's own joint forces, a teleport that resets every history, bit-identical determinism, stable
stiff chains (a 50-link chain and a telescopic boom), 10,000 bodies within budget, and (owner, section 14) ratio
couplings: a gear, belt and chain, a train of three or more stages, a differential-like coupling of three bodies,
and a torque readout.

**Rapier, measured** (release build, Apple M4, 60 Hz, `enhanced-determinism`):

| Criterion | Rapier 0.31 |
|---|---|
| Joint forces for stress | Impulses are Gram-Schmidt orthogonalised per joint, not physical: a welded cantilever reads 0 N·m at its root |
| 50-link chain, impulse joints | links drift apart: 0.157 m at 4 substeps, 0.049 m at 8 |
| 50-link chain, multibody | exploded; 12 ms a step before it did |
| Telescopic boom tip sag (should be rigid) | 0.097 m at 4 substeps, 0.024 m at 8, 0.006 m at 16 |
| Determinism | two runs bit-identical |
| 1,000 boxes / 10,000 boxes | 0.17 ms / 2.29 ms average, 29 ms worst |
| Gears | multibody only, two bodies only; ratio −0.03682 against −0.03704 (0.6 % drift); no torque readout; no three-body form |

**Ours, measured** (same machine; tests in `crates/kn-physics/src/tests.rs`):

| Criterion | Ours | Hand value |
|---|---|---|
| Cantilever root stress (2 m 100 × 100 mm steel beam, 0.3 m steel cube at the tip) | 34.180098 MPa | M c / I = 34.180098 MPa |
| Root shear | 3618.1635 N | 3618.1635 N |
| Pendulum period (1 m, 20 mm steel ball, 0.05 rad) | 2.0068833 s | 2.0068833 s |
| 50-link chain released, energy growth over 10 s | 0.10 J of 9674 J | must not grow (≤ 1 %) |
| 50-link chain, largest gap between links | 1.8e-15 m | 0 (reduced coordinates) |
| Three-stage 27:1 gear train, output/input speed | −0.0370370 | −1/27 = −0.0370370 |
| Output held at its stop, 10 N·m input | 270.000 N·m | 270 N·m |
| Determinism | two runs bit-identical | |
| 1,000 boxes settling in a 4-layer pile | 2.4 ms average, 17 ms worst | |
| 10,000 boxes settling | 26 ms average, 230 ms worst; 0 ms once asleep | |
| 50-link chain released | 4.4 ms average | |
| Gear train | 0.34 ms | |

**Decision: our own solver** (`kn-physics`), using parry3d only for collision geometry. Rapier fails the four
criteria that matter most to this game: stress from joint forces, stiff chains and booms, and gears with their
torques. It is far faster on loose boxes, and that is the open cost: ours is 10–15× slower on a pile of boxes.
The 10,000-body exit test of phase 1 is not met yet; most of that scene is asleep in play, and the remaining
work is a parallel contact solve and cheaper contact rows. The Rapier spike is deleted.

## 2. How the solver works (2026-12-10)

- **Reduced coordinates** (Featherstone, *Rigid Body Dynamics Algorithms*, 2008): each body tree is solved by the
  articulated-body algorithm, so chains and booms cannot drift apart. Each link is handled about its own centre of
  mass, with spatial shifts between links; one far origin cancelled catastrophically on long ball chains. A ball
  joint's projected inertia is formed in closed form about its anchor.
- **Fourth-order Runge-Kutta-Munthe-Kaas** for the smooth motion (Munthe-Kaas 1999), with adaptive microsteps so no
  joint turns more than 0.05 rad in one; semi-implicit Euler drifted 124 % on the chain. A step is split into more
  substeps while any joint would turn more than 0.25 rad in one.
- **Joint rows solved exactly**: limits, friction, loop closures and gear couplings form blocks, each solved by an
  active-set method on `J M⁻¹ Jᵀ`, so a 27:1 train against its stop holds exactly. Contacts are soft and solved by
  projected Gauss-Seidel (Catto, *Solver2D*, 2024).
- **Position projection** after each substep (Cline & Pai, ICRA 2003): couplings to zero error (a gear's tooth
  phase never drifts), limits and resting contacts to where their velocity puts them.
- **Islands sleep** together (bodies joined by couplings, loop joints or contacts).
- Joint loads come from the solver's own impulses; the gear mesh's share is kept apart, so a hinge's held torque
  reads the torque the gear carries.
