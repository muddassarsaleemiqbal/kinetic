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

## 3. Solver corrections found by the agent player in the lab (2026-12-10)

Playing the physics lab found eight solver and lab faults (issues #2 to #10). Each core fix began with a failing
test against a hand value:

- **Compound shapes.** A contact on a compound collider (the cylinder, a rotated parry cylinder) is read through
  its sub-shape's pose. Before, a cylinder fell through the ground and the gear train jammed (#2). Test: a cylinder
  lying on its side rests at its radius.
- **Contact frame fixed for the step.** A contact's normal is held in world axes for the whole step, while its
  anchors move with their bodies (Box2D v3, Catto 2024). A normal that turned with a spinning shaft pushed it from
  a contact it never touched (#3). Test: a 500 rad/s shaft keeps its spin beside another shaft.
- **Non-finite poses** are skipped in the narrow phase, not passed to parry (#4).
- **Joint frames must meet.** `add_joint` returns `FramesApart` when the two frames are more than 1 mm or 1 mrad
  apart along the joint's constrained directions. A misplaced bearing used to be grafted silently, which hid the
  gear train's input pinion (#6).
- **Rank-revealing block solve.** Gaussian elimination drops the row of a column with no pivot left (Golub & Van
  Loan, section 5.4) instead of skipping the whole block. A closed hinge loop (the rope bridge's last hinge) holds
  both posts (#7). Test: each post carries half the bridge's weight within 1 %.
- **Rectangle sections are named by joint-frame axis** (`y`, `z`). The lab had swapped them (#8).
- **Row buffer reused** across substeps. A thousand-box block went from 1.4 GB resident to 80 MB (#9).
- **Faster exact blocks.** Row operations work on whole slices, free rows are a mask, and dry friction that
  slipped starts at its bound. A 50-link chain with friction at every joint (150 rows in one block) went from
  21.6 ms to 8.0 ms a step (#10). Building the block's matrix (one response per row) is now the larger part of the
  cost.

**Current figures** (release build, Apple M4, `cargo run --release -p kn-physics --example bench`):

| Scene | Average | Worst |
|---|---|---|
| 1,000 boxes settling in a 4-layer pile | 1.65 ms | 7.7 ms |
| 10,000 boxes settling | 20.5 ms | 147 ms |
| 50-link chain released | 3.8 ms | 22 ms |
| 50-link chain, 0.05 N·m friction per joint | 8.0 ms | 34 ms |
| Three-stage gear train | 0.28 ms | 2.6 ms |

## 4. One network solver, and how it is coupled to the multibody solver (2026-12-10)

**The solver** (`crates/kn-net`, plan section 5.2): one sparse nodal solver for every domain. Every element reports
its terminal flows and their Jacobian through one trait; the solver forms the Newton companion stamp from them
(Ho, Ruehli & Brennan 1975) and owns conservation at the nodes. Every source carries its own impedance (a battery's
internal resistance, a generator's sub-transient reactance, a pump's leakage), so the matrix stays a nodal
admittance matrix: diagonally dominant by columns, factorised by LU without pivoting in a minimum-degree order
found once per topology (Tinney & Walker 1967); only the numbers are refactorised. Newton's method has a
backtracking line search and a convergence report. `Network<f64>` serves DC, hydraulics, fuel, coolant and heat;
`Network<Complex>` serves three-phase AC phasors, phase by phase (unbalance, neutral and earth solved as they are).
A per-domain `gmin` shunt keeps an isolated node solvable: a single 1e-12 for every domain was a real 5 L/min leak at
54 bar in hydraulic units, found by the conservation test, so fluids use 1e-20 m³/(s·Pa).

**The coupling.** Motors, pumps, generators and cylinders have mechanical ports. Each step:
1. the network is solved at the joints' present rates;
2. each port's rate is nudged and the change in every potential found by one back-substitution with the step's
   own factorisation, giving the port's damping `c = −∂effort/∂rate` (a DC motor's `k²/R`, a cylinder's
   `A²/(G + C/Δt)`);
3. the multibody solver applies `effort − c (ω − ω₀)` as a joint drive with the damping solved implicitly in every
   substep (`kn_physics::Drive`, new): stable at any stiffness (test: `c h / J` = 106 settles without overshoot);
4. the potentials are moved along the same line to the joint's actual mean rate over the step, Newton finishes
   them where the network is nonlinear, and the elements commit.

This replaces the physics lab's motor torque set once per step from the last speed (an explicit drive) with a
speed-dependent drive solved implicitly: the Phase 1a motor-oscillation item is answered for every port.

**The step must be 1/240 s or finer.** At 1/60 s a stiff hydraulic circuit (a 50 mm cylinder with 0.15 L chambers,
hydraulic stiffness about 2.6e7 N/m on a 200 kg rod, `ω Δt` = 6) either kept a commit error of up to 60 % of the
pump's flow for a step (committing along the line only) or rang (finishing with Newton). At 1/240 s with Newton's
finish, every commit conserved flow to 1e-14 m³/s and the rod's speed was smooth through extension, the relief and
an overrunning retraction. The networks lab steps its world at 240 Hz with one substep (the same physics cost as
60 Hz with four).

**Cylinder chambers hold oil, not rates.** Each chamber's state is the oil it holds, `V + stored(p, V/β)`, with
`V` taken at the end-of-step volume; its law is `(held now − held before)/Δt` = inflow. The rate form it replaced,
`C dp/dt + A v`, was re-solved at commit with the end position and was not conservative: a sealed cylinder worked
back and forth pumped itself from 3.1 to 66.9 bar in 19 cycles, and the lab's held boom rose past 2,000 bar (#13).

**Cavitation.** Oil cannot hold tension: below zero gauge a chamber's stored oil follows a softplus floor that bottoms
out 5 kPa above vacuum (gas release; Merritt, section 2.3). The earlier compliance law `1 − 2p/p_s` let an
overrunning boom drive the rod end below vacuum, to −3 bar absolute (#11).

**The tests** (`crates/kn-net/src/tests`), against hand values:

| Test | Solver | Hand | Tolerance |
|---|---|---|---|
| 55 W lamp on a 12 V battery through a 10 A blade fuse | 4.7118 A | 4.712 A | 0.5 % |
| 0.5 Ω fault: fuse blows (ISO 8820-3 law from the lamp's heat) | in the step ending 0.333 s | 0.318 s | the step |
| DC motor stall torque `k E / R` | 3.028568 N·m | 3.028571 N·m | 0.01 % |
| DC motor no-load speed `E / k`, flywheel through the port | 254.399 rad/s | 254.4 rad/s | 0.1 % |
| Bolted three-phase fault, IEC 60909-0 | 2,300.94 A | 2,300.94 A | 0.5 % |
| Line-to-earth fault through a Dyn11 transformer | 2,951.95 A | 2,951.96 A | 0.5 % |
| Magnetic trip on both faults | the fault's step | at once | |
| 2.003 In overload, IEC 60947-2 long-time release | 83.433 s | 83.427 s | the step |
| Cylinder speed `Q / (A (1 + p/β))` against 10 kN | 0.1246 m/s | 0.1267 m/s (1.1 % leak) | 2 % |
| Relief valve holding at the stop | 157.29 bar | 157.5 bar | 1 % |
| Pump torque `D p / (2π η)` | 27.81 N·m | 27.85 N·m | 1 % |
| Sealed cylinder worked ± 10 mm at 8 Hz, 19 cycles | Δp < 0.1 bar | 0 | 0.1 bar |
| Its cap end's peak as the cavity closes, `β A Δx / V` | 42–47 MPa | 44.4 MPa | 6 % |
| A starved chamber bottoms out between −0.95 bar and vacuum | in range | −1.013 bar floor | |
| Conservation at every solve and commit through a cycle | ≤ 1e-14 m³/s | 1e-10 | |
| Two runs | bit-identical | | |

**Rigid loop joints (kn-physics, #14).** Playing the hydraulics bench found the boom's cylinder sinking through its
stop and its rod pin opening by 4.9 mm. Loop-closing joint rows and couplings were soft (a 60 Hz spring), and a
slider stop was only projected while its impulse was positive. Loop rows are now rigid equality rows, solved with
the tree's other rows and projected exactly to zero error from the current poses (Cline & Pai 2003), and a stop
gives back any overlap. Test: a boom lifted by its cylinder from 500 N to 30 kN stays above its lower stop
(−1 mm), reaches the upper one, and swings 28.1675° ± 0.01° (hand geometry).

## 5. The networks lab (2026-12-10)

`kinetic --lab networks`: four benches side by side (12 V, three-phase, hydraulics, fuel and coolant), each a
`kn-net` network coupled to real joints through ports. Choices:

- **240 Hz world, one substep** (section 4).
- **The flow view (V)** draws each conductor as a tube with a procedural pattern in its shader, the pattern's travel
  being `∫ speed dt` per conductor, not instanced particles: 57 conductors, 65,000 triangles, 0.03–0.17 ms CPU.
  Hoses move at the liquid's own speed `Q/A` (checked by cross-correlation of two shots: 1.264 m/s against a hand
  1.267 m/s); cables pulse at 0.1 m/s per ampere (capped at 4 m/s), since electron drift is far too slow to see.
- **AC cables carry no heat model** yet; DC cables do (insulation glows over its rating).
- **Benches' views** (keys 1–4) give back, up and an across offset, so the HUD panel never covers the machine.
- **Legends** are placed greedily: a gauge's label goes under it, or a row lower, wherever it is clear of those
  already shown.

Measured against hand values in the lab (debug build): 12 V lamp 22.6 W at 12.69 V; fuse blew 1.42 s after a
1.75× overload (curve 1.47 s); pump torque 6.37 N·m (`D Δp / 2πη`); boom at its stop 28.2° (hand 28.17°), relief
106.1 bar; AC 227.6 V, 12.8 A a phase at 1,497 rpm; thermal trip 108.8 s after a 1.80× overload (curve 109.8 s);
magnetic trip on a line-to-earth fault within 4 ms; radiator 60.1 °C shedding 14.05 kW (UA ΔT = 14.0 kW).
