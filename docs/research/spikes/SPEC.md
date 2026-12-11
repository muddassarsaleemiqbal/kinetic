# Core method spike: shared benchmark spec

Two standalone Rust spikes are built against this same spec, so their numbers compare fairly:
- **Spike M** (maximal coordinates): bodies in maximal coordinates, joints as constraints, a direct sparse LDLᵀ of the whole island (Baraff 1996, "Linear-time dynamics using Lagrange multipliers"), and an implicit stepper. Nested dissection for exact multicore parallelism is optional.
- **Spike R** (reduced coordinates): the family the current core uses. A Featherstone articulated-body solver with Gauss-Seidel constraint and contact rows, plus the proposed **Ω per-link row batching**: apparent inverse inertia from one O(n) pass, rows solved against their link, one push up the tree.

Each spike is a separate Cargo crate in its own folder:
- `/Volumes/External SSD/kinetic-research/spikes/maximal/` for M;
- `/Volumes/External SSD/kinetic-research/spikes/reduced/` for R.

Each crate has its own target folder inside it. Neither is part of the game's workspace.

## Rules for both spikes
- **Safe Rust** (`#![forbid(unsafe_code)]`) and f64 throughout.
- **Dependencies:** none beyond std, except optionally `rayon`, which is MIT or Apache-2.0. Write your own small vector and matrix types.
- **Determinism:**
  - bit-identical state hashes on 1 thread and N threads;
  - libm-equivalent care: no fused multiply-add unless explicit and consistent, and no HashMap iteration order;
  - the hash covers the **full state**: positions, orientations, velocities and constraint impulses.
- **Real physics, no magic:**
  - gravity 9.81 m/s²;
  - real masses and inertias from the given box dimensions and steel density of 7,850 kg/m³;
  - Coulomb friction μ = 0.8 against flat ground at y = 0.
- **Timestep:** 240 Hz, fixed. Substeps and iterations are free choices, but report them, and the accuracy tests must pass at the chosen setting.
- **Build in release mode** with `CARGO_BUILD_JOBS=1`, `nice -n 10`, and the target dir inside the crate. Never touch the game's repo or its `target/`.

## Scenes (each generated in code, size-parameterised)

### S1, the train (scene I's physics, without welds or networks)
- 72 wagons in a line along +x, wagon centres 6 m apart.
- Each wagon is a box 5 × 1 × 2 m with a mass of 4,000 kg (a uniform box inertia), and has 4 wheels:
  - each wheel a cylinder of radius 0.45 m, width 0.3 m and mass 150 kg;
  - on revolute joints about the wagon's z axis;
  - at (±1.8, −0.6, ±1.0) from the wagon's centre.
- Wheels touch the ground through contacts.
- Wagons are joined by spherical (ball) hitches at their ends. Wagon k+1's front hitch meets wagon k's rear hitch, so the train is **one connected island** of 72 + 288 = 360 bodies.
- **Drive:** a torque of 2,000 N·m on each of wagon 0's four wheels, from rest.
- **Run:** 10 s of simulated time (2,400 steps).
- **Report:** mean and worst ms a step; the train's speed at 10 s; ground-contact penetration (max and mean); the hitch joint drift (max gap, m); the total wheel vertical load against total weight (it must balance within 0.5 % at rest).

### S2, the loop-heavy machine (scene A's physics)
- A fixed base. Then a chain of K arm sections, each a box 3 × 0.4 × 0.4 m (steel density), joined by revolute joints about z.
- Every arm joint is driven by a **hydraulic-cylinder-like actuator**: a cylinder body (0.1 m radius, 1 m long, steel) pinned by a revolute joint to the previous section, and a rod body (0.05 m radius, 1 m long) pinned to the next section, with a prismatic joint between cylinder and rod. Each actuator closes **one kinematic loop**.
- The prismatic joint is driven to hold a target length with a PD drive of stiffness 1e7 N/m and damping 1e5 N·s/m. This stands in for hydraulics; the spikes don't model fluid.
- A 5,000 kg box load hangs from the last section's tip on a spherical joint.
- **K = 30** gives the plan's 30 cylinders, with 30 + 30 × 2 + 1 = 91 bodies. Also run with K = 30 and 9 branches: 9 extra arms of 30 sections each, sharing the base, giving ~900 bodies and 300 loops, close to scene A's intended ~1,000 bodies.
- **Run:** hold for 2 s, then change every actuator's target by +5 % over 2 s, then hold for 1 s.
- **Report:** ms a step; loop closure error (max, m); tip position error against the kinematic target at the end; the energy drift while holding.

### S3, accuracy tests (each must pass, and report the error)
1. **Pendulum:** a 1 kg point-like body (0.05 m cube) on a 1 m massless-rod revolute pendulum, released at 10°. The period must match 2π√(L/g)·(1 + θ₀²/16) within 0.5 %.
2. **Gear train:** five gears in a chain of meshes, ratio 27:1 overall. The input is driven with 10 N·m and the output is locked. The reaction torque at the output must be 270 N·m within 0.1 %.
3. **Whipping chain:** 50 links, each 0.1 × 0.02 × 0.02 m, steel, hanging from a fixed point, released from horizontal. Over 3 s the total energy must never rise by more than 0.1 % (no gain), and the link gap must stay under 1 mm.
4. **Mass ratio 10,000:** a 1 kg link chain of 10 links carrying a 10,000 kg block, hanging at rest for 5 s. The gap must stay under 1 mm, with no energy gain.
5. **Stack:** 10 boxes of 1 m³ (steel) stacked on the ground. They must stay standing for 10 s, with drift under 1 cm.

## Output
Each spike writes `RESULTS.md` in its folder, containing:
- the table of S1, S2 (all sizes) and S3, with ms a step at 1 thread and at 10 threads;
- whether the hashes match on 1 and 10 threads;
- substeps and iterations used;
- the peak RSS.

It also includes a short honest section on what's missing against a full game core: rope, welds, networks, sleeping, contact patches, and so on.

## Reference numbers from the real core (×1, sim time a 60 fps frame = 4 steps)
- **Scene I**, a 360-body train with 72 welded wagons plus networks: physics ~112.6 ms a frame, so ~28 ms a step.
- **Scene A**, a 172-body machine with ropes and networks: physics ~3.4 ms a frame.

The spikes' S1 and S2 aren't identical to those scenes, so compare them with care.
