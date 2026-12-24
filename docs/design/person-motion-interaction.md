# Motion Quality, IK on Real Controls, Climbing, Carrying & Tools

Domain specification for Kinetic's physics-layered procedural and motion-matched locomotion, terrain foot IK, real-control
hand IK and force feedback, gaze/aim, physical cab entry/exit, three-point climbing, weight-accurate carrying/pushing,
and hand-tool/instrument interaction (Phase 1i — step 8 of [`docs/PLAN.md`](../PLAN.md) §17.7).

Parent master architecture: **[`person.md`](person.md)**. Sibling specifications:
- **[`person-body-balance.md`](person-body-balance.md)** (15-segment Featherstone body, LIPM/ICP balance, falls, water, crowds)
- **[`person-physiology-camera.md`](person-physiology-camera.md)** (effort/fatigue, cold/heat comfort, camera, controls, agent player)

**Clean-room rule:** Every kinematic solver, grasp model, lifting limit and climbing standard comes from public
robotics, graphics and ergonomics literature (Tolani, Goswami & Badler 2000; Buss 2004; Clavet 2016; Waters et al. 1993;
Snook & Ciriello 1991; ISO 11228; ISO 2867; NASA-STD-3001). Zero game-derived rigs, animations or formulas.

---

## 1. Motion Quality: Procedural + Motion-Matched Layer over Physics (`kn-person-motion`)

Purely procedural physics walkers often look stiff and robotic; purely kinematic animation ignores slopes, mud, wind,
carried weights and impacts. Kinetic combines both in a **physics-first reference-tracking architecture** (mirroring
modern character-control robotics):

```text
  Player/Agent Input ──► LIPM / ICP Balance (240 Hz) ──► Footsteps, Lean, Speed, Support Frame
                                                                     │
  Clean-Room Motion Clip Bank (CC0 / procedural capture)             ▼
        └──► Lightweight Motion Matcher (60 Hz) ──► Reference Pose (q_ref, q̇_ref)
                                                                     │
                   Terrain Foot IK + Control Hand IK + Gaze (60 Hz) ─┘
                                                                     ▼
                   Implicit PD + VMC Leg Torques + Bounded Grasp Rows (240 Hz, kn-physics)
                                                                     ▼
                   Actual Solved Segment Poses ──► Visual Skinning (zero solver override!)
```

- **Authored / motion-matched kinematics never override physics:** The motion matcher (Clavet 2016, *Motion Matching
  and the Road to Next-Gen Animation*; Holden et al. 2020) searches a small, clean-room motion bank (`~4–6 min` of
  clean walk, jog, sprint, turn, crouch, strafe, step-up and idle cycles — either human mocap whose licence permits a
  sold product, or procedurally generated biomechanical cycles, stored as quantized `i16` quaternions at 30 Hz,
  `~8 MB` total) using a 12-float feature vector (future root trajectory from LIPM + current foot positions/velocities in
  pelvis frame).
- **Clip licences.** Each clip's licence is recorded in `ASSETS-LICENSE.md`. The CMU motion-capture database is, as
  recalled, free for commercial products with a no-resale clause, which is **not** CC0, and SFU's terms must be checked
  (both from memory: verify before use). Where a licence is unclear, the clip is synthesised procedurally instead.
- **The search is a tree, never brute force.** A 5-minute bank of about 9,000 poses with 12 features costs 100–190 µs a
  brute-force search in scalar Rust, which at 20 Hz is about 12 µs a step amortised (four times the whole balance
  controller) and a 40 µs burst every 12th step. A bounding-volume tree over the features (Holden et al. 2020 report
  about 10×) brings it to about **0.3 µs a step** (research estimate). NPC searches are spread round-robin across steps;
  ties go to the lowest pose index (determinism).
- **Why it stays natural under all conditions:** The matched clip supplies natural hip sway, arm swing, pelvic obliquity
  and knee-bend style as the **reference trajectory** $(\mathbf{q}_{\text{ref}}, \dot{\mathbf{q}}_{\text{ref}})$ for
  `kn-physics`'s implicit joint `Drive`s. Because the actual skeleton is integrated by Featherstone dynamics:
  - Carrying a 20 kg fuel can on the right side automatically tilts the torso left and damps right-arm swing;
  - Walking into a 20 m/s gust or uphill naturally shifts the torso lean from the LIPM balance controller;
  - Stepping into a rut or getting bumped by a swinging crane hook produces real physical stagger with zero "canned
    stumble animation"!
- **Critically damped spring-damper inertialisation (cubic/quintic polynomial offset decay):** Clip transitions blend via
  critically damped polynomial offset decay over `0.15 s` in joint space, guaranteeing $C^1$ continuous reference
  velocities with zero popping and zero cost of evaluating two clips simultaneously.

---

## 2. Foot IK, Hand IK onto Real Controls & Look/Aim

### 2.1 Foot IK on rough terrain, stairs and moving decks

To eliminate foot skating, knee popping, and floating soles on uneven ground (`terrain.md`), stairs (`structure.md`
`step`) and curved vehicle decks:

1. **Contact-locked stance phase:** While a foot is in stance (`foot_contact_n > 20 N`), its reference world position is
   locked to its contact anchor in the supporting body's local frame (so it rides a moving truck bed or ship deck with
   exact zero drift!).
2. **Obstacle-clearing swing trajectory:** When swinging from $\mathbf{p}_{\text{start}}$ to the LIPM capture target
   $\mathbf{p}_{\text{step}}$, the controller probes 3 intermediate terrain/geometry heights along the arc and shapes a
   cubic Hermite swing curve clearing the highest obstacle by $\Delta h_{\text{clear}} = 0.06\text{ m}$ (up to
   $0.400\text{ m}$ step rise), pitching the toe up slightly at heel strike and rolling off at toe-off.
3. **Analytic 2-bone leg IK + ankle alignment:** Given hip world position $\mathbf{p}_H$, target ankle position
   $\mathbf{p}_A$, thigh length $L_1$, shank length $L_2$, and knee pole vector $\hat{\mathbf{n}}_{\text{knee}}$
   (aligned with foot heading), the exact knee angle solves in closed form via the law of cosines (with soft-extension
   damping past $97\%$ reach to prevent hyperextension pop!):
   ```text
   d       = clamp(|p_A − p_H|, |L_1 − L_2| + 0.02, 0.985 · (L_1 + L_2))
   θ_knee  = π − acos((L_1² + L_2² − d²) / (2 L_1 L_2))
   ```
   The ankle orientation aligns the boot sole plane to the local `PatchSample.surface_normal` (clamped to anatomical
   ankle limits `−45°..+25°` pitch, `±22°` roll).
4. **Pelvis height lowering:** Whenever the lower foot on a slope or stair requires $> 96\%$ leg extension, the desired
   pelvis height $z_c^*$ drops smoothly by the exact deficit so both feet keep firm contact!

### 2.2 Hand IK onto real controls (`docs/catalogue/controls.md`, `body.md`, `cab.md`)

`PLAN.md` §12.3 requires that **every control you operate is visibly moved by the hand you see** — never floating ghost
levers or disembodied button clicks.

#### Typed `GripAffordance` metadata on catalogue parts

Every interactable catalogue family exposes one or more static local-frame `GripAffordance` descriptors (part of its
parametric geometry, `PLAN.md` §15.2):

| Catalogue family | Affordance geometry | Grasp preset | Hand/foot actuation mode |
| --- | --- | --- | --- |
| `steering_wheel` | Circular/D-rim spline (diameter `350–520 mm`), hand zones at 9–3 / 10–2 o'clock | `PowerWrap` (radius = rim section) | Bilateral tangential torque drive on column hinge; automatic hand-over-hand re-grip past `±140°` turn! |
| `lever`, `control_stick` | Cylindrical/sculpted grip axis + travel gate/cone | `PowerWrap` or `PistolGrip` | Bounded force `ExternalRow` driving lever/stick `JointId` along real gate/axes; feels pilot-valve & cable force feedback! |
| `push_button`, `screen` | Surface normal + press depth (`2–8 mm`) + diameter (`≥ 9 mm`) | `IndexPress` | Fingertip contact point drives button travel to detent/click or emits screen touch `(u, v)`! |
| `toggle_switch`, `stalk` | Pivot axis + throw angle (`±15°–35°`) | `PinchFlick` | Thumb/index flicks toggle guard then bat (or fingers reach stalk without leaving `steering_wheel` rim!) |
| `rotary_control` | Rotation axis + knob diameter (`15–60 mm`) + detents | `PinchTurn` | Wrist pronation/supination turns knob through physical detents (requires key item for key switches) |
| `pedal` | Foot pad plane + pivot axis (`floor` or `suspended`) | `BootBall` | Left/right `Foot` IK + ankle plantarflexion pushes pedal against real return spring & hydraulic master cylinder! |
| `handle_lock` | Grip bar (`90–200 mm`) + pull/turn release travel | `HookGrip` / `PinchTurn` | Pulls handle to release `latch`, then pulls/pushes `closure_panel` on its `closure_hinge` |
| `ladder`, `handrail` | Rung bar / rail spline (`Ø 25–42 mm`, pitch `250–300 mm`) | `PowerWrap` (3-point lock) | Bounded 3D `ExternalRow` grip supporting body weight up to hand pull-off strength |
| `E-*`, `F-QC`, `M-BOLT` | Probe/socket/hex axis + clearance cone | `ToolHold` (tool tip aligned) | Aligns held `multimeter` probe tip, `test_gauge_kit` coupler, or `wrench_set` jaw onto exact port axis! |

#### Analytic 7-DOF swivel-angle arm IK + torso lean extension

Each arm (`UpperArm` + `Forearm` + `Hand`, 7 DOFs) solves in **closed form in `< 1.5 µs`** using the **Tolani, Goswami
& Badler (2000)** analytic swivel-angle algorithm (*Graphical Models* 62(5):353–388):
1. Place the wrist frame $(\mathbf{p}_W, \mathbf{R}_W)$ from the target `GripAffordance` minus palm offset.
2. Solve exact elbow flexion $\theta_{\text{elbow}}$ from $\|\mathbf{p}_W - \mathbf{p}_{\text{shoulder}}\|$ via law of
   cosines.
3. Choose the **swivel angle $\psi$** (rotation of the elbow around the shoulder–wrist axis) by projecting a
   biomechanically comfortable reference elbow vector (downward and slightly outward, avoiding torso/seat-bolster
   penetration via a 1-step signed-distance clamp!).
4. Recover exact shoulder `Ball` quaternion and wrist `Ball` quaternion (including forearm pronation/supination).
5. **Reaching across a cab (torso lean):** When a target control (e.g. passenger-side fuse box or overhead crane switch)
   lies `0.05–0.28 m` beyond arm reach from neutral seated posture, a 2-iteration **Damped Least-Squares (DLS)** step
   (Buss 2004, `λ = 0.08`) leans and twists the `Torso` `Ball` joint naturally toward the target within its anatomical
   limits (and within `seat_belt` webbing slack when buckled!). If still out of reach, the interaction is physically
   refused ("Out of reach — lean closer or unbuckle"), honouring `docs/fidelity.md` ("Never faked: interaction through
   a wall or across the vehicle")!

#### Procedural 10-DOF hand/finger pose (visual layer)

While the physical `Hand` is one rigid segment in `kn-physics`, the renderer receives a compact `HandPose` (12 bytes:
`GraspPreset`, grip diameter `u8`, closure fraction `u8`, thumb opposition `u8`, index extension `u8`) that curls the
rendered fingers cleanly around any parametric rim, bar, knob or tool handle at its exact real diameter.

#### Physical actuation of controls (zero magic)

When a hand grips a moving control (`lever`, `steering_wheel`, `handle_lock`, valve handwheel):
- `kn-couple-person` emits a bounded `ExternalRow::Bounded` coupling between the `Hand` link and the control's rigid
  body along the control's actuation direction, capped at real human hand force $F_{\text{hand,max}}$ (ISO 11228 /
  NASA-STD-3001: `~120–180 N` one-hand seated lever pull, `~80–120 N` steering rim tangential force per hand, scaled by
  fatigue!).
- **Consequences emerge naturally:** Turning a heavy truck's steering wheel at standstill without power steering (`pump`
  failed or engine off) visibly strains the driver's arms and turns slowly; pulling a jammed rusted latch or an
  over-pressurised spool lever resists physically and cannot be magically forced!

### 2.3 Look and aim

Gaze follows a coupled 3-stage biomechanical hierarchy (eye → head/neck → upper torso):
1. Target gaze direction $\hat{\mathbf{d}}_{\text{gaze}}$ comes from camera look yaw/pitch (player) or focus target
   (NPC/tool probe).
2. **Eyes** (visual saccade, `±25°` yaw, `±18°` pitch) track instantaneously; **HeadNeck** tracks `65%` of residual yaw
   and `80%` of pitch via critically damped `Drive` ($\omega_n = 14\text{ rad/s}$, clamped to `±75°` yaw / `−50°..+60°`
   pitch); **Torso** follows the remaining yaw smoothly (`±30°`) before triggering a crisp turn-in-place footstep when
   standing on foot!

---

## 3. Interaction Mechanics

### 3.1 Entering and leaving cabs through real doors, steps and seats (`cab.md`, `body.md`)

There is **no teleporting through closed doors or walls into seats**:
1. **Door opening:** Player looks at and interacts with `handle_lock` → hand IK reaches the handle, pulls it to release
   `latch`, and swings `closure_panel` open on `closure_hinge`. If the door is locked, jammed by crash deformation
   (`damage-wear-impacts.md`), or blocked by a wall/tree outside, it physically stops — the player must use the other
   door, a roof hatch, or break/unbolt the obstacle!
   *As built (`decisions.md` §1263):* the handle, its lock and the latch it lifts, `kn_impact::Handle` and
   `kn_couple_impact::closure::Lever`; the door is drawn open past the worker's side, and nobody climbs in through it yet.
2. **Clearance check (player-built cabs!):** Before stepping through a door opening, `kn-person-interact` sweeps a
   crouched ISO 7250 bounding capsule (`width = 0.48 m`, `depth = 0.34 m`, `height = 1.05 m` crouched / `0.88 m` tight
   crawl) through the actual opening geometry. If a player builds a cab door too tiny for a real human body, the builder
   warns ("Door opening too narrow to enter") and on-foot entry physically blocks!
3. **Climbing in & seating:** If the cab floor is $> 0.400\text{ m}$ above ground, the person climbs the placed `step`s,
   `ladder` rungs and `handrail`s (using the 3-point climbing controller below) to the doorway, ducks through the opening
   while holding the A-pillar grab handle, pivots the pelvis onto the `seat` cushion, and transfers full body weight onto
   the `seat`'s real suspension (`spring_mechanical` / `air_spring` + `damper` visibly sags under the 80 kg operator!).
   As built (decision §1233): `kn_stress::person::seat`, a spring seat with a dial for the operator's weight.
4. **Seat belt (`cab.md` `seat_belt`):** Once seated, pressing the belt key (or auto-prompted with realism hint) drives
   the right/left hand across the chest to latch the buckle (`sensor_presence` closes, turning off the cab warning lamp!).
   While buckled, **two bounded unilateral `ExternalRow` webbing constraints** (lap belt across `Pelvis`, diagonal
   shoulder belt across `Torso`) lock on emergency deceleration ($> 0.45\text{ g}$ per UN ECE R16) with real webbing
   elongation (`~8–12%` at load-limiter force `2–6 kN`) and pretensioner firing if wired to `airbag_module`.
   As built (decisions §421, §1322): `kn_couple_person::belt`, whose reel pays out and winds in while it is free, locks at
   the regulation's 0.45 g or at 2 g of webbing, lets out no more than its 25 mm after that, and whose pretensioner pulls
   100 mm in over 12 ms at 2.5 kN when the airbag's controller fires it (crash sled, damage lab bench 7).
5. **Exiting:** Unbuckle → open door → pivot out onto step/ladder → step down to ground (never jumping blind if a ladder
   is present, though the player can jump off a low pickup sill!).
6. **The seated operator is a reduced seated body.** A seat cushion's suspended mass (about 15–30 kg) is lighter than
   the person, so the coupling must stay two-way, inside the vehicle's island; a full 15-link body there would add
   about 0.12 ms a frame to the vehicle's serial chain. Once seated, the person becomes **one rigid body** with the
   occupant's real mass and inertia (limbs lumped by the parallel-axis theorem, no ballast), resting on the seat cushion
   and backrest by contact rows and held by the belt's unilateral rows; the feet rest on the floor or pedals.
   - **Controls are bounded drives on the controls' own joints:** the hand's force limit times the lever arm sets the
     drive's torque limit, and the hand and foot reactions go into the cab through the seat and floor, in the same
     island, so the machine-plus-occupant system conserves momentum exactly.
   - **The visible arms and legs** are drawn by IK onto the controls' solved poses.
   - **Promotion to the full body** on getting up, on a belt-lock event above 0.45 g, or on cab deceleration above 4 g
     (the unbelted criterion), conserving the CoM state.
     *As built (`decisions.md` §1264):* `kn_couple_person::occupant`; without a belt also once they slide 0.1 m off their place.
   - **Cost** about 4.5 µs a step instead of 31 (research estimate).

### 3.2 Climbing onto machines with three points of contact (`structure.md`)

Accessing tall cranes, excavators, 1 MW generator containers, wheel loaders, and ships uses one unified **Three-Point-of-Contact
Climbing Controller** grounded in **ISO 2867** (earth-moving machinery access systems) and **EN ISO 14122-4** (fixed
ladders):

- **Climbable graph:** Any placed `ladder` (rung pitch `250–300 mm`), `step` (rise `≤ 400 mm`), `handrail` / grab handle,
  or structural edge within reach exposes discrete or continuous `ClimbHold`s attached to their parent `BodyId`. A
  crawler's track frame and grousers serve as steps through ordinary contact. The builder checks that every operator
  station has an ISO 2867 access path.
- **One-way coupling.** A climber on a heavy machine (effective mass at the hold at least 20 times the person's) is
  coupled one way (`person.md` §5): the rungs are kinematic supports in the person's island, so no impulse from the
  person reaches the crane in the same step and the crane's serial chain does not grow.
- **Three-point invariant:** At every instant during climbing, **at least 3 of the 4 extremities** (both feet + one hand,
  or both hands + one foot) remain locked to their `ClimbHold`s via bounded 3D `ExternalRow` grasps while the 4th limb
  advances to the next rung/handle in the player's commanded direction (`W/S/A/D`).
- **Physical loads and hazards:**
  - Each hand hold is capped at real pull-off grip strength (`F_grip_max ≈ 450–650 N` dry, reduced by up to `45%` when
    gloves/rungs are wet or icy, `weather-precip.md`, and scaled down by forearm fatigue).
  - The person's full 80 kg mass (plus any strapped backpack/belt tool, never heavy 2-hand carried crates — you cannot
    climb a vertical ladder while holding a 20 kg jerrycan in both hands!) loads the ladder rungs and handrails into
    `kn-structure`! A corroded or unbolted handrail that snaps releases its hold, forcing immediate re-grip or a fall!
  - Climbing a ladder on a swaying mobile crane or pitching vessel naturally rides the parent body's motion while inertial
    forces test grip strength. A crane's sway at a ladder is well under 1 m/s², about 80 N per m/s² on the grips against
    a 450–650 N pull-off strength, so the danger is jolts, handled by the persistence-gated feed-forward
    (`person-body-balance.md` §2.2) and the bounded grip rows, which let go instead of flinging the body.
- **The grip assist** (owner, `PLAN.md` §25: forgiving, on by default, switchable off) is three physical things:
  1. automatic three-point sequencing: the player holds `W`, and the controller moves one limb at a time;
  2. an immediate re-grasp of the nearest hold within reach when a hold releases, as people do;
  3. a raised grip-force cap (for example 1.5×) with half the wet and icy derating.

  It never holds the person without a hold, and never allows a rise over 0.40 m or a reach past arm length. It is a
  setting, as the sandbox clinic switch is, recorded in `docs/fidelity.md`'s accepted additions ("the climb assist",
  accepted by the parent agent under the owner's delegation, 2026-12-12).
- **Climbing speed** (test): a 4 m ladder in about 8–14 s, a rung every 0.5–0.7 s (from memory: verify).

### 3.2a Climbing terrain: spoil heaps, banks and trenches

Scrambling above $\arctan\mu$ (`person-body-balance.md` §2.4) is modelled from the terrain model, not added on:
1. **Soil gives way under the boot.** A boot on loose fill at or near its angle of repose sets off the terrain's local
   relaxation (`terrain.md`), so the person slides down with the soil.
2. **Ledge holds from the heightfield.** Where the slope is over about 60° and the top edge is within reach, the edge
   is a `ClimbHold`. Its strength comes from the soil's bearing capacity (`terrain.md`), so a crumbling trench lip
   breaks away.
3. **Mantle** up to 1.04 m (`docs/decisions.md` §957; 1.15 m was the aim, and the haul fails from 1.05 m).
4. **Real site rules follow.** A 2 m trench cannot be climbed out of without a ladder, a step-cut or a ramp, which is
   real (OSHA 29 CFR 1926.651(c)(2) requires a means of egress in trenches 1.22 m deep and more) and rewards placing
   a ladder.

### 3.3 Carrying, placing, pushing and pulling with real weight

#### Carrying and placing (single-person limits; two-person lifts deferred)

Carrying physics follows the **NIOSH Revised Lifting Equation** (Waters et al. 1993, *Ergonomics* 36(7):749–776) and
**ISO 11228-1** (manual lifting and carrying):

| Mass band | Grip mode | Speed & climb impact | Metabolic / fatigue impact |
| --- | --- | --- | --- |
| **`≤ 12 kg`** (hand tools, small parts, 5 L oil can, multimeter, small battery) | **1-hand** (other hand stays free to open doors, hold handrails, or operate a second tool!) | Full walk/jog speed; can climb `step`s and ladders using free hand + 3-point shift | Low (`Pandolf` $L/W \le 0.15$) |
| **`12–25 kg`** (20 L jerrycan `~19 kg`, wheel chock pair, toolbox, 6 kg extinguisher, small alternator) | **2-hand** (carried close to waist/chest; doors must be pushed with shoulder/foot or item set down) | Walk speed capped `~1.3–1.6 m/s`, no sprint, cannot climb vertical ladders | Moderate (`NIOSH LI ≤ 1.1`, sustainable minutes) |
| **`25–50 kg`** (heavy 12 V truck battery `~35 kg`, spare pickup wheel `~32 kg`, hydraulic pump, composite outrigger mat) | **2-hand braced stagger** (torso leans back, CoM shifts forward, knees slightly flexed) | Slow walk `~0.6–1.1 m/s`, steep slopes hard, rapid $W'$ anaerobic drain | High (`NIOSH LI = 1.1–2.2`; must set down and rest every `15–45 s`) |
| **`> 50 kg`** (engines, axles, heavy beams, full 200 L drums) | **Refused for single-person lift** (two-person lifts deferred; can only **push/roll/slide** if friction allows, or lift with `jack`, `winch_drum`, `forks`, or crane!) | Plain game hint: *"Too heavy to lift alone (78 kg) — use a jack, winch, or hoist."* | — |

- **Physical coupling of carried items:** A carried object stays a real `kn-physics` body coupled to the `Hand`(s) via
  stiff compliant `ExternalRow` grasp constraints (never zeroing its mass!). Its mass and inertia automatically shift
  the person's `com_world`, load their boots in mud/snow, tilt a light boat when carried to one side, and swing with
  momentum when turning!
- **Precision placement:** Holding right-mouse (or fine-place key) projects a subtle ghost silhouette onto the aimed
  surface/bracket/port within arm reach (`≤ 0.85 m` from shoulder), lowers the hands smoothly via IK, and releases the
  grasp constraints once supported — zero magical mid-air floating!

#### Pushing and pulling (`ISO 11228-2`, Snook & Ciriello 1991)

When hands brace against a heavy movable body (pushing a dead pickup onto a workshop ramp, rolling a trailer drawbar
onto a `tow_hitch` ball, sliding a crate, pulling a heavy winch rope):
- Hands plant via `ExternalRow` onto the pushed surface; pelvis lowers and leans into the push direction (`~20°–35°`).
- **Peak sustained horizontal force** is the **minimum** of two real physical bounds:
  1. **Musculoskeletal push/pull limit** (Snook & Ciriello 1991, *Ergonomics* 34(9):1197–1213; ISO 11228-2): initial peak
     `~380–450 N` (2-hand braced push), sustained `~220–280 N` (scaled by fatigue);
  2. **Boot–ground traction limit:** $F_{\text{traction}} = \mu_{\text{boot}} \cdot N_{\text{feet}}$ (on dry concrete
     $\mu = 0.80 \Rightarrow \sim 625\text{ N}$, so muscle limits; on wet ice $\mu = 0.10 \Rightarrow \sim 78\text{ N}$,
     so your boots slide backward before you can budge a trailer!).

### 3.4 Using hand tools and instruments on real ports (`docs/catalogue/tools.md`, `safety.md`)

Every hand tool is a real physical item carried in the hands and mated to typed catalogue ports (`connections.md`):

| Hand tool (`tools.md` / `safety.md`) | Hand IK & posture | Real solver interaction (zero faking) |
| --- | --- | --- |
| **`multimeter` / clamp meter / handheld scope** | Left hand holds meter upright inside natural reading cone (`0.35–0.45 m` from eyes so its real rendered display is readable in 1st person!); right hand reaches black/red probe tips onto `E-TERM`/`E-POST`/`S-PIN` or closes clamp jaws around `cable`. | Probes inject the meter's true input impedance ($10\text{ M}\Omega$ voltage, $10\text{ m}\Omega$ shunt current, $500\text{ V}/1\text{ kV}$ test source for insulation) into `kn-net-dc` / `kn-net-ac` and display the exact solved reading! Wrong range/CAT on a live 400 V bus blows the meter's internal fuse or arcs! |
| **`test_gauge_kit` (hydraulic/pneumatic/fuel/compression)** | Hands align quick-coupler sleeve onto ISO 15171 `F-QC` test point (or spark-plug thread) and hold dial visible. | Opens a real `kn-net-fluid` tap port; Bourdon dial needle tracks live solver pressure / turbine flow (`0–600 bar`, `0–300 L/min`). |
| **`wrench_set` & torque wrenches** | Hands grip wrench handle at real lever length $L_w$, jaw snaps onto `M-BOLT` hex; arm pulls tangentially. | Applies real torque $\tau = F_{\text{hand}} L_w$ into `kn-structure` VDI 2230 bolt preload (`damage-wear-structure.md` §3.1) until click-wrench trip torque or nut removal! |
| **`fuel_nozzle` / `portable_container`** | Right hand inserts spout into compatible `F-FILL` neck (ISO 9158/9159/22241 physical fit check!); index squeezes trigger or tilts jerrycan. | Feeds real fuel flow into `kn-net-fluid` / `tank_liquid` (`machines-storage.md`), auto-shuts off when sensing port wets, or spills if overfilled/tipped! |
| **`jump_leads` / `diagnostic_tool` / `grease_gun`** | Two-hand clamp placement onto `E-POST`, SAE J1962 `D-CAN` plug-in, or lever pumping on DIN 71412 grease nipples. | Creates real jumper cable element in `kn-net-dc` (real voltage drop & spark on last clamp), queries live controller bus frames, or injects grease into `kn-wear` bearing/pin records! |
| **`shovel` / `pick`** (to be added to `docs/catalogue/tools.md`, outside this design's scope) | Two-hand grasp rows on a real body of about 2–2.5 kg with the blade its parameters give (width 0.15–0.30 m, `docs/catalogue/tools.md` `shovel`); the boot on the blade's tread pushes it in with up to body weight through ordinary contact; the `pick` for hard ground. | The blade cuts through the terrain's own cutting law (McKyes with the swept-volume cut and bank units, `terrain.md`), one swept cut at 60 Hz, about 1–3 µs; the scoop carries the soil parcel the cut actually took, its mass the cut's, never a fixed figure (`terrain.md` §4.2 E), shifting the CoM; a throw releases it ballistically with mass conserved exactly. Effort comes from the joints' power: shovelling is about 6–7 METs, 500–600 W (Ainsworth compendium, from memory: verify), sustainable at the critical power (`person-physiology-camera.md` §1.1). |
| **`jack` / `tyre_tools` / `extinguisher`** | Positions `jack` saddle under `lifting_point` and pumps handle; braces wheel brace on `M-HUB` lugs; pulls pin, aims nozzle and squeezes `extinguisher` lever (feeling real CO₂/powder discharge recoil thrust!). | Real multibody jack load path (sinks in soft mud via `kn-terrain`!), real lug-nut torque/air mass into `kn-tyre`, real suppressant jet into `kn-fire`! |

Built so far: the jack, the torque wrench, the fuel nozzle, the powder extinguisher and the jump leads, on the person lab's bench 8 (`docs/decisions.md` §1215, §1216). The shovel, on the terrain lab's bench 19: somebody digs a hole of six bites with it, on bent knees (§1117, §1270).

---

## 4. Data Layout and Solver Cadence

```rust
/// Per-person IK, grasp & interaction state (LOD0 only; 288 bytes).
pub struct PersonInteraction {
    pub arm_ik_target: [Option<ArmTarget>; 2],   // world pose, swivel hint, blend weight
    pub hand_pose: [HandPose; 2],                // 12 B procedural finger pose per hand
    pub grasps: [Option<GraspConstraint>; 4],    // L/R hand + L/R foot (climb/control/carry)
    pub carried_body: Option<BodyId>,            // real physics body held in hands
    pub carried_mass_kg: f64,                    // cached for LIPM CoM & NIOSH/Pandolf
    pub active_tool: Option<ToolBinding>,        // multimeter, wrench, nozzle, gauge, etc.
    pub seated_in: Option<SeatBinding>,          // SeatId + BeltId + buckle_latched + cab_body
    pub climb_state: Option<ClimbState>,         // active 3-point limb index & hold IDs
    pub gaze_dir_world: DVec3,                   // coupled eye/head/torso look target
}
```

- **240 Hz (`kn-couple-person`):** Active `GraspConstraint` bounded `ExternalRow`s (controls, climbing holds, carried
  items, seat belts, push/pull bracing) and probe/port network taps.
- **60 Hz (`kn-person-motion`):** Motion matching query (every 3rd frame = `20 Hz` with 60 Hz inertialisation), 2-bone
  foot IK, 7-DOF Tolani arm IK, DLS torso reach lean, gaze hierarchy, and `HandPose` generation.
- **10 Hz (`kn-person-interact`):** Nearby `GripAffordance` / `ClimbHold` spatial-grid query around the player's reach
  sphere (`1.5 m`), door clearance checks, and prompt affordance highlighting.

---

## 5. Validation Cases (`PER-09` to `PER-14`, `PER-20`, `PER-21`) and Edge Cases

### 5.1 Validation table

| ID | Test case | Inputs | Expected physical result | Published reference | Tolerance | Tier |
| --- | --- | --- | --- | --- | --- | --- |
| **PER-09** | **7-DOF arm IK & 2-bone leg IK exactness** | 1,000 random reachable targets inside workspace (including near full extension and seated cab reach) | End-effector reaches target within `< 1 mm`, zero `NaN`, zero joint-limit violations, `< 2 µs`/solve | Tolani, Goswami & Badler (2000); Buss (2004) | `< 1 mm` pose; `0` limit violations | **CI** |
| **PER-10** | **Hand-on-control force & stalled valve feedback** | Seated person pulls (a) free `lever` (`20 N` spring); (b) seized `lever` locked against hard stop; turns `steering_wheel` `±360°` | (a) Lever reaches full stroke smoothly with hand locked to knob (`< 3 mm` slip); (b) hand force saturates at `F_hand_max` without breaking lever or exploding; (c) steering performs clean hand-over-hand re-grip past `±140°` | ISO 11228; NASA-STD-3001 | `< 3 mm` grip; exact `F_hand_max` cap | **CI** |
| **PER-11** | **Cab entry, door clearance & seat load transfer** | Approach pickup with (a) unlocked `0.85 m` door; (b) locked/blocked door; (c) narrow `0.35 m` player-built hatch | (a) Hand pulls handle, door swings open, person steps in and sits; with feet on the floor the seat carries only part of the weight (seat-pressure studies: about 75–85 %, from memory: verify), and seat + backrest + floor loads sum to the weight `784.5 N` (`80 kg`); (b) & (c) physically refuse entry with clear reason | ISO 7250-1; `cab.md`; `body.md` | `±1%` on the sum; exact pass/refuse | **CI** |
| **PER-12** | **3-point ladder climb & wet/snapped-rail response** | Person climbs `4 m` vertical `ladder` (`280 mm` rungs) in (a) dry conditions; (b) icy rungs with $15\text{ m/s}$ gust; (c) top handrail broken mid-climb | (a) Maintains $\ge 3$ active holds at every 240 Hz step; (b) slows and tests reduced grip bound; (c) broken rail releases hold cleanly without NaN | ISO 2867; EN ISO 14122-4 | `≥ 3` holds invariant on normal climb | **CI** |
| **PER-13** | **Real-weight carry, CoM shift & ice-vs-concrete push** | (a) Carry `25 kg` crate: verify total `com_world` and foot load; attempt `60 kg` engine block; (b) push `1,500 kg` rolling pickup on concrete ($\mu = 0.80$) vs ice ($\mu = 0.10$) | (a) Total foot load rises by exact `245.2 N`, `60 kg` lift refused; (b) concrete push delivers `≥ 250 N` rolling the truck; ice push slips boots at `~78 N` | Waters et al. (1993) NIOSH; Snook & Ciriello (1991) | `±1%` load & traction slip bound | **CI** |
| **PER-14** | **Multimeter & pressure gauge on live ports** | On-foot person probes live `12.72 V` lamp circuit (`DC-01`) with `multimeter` and `150 bar` hydraulic test point (`HYD-03`) with `test_gauge_kit` | Hand IK places probe tip onto exact port; meter reads `12.72 V ± 0.1%`, gauge reads `150.0 bar ± 0.5%`; moving `1.5 m` away breaks reach cleanly | `tools.md`; IEC 61010; ISO 15171 | `0.1%` V; `0.5%` bar; exact reach check | **CI** |
| **PER-20** | **Shovel in loam** | 60 strokes in loam at a stated working rate of **10 strokes a minute** (a stroke every 6 s: cut, lift, throw and recover) | Mass conserved to one bank unit; the parcel's mass, whatever the cut took, in the CoM; output about 0.5–1.5 m³/h of bank (manual-excavation rates in estimating guides, from memory: verify), which at this rate is about 1.4–4.2 kg a stroke at loam's bank density of about 1,700 kg/m³: a consistency check on the cut, not a target mass | `terrain.md` cutting law | One bank unit; rate in band | **CI** |
| **PER-21** | **Trench egress and the grip assist** | (a) Out of a 1.0 m trench and a 2.0 m trench; (b) 4 m ladder on a crane swaying 0.5 m/s² at 0.5 Hz, assist on and off | (a) 1.0 m: mantle; 2.0 m: refused without a ladder or step-cut; a crumbling lip releases cleanly; (b) no fall in 10 climbs; with the assist off the grip never exceeds its cap | OSHA 29 CFR 1926.651(c)(2); ISO 2867 | Exact pass or refuse | **CI** |

### 5.2 Edge cases

- **Operating controls while standing outside a cab:** A crane's outrigger lever bank (`controls.md` `lever`) or a
  genset control panel is operated on foot! Because `GripAffordance` uses the exact same arm IK + torso DLS solver
  whether seated or standing, standing control operation works identically — and stops if the person steps out of reach.
- **Opening a door on a steep side slope or in a 25 m/s gale:** Because the door is a real `closure_panel` on a
  `closure_hinge` pushed by `kn-aero-surface` wind and gravity, opening a heavy truck door uphill or into a gale takes
  real arm effort, and letting go lets the wind slam it shut!
- **Entering a rolling or floating vehicle:** Climbing onto a slow-moving boat or tractor step (`< 1.5 m/s` relative)
  engages the support platform frame smoothly; attempting to grab a fast-moving vehicle (`> 3.5 m/s`) exceeds
  `F_grip_max` and pulls the hand off cleanly rather than snapping the player into the seat at highway speed.
- **Dropping a tool in deep mud or water:** Dropped tools remain physical bodies in `kn-physics`; a steel wrench sinks
  in water (`air-water-hydro.md`), while a sealed plastic toolbox or life ring floats.

---

## 6. References

- Buss, S. R. (2004). *Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares Methods*. University of California, San Diego.
- Clavet, S. (2016). *Motion Matching and the Road to Next-Gen Animation*. Public nearest-neighbour kinematic trajectory search formulation.
- EN ISO 14122-4:2016. *Safety of machinery — Permanent means of access to machinery — Part 4: Fixed ladders*.
- Holden, D., Kanoun, O., Perepichka, M., & Popa, T. (2020). Learned motion matching. *ACM Transactions on Graphics (SIGGRAPH)*, 39(4), Article 53.
- ISO 2867:2011. *Earth-moving machinery — Access systems* (step heights, ladder geometry, handholds).
- ISO 11228-1:2021 & ISO 11228-2:2007. *Ergonomics — Manual handling — Part 1: Lifting, lowering and carrying; Part 2: Pushing and pulling*.
- NASA-STD-3001 Vol. 2 (Rev. C, 2022). *NASA Space Flight Human-System Standard: Human Factors, Habitability, and Environmental Health* (hand/arm actuation strength envelopes).
- Snook, S. H., & Ciriello, V. M. (1991). The design of manual handling tasks: revised tables of maximum acceptable weights and forces. *Ergonomics*, 34(9), 1197–1213. DOI `10.1080/00140139108964855`.
- Tolani, D., Goswami, A., & Badler, N. I. (2000). Real-time inverse kinematics techniques for anthropomorphic limbs. *Graphical Models*, 62(5), 353–388. DOI `10.1006/gmod.2000.0528`.
- Waters, T. R., Putz-Anderson, V., Garg, A., & Fine, L. J. (1993). Revised NIOSH equation for the design and evaluation of manual lifting tasks. *Ergonomics*, 36(7), 749–776. DOI `10.1080/00140139308967940`.

---

## Pre-validation (2026-12-12)

Corrections from `docs/research/prevalidate-person.md` (§6.4, items 6, 16–19 and 25), applied here: motion matching
by a search tree, about 0.3 µs a step, ties to the lowest index (§1); the seated operator as a reduced seated body with
controls as bounded drives on their own joints (§3.1, item 6); the grip assist defined as three physical things
(§3.2); terrain ledge holds, soil giving way and trench egress (§3.2a); crawler grousers as steps and the builder's
ISO 2867 access check (§3.2, §3.2a); the `shovel` and `pick` (§3.4); PER-11 tests that seat + backrest + floor sum to the weight; clip
licences recorded and the CMU/SFU claim corrected (§1). New cases PER-20 and PER-21. Two follow-ups sit outside this
design's scope: recording the grip assist (and the play-scaled recovery) in `fidelity.md`, and adding `shovel` and
`pick` to `docs/catalogue/tools.md`. Both are now done (`docs/fidelity.md`'s accepted additions, 2026-12-12; the
catalogue's `shovel`).

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`, `docs/decisions.md` §27): the shovelful's
mass is the cut's, the blade from the catalogue, and PER-20 states a stroke rate so its output band and the mass agree
(C9, N2); the grip assist points to `docs/fidelity.md`'s accepted additions, and the closing note separates §3.2's
three things from §3.2a's terrain holds (S8).
