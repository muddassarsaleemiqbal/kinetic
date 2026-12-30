# The Person's Body: Articulation, Balance, Falls, Water & Crowds

Domain physics specification for Kinetic's articulated human body, anthropometric inertia, bipedal balance on rough and
moving surfaces, soft-ground foot contact, wading/swimming, physical falls and recovery, and crowd levels of detail
(Phase 1i — step 8 of [`docs/PLAN.md`](../PLAN.md) §17.7).

Parent master architecture: **[`person.md`](person.md)**. Sibling specifications:
- **[`person-motion-interaction.md`](person-motion-interaction.md)** (motion layering, foot/hand IK, controls, cab entry, climbing, carrying, tools)
- **[`person-physiology-camera.md`](person-physiology-camera.md)** (effort/fatigue, cold/heat comfort, first/third-person camera, controls, agent player)

**Clean-room rule:** Every segment proportion, inertial parameter, balance law, contact model and tolerance comes from
public biomechanics, robotics and ergonomics literature (ISO 7250-1, SAE J833, ANSUR II, de Leva 1996, Winter 2009,
Vukobratović & Borovac 2004, Pratt et al. 2006, Koolen et al. 2012, Wong 2008). Nothing is derived from any other game.

---

## 1. Anthropometry and Featherstone Articulation (`kn-person-body`)

### 1.1 Why a 15-segment Featherstone tree (and not a capsule)

A classic game "capsule controller" with canned animations fails every physical goal in `PLAN.md` §12.3 and §17.6:
- It cannot stand on a pitching crane deck or accelerating truck bed by leaning against real inertial forces;
- It cannot push a heavy hydraulic lever or pull a stuck pickup and feel genuine boot slip or reaction torque;
- It cannot carry a 25 kg toolbox and shift its centre of mass, raise ground pressure in mud, or load a vehicle's
  suspension seat (`cab.md` `seat`) and ECE R16 belt (`seat_belt`) in a crash;
- Its transition to ragdoll on a fall pops discontinuously because the capsule never had limb momenta.

Conversely, simulating 65 rigid finger and rib bones at 240 Hz wastes CPU and violates `kn_physics::limits` (tiny
phalanges near the 5 mm floor and extreme mass ratios). Kinetic therefore models every LOD0 person as a **15-segment,
14-joint reduced-coordinate Featherstone tree** (`34` internal DOFs + `6` floating base DOFs = `40` total DOFs) in the
exact same `kn-physics` world as vehicles and machines:
- **Zero joint drift** at any impact or crane acceleration (reduced coordinates);
- **Exact whole-body mass, CoM and inertia** from anthropometric data, zero hidden ballast (`PLAN.md` §15.2);
- **Hands and feet are real physics links** with real contact forces, while fingers and facial features are lightweight
  kinematic skin meshes layered onto the physical hand/head segments (`person-motion-interaction.md` §2.3).
- **Shapes the core must add.** `kn-geom` has box, sphere, capsule and cylinder only. The torso is a compound of
  capsules, the feet a box sole with a capsule heel, and the pelvis and hands round boxes: a round box or capsule
  compounds are added to `kn-geom` (`person.md` §2.2), with a short self-collision pair list inside the tree
  (forearm–thigh, hand–torso).

### 1.2 Parametric body sizing & de Leva (1996) segment inertia table

All body dimensions and segment masses scale parametrically from stature $H$ and bare mass $M_0$ using **ISO 7250-1**,
**SAE J833** (human physical dimensions for earth-moving machinery operators), **ANSUR II** (Gordon et al. 2014), and
**de Leva (1996)** (adjustments to Zatsiorsky–Seluyanov's inertia parameters, *J. Biomechanics* 29(9):1223–1230;
cross-checked against Winter 2009, Table 4.1).

The default reference operator represents the 50th-percentile work-clothed adult ($H = 1.755\text{ m}$, bare mass
$M_0 = 77.5\text{ kg}$ + standard workwear and steel-toe boots $2.5\text{ kg} \Rightarrow M_{\text{op}} = 80.0\text{ kg}$;
standing eye height $1.640\text{ m}$, shoulder bideltoid breadth $0.485\text{ m}$, functional forward reach $0.78\text{ m}$,
step-up ceiling $0.400\text{ m}$ matching `docs/catalogue/structure.md` `step`). Crowds and optional player builds
parameterise $(H, M_0)$ continuously across the 5th–95th percentile envelope ($1.53\text{–}1.88\text{ m}$,
$52\text{–}102\text{ kg}$).

| # | Segment | Parent | `kn-physics` Joint | DOFs | Bare mass frac $f_m$ (de Leva) | Mass at $M_0 = 77.5\text{ kg}$ (+ gear) | Segment length / $H$ | CoM frac (prox→dist) | Radii of gyration $(r_{\text{sag}}, r_{\text{trans}}, r_{\text{long}}) / L$ | Collider primitive (`kn-geom`) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0 | `Pelvis` | World | Floating | 6 | `0.1117` | `8.657` (+0.40) | `0.083` | `0.612` | `(0.615, 0.551, 0.587)` | Capsule / round box `0.34×0.18×0.22 m` |
| 1 | `Torso` | `Pelvis` | `Ball` (L4/L5) | 3 | `0.3229` | `25.025` (+0.70) | `0.261` | `0.480` | `(0.372, 0.347, 0.191)` | Tapered hull / 2 capsules `0.38×0.44×0.24 m` |
| 2 | `HeadNeck` | `Torso` | `Ball` (C1–C7) | 3 | `0.0694` | `5.379` (+0.00) | `0.139` | `0.500` | `(0.303, 0.315, 0.261)` | Capsule `r = 0.095 m, h = 0.06 m` |
| 3–4 | `UpperArm` (L/R) | `Torso` | `Ball` (shoulder) | 2×3 | `2 × 0.0271` | `2 × 2.100` (+0.10) | `0.161` | `0.577` | `(0.285, 0.269, 0.158)` | Capsule `r = 0.048 m, l = 0.282 m` |
| 5–6 | `Forearm` (L/R) | `UpperArm` | `Hinge` (elbow) | 2×1 | `2 × 0.0162` | `2 × 1.256` (+0.00) | `0.153` | `0.457` | `(0.276, 0.265, 0.121)` | Capsule `r = 0.038 m, l = 0.268 m` |
| 7–8 | `Hand` (L/R) | `Forearm` | `Ball` (wrist+pron.) | 2×3 | `2 × 0.0061` | `2 × 0.473` (+0.00) | `0.106` | `0.369` | `(0.288, 0.235, 0.184)` | Rounded box `0.085×0.175×0.032 m` |
| 9–10 | `Thigh` (L/R) | `Pelvis` | `Ball` (hip) | 2×3 | `2 × 0.1416` | `2 × 10.974` (+0.20) | `0.241` | `0.410` | `(0.329, 0.329, 0.149)` | Capsule `r = 0.075 m, l = 0.422 m` |
| 11–12 | `Shank` (L/R) | `Thigh` | `Hinge` (knee) | 2×1 | `2 × 0.0433` | `2 × 3.356` (+0.10) | `0.247` | `0.446` | `(0.255, 0.249, 0.103)` | Capsule `r = 0.052 m, l = 0.433 m` |
| 13–14 | `Foot` (L/R) | `Shank` | `Ball` (ankle) | 2×3 | `2 × 0.0137` | `2 × 1.062` (+0.60) | `0.152` | `0.442` | `(0.257, 0.245, 0.124)` | Box sole with a capsule heel `0.105×0.078×0.275 m` (one box face, 4 points, one exact contact block; the heel rolls the CoP smoothly from heel to toe) |
| **Sum** | **15 links** | | **14 joints** | **40** | **`1.0000`** | **`77.5 + 2.5 = 80.0 kg`** | | | | |

*Note on wrist/forearm pronation:* Pairing a 1-DOF `Hinge` elbow with a 3-DOF `Ball` wrist (allocating forearm axial
twist to the wrist `Ball`'s roll axis, with anatomical limits $\pm 80^\circ$) gives each arm **7 DOFs** matching exact
analytic swivel-angle arm IK (`person-motion-interaction.md` §2.2) using **only** `kn-physics`'s native `Ball` and
`Hinge` joints — zero synthetic zero-mass bodies!

### 1.3 Compliance with `kn_physics::limits` (`decisions.md` §19)

The person crates use only the foundation, so they read these constants from `kn-limits` (foundation, `builder.md`
T11), which `kn-physics` re-exports as `kn_physics::limits`. Body and joint handles (`BodyId`, `JointId`) below live in
`kn-couple-person`'s binding; the person crates index links by number ([`consistency.md`](consistency.md) §1).

Every segment satisfies `crates/kn-physics/src/limits.rs` with large safety margins:
1. **Smallest dimension (`SMALLEST_PART = 0.005 m`):** Smallest physical collider is `Hand` thickness (`0.032 m = 6.4×`
   floor) and `Foot` height (`0.078 m = 15.6×` floor).
2. **Segment density (`1..22,600 kg/m³`):** Human tissue densities from Dempster (1955) and Clauser et al. (1969) lie in
   `920 kg/m³` (`Torso` with lungs) to `1,160 kg/m³` (`Hand`/`Foot` + steel-toe boot `~1,280 kg/m³`) — strictly inside
   real material bounds.
3. **Mass ratio across joints (`LARGEST_MASS_RATIO = 10,000`):**
   - Internal tree: largest adjacent-link ratio is `Torso / UpperArm = 25.7 / 2.2 = 11.7` (global `Torso / Hand = 54.4`),
     two orders of magnitude below `10,000`.
   - **Critical architectural rule for machine interaction:** Joining a `0.47 kg` `Hand` directly to a `50,000 kg` mobile
     crane chassis via `World::add_joint` would produce a ratio of `106,000 > 10,000` and be refused by
     `JointError::MassRatio`! Therefore, **every hand grasp, ladder hold, control grip, and seat-belt restraint uses
     bounded `ExternalRow` constraints** (never tree grafts via `add_joint`). This simultaneously respects
     `kn_physics::limits`, prevents topology rebuilds on grab/release, and enforces finite human grip strength!

### 1.4 Anatomical joint limits and peak isometric torque envelopes

Every joint carries physiological range-of-motion stops (ISO 7250 / Pheasant & Haslegrave 2006) and human peak joint
torque limits (Winter 2009; Chaffin, Andersson & Martin 2006) that cap the controller's `Drive` efforts so the person
can never exert robotic super-human forces:

| Joint | Flexion / Extension | Abduction / Adduction | Internal / External Twist | Peak Drive Torque $\tau_{\max}$ (N·m) |
| --- | --- | --- | --- | --- |
| `Lumbar` (`Pelvis → Torso`) | `−30°` / `+70°` | `±30°` | `±35°` | `220` ext / `160` flex / `120` lat |
| `Neck` (`Torso → HeadNeck`) | `−50°` / `+60°` | `±40°` | `±75°` | `35` |
| `Shoulder` | `−50°` / `+170°` | `−20°` / `+170°` | `−70°` / `+90°` | `95` |
| `Elbow` (`Hinge`) | `0°` / `+145°` | — | — | `70` |
| `Wrist` (`Ball` + pron.) | `−70°` / `+75°` | `−25°` / `+35°` | `±80°` (pron/sup) | `22` |
| `Hip` | `−25°` / `+125°` | `−20°` / `+45°` | `−40°` / `+45°` | `240` ext / `170` flex / `140` abd |
| `Knee` (`Hinge`) | `0°` / `+140°` | — | — | `210` ext / `110` flex |
| `Ankle` (`Ball`, yaw tight) | `−45°` / `+25°` | `±22°` (inv/ev) | `±10°` | `140` plantar / `60` dorsi |

---

## 2. Balance Controller: LIPM, ZMP & Capture Point (`kn-person-balance`)

### 2.1 Linear Inverted Pendulum, ZMP and Instantaneous Capture Point (ICP / DCM)

Standing, walking, running, counter-leaning against wind or heavy loads, and balancing on moving platforms are governed
by the **3D Linear Inverted Pendulum Model (LIPM)** with **Instantaneous Capture Point (ICP)** — also termed the
Divergent Component of Motion (DCM) (Kajita et al. 2001; Vukobratović & Borovac 2004; Pratt et al. 2006; Koolen et al.
2012; Englsberger, Ott & Albu-Schäffer 2015).

Let $\mathbf{x}_c$ be the person's true whole-body centre of mass (including any carried object in the hands!), $\dot{\mathbf{x}}_c$
its velocity, and $z_c = (\mathbf{x}_c - \mathbf{p}_{\text{sup}}) \cdot \hat{\mathbf{u}}_{\text{eff}}$ its height above
the support centroid along the effective upward vertical $\hat{\mathbf{u}}_{\text{eff}}$:

```text
ω_0 = sqrt(g_eff / max(z_c, 0.35))                 [rad/s; ≈ 3.1585 rad/s at z_c = 0.983 m, g = 9.80665]
ξ   = x_c_horiz + (v_c_rel_horiz) / ω_0            [Instantaneous Capture Point on support plane, m]
```

where the horizontal projection and velocity are evaluated **in the instantaneous frame of the supporting surface**!

The Capture Point evolves with unstable first-order dynamics driven by the Centroidal Moment Pivot / Zero-Moment Point
$\mathbf{p}_{\text{ZMP}}$:

```text
dξ/dt = ω_0 · (ξ − p_ZMP)
```

To drive $\boldsymbol{\xi}$ smoothly to a desired reference capture point $\boldsymbol{\xi}_{\text{ref}}$ (derived
from the player's or agent's desired horizontal velocity $\mathbf{v}_{\text{cmd}}$), the controller computes the
desired ZMP $\mathbf{p}_{\text{ZMP}}^*$ and clamps it strictly inside the **actual support polygon** $\mathcal{S}$
(convex hull of currently loaded boot-sole contact points):

```text
p_ZMP_raw = ξ − (ξ_dot_ref / ω_0) + k_ξ · (ξ − ξ_ref)     [k_ξ ≈ 1.8–2.5, critically damped capture tracking]
p_ZMP*    = project_onto_polygon(p_ZMP_raw, S_support)
```

- **Ankle / quiet-stance strategy:** While $\mathbf{p}_{\text{ZMP,raw}} \in \mathcal{S}$, the person balances smoothly
  without stepping by shifting centre of pressure across the soles.
- **Hip / momentum-pivot strategy:** When $\mathbf{p}_{\text{ZMP,raw}}$ exits $\mathcal{S}$ modestly (e.g. a sharp bump
  on a truck bed or a gust of wind), the controller generates a counter-rotating torso/arm centroidal angular momentum
  rate $\dot{\mathbf{L}}_c$ (Pratt et al. 2006, Foot Rotation Indicator / Centroidal Moment Pivot) up to $\tau_{\text{hip,max}}$,
  extending the effective capture margin by $\Delta r_{\text{hip}} \approx 0.026\text{–}0.056\text{ m}$ (a flywheel with
  trunk limits, 150 N·m and 40° to 450 N·m and 60°; research estimate, `docs/research/prevalidate-person.md` §2.1). Ankle
  plus hip recovers a feet-in-place push of at most about Δv 0.45–0.55 m/s.
- **Degenerate support polygons.** On a step nosing or a ladder rung the sole touches along a 2-point line, so the
  polygon collapses to a segment or a point: `project_onto_polygon` handles both. The hull uses a monotone chain with
  index tie-breaks (determinism).
- **Stepping strategy (capture step):** Whenever $\boldsymbol{\xi}$ exceeds the ankle+hip margin or the gait phase
  calls for the next footfall, the swing foot targets the **analytical capture footstep** (Koolen et al. 2012):

```text
p_step = ξ_end + b_walk(v_cmd, T_step) + offset_lateral(stance_side)
```

  where $T_{\text{step}} \in [0.28, 0.55]\text{ s}$ adapts inversely with speed and perturbation magnitude, and
  $\mathbf{b}_{\text{walk}}$ is the periodic DCM offset for steady walking/running at $\mathbf{v}_{\text{cmd}}$:
  $\mathbf{b}_{\text{walk}} = -\mathbf{v}_{\text{cmd}} / \omega_0 \cdot (1 - e^{-\omega_0 T_{\text{step}}})^{-1}$
  (exact periodic LIPM gait solution!).
  Running has a flight, which this has not: as built, each stance pushes at the centre of mass and the next foot comes
  down half a stance ahead of it (`decisions.md` §1265).

### 2.2 Standing and walking on moving, accelerating and tilting platforms

A key requirement (`PLAN.md` §17.6; standing in an accelerating pickup bed, climbing a swaying mobile crane deck, or
walking a pitching trawler deck in JONSWAP waves) drops out **automatically** from evaluating LIPM in the support
body's non-inertial frame:

1. From the primary stance contact's `BodyId`, query the supporting rigid body's world pose, linear velocity
   $\mathbf{v}_p$, linear acceleration $\mathbf{a}_p$, angular velocity $\boldsymbol{\omega}_p$, and angular acceleration
   $\boldsymbol{\alpha}_p$. The accelerations are the support's **solved accelerations** from the ABA, not differenced
   velocities. Only the part of the acceleration that has **persisted for 40 ms** is fed forward (a step-indexed ring
   buffer), then low-passed at 4 Hz. A single-step contact spike (a bucket striking rock) is already in the CoM's
   relative velocity and so in the ICP; feeding it forward too would count it twice and cause a needless step, which
   the earlier 25 Hz differenced filter did (research, `p2_platform.py`).
2. Compute the platform point velocity and acceleration at the person's CoM offset $\mathbf{r} = \mathbf{x}_c - \mathbf{x}_p$:
   ```text
   v_plat(x_c) = v_p + ω_p × r
   a_plat(x_c) = a_p + α_p × r + ω_p × (ω_p × r) + 2 ω_p × v_rel
   g_eff       = g − a_plat(x_c)                              [effective gravity vector in platform frame]
   ```
3. Define the **effective upright axis** $\hat{\mathbf{u}}_{\text{eff}} = -\mathbf{g}_{\text{eff}} / \|\mathbf{g}_{\text{eff}}\|$
   (clamped to at most $30^\circ$ from true vertical so wild vehicle rolls trigger bracing/falling rather than sideways
   spider-walking!).
4. Compute $\boldsymbol{\xi}$ using $\mathbf{v}_{\text{rel}} = \dot{\mathbf{x}}_c - \mathbf{v}_{\text{plat}}(\mathbf{x}_c)$
   and $\hat{\mathbf{u}}_{\text{eff}}$:
   - **Accelerating truck bed ($a_x = 2.0\text{ m/s}^2$):** $\hat{\mathbf{u}}_{\text{eff}}$ tilts forward by
     $\arctan(2.0 / 9.80665) = 11.53^\circ$; the person naturally leans forward into the acceleration, widens stance
     proportional to $\|\mathbf{a}_{\text{plat,horiz}}\| / g$, and holds position without sliding if $\mu_{\text{boot}} > a_x / g = 0.204$.
     The CoP must sit 20 cm behind the CoM. **Facing forward with feet together** the heel is only 5.5 cm behind the
     ankle, so any onset faster than about 2 m/s³ needs **one capture step**, as it does for real standing passengers
     (balance without holding on is lost at around 1–1.5 m/s² sudden onset: De Graaf & Van Weperen 1997; Powell &
     Palacín 2015; from memory, verify). **Side-on with a 0.30 m stance**, none is needed.
   - **Swaying crane walkway / pitching ship deck:** As the deck sways sinusoidally, the torso tracks $\hat{\mathbf{u}}_{\text{eff}}$
     while knees flex as active vertical shock absorbers and feet take real balancing side-steps if the deck lurches past
     the support polygon. Deck sway of ±0.4 m at 0.4 Hz is ±2.53 m/s², a ship in a heavy sea rather than a crane
     walkway, and needs 8–23 capture steps in 20 s or a handrail; ±0.1 m needs none and ±0.2 m none side-on.
   - **Slippery surface coupling:** The horizontal friction force the balance solver expects from each foot is bounded by
     $\mu_{\text{eff}} N_{\text{foot}}$. On wet steel or glazed ice ($\mu = 0.08\text{–}0.15$), the controller automatically
     shortens stride length, lowers CoM slightly, and caps requested horizontal acceleration to $0.75 \mu_{\text{eff}} g$
     — and if the player sprints or turns sharply anyway, the real `kn-physics` contact friction row saturates and the
     boots **physically slip**!
     As built (`kn-couple-person` `walk/careful.rs`, `docs/decisions.md` §966): under a friction of 0.42 the steps are
     quick and short, and under 0.29 the walk gives way to one careful step at a time, at about 0.35 m/s. Ice they can
     see they stop before and step onto; ice they cannot see fells them. Of those who fall on ice about one in three gets
     up again by themselves (§967).

### 2.3 Whole-body torque generation: why it is cheap, robust and never jittery

Whole-body Quadratic Programming (QP) solvers used on research humanoids cost $0.3\text{–}1.5\text{ ms}$ per robot per
step — far too expensive for 100 people at 240 Hz. Kinetic instead uses **Implicit Proportional-Derivative + Analytical
Virtual Model Control (VMC)** (Pratt et al. 2001, *Int. J. Robotics Research* 20(2):129–143) directly through
`kn-physics`'s existing implicit `Drive` primitive (`decisions.md` #4):

1. **Centroidal virtual wrench on the Pelvis/Torso:** From desired $\mathbf{p}_{\text{ZMP}}^*$ and desired CoM height
   $z_c^*$ (adapting to terrain slope, crouch, and knee clearance):
   ```text
   F_vert  = M · (g_eff_n + k_pz (z_c* − z_c) − k_dz v_z_rel)
   F_horiz = M · ω_0² · (x_c_horiz − p_ZMP*)                  [exact LIPM restoring horizontal force]
   τ_torso = K_rot · log(R_torso^T R_target) − D_rot · ω_rel   [keeps torso aligned with u_eff & facing]
   ```
2. **Jacobian-transpose leg torque distribution ($O(1)$ per leg, zero matrix inversion!):**
   For each stance foot $i \in \{L, R\}$ carrying load weight $w_i \in [0, 1]$ ($w_L + w_R = 1$, computed from $\mathbf{p}_{\text{ZMP}}^*$
   projection between the two feet), the desired ground reaction force $\mathbf{F}_i = w_i (\mathbf{F}_{\text{vert}} + \mathbf{F}_{\text{horiz}})$
   is clamped to the friction cone $\|\mathbf{F}_{i,t}\| \le \mu_{\text{eff}} F_{i,n}$ and mapped to hip/knee/ankle
   feedforward torques via the 3-link leg Jacobian transpose:
   ```text
   τ_leg_i = −J_foot_i^T · F_i + τ_grav_comp_i
   ```
   Because each leg has only 3 bodies (thigh, shank, foot), $\mathbf{J}_{\text{foot},i}^T \mathbf{F}_i$ is 18 flops —
   exact, smooth, branch-free, and strictly $O(1)$!
3. **Implicit joint tracking (`kn_physics::Drive`):**
   Every joint receives a speed-dependent implicit drive (`effort = τ_ff + k_p (q_ref − q)`, `damping = k_d`), where
   `k_d` is solved **implicitly inside every Featherstone substep** (`decisions.md` #4), with total torque clamped to
   the anatomical strength table (§1.4) scaled by current muscular fatigue (`person-physiology-camera.md` §1).
   As built (`kn-couple-person` `drives.rs`, `stood.rs`; `docs/decisions.md` §1500 to §1503): the gains are one set for a standing
   leg, one for a swinging one and one for a bearing arm, fitted to contacts and joints that are solved to their exact answer.
   On top of them the hip that swings a walk's leg is a little stiffer and less damped, the ankle a walk goes over gives at 0.7
   of its strength so that the body rolls over the foot, and a sole's sideways torque is held to what the load on it carries.
   A foot counts as on its ground until its ankle has risen a millimetre from where it last bore.
4. **Why it NEVER jitters:**
   - **Unconditional stability:** Implicit damping inside `Drive` eliminates high-frequency PD ringing even when feet
     impact rigid concrete or steel decks at 240 Hz (`c h / J` stable to $> 100$ per `decisions.md` #4).
   - **Zero double-correction fighting:** Contact rows solve boot-to-ground non-penetration and static friction exactly
     (`kn-constraint`), while the VMC drive only supplies bounded compliant muscle torque — never teleporting or
     position-forcing the pelvis!
   - **Machine contact spikes do not fling.** Person contacts cap push-out at about **0.5 m/s** (per-body cap; the
     core's global push-out reaches 3 m/s, which would fling a person when a machine part penetrates them); the real
     shove is carried by the velocity rows, so the knockback trigger ($\Delta v > 2.2$ m/s, §4.1) is a real hit.
     As built (decision §1235): `kn_couple_person::PUSHED` on every segment.
   - **No tunnelling.** A forearm capsule is 3.8 cm in radius; above about 9 m/s (a fall of more than 4.4 m) a limb
     travels far enough in a step to pass through a 5 mm plate, so person links carry **speculative contacts** above
     9 m/s.
   - **Spawned at rest.** A person spawned standing starts at the static pose and contact preload (no phantom loads),
     so on a 20° slope there is no step and under 1 mm of motion in 1 s.
   - **No micro-creep while standing still:** Static standing friction uses `kn-physics`'s true static friction
     projection (`decisions.md` #17), so a standing person on a $20^\circ$ concrete ramp stays planted to $< 1\text{ mm}$
     with zero jitter, and sleeps cleanly when idle on static ground!

5. **Crouching and jumping (as built):** standing, the hips go down by up to 0.34 m and the trunk leans to keep the centre of
   mass over the feet; walking, by up to 0.15 m (`decisions.md` §1266). A jump is a dip and a push of both legs at the
   centre of mass, as hard as their joints carry: 16 cm at most (§1267).

### 2.4 Slopes, stairs, kerbs, mud and snow (`kn-terrain` seam)

Each LOD0 foot queries `kn-terrain-contact` ([`terrain.md` §5.1](terrain.md#51-what-terrain-gives-a-contact-patch-patchquery--patchsample))
using a **4-point boot sole `PatchQuery`** (`heel`, `ball_medial`, `ball_lateral`, `toe`; `width = 0.105 m`,
`length = 0.275 m`, `grouser_height = 0.008 m` boot lug tread) plus rigid-body contact queries from `kn-contact` (for
vehicle decks, metal `step`s, stairs, and concrete floors). As built (decision §1235), a sole takes up the water and the oil of
the floor it comes down on and leaves them on the next ones, and the pair's grip goes by them:
- **Slopes:** Up to $\arctan(\mu_{\text{boot}})$ (typically $32^\circ\text{–}38^\circ$ dry rock/earth, $20^\circ\text{–}25^\circ$
  loose gravel/scree, $6^\circ\text{–}10^\circ$ wet ice). Above sustainable walk slope, the balance controller leans into
  the slope and transitions to scrambling/hand-bracing or slides realistically downslope.
  Built: sliding down sitting and scrambling up on hands and feet, on the person lab's bench 9 (`docs/decisions.md` §1218); which of them, whoever drives the person says.
- **Stairs and vehicle steps (`structure.md` `step`):** Steps up to the anatomical limit $h_{\text{step,max}} = 0.400\text{ m}$
  are cleared smoothly by the swing-foot trajectory (`person-motion-interaction.md` §2.1) without needing special
  "stair ramp" hacks — the foot physically lands on each tread! Rises $> 0.400\text{ m}$ require climbing (`ladder` /
  handhold) or a vault/mantle (`≤ 1.15 m` ledge with both hands free).
- **Soft mud & snow (Bekker–Reece + Terzaghi):**
  - Single-leg boot pressure is $p \approx 26.7\text{ kPa}$ unloaded (`~36.7 kPa` carrying 30 kg).
  - On soft snow (`terrain.md` §3.5), the boot sinks $z_0 \approx 12\text{–}25\text{ cm}$, committing a real `PatchCommit`
    footprint (leaving physical boot tracks in snow and wet mud!) and paying real Bekker compaction work + Hegedus
    bulldozing drag (`R_c + R_b`), which physically slows walking speed and raises Pandolf metabolic effort!
  - On saturated 40% MC clay mud, sticky adhesion $c_a$ adds pull-out resistance on swing-foot lift-off, producing an
    authentic squelching, heavy-boot stride!

---

## 3. Wading and Swimming (`kn-water-surface` & `kn-hydro` Seam)

When a person walks into a river, flooded road, lake or ocean, each of the 15 segments queries `WaterSample`
([`air-water-hydro.md` §2.3](air-water-hydro.md#23-waterquery-and-watersample-api)) at its segment centroid and ends
(exact analytic capsule/box submersion fraction $f_{\text{sub},i} \in [0, 1]$ — zero expensive triangle clipping needed
for 15 simple primitives!):

1. **Archimedes buoyancy & life jacket:**
   - Each segment applies upward buoyancy $\mathbf{F}_{B,i} = \rho_w V_i f_{\text{sub},i} \mathbf{g}$ at its submerged
     centroid (with $\rho_{\text{body}} \approx 1,010\text{ kg/m}^3$ lungs-inflated: slightly buoyant in $1,025\text{ kg/m}^3$
     seawater, nearly neutral in $999\text{ kg/m}^3$ freshwater).
   - Wearing a `safety_equipment` life jacket (EN ISO 12402-3, `150 N` chest foam/inflatable collar) adds a buoyant
     element on the upper anterior `Torso` that naturally self-rights the head above the water surface!
2. **Hydrodynamic drag & added inertia (implicit `BodyDamping` + `AddedInertia`):**
   - Each submerged segment experiences quadratic drag $\mathbf{F}_{D,i} = -\frac{1}{2} \rho_w C_{D,i} A_{\text{proj},i} f_{\text{sub},i} \|\mathbf{v}_{\text{rel},i}\| \mathbf{v}_{\text{rel},i}$
     ($C_D \approx 1.0\text{–}1.2$ circular cylinder segments; Hoerner 1965) linearised into `BodyDamping`, plus circular-cylinder
     transverse added mass $m_{A,i} = \rho_w V_i f_{\text{sub},i}$ via `World::set_added_inertia` (`air-water.md` §2.2),
     guaranteeing zero light-limb bounce in waves!
3. **Depth regimes (100% emergent from depth $h_w$):**
   - **Ankle to knee ($0.10\text{–}0.50\text{ m}$):** Normal bipedal walking with hydrodynamic leg drag; fast river current
     ($> 1.5\text{ m/s}$) pushes legs downstream, requiring upstream counter-lean.
   - **Thigh to chest ($0.50\text{–}1.25\text{ m}$):** Buoyancy reduces normal foot load $N = M g - F_B$ sharply (at chest
     depth $N \approx 0.25 M g$), cutting boot traction $\mu N$ by 75% — fast water (`> 1.0 m/s`) sweeps the person off
     their feet just as real floodwaters do (Abt et al. 1989 flood-stability criterion $h_w \cdot v_w \gtrsim 0.7\text{–}1.2\text{ m}^2/\text{s}$!).
   - **Deep water ($> 1.35\text{ m}$ or feet off bottom):** Balance controller transitions smoothly to **Swimming / Treading
     Mode**: torso pitches prone (or vertical when treading), limbs execute procedural breaststroke/freestyle strokes
     whose swept hand/foot areas generate real hydrodynamic propulsive thrust (Cappaert & Rushall; Sanders 1999; peak
     sustained swim speed `~1.0–1.3 m/s` unloaded, impossible while carrying heavy tools — forcing the player to drop
     heavy cargo or wear a life jacket!).
   - **As built** (`kn-couple-person` `swim.rs`, `docs/decisions.md` §960): treading water on the spot, a crawl with the head up at 0.6 to 0.8 m/s, and standing
     up in about 1 m of water, all searched for in the engine; out up a bank of up to 1 in 5 (§965). Someone knocked over in 0.45 to 1.05 m mostly stands up
     again, and whoever turns round there wades round in a curve (§962). Out of deep water they haul themselves over an edge up to 0.25 m
     high by the arms (`mantle/haul.rs`, §963).

---

## 4. Loss of Balance, Falls, Impacts and Getting Up

### 4.1 Real loss-of-balance transition (no arbitrary ragdoll triggers)

Ragdoll is **never** triggered by a scripted damage number or key-press hack; it emerges strictly from physics when the
balance controller cannot physically recover:

| Trigger condition | Exact physical criterion | Resulting controller state |
| --- | --- | --- |
| **Capture-point escape** | $\|\boldsymbol{\xi} - \mathbf{p}_{\text{foot,best}}\| > d_{\text{capture,max}}$ ($0.75\text{ m}$ unloaded, shrinking with load/fatigue) for $> 80\text{ ms}$ with no reachable handhold | **`Falling` (Active Protective Ragdoll)** |
| **Airborne drop** | Zero foot/hand contacts and vertical fall distance $> 1.2\text{ m}$ or downward speed $> 4.5\text{ m/s}$ | **`Airborne` → `Landing` (knee absorption)** or **`Falling`** if impact exceeds leg absorption (`> 3.8 m/s` / `~0.75 m` drop stiff-legged, `> 6.5 m/s` / `~2.1 m` with crouch roll) |
| **External knockback / vehicle strike** | Peak impulse on torso/pelvis shifts $\Delta v > 2.2\text{ m/s}$ or angular tumble rate $\|\boldsymbol{\omega}_{\text{torso}}\| > 5.0\text{ rad/s}$ | **`Falling` (Active Protective Ragdoll)** |
| **Unbelted cab crash** | Seated occupant without `seat_belt` experiences cab deceleration $> 4\text{ g}$ | Occupant slides off `seat` into dashboard/windscreen under real inertia (`cab.md` `seat_belt`) |

### 4.2 Protective fall reflex (not a limp noodle)

During `Falling`, joint drives do **not** drop to zero (which creates unrealistic lifeless ragdolls). Instead, joint
stiffness drops to `10–20%` of standing gains with moderate damping (`ζ ≈ 0.7`), while a **protective bracing reflex**
steers the forearms toward the predicted impact plane and tucks the chin toward the chest (Hsiao & Robinovitch 1998,
*J. Biomechanics* 31(1):1–10). Once kinetic energy settles below `0.15 J/kg` for `0.35 s` (and no severe knockout
policy holds the person down), the controller automatically initiates physical recovery.

### 4.3 Impact measurement & damage-wear interface

Every contact impulse exceeding `150 N·s` on the `HeadNeck`, `Torso`, or limbs records:
- **Impact severity (`HIC_15` and peak g) from the impact speed and a material-pair table.** The formula
  (Head Injury Criterion over a 15 ms sliding window, NHTSA FMVSS 208 / SAE J885) is below,
  $$\text{HIC}_{15} = \max_{t_2 - t_1 \le 0.015\text{ s}} \left\{ (t_2 - t_1) \left[\frac{1}{t_2 - t_1} \int_{t_1}^{t_2} \frac{a_{\text{head}}(t)}{g}\,dt\right]^{2.5} \right\}$$
  but it is **not** fed the solver's head acceleration: a head-on-concrete pulse lasts 2–6 ms, the step is 4.17 ms and
  the contact is a 60 Hz spring, so the solver's HIC is the same on every surface and changes 4.6× between 240 and
  960 Hz (a 1.5 m head-first fall onto concrete would not reach the clinic at 240 Hz, a 2 m fall into snow would at
  960 Hz). Instead the **normal impact speed at first contact** (exact to the step) and the **surface pair's
  stiffness** map to HIC and peak g through a table with one entry per material pair, **calibrated against ASTM F1292 /
  EN 1177 drop data** (the research's rough stiffnesses are from memory and are not test values). Research reference
  values to calibrate: at 5.4 m/s (head drop 1.49 m), about 4,160 on steel or concrete, 1,000 on compacted soil, 355 on
  turf, 106 on mud or snow.
- **Peak torso deceleration ($g$)** and **crush force** (e.g. a vehicle slipping off a `jack` without axle stands,
  `docs/catalogue/tools.md` `jack`).
- **Clinic triggers** (`person.md` §9.3): the impact-severity table above, a sustained crush force on the torso, and
  the airway submerged, each with a cited threshold, counted in integer steps. As built for the crush (decisions
  §1331, §1234): what the load leaves of a breath, `kn_person_physio::crush`, on the airway that drowning runs on; and
  someone under more than they can push off stays down.
- **Policy separation:** `kn-person-body` only outputs the deterministic `ImpactEvent { part, impulse_ns, peak_g, hic_15, crush_n }`. How harshly gameplay responds (stagger-and-dust-off vs brief fade-to-base-clinic vs optional realistic injury) is a clean gameplay policy decided by the owner (`person.md` §9.3 Q1)!

### 4.4 Physical get-up controller

Getting up is driven purely through joint `Drive` torques (zero teleporting upright!):
1. **Orient check:** Read `Torso` forward axis vs world up → classify `Supine` (face up) or `Prone` (face down).
2. **Stage 1 (`Roll` — `0.4–0.6 s`, if supine):** Roll torso/pelvis to prone using shoulder/hip twist drives.
3. **Stage 2 (`Quadruped / Push-up` — `0.5–0.7 s`):** Place hands near shoulders, extend elbows and flex hips/knees to
   bring CoM over knees and toes.
4. **Stage 3 (`Half-kneel → Stand` — `0.6–0.9 s`):** Plant strongest foot under CoM, drive hip/knee extension via VMC
   until $z_c \ge 0.85 z_{\text{stand}}$ and $\boldsymbol{\xi} \in \mathcal{S}$, then seamlessly re-enter `Standing`.
5. **Stuck-geometry escape guard:** If pinned under heavy debris or trapped in a tight crevice for $> 3.0\text{ s}$ with
   zero upward progress, the player gets a clean manual "Extricate / Stand clear" prompt (using the documented
   `World::teleport` to the nearest clear ground point, `PLAN.md` R6).

---

## 5. Crowds and Simulation Levels of Detail (`kn-person-crowd`)

For the "alive world" of `PLAN.md` §7 and §20 (workers on construction sites, port crews, townspeople on sidewalks),
every person uses the **exact same person identity, anthropometric build, route state and clothing**, stepped at four
seamless levels of detail with conserved state across transitions (`docs/fidelity.md`):

| Level | Distance / Scope | Physics representation | Cadence | Cost / person (1-thread) | Memory / person | Promotion / demotion conservation |
| --- | --- | --- | --- | --- | --- | --- |
| **LOD0 — Full Articulated** | Player always; NPCs by **count**: the nearest 6 within `0–25 m`, plus anyone touching the player's machines (`consistency.md` §3.1) | 15-segment Featherstone tree, full LIPM/ICP balance, 4-pt foot `PatchQuery`, full hand/foot IK, tools | `240 Hz` physics + `60 Hz` IK | `~27–31 µs/step` walking, standing, climbing, carrying (`~3 µs` controller + `~25 µs` body); `~42 µs` running, `~70 µs` falling (estimates) | `4.5 KB` | Exact pose, velocity, gait phase, carried mass & fatigue preserved |
| **LOD0s — Reduced Seated** | Operators seated in a cab (`person-motion-interaction.md` §3.1) | 1 rigid body with the occupant's real mass and inertia on the seat cushion and backrest by contact rows, belt rows; controls as bounded drives on their own joints; visible limbs by IK | `240 Hz` in the vehicle's island | `~4.5 µs/step` (estimate) | `~1 KB` | CoM state conserved on promotion to LOD0 (getting up, belt lock above 0.45 g, cab deceleration above 4 g) |
| **LOD1 — Reduced Physical** | Active workers / nearby pedestrians `25–80 m` | 1 rigid upright body (pelvis/torso capsule, exact $M$ & $I_{yy}$) with LIPM balance wrench + 1 terrain/floor height query + kinematic procedural 2-bone legs/arms for rendering | `240 Hz` (or `60 Hz` sub-stepped) | `~3 µs/step` (estimate) | `1.1 KB` | Matches total mass $M$, CoM $(\mathbf{x}_c, \dot{\mathbf{x}}_c)$, yaw, gait phase $\phi \in [0, 1)$, fatigue $W'$ |
| **LOD2 — Kinematic Crowd** | Townspeople & distant site crews `80–300 m` (target **1,000** simultaneously in view!) | Point-mass agent on sidewalk/site nav-graph with Helbing–Molnár (1995) social-force collision avoidance, terrain height clamp, speed capped by local slope & weather (`rain/snow/wind`), GPU instanced vertex-baked walk cycles | `30 Hz` (every 8th 240 Hz step) | `~3 µs/tick` (`~0.15 ms/frame` for 1,000 across 10 cores!) | `128 B` | Position, velocity, heading, gait phase $\phi$, destination spline; hysteresis band `±5 m` prevents boundary thrashing |
| **LOD3 — Statistical Citizen** | World background `> 300 m` (up to **10,000** across 128 km map) | Analytical advancement $s(t) = s_0 + v_{\text{sched}} \Delta t$ along daily town/work route graph | `1 Hz` (amortised 167/frame) | `~0.15 µs/tick` (`< 0.03 ms/frame` total!) | `64 B` | Exact deterministic route position $s$, schedule ID, anthropometric seed |

A worker or a rider in LOD1 is `kn-couple-person` `afar.rs`: legs that push on what they stand on, stairs, mud and decks included, the figure that is seen of them and the third of a
second a change is drawn over (decisions §1622). In a scene as it is played the nearest 12 are LOD0, twice the count above.

**Social-force crowd avoidance (LOD2/LOD1, Helbing & Molnár 1995, *Phys. Rev. E* 51(5):4282–4286):**
Each agent accelerates toward its spline waypoint $\mathbf{e}_i^0$ with relaxation time $\tau = 0.5\text{ s}$ while
receiving short-range exponential repulsion from nearby people ($r < 1.5\text{ m}$), moving vehicles (hard yield / step
back onto kerb!), and static obstacles via a deterministic spatial cell grid (sorted ascending `AgentId` sums — zero
thread-order drift!). As built for vehicles (decision §1179): `kn_person::crowd::give_way`, the *Highway Capacity Manual*'s
critical headway before a lane, and a border's push from one that stands.

---

## 6. Data Layout and Solver Interface

All runtime states are flat Structure-of-Arrays (SoA) `Vec`s indexed by dense `PersonId(u32)` — zero `HashMap`, zero
per-step heap allocation:

```rust
/// Core LOD0 physical body handles & anthropometric parameters (192 bytes).
pub struct PersonBody {
    pub id: PersonId,
    pub lod: PersonLod,                  // Lod0 | Lod1 | Lod2 | Lod3
    pub stature_m: f64,                  // H (1.53..1.88 m; default 1.755 m)
    pub bare_mass_kg: f64,               // M_0 (52..102 kg; default 77.5 kg)
    pub gear_mass_kg: f64,               // workwear, boots, life jacket
    pub links: [BodyId; 15],             // Pelvis, Torso, Head, 2x(UA,FA,Hand), 2x(Thigh,Shank,Foot)
    pub joints: [JointId; 14],           // 10 Ball + 4 Hinge
    pub posture: PostureState,           // Standing | Walking | Running | Crouching | Climbing | Seated | Swimming | Falling | GettingUp
    pub support_body: Option<BodyId>,    // platform body (ground, truck bed, crane, boat)
    pub com_world: DVec3,                // exact 15-link + carried payload CoM
    pub com_vel_world: DVec3,
}

/// LIPM / ICP balance controller state per LOD0/LOD1 person (160 bytes).
pub struct BalanceState {
    pub icp_horiz: DVec2,                // ξ in support-platform local frame
    pub zmp_target: DVec2,               // clamped inside active support polygon
    pub eff_up: DVec3,                   // u_eff = -g_eff / |g_eff|
    pub plat_accel_ff: DVec3,            // solved support acceleration, 40 ms persistence-gated, then 4 Hz low-passed
    pub gait_phase: f64,                 // [0, 1) continuous deterministic cycle
    pub stance_foot: Side,               // Left | Right
    pub foot_step_target: [DVec3; 2],    // world-space capture step targets
    pub foot_contact_n: [f64; 2],        // actual solver normal force per foot (N)
    pub fall_timer_s: f64,               // hysteresis before Falling transition
    pub getup_stage: u8,                 // 0=none, 1=roll, 2=pushup, 3=kneel_stand
}
```

**Execution cadence:**
- `240 Hz`: Whole-body CoM, platform $\mathbf{g}_{\text{eff}}$, ICP/ZMP update, foot `PatchQuery`, VMC leg torques,
  implicit joint `Drive`s, `WaterSample` buoyancy/drag, `AddedInertia`, and impact `HIC_15` windowing.
- `60 Hz`: `PatchCommit` footprints on deformable soil/snow, LOD0 ↔ LOD1 ↔ LOD2 hysteresis transitions.
- `30 Hz`: LOD2 crowd social-force step; `1 Hz`: LOD3 statistical citizen routes.

---

## 7. Validation Cases (`PER-01` to `PER-08`) and Edge Cases

### 7.1 Validation table

| ID | Test case | Inputs | Expected physical result | Published reference | Tolerance | Tier |
| --- | --- | --- | --- | --- | --- | --- |
| **PER-01** | **Anthropometric mass, CoM & `limits` check** | 5th, 50th, 95th-pct builds ($1.53, 1.755, 1.88\text{ m}$; $52, 80, 102\text{ kg}$) | $\sum f_{m,i} = 1.0000$; standing $z_{\text{CoM}} / H = 0.560 \pm 0.015$; every link passes `kn_limits::check_body` & `ratio_allowed` | ISO 7250-1; de Leva (1996) Table 4; Winter (2009) | `≤ 1e-6` mass sum; `±1.5%` $z_{\text{CoM}}$ | **CI** |
| **PER-02** | **LIPM capture-point push recovery & fall threshold** | 80 kg person standing ($z_c = 0.983\text{ m}, \omega_0 = 3.1585\text{ rad/s}$): pushes at the pelvis of (a) $25\text{ N}\cdot\text{s}$, (b) $80\text{ N}\cdot\text{s}$, (c) $200\text{ N}\cdot\text{s}$ (replacing 40 N·s, which sits on the ankle + hip boundary at 39.4 N·s and would be flaky); (d) largest feet-in-place push; (e) lean-and-release (tether) | (a) No step; (b) one capture step within `±0.05 m` of the ICP prediction, arrests without falling; (c) protective `Falling`, settles, full physical `GettingUp` within `3.5 s`; (d) Δv 0.45–0.55 m/s; (e) largest single-step recovery within ±3° of the published young-adult means, **32.5°** (men, Thelen et al. 1997) and **30.7°** (women, Wojcik et al. 1999), SD ≈ 3° (`docs/research/verified-reference-data-B.md` correction 3; the prototype's 26.7–31.7° agrees only at its upper end, so its reaction and swing times are re-examined before the test is set) | Pratt et al. (2006); Koolen et al. (2012) | `±0.05 m` step; exact state transitions; `±3°` (e) | **CI** |
| **PER-03** | **Accelerating truck bed & swaying crane deck** | (a) Truck bed accelerating at $a_x = 2.0\text{ m/s}^2$ with jerk $5\text{ m/s}^3$ ($\mu = 0.75$ vs ice $\mu = 0.10$), facing forward feet together and side-on with a 0.30 m stance; (b) crane walkway swaying $\pm 0.1$ and $\pm 0.2\text{ m}$ at $0.4\text{ Hz}$; (c) one-step $+30\text{ m/s}^2$ spike on the support | (a) Dry deck: lean $11.5^\circ \pm 1.5^\circ$; side-on 0 steps; facing forward at most 1 capture step, no fall; ice ($\mu = 0.10 < 0.204$): boots slip; (b) ±0.1 m: no step; ±0.2 m: no step side-on; (c) no step, pelvis Δv under 0.15 m/s | Non-inertial LIPM / ZMP (Vukobratović & Borovac 2004) | `±1.5°` lean; exact dry-hold / ice-slip | **CI** |
| **PER-04** | **Soft-ground boot sinkage & slope static friction** | 80 kg person standing on (a) $20^\circ$ dry concrete ($\mu = 0.70$); (b) fresh snow (`terrain.md` §3.5, $b = 0.105\text{ m}$); (c) 40% MC clay mud | (a) Spawned standing: no step, under 1 mm of motion in 1 s; creep `< 1 mm` over `10 s` (zero jitter); (b) single-leg sinkage $z_0 = 0.218\text{ m} \pm 5\%$ with conserved footprint `PatchCommit`; (c) increased walking drag vs asphalt | Bekker (1969); Reece (1965); Wong (2008) Table 2.3 | `≤ 1 mm` slope; `±5%` snow sinkage | **CI** |
| **PER-05** | **Stairs & 400 mm step-height envelope** | Person walking up $180\text{ mm}$ standard stairs, $380\text{ mm}$ truck `step`, and facing a $480\text{ mm}$ vertical block | Smoothly climbs $180\text{ mm}$ and $380\text{ mm}$ steps with zero foot clipping; refuses normal walk step-up at $480\text{ mm}$ (`> 400 mm` limit) unless mantling | ISO 7250-1; `docs/catalogue/structure.md` `step` | Exact pass/block boundary | **CI** |
| **PER-06** | **Drop impact & `HIC_15` / belt restraint** | (a) $1.5\text{ m}$ jump landing ($v = 5.42\text{ m/s}$); (b) $36\text{ km/h}$ ($10\text{ m/s}$) vehicle stop ($20\text{ g}$ over $50\text{ ms}$) belted vs unbelted | (a) Knees flex and absorb landing without falling; (b) ECE R16 belted occupant stays in seat with $\text{HIC}_{15} < 300$; unbelted occupant slides forward into dash; (c) head impacts at 3, 5.4 and 7.7 m/s on concrete, soil and snow give the calibrated table's HIC, independent of the step rate | NHTSA FMVSS 208; UN ECE R16; ASTM F1292 / EN 1177 | `±1%` checks the `HIC_15` formula only; belted containment; (c) `±10%` of calibration, 240 vs 960 Hz within 2 % | **CI** |
| **PER-07** | **Water buoyancy, wading sweep & life jacket** | 80 kg person ($\rho = 1,010\text{ kg/m}^3$): (a) freshwater vs seawater buoyancy; (b) $1.0\text{ m}$ river at $1.5\text{ m/s}$ ($h v = 1.5\text{ m}^2/\text{s}$); (c) `+150 N` life jacket | (a) $F_B = 776.0\text{ N}$ fresh vs $796.2\text{ N}$ sea; (b) swept into swimming mode per Abt et al. criterion; (c) life jacket keeps head above waterline at zero swim effort | Archimedes; Abt et al. (1989); EN ISO 12402-3 | `±1%` $F_B$; exact sweep & float states | **CI** |
| **PER-08** | **LOD conservation & 1,000-crowd determinism** | Promote/demote person across `LOD0 ↔ LOD1 ↔ LOD2`; run 1,000 LOD2 + 100 LOD0 people at 1 thread vs 10 threads | Position/velocity/gait phase continuous (`< 5 mm` seam) across LOD switches; `0` bit difference between 1 and 10 threads | `PLAN.md` §17.4; Helbing & Molnár (1995) | `< 5 mm` seam; `0` bit hash diff | **Gate** |

### 7.2 Edge cases

- **Standing astride two independently moving bodies (e.g. truck bed and loading dock):** Support velocity/acceleration
  averages weighted by each foot's normal force $w_L, w_R$. If the gap widens past maximum stride ($0.85\text{ m}$), the
  balance controller shifts full weight onto the trailing foot (`w → 1.0`) and steps onto a single body rather than
  stretching the pelvis into splits!
- **Standing on a thin or deformable moving plank / crane outrigger mat:** Because the person is a real 80 kg mass in
  `kn-physics`, walking onto the cantilevered tip of an unanchored plank genuinely tips the plank (and walking across a
  light boat gunwale heels the boat!).
- **High-wind gusts (`kn-atmo`):** Body segments present real frontal/lateral area ($\approx 0.65\text{ m}^2$ front,
  $0.35\text{ m}^2$ side, $C_D \approx 1.1$, Hoerner 1965). In a $25\text{ m/s}$ storm gust, wind force reaches
  $\frac{1}{2}(1.225)(1.1)(0.65)(625) \approx 274\text{ N}$ — the LIPM controller leans $\sim 19^\circ$ into the wind!
  As built (2026-12-23, `kn_couple_person::Person::in_wind`, decision §1198): each segment drags as its own cylinder does, with
  loose clothes' 1.14 of it; the lean goes to the balance law as a deck's acceleration does, 0.3 s behind the wind.
- **Teleport (`World::teleport`):** Moving the person (fast travel, reset, extricate) moves all 15 rigid bodies by the
  exact rigid transform in one call, resets `plat_accel_ff` and its gate, clears contact warm starts and `HIC_15` history buffers, so
  a teleport never registers as a crash (`PLAN.md` R6).

---

## 8. References

- Abt, S. R., Wittler, R. J., Taylor, A., & Love, D. J. (1989). Human stability in a high flood hazard zone. *Water Resources Bulletin*, 25(4), 881–890.
- Chaffin, D. B., Andersson, G. B. J., & Martin, B. J. (2006). *Occupational Biomechanics* (4th ed.). Wiley. ISBN `978-0-471-72343-1`.
- Clauser, C. E., McConville, J. T., & Young, J. W. (1969). *Weight, Volume, and Center of Mass of Segments of the Human Body*. AMRL-TR-69-70, Wright-Patterson AFB.
- de Leva, P. (1996). Adjustments to Zatsiorsky–Seluyanov's segment inertia parameters. *Journal of Biomechanics*, 29(9), 1223–1230. DOI `10.1016/0021-9290(95)00178-6`.
- Dempster, W. T. (1955). *Space Requirements of the Seated Operator*. WADC-TR-55-159, Wright-Patterson AFB.
- EN ISO 12402-3:2020. *Personal flotation devices — Part 3: Lifejackets, performance level 150*.
- Englsberger, J., Ott, C., & Albu-Schäffer, A. (2015). Three-dimensional bipedal walking control based on divergent component of motion. *IEEE Transactions on Robotics*, 31(2), 355–368.
- Gordon, C. C., et al. (2014). *2012 Anthropometric Survey of U.S. Army Personnel (ANSUR II): Methods and Summary Statistics*. Technical Report NATICK/TR-15/007.
- Helbing, D., & Molnár, P. (1995). Social force model for pedestrian dynamics. *Physical Review E*, 51(5), 4282–4286.
- Hoerner, S. F. (1965). *Fluid-Dynamic Drag*. Hoerner Fluid Dynamics.
- Hsiao, E. T., & Robinovitch, S. N. (1998). Common protective movements govern unexpected falls from standing height. *Journal of Biomechanics*, 31(1), 1–10.
- ISO 7250-1:2017. *Basic human body measurements for technological design — Part 1: Body measurement definitions and landmarks*.
- Kajita, S., et al. (2001). The 3D Linear Inverted Pendulum Mode: A simple modeling for a biped walking pattern generation. *Proc. IEEE/RSJ IROS*, pp. 239–246.
- Koolen, T., de Boer, T., Rebula, J., Goswami, A., & Pratt, J. (2012). Capturability-based analysis and control of legged locomotion, Part 1: Theory and application to three simple gait models. *Int. J. Robotics Research*, 31(9), 1094–1113.
- Pheasant, S., & Haslegrave, C. M. (2006). *Bodyspace: Anthropometry, Ergonomics and the Design of Work* (3rd ed.). CRC Press. ISBN `978-0-415-28520-9`.
- Pratt, J., Chew, C.-M., Torres, A., Dilworth, P., & Pratt, G. (2001). Virtual Model Control: An intuitive approach for bipedal locomotion. *Int. J. Robotics Research*, 20(2), 129–143.
- Pratt, J., Carff, J., Drakunov, S., & Goswami, A. (2006). Capture Point: A step toward humanoid push recovery. *Proc. IEEE-RAS Humanoids*, pp. 200–207.
- SAE J833:2020. *Human Physical Dimensions* (Earth-moving machinery operator anthropometry).
- UN ECE Regulation No. 16. *Safety-belts, restraint systems, child restraint systems*.
- Vukobratović, M., & Borovac, B. (2004). Zero-Moment Point — Thirty-five years of its life. *Int. J. Humanoid Robotics*, 1(1), 157–173.
- Winter, D. A. (2009). *Biomechanics and Motor Control of Human Movement* (4th ed.). Wiley. ISBN `978-0-470-39818-0`.

---

## Pre-validation (2026-12-12)

Corrections from `docs/research/prevalidate-person.md` (§6.4, items 5, 8–12, 14, 15), applied here: LOD0 about
27–31 µs a step (not 60) and a new reduced seated body at about 4.5 µs (§5); the hip strategy adds 2.6–5.6 cm, not
8–12 cm (§2.1); PER-02 pushes of 25, 80 and 200 N·s plus lean-and-release; the platform feed-forward from the solved
acceleration, 40 ms persistence-gated then 4 Hz (§2.2); PER-03 restated (one capture step allowed facing forward,
jerk specified, sway of ±0.1 and ±0.2 m, a spike case); impact severity from impact speed and a calibrated
material-pair table, with PER-06's ±1 % limited to the formula (§4.3); a box sole with a capsule heel, capsule
compounds, degenerate support polygons (§1.1, §2.1); the person push-out cap and speculative limb contacts (§2.3);
spawning at rest. LOD0 NPCs are chosen by count (the nearest 6), matching the shared frame's people row. All costs are
estimates; reference data marked "from memory" are to be verified.

Consistency pass (2026-12-12; `docs/research/verified-reference-data-B.md` correction 3): PER-02 (e)'s lean-and-release
limit is the published young-adult means, 32.5° and 30.7° ± 3°, not 25–33°. The LOD2 band (from 80 m) is the person
design's own; `lod.md`'s 70 m is the vehicles' (N3).
