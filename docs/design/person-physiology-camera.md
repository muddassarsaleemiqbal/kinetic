# Physiology Light, Camera & Feel, Controls and Agent Player

Domain specification for Kinetic's light physiology (exertion, fatigue, cold and heat comfort — strictly no hunger or
thirst meters), whole-body vibration telemetry, first- and third-person camera with vestibular stabilisation and
motion-sickness safeguards, keyboard/mouse feel, and the unified agent-player input path (Phase 1i — step 8 of
[`docs/PLAN.md`](../PLAN.md) §17.7).

Parent master architecture: **[`person.md`](person.md)**. Sibling specifications:
- **[`person-body-balance.md`](person-body-balance.md)** (15-segment Featherstone body, LIPM/ICP balance, falls, water, crowds)
- **[`person-motion-interaction.md`](person-motion-interaction.md)** (motion layering, foot/hand IK, controls, cab entry, climbing, carrying, tools)

**Clean-room rule:** Every metabolic, thermal, vibration and vestibular equation comes from published ergonomics,
biomechanics and physiology literature (Pandolf et al. 1977; Skiba et al. 2012; Gagge et al. 1971; Osczevski & Bluestein
2005; ISO 7243; ISO 7933; ISO 2631-1; IEC 60479-1; Grossman et al. 1988). Zero hunger/survival tropes, zero game-derived
formulas.

---

## 1. Physiology Light (`kn-person-physio`)

`PLAN.md` §12.3 is explicit: **"No hunger or thirst."** Physiology exists **only** where physical effort or outdoor
weather genuinely shapes engineering and operational play: carrying heavy parts, sprinting or wading through deep mud
and snow, pumping jacks, working outdoors in winter gales vs heated cabs, and measuring operator ride comfort in the
engineering view.

### 1.1 Metabolic effort and muscular fatigue

#### Locomotion & load-carriage metabolic rate (Pandolf et al. 1977)

For walking, running, wading, and carrying loads of mass $L$ (kg) by a person of mass $W$ (kg) at speed $v$ (m/s) on
grade $G$ (%) over terrain factor $\eta$:

```text
M_walk = 1.5 W + 2.0 (W + L) (L / W)² + η (W + L) (1.5 v² + 0.35 v G)     [Watts, metabolic]
```

*(Pandolf, Givoni & Goldman 1977, *J. Appl. Physiol.* 43(4):577–581; Pandolf et al. 1976 for snow).* Pandolf is a
**walking** equation: above about 2.2 m/s the **ACSM running equation** (ACSM 2013, *Guidelines for Exercise Testing
and Prescription*, metabolic equations) is used instead (Pandolf would give 3,750 W at 5.5 m/s). Terrain factor
$\eta$ is derived directly from `PatchSample` (`terrain.md`): `1.0` asphalt/concrete/deck, `1.1` compacted gravel/dirt,
`1.5` loose gravel/ploughed loam, `1.8` saturated clay mud/peat bog, `2.1` loose dry sand, and
`1.3 + 0.082 · z_snow_cm` in snow (capped at `3.5`).

For climbing, swimming, pushing, lifting, and manual tool work (pumping a hydraulic `jack`, turning heavy manual
steering, torquing bolts), actual solver joint mechanical power $P_{\text{mech}} = \sum_i |\tau_i \dot{q}_i|$ and
isometric holding power $P_{\text{iso}} = \sum_i k_{\text{iso}} |\tau_i|$ convert to metabolic rate via standard human
muscular efficiency $\eta_{\text{musc}} = 0.25$ (Winter 2009):

```text
M_total = max(M_basal, M_walk + (P_mech_arms + P_iso) / 0.25)              [M_basal ≈ 85 W seated, 100 W standing]
```

#### Two-pool aerobic / anaerobic fatigue (Critical Power / $W'$ balance, Skiba et al. 2012)

Rather than an arbitrary "stamina bar", muscular fatigue tracks the real anaerobic work reserve $W'_{\text{rem}} \in [0, W'_{\max}]$
above sustained aerobic Critical Power $M_{\text{crit}}$ (Skiba, Chidnok, Vanhatalo & Jones 2012, *Med. Sci. Sports
Exerc.* 44(8):1526–1532):

- **Reference adult operator:** $M_{\text{crit}} \approx 820\text{ W}$ metabolic (about 70 % of a VO₂max of
  42 ml/kg/min for an active worker; ACSM norms and Poole et al. 2016, *Med. Sci. Sports Exerc.* 48(11), from memory:
  verify), anaerobic reserve $W'_{\max} = 64\text{ kJ}$ metabolic ($\approx 16\text{ kJ}$ mechanical). The earlier
  480 W (about 17 ml/kg/min) emptied the reserve in **2.5 min at the default jog** (2.4 m/s, about 900 W by ACSM),
  which this design says must never happen; at 820 W the jog lasts about 13 min, a brisk walk (509 W) and walking in
  30 cm of snow (540 W) are sustainable, and a sprint at 5.2 m/s (about 1,836 W) empties it in about 63 s (research
  estimates, `docs/research/prevalidate-person.md` §2.7).
- **Depletion ($M_{\text{total}} > M_{\text{crit}}$):**
  $$\frac{d W'_{\text{rem}}}{dt} = -(M_{\text{total}} - M_{\text{crit}})$$
  - *Example 1 (carrying 20 kg jerrycan on flat asphalt at 1.2 m/s):* $M = 348.5\text{ W} < M_{\text{crit}}$ → zero
    anaerobic drain; sustainable indefinitely!
  - *Example 2 (carrying 20 kg jerrycan up a 10% muddy slope, $\eta = 1.8$, at 1.2 m/s):* $M = 1,277.3\text{ W} \Rightarrow$
    net drain $\approx 457\text{ W}$ at $M_{\text{crit}} = 820$ W $\Rightarrow$ depletes $W'$ in ~140 s, naturally forcing
    a slower pace or a vehicle.
  - *Example 3 (sprinting at 5.5 m/s unloaded):* by the ACSM running equation $M \approx 1.9\text{ kW}$ (not the
    earlier 1,450 W, which was inconsistent with its own formula) $\Rightarrow$ depletes in about 60 s.
- **Recovery ($M_{\text{total}} < M_{\text{crit}}$):** Exponential reconstitution with time constant
  $\tau_{W'} = 546 \exp(-0.01 (M_{\text{crit}} - M_{\text{total}})) + 316\text{ s}$ (Skiba et al. 2012). **Only while
  the person rests**, seated (in a cab, on a bench) or standing idle, the time constant is scaled to
  `τ_rec ≈ 25–45 s`, so waiting never feels tedious; **never during play** (moving, working, climbing), where
  recovery follows the published model, so heavy bursts still matter. This rest-only scaling (Skiba's 316–862 s to
  25–45 s) is a **deliberate departure** from the published model, recorded in `docs/fidelity.md`'s accepted additions
  (accepted by the parent agent under the owner's delegation, 2026-12-12):
  $$\frac{d W'_{\text{rem}}}{dt} = \frac{W'_{\max} - W'_{\text{rem}}}{\tau_{W'}}$$
- **Effect on body physics:** Define exertion fraction $f_{\text{fat}} = 1 - W'_{\text{rem}} / W'_{\max} \in [0, 1]$.
  Past $f_{\text{fat}} > 0.5$:
  - Maximum sprint speed smoothly tapers down toward brisk walk ($1.6\text{ m/s}$);
  - Peak joint drive torques $\tau_{\max}$ and hand grip force $F_{\text{grip,max}}$ taper smoothly down to `65%`
    (never `0%` — the player never collapses helplessly on flat ground, they simply feel heavy and slow down!);
  - Audible breathing rate & subtle hand-aim tremor rise smoothly.

### 1.2 Cold and heat in the open (`kn-weather` & `kn-net-heat` seam)

Thermal comfort consumes `ComfortEnvironment` directly from [`weather.md`](weather.md) / [`weather-precip.md`](weather-precip.md)
(air temperature $T_{\text{air}}$, relative humidity $\text{RH}$, 2 m wind $u_2$, solar irradiance $G_{\text{POA}}$,
Osczevski–Bluestein Wind Chill $T_{\text{wc}}$, and ISO 7243 WBGT) when outdoors, or the cab's real `kn-net-heat` air
node temperature $T_{\text{cab}}$ (driven by placed `heater_coolant`, `heater_electric`, AC evaporator, `vent_outlet`,
and open windows/doors!) when inside a vehicle or heated workshop!

#### Lightweight 2-node thermal balance (Gagge, Stolwijk & Nishi 1971; ASHRAE Fundamentals ch. 9)

Using DuBois body surface area $A_D = 0.202\,W^{0.425} H^{0.725}$ ($1.956\text{ m}^2$ for $80\text{ kg}, 1.755\text{ m}$)
and effective clothing insulation $I_{\text{cl}}$ (`0.8 clo` standard workwear, `1.6 clo` winter gear, reduced by
`45%` when soaked by rain or water immersion until dried indoors; as built, decision §1237, wet clothes also stand near the wet
bulb while they dry, `kn_person_physio::thermal::Wet`):

```text
q_dry  = (T_skin − T_op) / (I_cl_eff + 1 / (f_cl · (h_c(u_2) + h_r)))    [W/m², sensible convective + radiative]
q_evap = min(q_evap_max(RH, u_2), q_sweat(T_core, T_skin))               [W/m², evaporative cooling]
C_skin · dT_skin/dt = Q_core_to_skin − A_D · (q_dry + q_evap)            [T_skin nominal 33.7 °C]
C_core · dT_core/dt = (M_total − P_mech + Q_shiver) − Q_core_to_skin     [T_core nominal 36.8 °C]
```

- **Cold exposure ($T_{\text{skin}} < 30\,^\circ\text{C}$, e.g. working outdoors in $-10\,^\circ\text{C}$ wind or soaked
  after wading a winter river):**
  - Visible condensation breath mist in cold air (`T_air < 6 °C`), subtle shivering in hands (fine probing/bolting takes
    slightly steadier aim), and elevated resting metabolic cost (+`40–80 W` shivering).
  - Stepping into a heated cab (where the player actually wired/plumbed a heater and shut the door!) or an indoor
    workshop warms $T_{\text{skin}}$ smoothly back to comfort within `30–60 s`.
- **Heat exposure ($\text{WBGT} > 28\,^\circ\text{C}$ or working beside a hot engine/fire):**
  - Raises sweat evaporation and mildly lowers effective $M_{\text{crit}}$ (`−15%` at $\text{WBGT} = 32\,^\circ\text{C}$),
    making heavy manual work in midsummer sun or hot engine rooms tire faster unless shaded or cooled.
- **No tedious survival bars:** Thermal state never kills a player on a normal workday — it produces genuine operational
  motivation for cab heaters, doors, glazing, winter gear and shade (`PLAN.md` §12.3, §24).

### 1.3 Whole-body vibration (ISO 2631-1) & environmental hazards

- **ISO 2631-1 cab ride comfort (`docs/catalogue/cab.md` `seat`):** The standard's frequency weightings (`W_k`
  vertical, `W_d` horizontal) are each **four biquads per axis** (band limiting, a–v transition and upward step), on 3
  axes, pre-warped for 240 Hz sampling (about 48 floats of state, not 6). They run on seated `Pelvis` acceleration
  at 240 Hz, computing rolling 10 s RMS weighted acceleration $a_{w,\text{rms}}$ ($\text{m/s}^2$). Players in the
  engineering view can directly compare a bare rigid seat (`a_w ≈ 1.4 m/s²`, exceeding EU 2002/44/EC daily limit
  `1.15 m/s²`) against a tuned air-suspension `seat` (`a_w ≈ 0.45 m/s²`) over the same rough quarry track!
- **Environmental hazard sensors (readouts feeding gameplay policy):**
  - **Electrical touch/step voltage (IEC 60479-1): the body is a network element.** Touching a conductor connects a
    dormant body element between the touched conductor and the feet's earth contact (or the other hand), with IEC
    60479-1's voltage-dependent body impedance (about $1\,000\,\Omega$ dry, $500\,\Omega$ wet at mains voltage). The
    shock current then **flows in `kn-net-dc` / `kn-net-ac`**, so a residual-current device (30 mA, IEC 61008) or
    earth-fault protection sees it and **trips by its own curve**; computing the touch current outside the network
    would never trip anything. Against IEC 60479-1 thresholds (`10 mA` let-go, `50 mA` hazard) it causes an immediate
    involuntary recoil release of the hand. A dormant slot is a numeric change, so touching adds no topology event.
    As built (decision §562): `kn_net::ac::Touch`, with the shoes and the floor in series; a hand's grasp sets it
    (`kn_couple_person::live`), and what the current does to the hand and the heart is `kn_person_physio::Shock` (decisions
    §898, person lab bench 7).
  - **Enclosed CO₂ / exhaust (`safety.md` `extinguisher`):** Discharging a fixed CO₂ suppression system inside a sealed
    1 MW genset container drops local O₂ fraction below `16%`, triggering a clear hypoxic warning and prompt to exit.
    As built (decision §1320): `kn_person_physio::breath`, with the oxygen, carbon dioxide, carbon monoxide and smoke marks
    of the NIOSH tables, Stewart's equation for the haemoglobin and Jin's rule for seeing in smoke; the damage lab's fire
    bay and burning meadow breathe it (§1321).

### 1.4 Two layers over physiology (`PLAN.md` §24)

| Aspect | Default Layer (Plain Game — fun first) | Opt-In Engineering Layer (`Details` / `Ergonomics`) |
| --- | --- | --- |
| **Exertion & carrying** | Zero HUD numbers or stamina bars. Natural heavy-breathing audio, gradual slow-down under heavy loads, plain prompt ("Too heavy to lift alone — use a jack or hoist") | Live metabolic rate $M$ (W / MET), Pandolf terrain factor $\eta$, anaerobic reserve $W'$ (kJ), NIOSH Recommended Weight Limit (RWL) & Lifting Index (LI), real hand grip/push forces (N) |
| **Cold, heat & cab comfort** | Breath mist in cold air, subtle hand shiver, light frost/condensation cues, plain hint ("Cold outside — warm up in the cab") | Live $T_{\text{air}}, T_{\text{cab}}$, Osczevski–Bluestein Wind Chill $T_{\text{wc}}$, ISO 7243 WBGT, $T_{\text{skin}}, T_{\text{core}}$, clothing `clo`, and `ISO 2631-1` $a_{w,\text{rms}}$ ride-comfort plot + CSV export |
| **Instruments on foot** | Point probe at a wire or test point and read the crisp dial/LCD on the held `multimeter` or `test_gauge_kit` directly | Full data-logger recording, oscilloscope waveforms, live equations (`Explain mode`), and IEC/ISO compliance pass/fail badges |

---

## 2. Camera and Feel (`kn-camera`)

`PLAN.md` §12.3 establishes the camera hierarchy: **first-person cab view with your hands on the real controls as the
main view**, a **chase and orbit camera outside**, a **free camera for building and photos**, and **vehicle-mounted
cameras shown on screens**.

### 2.1 First-person camera with physical vestibular stabilisation (VOR)

Mounting a camera rigidly to a physical `HeadNeck` rigid body causes intolerable motion sickness (high-frequency footstep
jars, engine-mount buzz, and sideways roll during walking or falling). Conversely, detaching the camera completely from
the body makes movement feel like a floating ghost.

Kinetic models the real **human Vestibulo-Ocular Reflex (VOR)** and head-stabilisation bandwidth (Grossman et al. 1988,
*Exp. Brain Res.* 70:470–478; Pozzo, Berthoz & Lefort 1990):

1. **Position coupling (plan-based split on true eye midpoint $\mathbf{p}_{\text{eye}}$ of `HeadNeck`):**
   - **Low band = the balance controller's planned CoM path** (plus the planned crouch, step-up, ladder rung, seat
     travel and cab pitch/roll). It follows real body height (crouching, stepping onto a 400 mm truck step, climbing a
     ladder rung by rung, ducking under a door lintel) with **no lag** and **no leaked bob**: the plan is smooth by
     construction and known without delay. A fixed 1.8 Hz split was rejected: walking bob sits at the step frequency
     (1.75–2.0 Hz) and lateral sway at the stride frequency (0.9–1 Hz), both at or below 1.8 Hz, so it leaked 36 mm of
     lateral sway against a 10 mm clamp and added 0.08 s on a step-up (a 0.6 Hz split added 0.40 s; research,
     `p5_camera.py`).
   - **Feel band = solved head minus the plan:** Attenuated by a configurable user **Head Motion Scale**
     $s_{\text{bob}} \in [0.0, 1.0]$ (default **`0.18`**) and hard-clamped to comfort limits:
     - Vertical step bob amplitude: **`≤ 18 mm`** at walk, **`≤ 28 mm`** at sprint (at default `0.18`: `~8 mm` walk —
       subliminal weight feel without screen shake; the head's own walking bob is about 45 mm);
     - Lateral sway amplitude: **`≤ 10 mm`**;
     - Engine-idle / cab road vibration (`PLAN.md` §21.2a, §22.3): subtle `≤ 1.5 mm` / `≤ 0.15°` micro-tremor driven
       strictly by the real `seat` / `M-MOUNT` acceleration!
2. **Orientation coupling (horizon-stabilised):**
   - Camera yaw and pitch track the player's mouse look directly (`0` lag!).
   - Physical torso/head roll and pitch disturbances (footfalls, off-road bumps, boat waves) are high-pass rejected and
     clamped to **`≤ 0.8°` roll** and **`≤ 1.0°` pitch** by default (with a strict **Horizon Lock** toggle setting
     disturbance roll/pitch to **`0.0°`** for boats, helicopters, and sensitive players!).
3. **Motion-sickness safeguards (always on / user-configurable):**
   - **Zero forced camera spin on falls/ragdoll:** When `PostureState::Falling` triggers, the first-person camera
     **never** tumbles wildly with the skull! Instead, it smoothly decouples into a horizon-level damped follow (`≤ 8°`
     soft tilt, or optionally pulls out to a brief 3rd-person watch until `GettingUp` finishes), then blends back to eye
     anchor smoothly over `0.35 s`.
   - **Fixed configurable FoV (`65°–105°` horizontal, default `80°`):** Never zooms wildly on sprint or impact; subtle
     precision-inspect zoom (`-15°` smooth over `0.2 s`) only on explicit right-click/zoom hold when probing small
     terminals or reading distant gauges.
   - **Optional peripheral comfort vignette:** Gently dims screen edges during rapid turns or high-wave boat roll when
     enabled in Accessibility settings.
   - **Near-clip cab clearance:** Camera near plane (`0.03 m`) plus a `0.06 m` eye-offset clamp prevents clipping through
     cab A-pillars, sun visors, headrests, or the player's own torso mesh (head mesh hidden in 1st person while keeping
     full shadow casting and mirror reflections!).

### 2.2 Third-person on-foot and vehicle cameras

- **Third-person on foot (over-shoulder / chase, toggleable via `V` or camera key):**
  - Orbit pivot tracks smoothed `UpperTorso` position (`distance = 2.6 m`, slight `0.35 m` right shoulder offset so the
    character never blocks aimed controls/tools; scrollable `1.8–5.0 m`).
  - Sweeps a `0.15 m` radius sphere-cast from pivot to camera against terrain and vehicle/building colliders so the
    camera pulls in smoothly instead of clipping inside walls or cabs; auto-transitions to 1st-person when entering a
    tight cab (unless the player chooses external vehicle chase/orbit!).
- **Outside vehicle chase & orbit (`PLAN.md` §12.3):** Critically damped spring-arm following vehicle velocity heading
  (chase) or free mouse orbit around vehicle CoM, completely decoupled from person head bob.

### 2.3 Keyboard and mouse feel (`PLAN.md` §12.3)

`PLAN.md` §12.3 specifies **keyboard and mouse only, fully rebindable** at launch:
- **Zero "drunk physics" lag on WASD:** Although the body is 100% physical, the LIPM desired velocity $\mathbf{v}_{\text{cmd}}$
  and capture-point target $\boldsymbol{\xi}_{\text{ref}}$ update on the **exact next 240 Hz step** (`4.17 ms` latency)
  with crisp input shaping. **Latency is not reaching speed:** the first reaction is on the next step, but a real body
  reaches walking speed in about **0.85–1.1 s** (gait initiation: Brenière & Do 1986; Jian et al. 1993, from memory:
  verify); reaching 1.4 m/s in the 0.1–0.2 s games conventionally use would need the CoP 0.93 m behind the CoM, which
  no foot can do.
- **"Real but responsive" (decided: accepted by the parent agent under the owner's delegation, 2026-12-12;
  `docs/fidelity.md`; `person.md` §9.3 Q5):** real acceleration, made to feel
  immediate by the first CoP shift and torso lean on the very next step, the swing foot off the ground within 0.10 s
  with no anticipatory adjustment, a quick first step (0.30 s, CoP driven to the heel), a camera with no added lag
  (§2.1), a stop within one step, and footstep sound on each real contact. That reads as weighty and immediate, not
  floaty: floaty comes from sliding feet, camera lag and slow stops, none of which is needed (`PER-19`):
  - Walk (`1.4 m/s`), Jog default (`2.4 m/s`, or Walk default + `Shift` sprint `5.2 m/s`), Slow/Precision (`0.7 m/s`,
    or mouse-wheel step speed), Crouch (`Ctrl` / `C`, lowers eye height from `1.64 m` to `1.02 m` for inspecting under
    chassis or entering low hatches), Jump/Vault (`Space`). The body does each (`decisions.md` §1265 to §1267): it walks
    crouched with the eyes about 0.24 m lower, and at 1.02 m only stands.
  - Releasing WASD immediately sets $\boldsymbol{\xi}_{\text{ref}}$ to the next achievable zero-velocity capture step,
    halting crisply within 1 short step (`~0.25–0.35 s`) instead of sliding forward sluggishly!
- **Direct control manipulation (cab & on-foot):**
  - **Standard driving keys** (`W/S/A/D`, `Space` brake, gear keys) drive the seated hands/feet onto the vehicle's real
    `steering_wheel`, `pedal`s, and shift `lever` smoothly at real rack/pedal travel rates (`PLAN.md` §22.3).
  - **Direct cab/panel interaction (Free-Look + Click/Drag):** Aiming at any `push_button`, `toggle_switch`, `rotary_control`,
    `lever`, `handle_lock`, or `screen` highlights its clean minimal icon; clicking presses/toggles it, and dragging
    (or scrolling the mouse wheel) moves proportional levers/knobs smoothly — always driven by the physical hand IK!
- **Raw 1:1 mouse look:** Direct `MouseMotion` radians with zero hidden OS/engine acceleration curve, independent hip and
  precision-probe sensitivities.

### 2.4 The agent player drives the exact same body (`docs/agent-player.md`, `PLAN.md` R20)

The agent player (`kn-play` → `kn-agent-host`) has **zero special APIs, zero state reads, and zero teleport shortcuts**:

```text
  Real Keyboard & Mouse ──┐
                          ├──► Bevy Input Events ──► PersonInput (per fixed 240 Hz step) ──► kn-person-*
  kn-play (JSONL cmds)  ──┘
```

- Every fixed step reads one compact deterministic `PersonInput` struct (`move_axes: [f64; 2]`, `look_delta: [f64; 2]`,
  `buttons: u32` bitmask for sprint/crouch/jump/interact/primary/secondary/belt/camera, `wheel_delta: i16`,
  `drag_delta: [f64; 2]`).
- Because both real players and `kn-play` inject identical Bevy input events before the fixed-step consumer runs, the
  agent player walks on foot, climbs ladders, opens real cab doors, reads the held `multimeter` screen from its own
  offscreen PNG screenshots, and drives vehicles through the **exact same 15-segment physics body**!
- **Bit-identical replay:** Recording and replaying a `PersonInput` log reproduces the exact same footsteps, ruts, hand
  IK poses, fuel-can spills, and screenshots across runs and thread counts.

---

## 3. Data Layout and Solver Cadence

```rust
/// Light physiology & comfort state per LOD0/LOD1 person (112 bytes).
pub struct PersonPhysio {
    pub metabolic_w: f64,             // current total metabolic rate M (W)
    pub w_prime_rem_j: f64,           // anaerobic reserve W'_rem (0..64,000 J)
    pub fatigue_frac: f64,            // 0..1 exertion index
    pub t_core_c: f64,                // core temp (nominal 36.8 °C)
    pub t_skin_c: f64,                // skin temp (nominal 33.7 °C)
    pub clothing_clo: f64,            // dry insulation (0.8 standard, 1.6 winter)
    pub wetness_frac: f64,            // 0..1 clothing soak from rain/water
    pub wbgt_c: f64,                  // cached ISO 7243 WBGT from weather/cab
    pub wind_chill_c: f64,            // cached Osczevski-Bluestein T_wc
    pub vib_biquad_z: [f64; 48],      // ISO 2631-1 W_k/W_d: 4 biquads × 3 axes × 2 states, plus spare
    pub vib_aw_rms: f64,              // rolling 10 s weighted RMS acceleration (m/s²)
    pub breathing_phase: f64,         // drives audio breathing cadence & cold mist puffs
}

/// Vestibular-filtered camera state (player-only, 128 bytes; lives in kn-camera, zero sim feedback!).
pub struct PersonCameraState {
    pub mode: CameraMode,             // FirstPerson | ThirdPersonFoot | VehicleChase | VehicleOrbit | Free
    pub yaw_rad: f64,
    pub pitch_rad: f64,
    pub eye_plan_pos: DVec3,          // planned-CoM posture anchor (from the balance plan)
    pub bob_feel_pos: DVec3,          // clamped (solved head − plan) feel cue
    pub comfort_bob_scale: f64,       // user slider 0..1 (default 0.18)
    pub horizon_lock: bool,           // 0° disturbance roll/pitch option
    pub fov_deg: f64,                 // 65..105° (default 80°)
}
```

- **240 Hz:** `PersonInput` latch, ISO 2631-1 biquad update (seated person only: 12 biquads), and the body network
  element's current read back for the recoil check.
- **60 Hz:** `PersonCameraState` vestibular filter & collision sweep (strictly read-only consumer of simulation state —
  never feeds back into physics except through `PersonInput.look_delta`!).
- **1 Hz (`step % 240 == 0`):** `PersonPhysio` Pandolf/critical-power $W'$ update and Gagge 2-node thermal comfort step
  (cost `< 0.5 µs` per person!).

---

## 4. Validation Cases (`PER-15` to `PER-19`, `PER-22`) and Edge Cases

### 4.1 Validation table

| ID | Test case | Inputs | Expected physical result | Published reference | Tolerance | Tier |
| --- | --- | --- | --- | --- | --- | --- |
| **PER-15** | **Pandolf load-carriage metabolic rate & $W'$ fatigue** | $W = 80\text{ kg}, L = 20\text{ kg}, v = 1.2\text{ m/s}$: (a) flat asphalt ($\eta = 1.0, G = 0\%$); (b) $10\%$ muddy slope ($\eta = 1.8, G = 10\%$) | (a) $M = 348.5\text{ W}$ ($W'$ stays at 100%); (b) $M = 1\,277.3\text{ W}$ ($W'$ drains at $M - M_{\text{crit}}$ and recovers smoothly at rest); (c) jogging at 2.4 m/s on flat ground: $W'$ lasts ≥ 10 min; sprinting at 5.2 m/s empties it in 45–90 s | Pandolf et al. (1977); Skiba et al. (2012) | `≤ 0.5%` $M$; `≤ 1%` $W'$ rate | **CI** |
| **PER-16** | **Cold-wind & heated-cab thermal comfort** | 80 kg person ($A_D = 1.956\text{ m}^2$, `0.8 clo`) standing `10 min` in $-10\,^\circ\text{C}, 10\text{ m/s}$ wind ($T_{\text{wc}} = -20.30\,^\circ\text{C}$), then entering $+20\,^\circ\text{C}$ heated cab | $T_{\text{skin}}$ drops below $30\,^\circ\text{C}$ triggering cold cue outdoors, then recovers monotonically indoors; zero hunger/thirst state exists | Gagge et al. (1971); Osczevski & Bluestein (2005); ISO 7243 | `±0.1 °C` $T_{\text{wc}}$; `±0.5 °C` $T_{\text{skin}}$ | **CI** |
| **PER-17** | **ISO 2631-1 cab seat vibration weighting** | Inject pure `6 Hz` sinusoidal vertical acceleration ($1.0\text{ m/s}^2$ RMS) and `40 Hz` vibration into seated pelvis | `W_k` and `W_d` on 3 axes match the standard's tabulated weighting at every one-third-octave centre, `6 Hz` at the `W_k` peak; `40 Hz` at the standard's value, **−10.05 dB** (factor 0.314, ISO 2631-1:1997 Table 3 band 16; −12.2 dB is the 50 Hz band; `docs/research/verified-reference-data-B.md` correction 4); air-suspension `seat` reduces $a_{w,\text{rms}}$ vs rigid mount; filters pre-warped for 240 Hz | ISO 2631-1:1997 Table 3 (`W_k`, `W_d`) | `±0.5 dB` against the table | **CI** |
| **PER-18** | **VOR camera comfort clamps & agent-player input parity** | (a) Sprint + fall + rough off-road cab bounce with default camera & Horizon Lock; (b) replay 30 s walk/climb/cab/probe `PersonInput` script via `kn-play` | (a) Default roll `≤ 0.8°`, pitch `≤ 1.0°`, zero tumble spin during `Falling`, Horizon Lock `= 0.00°`; (b) identical `PersonInput` script produces bit-identical trajectory & screenshot hashes | Grossman et al. (1988); `docs/agent-player.md` | Exact clamps; `0` bit replay diff | **CI + Gate** |
| **PER-19** | **Start, stop and camera feel** | (a) Start from rest; (b) stop from 1.4 m/s; (c) camera while walking at a cadence of 1.75–2.0 Hz and on a 0.38 m step-up | (a) First CoP shift in step 1; swing foot off within 0.10 s; 1.3 m/s within 0.9 s; (b) at most one step, stopped within 0.5 s, overshoot ≤ 0.45 m; (c) bob on screen ≤ the clamp; 0 s extra lag on the step-up | Brenière & Do (1986); Jian et al. (1993) (from memory: verify) | As stated | **CI** |
| **PER-22** | **A touch trips a real RCD** | A 230 V touch on a TN system with a 30 mA RCD | The body current flows in `kn-net-ac`; the RCD trips by its curve | IEC 60479-1; IEC 61008-1 | Exact trip by curve | **CI** |

### 4.2 Edge cases

- **Camera inside a tightly packed cab with roll cage:** Near-clip clearance sphere checks against interior `trim_panel`
  and `tube_drawn` roll-cage bars, gently biasing eye position up to `3 cm` inward from the closest bar without shifting
  look ray alignment with `multimeter`/aim reticles.
- **High-altitude / underwater thermal exposure:** Cold seawater ($8\,^\circ\text{C}$, convective coefficient
  $h_c \approx 600\text{ W/(m}^2\cdot\text{K)}$ vs $15$ in air — $40\times$ faster cooling!) drops $T_{\text{skin}}$
  rapidly, making falling overboard in winter genuinely urgent to climb back aboard and warm up!
- **Time skip (`PLAN.md` §12.3):** When the player sleeps or skips hours, `PersonPhysio` advances analytically (full $W'$
  restoration, thermal equilibrium with shelter temperature, wet clothing dried indoors).

---

## 5. References

- ASHRAE (2021). *ASHRAE Handbook — Fundamentals*, Chapter 9: Thermal Comfort.
- Gagge, A. P., Stolwijk, J. A. J., & Nishi, Y. (1971). An effective temperature scale based on a simple model of human physiological regulatory response. *ASHRAE Transactions*, 77(1), 247–262.
- Grossman, G. E., Leigh, R. J., Abel, L. A., Lanska, D. J., & Thurston, S. E. (1988). Frequency and velocity of rotational head perturbations during locomotion. *Experimental Brain Research*, 70(3), 470–478.
- IEC 60479-1:2018. *Effects of current on human beings and livestock — Part 1: General aspects*.
- ISO 2631-1:1997. *Mechanical vibration and shock — Evaluation of human exposure to whole-body vibration — Part 1: General requirements*.
- ISO 7243:2017. *Ergonomics of the thermal environment — Assessment of heat stress using the WBGT index*.
- ISO 7933:2023. *Ergonomics of the thermal environment — Analytical determination and interpretation of heat stress using calculation of the predicted heat strain*.
- Osczevski, R., & Bluestein, M. (2005). The new wind chill equivalent temperature chart. *Bulletin of the American Meteorological Society*, 86(10), 1453–1458.
- Pandolf, K. B., Haisman, M. F., & Goldman, R. F. (1976). Metabolic energy expenditure and terrain coefficients for walking on snow. *Ergonomics*, 19(6), 683–690.
- Pandolf, K. B., Givoni, B., & Goldman, R. F. (1977). Predicting energy expenditure with loads while standing or walking very slowly. *Journal of Applied Physiology*, 43(4), 577–581.
- Pozzo, T., Berthoz, A., & Lefort, L. (1990). Head stabilization during various locomotor tasks in humans. *Experimental Brain Research*, 82(1), 97–106.
- Skiba, P. F., Chidnok, W., Vanhatalo, A., & Jones, A. M. (2012). Modeling the expenditure and reconstitution of work capacity above critical power. *Medicine & Science in Sports & Exercise*, 44(8), 1526–1532.
- Winter, D. A. (2009). *Biomechanics and Motor Control of Human Movement* (4th ed.). Wiley.

---

## Pre-validation (2026-12-12)

Corrections from `docs/research/prevalidate-person.md` (§6.4, items 20–24), applied here: critical power about 820 W
(to verify), the ACSM running equation above 2.2 m/s, the sprint at about 1.9 kW, and the play-scaled recovery named
as a departure for `fidelity.md` (§1.1); the touch current through the body as a network element so RCDs trip by
their own curves (§1.3, PER-22); `W_k` and `W_d` as four biquads per axis on 3 axes, tested ±0.5 dB against the
standard (§1.3, PER-17); the camera's low band is the controller's planned CoM path, default bob scale 0.18 (§2.1);
latency separated from reaching speed, with the "real but responsive" default written in and marked as the owner's
to confirm, since accepted (§2.3, PER-19). Reference values marked "from memory" are to be verified before they become test values.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`, `docs/research/verified-reference-data-B.md`,
`docs/decisions.md` §27): the faster W′ recovery limited to rest (seated or idle), never during play, the same scope as
`docs/fidelity.md`'s accepted addition (C17), which it now points to (S8); "real but responsive" recorded as decided;
PER-17's `W_k` at 40 Hz is −10.05 dB (reference B correction 4).
