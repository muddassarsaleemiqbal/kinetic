# Wear, corrosion, weathering, faults and workshop repair design

Detailed physical specification for Kinetic's wear mechanisms, corrosion and weathering, physical fault states,
instrument-driven diagnostics and workshop repair loop (`kn-wear`, `kn-corrosion`, `kn-fault`, Phase 1g; plan sections
5.3b, 12.1, 12.3, 17.6, 17.6a, 18.1a, 23 and 24; catalogues [`docs/catalogue/README.md`](../catalogue/README.md),
[`docs/catalogue/wheels-brakes.md`](../catalogue/wheels-brakes.md), [`docs/catalogue/joints.md`](../catalogue/joints.md),
[`docs/catalogue/fluids.md`](../catalogue/fluids.md), [`docs/catalogue/electrical-protection.md`](../catalogue/electrical-protection.md),
[`docs/catalogue/tools.md`](../catalogue/tools.md) and [`docs/catalogue/connections.md`](../catalogue/connections.md)).

See [`damage-wear.md`](damage-wear.md) for the master damage-and-wear architecture, multi-rate coupling, renderer/sound/
save seams, two-layer UI contract, monster scenes, determinism rules and crate boundaries.

**Clean-room rule:** Every wear rate, bearing life equation, filtration curve, oil-ageing law, contact-erosion rule and
corrosion equation below comes from published tribology, reliability and materials standards (Archard, Rabinowicz, Holm,
Montsinger/Arrhenius, ISO 281, ISO 4406, ISO 5011, ISO 9223/9224, ISO 16889, IEC 60085, IEC 60947, SAE J517, SAE J866,
ASTM D341, UIC 541-4). Nothing is derived from any other game.

---

## 1. Unified wear architecture: zero timers, real physics, exact time-skip advancement

The fidelity contract (`docs/fidelity.md`) forbids wear on a timer: **every wear variable advances solely from physical
work, load cycles, sliding distance, contaminant mass, thermal-chemical Arrhenius time, or corrosive wetness.**

- **Multi-rate integration:**
  - *Work/cycle accumulators* (brake friction work, clutch slip energy, bearing revolutions × $P^p$, cutting-edge
    sliding distance, switch arc energy) integrate into lightweight `f64` accumulators at **240 Hz** (or 60 Hz from
    substep sums) at `< 5 ns` per active part. Only **active** parts accumulate: parked, unloaded or sleeping parts
    are skipped. At 15,000 active items × 5 ns × 4 steps that is about **0.3 ms a frame** (research estimate), so the
    `< 0.2 ms` figure for 100,000 parts holds only with idle parts skipped.
  - *State updates* (thickness loss, clearance growth, oil oxidation, filter Δp, seal leak area, insulation $R_{\text{ins}}$)
    commit at **1 Hz** (every 240 steps), **spread over 60 frames by `item_id mod 60`** (about 0.01 ms a frame instead
    of 0.3–0.6 ms in one frame; deterministic), updating the owning solver's live physical parameters (`kn-physics`, `kn-net-*`,
    `kn-terrain`, `kn-drivetrain`) without touching topology unless a part seizes or ruptures.
  - *Corrosion & weathering* step at **0.01 Hz** (every 100 s sim time) and via exact closed-form analytical increments
    across player sleep / wait time skips (`PLAN.md` §12.3, §17.6a).

---

## 2. Wear mechanisms across all vehicle and machine systems

### 2.1 Tyre and track wear (hand-off to `tyres.md` and `tracks.md`)

`kn-wear` does **not** duplicate tyre or track wear equations; it registers their exact state into the unified
inspection, service-insert, and save ledger via read/write trait adapters:
- **Tyres ([`tyres.md` §3.2 & §4.2](tyres.md#42-tread-wear-and-hydroplaning)):** Schallamach–Turner abrasive work
  $\Delta h_{\text{tread}} = k_w f_{\text{abbr}} f_{T,\text{wear}}(T_s) E_{\text{slip}} / (b_{\text{eff}} 2\pi r_0)$,
  `1.6 mm` wear bar, wet-grip loss, hydroplaning, NHTSA permeation slow leak, punctures/sidewall cuts, bead unseating.
  Workshop inspection reads exact groove depth with `tyre_tools` tread gauge and pressure gauge; tread punctures take a
  plug kit (`tyre_tools`), sidewall cuts require swapping the `tyre` module.
- **Tracks ([`tracks.md` §3](tracks.md#3-running-gear-sprocket-idler-rollers-grease-adjuster-and-wear)):** Pin-and-bush
  internal pitch elongation $\varepsilon_{\text{wear}} \in [0, 0.035]$ from `PatchSample.abrasiveness` and tension,
  causing sprocket tooth climbing (`k_climb ≈ 1.2`), hooked teeth, higher drag and tooth skipping; grease tensioner
  bleeding/re-pumping.

### 2.2 Brake pads, shoes, rail blocks, discs and brake fluid (`wheels-brakes.md`)

1. **Temperature-dependent Archard wear (Archard 1953, *J. Appl. Phys.* 24; Lim & Ashby 1987):**
   For clamping normal force $F_n$, effective friction radius $r_{\text{eff}}$, wheel angular speed $\omega$, sliding
   distance $ds = r_{\text{eff}} |\omega|\,dt$, pad face area $A_{\text{pad}}$, and bulk pad/disc interface temperature
   $T_b$ (from `kn-net-heat` brake disc/drum node):
   ```text
   dV_pad  = k_pad(T_b)  · F_n · ds           →   dh_pad  = dV_pad / A_pad
   dV_disc = k_disc(T_b) · F_n · ds           →   dh_disc = dV_disc / A_swept
   ```
   where $k_{\text{pad}}(T_b) = k_{0,\text{pad}} [1 + c_T \exp((T_b - T_{\text{fade}}) / \Delta T_w)]$ captures the rapid
   wear acceleration when brakes are driven past their thermal fade onset (`k_0` calibrated to real compound lives:
   organic `1.5×10⁻¹⁴ m³/(N·m)` ≈ 40–50k km passenger life, low disc wear `0.06×`; ceramic `0.9×10⁻¹⁴`, very low dust;
   semi-metallic `1.2×10⁻¹⁴`, `0.22×` disc wear; sintered/truck `0.8×10⁻¹⁴`, high heat ceiling `650 °C`; carbon-ceramic
   `0.3×10⁻¹⁴`).
2. **Thermal fade (SAE J866 edge-code friction curve) & backing-plate scoring:**
   Friction coefficient $\mu(T_b, w_{\text{wet}}, h_{\text{pad}})$ follows each compound's published cold-bite, operating
   plateau, and high-temperature resin-outgassing fade drop (organic fades above `280–350 °C`; ceramic `500 °C`; sintered
   `650 °C`). When friction material wears to `h_pad = 0` (`backing plate contact`), $\mu$ drops to steel-on-iron
   `0.18`, disc wear spikes `25×` (scoring grooves visually onto the disc!), and sound emits harsh metal-on-metal
   grinding!
3. **Disc thickness wear, warping (DTV) & surface rust:**
   - Worn disc thickness $t_{\text{disc}} < t_{\min}$ reduces thermal mass $C_{\text{th}}$ and triggers thermal cracking
     when quenched in cold puddles while glowing (`T_b > 500 °C` + `WaterSample` splash → `disc_warped` sinusoidal
     thickness variation DTV $\Delta t_{\text{DTV}}$ causing real brake-pedal pulsation and steering judder!).
   - Parking outdoors in rain forms a thin rust film (`0–15 µm`, visual orange tint on iron rotors) that scrapes off
     with higher initial friction noise over the first 2–3 stops.
   > **As built (`decisions.md` §624).** `kn_wear::Disc` cracks by its thermal stress when splashed and
   > `kn_couple_damage::DiscBrake` pulses its caliper; per-part life is `kn_wear::Lot`.
4. **Brake fluid hygroscopic ageing & boiling / vapour lock (`PLAN.md` §17.6a, `wheels-brakes.md`):**
   Glycol brake fluid (DOT 3 / DOT 4 / DOT 5.1) absorbs ambient atmospheric moisture through rubber hoses over months
   ($w_{\text{H}_2\text{O}}(t)$ approaching `3.5–4.0%` over 2–3 years per FMVSS 116), lowering its boiling point linearly
   from dry to wet (`DOT 4: 230 °C → 155 °C`; `DOT 3: 205 °C → 140 °C`). Whenever caliper fluid temperature exceeds
   $T_{\text{boil}}(w_{\text{H}_2\text{O}})$, a vapour pocket volume $V_{\text{vap}}$ forms inside `kn-net-fluid`'s
   caliper `Volume` element — massively increasing compliance so **the brake pedal goes spongy and hits the floor**
   until cooled and bled!
   > **As built (`decisions.md` §1075).** `kn_couple_damage::VapourLock` in the four calipers of machines bench 4's car, on
   > `kn_net::fluid::Master`'s two circuits: after a long pass old fluid boils with the car standing, and the next press
   > finds the floor. A `RustedPipe` bursts there with half the brakes.
5. **Rail brake blocks (UIC 541-4):** Cast-iron (`P10`, high speed-dependent $\mu(v)$ rising at low speed → strong
   stopping grab), composite `K`-blocks and `LL`-blocks (`brake_rigging` service inserts) share the exact same Archard
   wear & thermal kernel, feeding wheel-tread thermal stress in `kn-rail`.

### 2.3 Clutch facings and flywheels (`machines-drivetrain.md` §2.2)

- Consumes exact slip energy $dE_{\text{slip}} = |\tau_{\text{clutch}} \Delta\omega|\,dt$ from `kn-drivetrain`'s active-set
  clutch constraint:
  ```text
  dh_facing = k_clutch(T_face) · dE_slip / (μ_face · A_facing · N_faces)
  ```
- **Consequences:**
  - *Manual diaphragm cover:* As `h_facing` thins, diaphragm spring fingers rise, shifting the bite point higher on the
    pedal and reducing clamp force $F_{\text{clamp}}$ once past wear margin until the clutch slips under full torque. Both
    facings count, so the fingers rise by four times twice `h` (`decisions.md` §594, with the diaphragm's own curve).
  - *Self-adjusting cover (SAC):* Holds clamp force and bite point constant until the adjuster hits its end-stop, then
    drops quickly — matching `docs/catalogue/drivetrain.md`.
  - *Thermal abuse (`T_face > 320 °C` organic, `> 450 °C` cerametallic):* Resin glazing reduces $\mu$ by 25–35% and
    produces acrid clutch-smoke particles; extreme slip warps/heat-checks the flywheel face (judder on take-up).
  - *Rear-main / input-shaft seal leak:* Oil reaching the dry bell housing sets `oil_contam > 0`, dropping $\mu$ by
    40–60% and causing sticky grab/judder (`machines-drivetrain.md` §2.1).

### 2.4 Bearings, pins, bushes and slewing rings (ISO 281:2007 & Archard $PV$)

1. **Rolling bearings (`bearing_rolling`, `wheel_hub`, `slewing_ring`, gearbox/motor bearings) — ISO 281:2007:**
   From `kn-physics` joint load readout (`F_r` radial, `F_a` axial, and tilting moment `M_t` for slewing rings), compute
   equivalent dynamic bearing load $P = X F_r + Y F_a$ (ISO 281 Table 3/5 factors by bearing type and contact angle).
   Basic rating life (millions of revolutions):
   ```text
   L_10  = (C / P)^p               (p = 3 ball bearings,  p = 10/3 roller bearings)
   L_10m = a_1 · a_ISO(κ, e_c · C_u / P) · L_10
   ```
   where:
   - $a_1 = 1.0$ (90% reliability baseline; per-part deterministic Weibull life multiplier $s_w \sim \text{Weibull}(\beta=1.5)$
     seeded from part ID only if fleet stochasticity is enabled — default `1.0` for deterministic reproducibility);
   - $\kappa = \nu(T_{\text{oil}}) / \nu_1(d_m, n)$ is the real oil/grease viscosity ratio (from oil grade, temperature and
     viscosity degradation in §2.7!);
   - $e_c \in [0.05, 0.85]$ is the **ISO 281 contamination factor**, driven directly by the circuit's **ISO 4406 fluid
     cleanliness code** (e.g. `16/14/11` filtered → $e_c = 0.6$; `22/20/17` bypassed/dirty → $e_c = 0.1$, cutting life
     nearly $6\times$!) or a torn rubber boot (`ball_joint`) / dry un-greased cavity ($e_c = 0.05, \kappa = 0.1$).
   - **ISO 281:2007 Table 13 analytical $a_{\text{ISO}}$** (clamped to `[0.1, 50.0]`):
     ```text
     a_ISO = 0.1 · [ 1 − (c₁ − c₂ / κ^c₃)^e₁ · (e_c · C_u / P)^e₂ ]^(−e₃)
     ```
     (e.g. radial ball bearings: $e_1 = 0.83, e_2 = 1/3, e_3 = 9.3$; exact constants per ISO 281 §§5–8 for radial ball,
     radial roller, thrust ball, thrust roller).
   - **Palmgren–Miner life consumption:** Each step accumulates $\Delta D_{\text{brg}} = \Delta N_{\text{rev}} / (L_{10m} \cdot 10^6)$.
   - **Staged physical symptoms (no sudden magic death):**
     - $D_{\text{brg}} \in [0.80, 1.0)$: **Raceway spalling onset** — friction torque rises $1.5\text{–}3\times$, heat
       generation jumps in `kn-net-heat`, radial/tilting play grows (`0.1–0.6 mm`, detectable by rocking a wheel on a
       jack or measuring a slewing ring with a dial gauge!), and sound synthesis emits speed-proportional bearing
       rumble/whine!
     - $D_{\text{brg}} \ge 1.0$ or thermal runaway ($T_{\text{brg}} > 180\,^\circ\text{C}$ when dry): **Seizure / cage
       collapse** — joint friction locks up in `kn-physics` (smokes/breaks shaft or locks wheel!).
   **Built** (`docs/decisions.md` §690): `kn_couple_damage::WornBearing` spends a hinge's `Bearing` by its own load and
   turning and gives the joint its friction (`World::set_joint_friction`): `½ μ P d` sound, 1.5 to 3 times that spalling, the
   torque its rings slip on their seats at once seized. It warms by its drag, thins its
   film and seizes past 180 °C; `Bearing` is a tapered roller's and a slewing ring's too (`docs/decisions.md` §693). Its raceways
   spalling, the hinge has their play, `Bearing::play` (§840). A gearbox's own, on a shaft that glows without oil, is
   `kn_drivetrain::bath::Inners` (§1078).
2. **Plain bearings, pin bushes & ball joints (`bearing_plain`, `pin_joint`, `pin_lug`, `ball_joint`, `linear_guide`):**
   Archard sliding wear driven by real $P \cdot V$ contact load and sliding speed:
   ```text
   dh_bush = k_bush(g_grease, c_grit) · (F_r / (D_pin · L_bush)) · (½ D_pin |ω_rel|) · dt
   ```
   - Fresh grease (`g_grease ∈ [0, 1]`, topped up with `grease_gun` on DIN 71412 nipples) keeps $k_{\text{bush}}$ low;
     working in quarry dust/mud without greasing drives $g_{\text{grease}} \to 0$ and multiplies wear $15\times$!
   - Growing radial clearance `c_pin = c_0 + dh_bush` directly sets the joint's deadband/backlash in `kn-physics`
     (giving the audible boom/bucket **knock** of a worn excavator and loose steering feel on a worn ball joint — and
     if a ball joint wears past its socket retention lip, the stud separates!). **Built** (`docs/decisions.md` §534):
     `kn_couple_damage::WornPin` wears a hinge's `Bush` by its own load and turning and gives the joint its play
     (`World::set_joint_clearance`) once it is twice the new one. `WornStud` does the same for a ball joint and parts it where its lip
     no longer holds the pull (§693); traction bench 7's corner has one under its knuckle (§1076).
     A pin rubs by its load, `μ ½ D F_r`, three times as hard dry as greased (`World::set_joint_bearing`, §812).

3. **Rubber mounts and bushes (`mount_isolator`, `bushing_elastomer`):** **Built** for mounts (`docs/decisions.md` §1025):
   `kn_wear::RubberMount` hardens on the elastomer clock of §2.5, its stiffness by Gent's modulus of its hardness, and tears by a crack that grows
   `B T²` a cycle over a least tearing energy.

**As built** (`decisions.md` §1145): the digger's stick, bucket, rocker and link pins wear by their own load and turning, and are loose joints from then on.

### 2.5 Seals, gaskets and hose ageing (real leaks in `kn-net-fluid`)

Every elastomer seal (`O-ring`, shaft lip seal, cylinder rod/piston seal, door `seal_profile`, head gasket) and
flexible `hose` tracks an **elastomer ageing index** $A_{\text{el}} \in [0, 1]$ driven by:
1. **Arrhenius thermal-oxidative hardening:** $\dot{A}_T = k_{el} \exp(-E_a / (R T))$ (NBR/nitrile ages rapidly above
   $100\,^\circ\text{C}$; EPDM above $125\,^\circ\text{C}$; FKM/Viton holds to $200\,^\circ\text{C}$; silicone to
   $220\,^\circ\text{C}$); plus UV/ozone weathering on exposed exterior hoses/seals.
2. **Hydraulic pressure-impulse fatigue (SAE J517 / ISO 6803):** Each pressure spike above $0.85 \, p_{\text{work}}$
   consumes impulse cycles ($N_{\text{imp}} = 2 \times 10^5$ for 2SN braided, $5 \times 10^5$ for 4SH/R13 spiral at
   $1.33 \, p_{\text{work}}$), reducing residual burst pressure from $4.0 \, p_{\text{work}}$ down toward
   $1.0 \, p_{\text{work}}$!
3. **Mechanical rod scoring & hose chafing:** Dirty/pitted hydraulic cylinder rods (`c_grit` or bent rod) score lip
   seals; unclamped hoses rubbing against vibrating steel frames wear their outer cover down to the wire braid.
4. **Physical manifestation in `kn-net-fluid` (never fake):**
   - **External leaks** (weeping hose crimp, worn cylinder rod seal, water-pump weep hole, under-torqued `fitting`,
     cracked gasket): opens a real sharp-edged orifice element `Orifice { area: A_leak }` from that fluid node to
     atmosphere (`p = 0` gauge)! Leak flow $Q_{\text{leak}} = C_d A_{\text{leak}} \sqrt{2 \Delta p / \rho}$ drains the
     real reservoir, drops circuit pressure, drives dripping particles + ground oil/coolant puddle decals at that exact
     part's world position, and feeds `kn-fire` if dripping onto hot exhaust!
   - **Internal bypass leaks** (worn hydraulic cylinder piston seal, worn pump clearances, worn rotary union): opens
     a cross-port `Orifice` between cap and rod chambers (or pump pressure and tank return), causing **boom drift
     downward under load** and sluggish hydraulic speed — diagnosable with `test_gauge_kit` flow & pressure testers!
     **Built** (`docs/decisions.md` §581): `kn_wear::Seal`, `kn_couple_damage::WornSeals`. The drift needs the rod end to
     drain (a spool open to tank in the middle, a relief); with both ports shut the load sinks only until both chambers
     stand at `W / A_rod`, and holds. A rotary union's passages leak into one another as its ring seals wear
     (`kn_couple_damage::CentreJoint`, `docs/decisions.md` §1074).
   - **Catastrophic hose burst:** When $p > p_{\text{burst,res}}(A_{\text{el}})$, `A_leak` jumps instantly to
     $0.5 \, A_{\text{bore}}$, spraying a high-pressure oil mist jet (and triggering a placed hose-burst valve if fitted!).

### 2.6 Filters clogging (liquid & air — ISO 16889 & ISO 5011)

Every placed `filter` (engine oil, hydraulic return/pressure/suction, fuel + water separator, coolant) and `air_filter`
holds a swappable **service insert** (`docs/catalogue/README.md`) defined by micron rating $x$, multipass beta ratio
$\beta_x$ (ISO 16889: capture efficiency $\eta_x = 1 - 1/\beta_x$, e.g. $\beta_{10} = 200 \Rightarrow 99.5\%$ capture;
coarse $\beta_{25} = 2 \Rightarrow 50\%$), and dirt-holding capacity $M_{\text{cap}}$ (grams):

1. **Contaminant capture & exponential cake pressure drop (ISO 16889 / ISO 5011):**
   As fluid/air carrying contaminant concentration $c_{\text{in}}$ flows at rate $Q$ through the element:
   ```text
   dm_dirt / dt = η_x · c_in · Q
   Δp_filter(Q, m_dirt) = Δp_clean(Q, μ) · [ 1 + k_cake · (m_dirt / M_cap)^3.5 ]
   ```
   The cubic-plus loading curve reproduces real pleated-media filters: pressure drop stays flat for the first 70% of
   capacity, then climbs steeply as pores bridge!
2. **Real downstream consequences:**
   - **Hydraulic / engine oil filter:** Inside `kn-net-fluid`, rising filter resistance triggers the **clogging
     indicator** (visual red pop-up button / differential-pressure switch) at $\Delta p_{\text{ind}}$ (typically `1.5–2.0 bar`),
     then opens the spring-loaded **bypass valve** at $\Delta p_{\text{bypass}}$ (`2.5–3.5 bar` return, `1.0–1.5 bar`
     engine oil). Once bypassed, unfiltered dirty fluid circulates freely, driving the circuit's ISO 4406 cleanliness
     code up and accelerating bearing ($e_c$), pump and injector wear! A clogged suction strainer drops inlet pressure
     below vapour pressure → **pump cavitation**!
   - **Fuel filter & water separator:** Has no bypass — clogging starves the injection pump (engine loses power under
     load and stutters!). Water coalescing fills the clear sight bowl (`visible water line`); if not drained via the
     drain cock, water reaches the injectors and seizes them!
   - **Air filter (ISO 5011):** Dust concentration comes from `kn-terrain` / `kn-atmo` dust plumes (quarries, dry dirt
     roads, helicopter rotor wash). Rising intake restriction lowers manifold pressure in `machines-engines.md` →
     **rich fuel/air ratio → black exhaust smoke and lost power** (`PLAN.md` §21.2a)!

### 2.7 Oil and coolant degradation (`PLAN.md` §17.6a)

Each lubrication or hydraulic sump (`engine_piston` sump, `gearbox_*`, `reservoir_hydraulic`) tracks a compact 5-scalar
fluid-health state (`20 B` per sump):
- **Thermal oxidation index** $\omega_{\text{ox}} \in [0, 1]$: Arrhenius doubling every $10\,^\circ\text{C}$ above
  $90\,^\circ\text{C}$ (mineral oil base life `~2,000 h` at $65\,^\circ\text{C}$ hydraulic / `~300 h` at $105\,^\circ\text{C}$
  engine; synthetic PAO `2.5×` longer). Oxidation thickens old oil at cold start and forms varnish/sludge.
- **Mechanical viscosity shear-down** $s_{\text{vis}} \in [0, 0.35]$: High-shear pump/gear operation shears VI improvers,
  thinning hot viscosity $\nu(100\,^\circ\text{C})$ (shifting ASTM D341 Walther parameters → lowers bearing $\kappa$ and
  increases pump internal slip!).
- **Soot loading** $w_{\text{soot}}$ (`0–8%`, engine oil only, fed from `machines-engines.md` combustion soot × blow-by):
  darkens oil visibly on the dipstick / sight glass from clear amber to opaque black, and above `4%` increases abrasive
  ring/cam wear and cold viscosity!
- **Fuel / coolant dilution** $w_{\text{dil}}$ (unburnt cold-start fuel or blown head-gasket coolant emulsifying oil
  into milky-brown mayonnaise visible on the dipstick and oil cap!).
- **ISO 4406 solid particle cleanliness code** (tracked as continuous particle mass concentration $c_{\text{part}}$,
  mapped to standard `16/14/11`–`24/22/19` codes in the engineering view): fed by wear debris generated by every
  bearing, gear, pump and cylinder in that loop, and removed by every `filter` in that loop!

### 2.8 Cutting edges, bucket teeth and ground-engaging tools (hand-off to `terrain.md`)

Ground-engaging tools (`bucket`, `blade`, `plough_body`, `tine`, `disc_tool`, `ground_engaging_tool` service inserts)
receive exact normal cutting force $F_n$, sliding distance $ds = v_{\text{tool}} dt$, and soil abrasiveness + rock
fraction `PatchSample.abrasiveness` from [`terrain.md` §4](terrain.md#4-tools-in-soil-bucket-blade-ripper-plough-and-spoil-heaps):

- **Rabinowicz abrasive wear (Rabinowicz 1995, *Friction and Wear of Materials*, 2nd ed., ch. 7):**
  ```text
  dh_edge = k_abr · f_soil_quartz · (F_n / (A_edge · H_HBW)) · ds
  ```
  where $H_{\text{HBW}}$ is tooth/edge hardness (`400–500 HBW` wear plate, `550–600 HBW` hard-faced/cast alloy teeth,
  `1,200+ HV` tungsten-carbide inserts).
- **Physical effect back into `terrain.md`:** As wear rounds the leading tip radius from sharp (`r_0 = 2 mm`) to blunt
  (`r_worn = 18–25 mm`), the Terzaghi tip-bearing footprint widens proportionally, increasing plunging/cutting resistance
  by **35–60%** (`terrain.md` §4.1) and visibly shortening the tooth/cutting-edge mesh! Striking embedded bedrock at
  high impact force (`F_imp > F_tooth_u`) snaps an individual tooth off its adapter!
- **Built** (`docs/decisions.md` §581): `kn_couple_terrain::Teeth` on a bucket, blade or tine, its radius bearing on the
  ground by `kn_terrain_tool::tip`: 35 to 52 % more draft in loam and clay from 18 to 25 mm, twice the draft in dry gravel.
  A tooth snaps off on rock past `f_u W / L`
  (`Teeth::that_snap`, `Bucket::strike`, §693).

### 2.9 Electrical contacts, brushes and insulation ageing

1. **Insulation thermal ageing (Arrhenius / Montsinger, IEC 60085 & IEEE C57.91):**
   Every cable, motor winding, transformer and alternator stator has an IEC 60085 thermal class ($T_{\text{class}}$:
   PVC `70 °C`, Class A `105 °C`, B `130 °C`, F `155 °C`, H `180 °C`, silicone `200 °C`; rated life $L_0 = 20\,000\text{ h}$
   at $T_{\text{class}}$, halving per $\Delta T_{1/2} = 8\text{–}10\text{ K}$):
   ```text
   L(T) = L_0 · exp( B_ins · (1/T − 1/T_class) ),       B_ins = ln(2) · T_class · (T_class + ΔT_1/2) / ΔT_1/2
   dD_ins / dt = 1 / L(T)
   ```
   (Matching the Montsinger winding thermal ageing referenced in [`machines-electric.md`](machines-electric.md).)
   As insulation life is consumed ($D_{\text{ins}} \to 1$) or moisture enters a wet/unsealed enclosure (`IP` rating vs
   rain/wading, `PLAN.md` §17.6a), insulation resistance $R_{\text{ins}}$ drops exponentially from `> 500 MΩ` down toward
   `< 1 MΩ` (detectable with the `multimeter` 1 kV insulation tester!) → triggers `30 mA` RCDs (`breaker`) and
   eventually breaks down into a hard **phase-to-earth or turn-to-turn short** in `kn-net-dc`/`kn-net-ac` (emitting
   smoke, arc flash and tripping upstream protection!).
2. **Switching contact erosion, arcing & contact welding (Holm 1967, *Electric Contacts*, ch. 55; IEC 60947-4-1):**
   Every `relay`, `contactor`, `breaker` and `switch_power` accumulates arc erosion whenever it opens or closes under
   load current $I_{\text{sw}}$ and circuit voltage $V_{\text{sw}}$ (DC arcs sustain far longer than AC zero-crossing
   arcs!):
   ```text
   Δm_contact = k_arc · (I_sw)^1.6 · t_arc(V_sw, I_sw, is_dc)
   ```
   - Eroded contacts develop rising contact resistance $R_c$ → extra $I^2 R_c$ heating → voltage drop to loads.
   - Closing into an inrush or fault current above the device's making capacity (e.g. a stuck starter or HV contactor
     without pre-charge!) or opening above breaking capacity **welds the contacts shut** (`stuck_closed = true` in
     `kn-net-dc`/`kn-net-ac`!) — a real fault that battery management systems and operators must diagnose!
3. **Brushes (`motor_dc`, `alternator_vehicle`, `slip_ring`):** Mechanical sliding wear + electrical commutation
   sparking wears carbon brushes until spring lift-off causes intermittent open circuit and chatter.
4. **Terminals & earth straps (`E-STUD`, `E-POST`, `earthing`):** Loose or corroded terminations raise $R_c$ from
   `0.2 mΩ` to `50–500 mΩ`, causing voltage drop under cranking, localized terminal heating, and bad-earth ground-loop
   faults (`PLAN.md` §17.6a).

### 2.10 Battery, engine and drivetrain wear (hand-off to `machines*.md`)

- **Batteries ([`machines-storage.md`](machines-storage.md)):** Calendar + cycle SEI/sulfation ageing, internal
  resistance $R_0$ rise, capacity fade (SoH), cell imbalance, and thermal runaway (which feeds ignition heat into
  `kn-fire`!). Checked on foot with `diagnostic_tool` conductance battery tester or `multimeter`.
- **Engines ([`machines-engines.md`](machines-engines.md)):** Piston-ring & valve-seat wear (reduces cylinder
  compression — measured on foot with `test_gauge_kit` compression tester! — and passes oil into combustion → **blue
  exhaust smoke**), injector nozzle erosion (from coarse fuel filter → **black smoke** and rough idle), turbocharger
  seal/bearing wear, EGR coking, DPF soot loading (`PLAN.md` §21.2a).
- **Drivetrain ([`machines-drivetrain.md`](machines-drivetrain.md)):** ISO 6336 gear pitting/tooth-root bending
  fatigue, belt glazing/fraying/snapping (`belt_drive` service insert), roller-chain stretch, universal-joint needle
  bearing wear.

---

**As built (plan 1.28, `decisions.md` §353).** `kn-wear` (damage, rank 12) holds five of §2's mechanisms, each a
small state with a `tick`-style call: `Pad` (Archard, k(T) = k₀[1 + c_T e^((T − T_fade)/ΔT_w)], friction fading
linearly to its hot value over 150 K above `fade`, 0.18 on the backing plate once the lining is gone; `Pad::organic`
k₀ 1.5 × 10⁻¹⁴, c_T 0.05, ΔT_w 25 K, fade 300 °C, μ 0.40 → 0.30), `Bearing` (radial ball bearings only: ISO 281
L₁₀ and a_ISO from κ, e_c and C_u/P, damage by revolutions over L₁₀ₘ, spalling from 0.8 and seized at 1),
`Bush` (pressure × sliding, a dry joint ×15, clearance grows by the depth), `Edge` (Rabinowicz with a quartz
fraction, the tip rounding from sharp to blunt) and `Insulation` (IEC 60085 Arrhenius life from the class, halving
every 10 K, consumed fraction D, resistance 500 MΩ × (1/500)^D, breakdown at D = 1). Tests WR-01, 03, 04, 07, 09 and
15. Discs' wear, their scoring and flash rust and the other pad compounds are `decisions.md`
§693's (`Pad::{ceramic, semi_metallic, sintered, scrapes}`, `Disc::{stand_wet, scrape}`); carbon-ceramic ones and rail blocks (`kn-rail`'s) are not here.

**As built, part 3 (`decisions.md` §354).** `kn-wear` also holds `BrakeFluid` (FMVSS 116 dry and wet points, water
approaching 4 % with τ = 1.158 years so new fluid holds 3.7 % at three years), `Hose` (an Arrhenius elastomer clock
shared with insulation, 10,000 h at the compound's limit; impulse life N(p) = N_imp (1.33 p_w / p)^5 above 0.85 p_w;
burst pressure 4 p_w falling to p_w with the worse of age and fatigue; a 0.05 mm² crimp weep past age 0.8 and half
the bore once burst), `Filter` (β capture, Darcy clean drop times 1 + k (m/M)^3.5 with k from the terminal drop, a
bypass that caps the drop and passes the rest unfiltered), `Contact` (Holm's I^1.6 per operation over the rated
endurance, ×3 on an inductive load, 5 → 100 mΩ, a weld above four times the rating), `Clutch` (Archard in energy
form, a diaphragm cover's margin or a self-adjusting cover's range, ×4 finger travel at the bite point, glazing past
320 °C to 70 % friction, oil taking friction off one for one up to 60 %) and `Oil` (rule-of-ten oxidation, Walther
viscosity, shear to 35 % off the hot viscosity, oxidation and soot thickening). Tests WR-02, 05, 06, 08, 11 and 12
check the laws; the fluid network's orifices, vapour pocket and bypass flow come with `kn-couple-damage`.

**As built, part 4 (`decisions.md` §355).** `kn-couple-damage` (couple, rank 21) puts three of them into the
networks. `Leak` gives each hose an `Orifice` from its line to the atmosphere, counts a spike once at its peak when
the line falls back under 0.85 p_w, bursts it above its residual pressure and sizes the orifice to the hose's hole.
`VapourLock` turns a caliper fluid's superheat into a pocket (sensible heat over water's latent heat, capped by the
water held, at its Clausius–Clapeyron pressure from the fluid's own boiling point) that `Volume::set_vapour` holds
until pressure condenses it. `RelayWear` erodes a relay's contacts on each closing (read on the first step that
carries it) and opening, sets the relay's contact resistance and welds it shut past the making capacity. The networks
gained `Orifice::set_area`, `Volume::set_vapour` and `Relay::set_contact`/`weld`. WR-02, WR-05 and WR-08 pass in the
networks; the filter's bypass path, the clutch's torque limit and the oil's viscosity reach their crates with
`kn-fault` and the machines' own steps.

## 3. Corrosion and weathering (`kn-corrosion`)

Corrosion and weathering are slow physical processes driven by `kn-weather` (humidity, temperature, rain, winter road
salt) and `kn-water-surface` (seawater immersion); wind-borne coastal salt spray comes from weather (`weather.md` §1), kept ultra-cheap (`< 0.05 ms` for 100k parts).

### 3.1 Atmospheric & marine corrosivity (ISO 9223:2012 & ISO 9224:2012)

Each exposed vehicle/structure updates an environmental corrosivity index `r_corr` (µm/year for bare carbon steel) at
**0.01 Hz** (every 100 s sim time) from local weather and water state:

| Exposure condition | ISO 9223 class | Bare carbon steel `r_corr` (µm/yr) | Time exponent $B$ (ISO 9224) | Bare Al (`6061` / `5083`) pitting factor |
| --- | --- | --- | --- | --- |
| Dry indoor workshop (`RH < 60%`) | **C1** | `1.0` | `0.523` | `0.02×` / `0.01×` |
| Temperate dry outdoor (`RH < 80%`) | **C2** | `15` | `0.523` | `0.05×` / `0.02×` |
| Rain / wet inland (`RH ≥ 80%`, time-of-wetness active) | **C3** | `40` | `0.523` | `0.10×` / `0.04×` |
| Coastal spray (`< 500 m` from sea) or winter salted road | **C4** | `65` | `0.523` | `0.25×` / `0.08×` |
| Direct seawater splash / bilge / unwashed road-salt mud | **C5 / CX** | `150–350` | `0.523` | `0.60×` / `0.15×` |

### 3.2 Protective finish barrier & physical consequences

1. **Coating barrier life (`docs/catalogue/README.md` finishes):**
   Intact paint / powder coat / e-coat blocks steel corrosion (`0.02×` underfilm crawl) until **mechanically chipped or
   scratched** by gravel abrasion, impact dents (`DeformCage` strain > 0.02), or UV/weathering chalking over years.
   Hot-dip galvanising (`85 µm` zinc) protects steel sacrificially at zinc's own ISO 9223 rate for the class (C5
   6.3 µm/yr) until zinc is locally depleted; stainless `1.4404` resists seawater while `1.4301` pits slowly in C5
   chloride; bare steel rusts immediately when wet.
2. **ISO 9224 power-law wall loss (exact closed-form across time skips!):**
   For cumulative equivalent wet-exposure age $t_{\text{eff}}$ (years):
   ```text
   d_corr(t_eff) = r_ref · (t_eff)^0.523         (exact analytical update for any Δt from 100 s to 10 years!)
   ```
   Every `0.05 mm` of accumulated wall thinning updates the part's structural `Section` thickness in `kn-structure`
   (thinning an old steel `tube` brake pipe until it bursts under hard braking, or rusting through a neglected frame
   rail / panel sill!), increases fastener breakaway torque (`seized rusty bolts` requiring penetrating oil / breaker
   bar in the workshop), seizes unused valves/caliper pistons, and raises bare electrical terminal/earth resistance!
3. **Galvanic corrosion:** Dissimilar metals in contact (e.g. carbon steel bolt in aluminium hull plate without
   isolator) immersed in saltwater (`C5/CX`) multiply anodic metal loss by `4×` (ASTM G82 galvanic series).
4. **Dirt, mud, soot & UV weathering:** Each exterior panel/part carries cheap `u8` surface-layer weights
   `(dust, mud, salt_crust, exhaust_soot, paint_fade)` updated at `0.1 Hz` from terrain dust/mud splash, exhaust soot
   plume direction (`PLAN.md` §21.2a), and solar UV — driving layered PBR roughness/albedo in the renderer and washed off
   by rain or a workshop pressure washer!

**As built (plan 1.28, `decisions.md` §352).** `kn-corrosion` (damage, rank 12): `Class` C1–CX with the table's
first-year steel losses (C5 at 150 µm, CX at 350), a `Layer` that grows ISO 9224's power law by equivalent age, and a
`Surface` of a metal (carbon steel, or aluminium 6061 or 5083 at the table's share) under a finish (bare; paint at 2 %
until chipped; a zinc coat at zinc's own ISO 9223 rate, with the steel untouched until it is gone), four times faster as
the anode of a galvanic pair wet with salt (C5, CX). A live `tick` and `advance_calendar(elapsed, segments)` with one
class a segment give the same wall, WR-10 and WR-14 within 1e-6. Zinc has its own ISO 9224 exponent, B = 0.813
(`decisions.md` §443).
Section thinning and rusted pipes are the coupling's (`kn_couple_damage::{RustedMember, RustedPipe}`, `decisions.md` §581);
a corroded or loose terminal is `kn_couple_damage::Terminal` (§693);
rusted bolts that seize, oil that
frees them and shanks that twist off are `kn_couple_damage::RustedBolt` (`decisions.md` §731). The air's class comes from ISO 9223's
dose-response (`kn_corrosion::Air`) at the weather's own warmth and damp with the sea wind's salt
(`kn_couple_weather::open_air`), and what lies on a surface, dust, mud, salt and soot, washed by rain and splashed by the road, with its
paint fading in the sun, is `kn_corrosion::Grime` (§730).

**As built** (`decisions.md` §1149): rust fills a sliding fit (`RustedFit`): a caliper's piston sticks, a safety valve does not lift, a wheel nut holds until it is
soaked.

---

## 4. Zero hidden health bars: real faults, diagnostics and workshop repair (`PLAN.md` §23)

### 4.1 The zero-health-bar invariant

No part in Kinetic has an abstract `hp: f32` or `condition: 0..100%` number that causes scripted random breakdowns.
Every single fault is a **real physical state variable** on a placed module, connection, or service insert:

| Real physical state | Where it lives | How it shows in the world | How it is diagnosed on foot (`tools.md`) | How it is fixed |
| --- | --- | --- | --- | --- |
| Blown fuse filament | `fuse` module (`kn-net-dc/ac`) | Visible melted link inside coloured housing; circuit dead | `multimeter` continuity / voltage across fuse | Pull & plug spare `fuse` |
| Corroded / loose earth strap | `earthing` / `E-STUD` (`kn-net-dc`) | Green/white crust, slow cranking, hot lug | `multimeter` voltage-drop test under load | Undo, clean, re-torque with `wrench_set` |
| Degraded motor/cable insulation | `cable` / `motor_*` (`kn-wear`) | Nuisance RCD trips; ozone/smoke on breakdown | `multimeter` 1 kV insulation tester (`MΩ`) | Replace `cable` or `motor_*` module |
| Weeping hydraulic hose / seal | `hose` / `cylinder_hydraulic` (`kn-net-fluid`) | Visible oil drips at fitting/rod; oil puddle; slow/drifting boom | Visual + `test_gauge_kit` pressure & flow tester | Replace `hose` or cylinder seal kit; top up oil |
| Clogged oil/fuel/air filter | `filter` / `air_filter` **service insert** | Red clogging indicator; bypass dirty oil; black exhaust smoke / power loss | Visual indicator / `test_gauge_kit` Δp or fuel pressure | Swap filter element insert with strap wrench |
| Worn brake pads / boiled fluid | `brake_caliper` **service insert** / `master_cylinder` | Squeal/grinding; scored disc; spongy floor pedal | Visual through caliper window; disc thickness gauge; fluid temp/test | Swap pad insert; replace scored disc; flush & bleed |
| Spalled wheel/boom bearing | `bearing_rolling` / `wheel_hub` / `slewing_ring` | Speed-linked whine/rumble; hot hub; play when rocked | Jack wheel & rock; IR thermometer; dial gauge | Pull & press new bearing / hub module |
| Worn pin bush / ball joint | `pin_joint` / `ball_joint` | Audible clunk/knock; loose steering | Pry bar play check (`wrench_set`) | Grease with `grease_gun`; swap bush/joint |
| Fatigue crack on crane boom | `girder_fabricated` weld hot-spot | Visible dark crack line at weld toe; creaking under lift | Visual inspection with `torch` (or eng. view stress) | Cut/weld repair or weld fish-plate / replace boom section |
| Bent frame / dented panel / cracked glass | `DeformCage` / `kn-structure` / `glazing` | Physically bent/dented/spiderwebbed; jammed door; steering pull | Visual; alignment / runout check | Beat/fill panel, replace panel/glass/arm module |

### 4.2 The workshop loop (`PLAN.md` §5.3b, §12.3, §23)

1. **Inspect & diagnose (on foot or in the builder/bench):** Walk around with `torch`, `multimeter`, `clamp meter`,
   `test_gauge_kit`, `diagnostic_tool` (OBD/J1939), `tyre_tools`, `wrench_set`, and `jack`. In the plain-game default
   layer, pointing at a visibly faulty part or opening the workshop clipboard translates physical symptoms into plain
   language ("Front left brake pad worn to metal — replace pads & disc"); in the engineering layer, full measured
   numbers appear (mΩ, bar, L/min, µm, ISO 4406 code, remaining $L_{10m}$ hours, Miner $D$).
2. **Modular repair (`PLAN.md` §18.1a):** Unbolt and swap any damaged module (`alternator`, `radiator`, `hose`,
   `brake_disc`, `glazing`, `panel_skin`, `boom_section`) with a new or salvaged module whose interfaces match — or
   weld a structural crack / fish-plate directly on steel frames.
3. **Service inserts (`docs/catalogue/README.md`):** Every wearing consumable (brake pads/shoes/rail blocks, clutch
   driven plate, filter elements, belts, spark/glow plugs, bulbs, wiper blades, pantograph strips, bucket teeth/edges,
   mower knives, spray tips, shear bolts, fuses) is **both selectable on its parent's card in the builder** (changing
   real friction, wear rate, filtration $\beta_x$, or shear-bolt rating!) **and swappable on foot** as an inventory item
   without disassembling its parent module!
4. **Quick full service (`PLAN.md` §5.3b, §12.1):** At an owned workshop bay, a "Quick Service" button executes the
   **exact same physical operations** automatically in one step (draining & refilling degraded oil/coolant/brake fluid,
   swapping worn service inserts below their service threshold, greasing all nipples, inflating tyres, billing exact
   parts & fluid cost in career) — **never a vehicle respawn!** Structural bends, dents and broken modules remain
   explicitly listed for repair or replacement so quick service keeps upkeep fun without erasing real crashes.

**As built (plan 1.28, `decisions.md` §356).** `kn-fault` (damage, rank 13) holds §4.1's table as code with no
health number anywhere: an `Inspect` trait that each part's own state answers (a pad's lining left, a fluid's water,
a filter's drop at rated flow against its terminal drop, a bush's clearance, a bearing's life used, a contact's or an
insulation's resistance, rust lost, a crack's ratio), each `Fault` naming the `Tool` families that find it, what they
read and its `Fix`. `inspect` shows only what the tools in hand find; `quick_service` runs each part's `Service`
(swap an insert past its threshold, drain and refill, grease every joint) and lists every fault left, which it never
touches. Thresholds: pads at three quarters of the lining, brake fluid at 3 % water, oil at its drain interval, 3 %
soot or a 25 % move of its 100 °C viscosity, a filter at its terminal drop, a joint dry below a quarter of its grease
and knocking at twice its new clearance, a contact past 50 mΩ, insulation under IEC 60364-6's 1 MΩ, rust past 1 µm.
`kn-couple-damage`'s `FuseSlot` makes a network fuse a service insert. WR-13 passes at the module level with a cracked
weld standing in for the bent wing until panels deform (1.27); the bay, its tools in the hand and billing come with
the game.

---

## 5. Data layout, validation cases (`WR-01` to `WR-15`) and edge cases

### 5.1 Compact SoA memory footprint

All wear, corrosion and fault records live in flat dense `Vec`s indexed by `PartId` / `ConnId` / `InsertId`:
- `BrakeWearState`: `48 B` (`pad_mm`, `disc_mm`, `dtv_um`, `rust_um`, `fluid_water_frac`, `compound_id`, accumulators)
- `BearingWearState`: `40 B` (`damage_d`, `rev_accum`, `grease_frac`, `clearance_mm`, `spall_level`, `bearing_spec_id`)
- `SealHoseWearState`: `32 B` (`age_idx`, `impulse_damage`, `chafe_frac`, `leak_area_m2`, `burst_res_pa`)
- `FilterWearState`: `32 B` (`dirt_g`, `water_ml`, `beta_spec_id`, `bypass_open`, `indicator_tripped`)
- `FluidHealthState`: `24 B` per sump (`ox_idx`, `shear_loss`, `soot_frac`, `dil_frac`, `part_conc_mg_l`)
- `ElecWearState`: `32 B` (`ins_damage`, `r_ins_ohm`, `contact_erosion`, `r_contact_ohm`, `welded_flag`)
- `CorrosionState`: `20 B` per structural/body/tube part (`finish_kind`, `chip_frac`, `zinc_um`, `loss_mm`, `t_eff_yr`, `dirt_layers: [u8; 4]`)
- **Total RAM for 100,000 parts:** `~3.2 MB` (corrosion on 100k parts = `2.0 MB`; active wear items ~15k = `0.6 MB`; fault
  event index = `0.6 MB`).

### 5.2 Validation table (`WR-01` to `WR-15`)

| ID | Test case | Inputs | Hand / published reference | Tolerance | Tier |
| --- | --- | --- | --- | --- | --- |
| **WR-01** | Brake pad Archard wear & fade curve (SAE J866) | Organic front pad ($A = 50\text{ cm}^2$, $k = 1.5\times 10^{-14}\text{ m}^3/(\text{N}\cdot\text{m})$, $\mu = 0.40$) absorbing $101.3\text{ kJ}$ single stop at $200\,^\circ\text{C}$ and $450\,^\circ\text{C}$ | Archard (1953): single $200\,^\circ\text{C}$ stop wears $dV = 3.80\text{ mm}^3 \Rightarrow dh = 0.760\,\mu\text{m}$; at $450\,^\circ\text{C}$ $\mu$ fades per SAE J866 curve and wear rate increases sharply | `0.5%` on $dh$; exact fade band | **CI** |
| **WR-02** | Brake fluid moisture ageing & vapour lock | DOT 4 fluid dry (`230 °C`) vs 3-yr wet (`3.7%` water, `155 °C`) heated to `175 °C` during Alpine descent | FMVSS 116: dry fluid stays solid liquid (firm pedal); wet fluid boils at `155 °C`, forming vapour pocket in `kn-net-fluid` and dropping caliper clamp pressure | `±2 °C` boil point; exact vapour-lock drop | **CI** |
| **WR-03** | Rolling bearing ISO 281 $L_{10}$ & $L_{10m}$ contamination sensitivity | Deep-groove `6208` ball bearing ($C = 32.5\text{ kN}$, $C_u = 1.40\text{ kN}$, $p = 3$), $P = 6.5\text{ kN}$, $1500\text{ rpm}$, $\kappa = 1.0$, clean ($e_c = 0.6$) vs dirty bypassed oil ($e_c = 0.1$) | ISO 281:2007: $L_{10} = 125.0\text{ Mrev}$ ($1388.9\text{ h}$); clean $a_{\text{ISO}} = 3.435 \Rightarrow L_{10m} = 4771\text{ h}$; dirty $a_{\text{ISO}} = 0.592 \Rightarrow L_{10m} = 823\text{ h}$ | `0.5%` | **CI** |
| **WR-04** | Plain pin-bush Archard wear & clearance knock | `90×90 mm` bronze excavator boom bush under $80\text{ kN}$ radial oscillation, greased vs ungreased dusty | Archard $PV$: ungreased dusty wear rate `≥ 10×` greased; clearance `c_pin` grows linearly with sliding work and injects real backlash in `kn-physics` | `1%` vs analytical $PV$ integral | **CI** |
| **WR-05** | Hose ageing, weep leak & burst in `kn-net-fluid` | `2SN DN12` hydraulic hose ($p_{\text{work}} = 275\text{ bar}$, $p_{\text{burst}} = 1100\text{ bar}$): (a) aged crimp weep `A_leak = 0.05 mm²` at $150\text{ bar}$; (b) impulse-fatigued hose pressured to $p_{\text{burst,res}}$ | (a) Orifice leak matches $C_d A \sqrt{2\Delta p/\rho}$ and drains reservoir exactly; (b) bursts within `1%` of $p_{\text{burst,res}}$ and drops line pressure immediately | `0.5%` flow & burst pressure | **CI** |
| **WR-06** | Liquid & air filter clogging & bypass cascade (ISO 16889 / 5011) | Oil filter ($\beta_{10} = 200$, $M_{\text{cap}} = 20\text{ g}$, $\Delta p_{\text{bypass}} = 2.5\text{ bar}$) fed dirt; air filter loaded with dust on running diesel | Oil Δp follows cake curve, opens bypass at `2.5 bar`, ISO 4406 particle count jumps and cuts downstream bearing $L_{10m}$; clogged air filter raises diesel black smoke | `1%` on Δp & bypass threshold | **CI** |
| **WR-07** | Insulation Arrhenius ageing & RCD / short fault (IEC 60085) | Class B ($130\,^\circ\text{C}$, $L_0 = 20\,000\text{ h}$, $\Delta T_{1/2} = 10\text{ K}$) winding held at $150\,^\circ\text{C}$ | IEC 60085, **Arrhenius form** (named because the halving rule gives `0.25×` at +20 K where Arrhenius gives `0.2583×`; both are "the standard"): $B = 11\,545.2\text{ K}$, $L(150\,^\circ\text{C}) = 5\,167\text{ h}$ (`0.2583×` rated); $R_{\text{ins}}$ drops monotonically until detectable by 1 kV tester and RCD trips | `0.2%` on $L(T)$ | **CI** |
| **WR-08** | Electrical contact arc erosion & high-inrush weld (Holm) | `12 V` `40 A` relay switching `30 A` inductive load vs `250 A` dead short | Contact resistance $R_c$ rises with Holm $\int I^{1.6} dt$ cycles; `250 A` closing inrush welds contact shut (`stuck_closed`) in `kn-net-dc` | `1%` erosion; exact weld state | **CI** |
| **WR-09** | Bucket tooth Rabinowicz wear & terrain cutting resistance | `20 t` excavator bucket teeth (`500 HBW`) digging sharp quarry gravel vs soft loam (`terrain.md` §4) | Quarry gravel wears tooth tip `≥ 5×` faster than loam; blunted tooth raises McKyes/Terzaghi plunging force by `35–60%`; swapping tooth insert restores baseline force | `2%` vs analytical Rabinowicz | **CI** |
| **WR-10** | ISO 9224 atmospheric & coastal steel corrosion + time skip | Bare carbon steel plate in ISO 9223 C4 (`65 µm/yr`) and C5 marine (`150 µm/yr`) over 10 simulated years (live ticks vs single 10-yr time skip) | ISO 9224 ($B = 0.523$): `216.7 µm/face` (C4) and `500.1 µm/face` (C5); time skip matches incremental ticks bit-for-bit within `0.1%`; `Section` thickness & burst strength drop accordingly | `0.1%` vs ISO 9224 & time-skip parity | **CI** |
| **WR-11** | Clutch facing Archard wear, bite-point shift & oil contamination | `280 mm` organic manual clutch absorbing `200` hill-start slips + oil seal leak (`oil_contam = 0.5`) | Facing thins per slip energy, shifting manual pedal bite point (while SAC cover holds); oil leak cuts $\tau_{\text{cap}}$ by `40–60%` | `1%` wear & torque drop | **CI** |
| **WR-12** | Oil oxidation, viscosity shear & soot degradation | Diesel sump run at $115\,^\circ\text{C}$ with `4%` soot vs normal $90\,^\circ\text{C}$ | Oxidation doubles per `10 °C`; hot viscosity shifts per ASTM D341; dipstick colour & Chen–Flynn friction increase visibly | `1%` oxidation; `3%` viscosity | **CI** |
| **WR-13** | End-to-end workshop fault-finding & Quick Service invariant | Pickup with 4 injected real faults (blown fuse, weeping brake hose, clogged fuel filter, worn pads) | Every fault diagnosed solely with placed tools (`multimeter`, `test_gauge_kit`, visual); Quick Service swaps wear inserts & fluids without resetting an unrelated bent wing | Exact physical state parity (zero respawn) | **Gate** |
| **WR-14** | Seasonal corrosion time skip by segments | Bare carbon steel, 10 years alternating half-years of ISO 9223 C3 and C4 | Skip by `(duration, rate)` segments at equivalent age equals live 100 s ticks (179.52 µm); a mean-rate skip (175.05 µm) is rejected | `1e-6` relative | **CI** |
| **WR-15** | Pad life on a mixed drive | Organic front pads at the WR-01 coefficients, 40 % urban / 35 % rural / 25 % motorway (research: 188 kJ/km at the brakes, 33 kJ/km a front pad) | 30,000–70,000 km to the 9 mm limit (research prototype: 36,400 km at $k = 1.5\times10^{-14}$, 60,700 km at $0.9\times10^{-14}$; the real-pad band is service data reproduced from memory: verify) | in band | **CI** |

### 5.3 Edge cases

- **Multi-year time skips (`PLAN.md` §12.3, §17.6a):** Sleeping 24 hours or skipping a winter season must never run
  millions of 1 Hz wear ticks. Every calendar process (ISO 9224 corrosion, elastomer/insulation Arrhenius ageing at
  ambient $T$, brake-fluid moisture absorption, tyre NHTSA permeation, battery self-discharge in `machines-storage.md`)
  exposes an exact closed-form `advance_calendar(dt_secs, env_segments)` method, costing `< 1 ms` for a 1-year skip.
  `env_segments` is a list of `(duration, rate)` segments (for corrosion: one a season or weather regime), integrated
  segment by segment by **equivalent age**, not a mean-rate summary: ISO 9224's power law with a changing rate is
  path-dependent. Over 10 years of alternating half-years in C3 and C4, live 100 s ticks give 179.52 µm, one skip at
  the mean rate 175.05 µm (−2.5 %), and a skip a season at a time by equivalent age 179.52 µm, exact (research,
  `docs/research/prevalidate-damage-wear.md` §2.5). WR-10's parity holds only in the segment form.
- **Zero-load / parked division guards:** Bearing $L_{10}$ with $P = 0$, filter Δp with $Q = 0$, and Arrhenius at
  $T < 150\text{ K}$ clamp denominators safely with zero NaN or infinity.
- **Wrong service insert fitted on foot (`docs/catalogue/README.md`):** Fitting a `30 A` fuse into a `10 A` cable
  circuit lets the cable melt and short instead of blowing the fuse; fitting a coarse `25 µm` fuel filter on a
  common-rail diesel passes abrasive grit and erodes the injectors; fitting a Class `10.9` bolt into a `torque_limiter`
  shear-bolt slot shifts release torque upward so the gearbox breaks first — all emerge naturally with zero special-case
  scripting! **As built** (decision §1170): the wire that melts behind the wrong fuse, `kn_net_dc::Insulated`.

---

## 6. References

- Archard, J. F. (1953). Contact and rubbing of flat surfaces. *Journal of Applied Physics*, 24(8), 981–988. DOI `10.1063/1.1721448`.
- ASTM D341-20. *Standard Practice for Viscosity-Temperature Equations and Charts for Liquid Petroleum or Hydrocarbon Products*.
- ASTM G82-98 (2021). *Standard Guide for Development and Use of a Galvanic Series for Predicting Galvanic Corrosion Performance*.
- FMVSS No. 116 (49 CFR §571.116). *Motor Vehicle Brake Fluids* (DOT 3, DOT 4, DOT 5.1 dry and wet equilibrium reflux boiling points).
- Holm, R. (1967). *Electric Contacts: Theory and Application* (4th ed.). Springer. ISBN `978-3-662-06690-4`.
- IEC 60085:2007 (*Electrical insulation — Thermal evaluation and designation*) & IEC 60947-4-1 (*Low-voltage switchgear — Contactors and motor-starters*).
- IEEE Std C57.91-2011. *IEEE Guide for Loading Mineral-Oil-Immersed Transformers* (Arrhenius thermal ageing).
- ISO 281:2007. *Rolling bearings — Dynamic load ratings and rating life*. ISO.
- ISO 4406:2021 (*Hydraulic fluid power — Fluids — Method for coding the level of contamination by solid particles*), ISO 5011:2020 (*Inlet air cleaning equipment*), ISO 6803 (*Rubber or plastics hoses — Hydraulic-pressure impulse test*), ISO 16889:2022 (*Hydraulic fluid power — Filters — Multi-pass method*).
- ISO 9223:2012 (*Corrosion of metals and alloys — Corrosivity of atmospheres*) & ISO 9224:2012 (*Guiding values for the corrosivity categories*).
- Lim, S. C., & Ashby, M. F. (1987). Wear-mechanism maps. *Acta Metallurgica*, 35(1), 1–24.
- Rabinowicz, E. (1995). *Friction and Wear of Materials* (2nd ed.). Wiley. ISBN `978-0-471-83084-9`.
- SAE J517 (*Hydraulic Hose*) & SAE J866 (*Friction Coefficient Identification System for Brake Linings*).
- UIC 541-4:2010. *Brakes — Brakes with Composite Brake Blocks — General Conditions for Certification*. International Union of Railways.

---

## Pre-validation (2026-12-12)

Corrections from `docs/research/prevalidate-damage-wear.md` (§5.4, items 16–17), applied here: `advance_calendar`
takes `(duration, rate)` segments integrated by equivalent age, not a mean-rate summary (§5.3; WR-14); the 1 Hz commit
is spread over 60 frames by id, and idle parts skip the 240 Hz accumulators (§1). The research also confirmed WR-01,
WR-03, WR-07 and WR-10's hand values and that Archard pads at these coefficients last 36,000–61,000 km on a mixed
drive (WR-15). WR-07 now names the Arrhenius form. Cost figures from the research are estimates.

