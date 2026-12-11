# Pre-validation: terrain and soil (digging), Phase 1c

Research agent report, 2026-12-11. Read-only review of `docs/design/terrain.md` (with `consistency.md`, `lod*.md`,
`world*.md`, `weather*.md`, `tracks.md`, `tyres.md`), `docs/PLAN.md` §5.3, §17, §17.6a, §20, §25, `docs/fidelity.md`,
`docs/decisions.md` §12–§25, `SYNTHESIS.md`, `spikes/reduced/RESULTS.md`, `contact-model.md`, and the core crates
(`kn-physics`, `kn-constraint`, `kn-couple`), read only. No product code was touched and nothing was built.

Prototypes are in `prevalidate-terrain-digging/` (each runs in under 1 minute with
`env -u HOME nice -n 10 /usr/bin/python3 <file>`; its output is saved beside it as `<file>.out`):

| File | What it does |
|---|---|
| `p1_cutting.py`, `p1b_search.py` | Reece/McKyes/McKyes–Ali cutting force exactly as `terrain.md` §4.1 writes it: closed-form limits, the fast β search, a chisel and plough check against ASABE D497 draft data, a 1.2 m bucket sweep against ISO 6015-class machine forces, cost per call |
| `p2_pile.py` | A bucket dump and a truck dump relaxing to repose on 0.125 m cells with an exact integer ledger: the design's scheme against a proposed one |
| `p3_exchange.py` | One heightfield + particle exchange step: swept cut, bank→bucket ledger, parcels poured and deposited, quantisation, and a DEM comparison |
| `p4_coupling.py` | 1-DOF couplings at 240 Hz: the soil normal row (design against an elastoplastic row) and a hydraulic stall against a hardening cut |
| `p5_costs.py` | The cost and memory model behind the tables below |

**Every number in this report is an estimate.** Python timings are scaled to Rust by operation counts, and NumPy's
vectorised loops are used as a cross-check (they ran at 30–46 ns per relaxation cell-pass, the same order as the
scalar Rust estimate). None of it was measured in the real code.

---

## Verdict

The chosen representation is right and should be built: a layered heightfield with sparse 0.125 m fine patches, a lazy
loose-soil overlay and ballistic soil parcels, with no DEM. Digging is cheap. One excavator's terrain work is about
0.2–0.4 ms a frame, and the design's terrain-only budgets are within 1–2× of my estimates. The LOD design was 10–40×
too optimistic; the terrain design repeats that mistake only in its **"Total Sim" columns**:
- T1 (one excavator) assumes ≤ 2 ms for the whole simulation, but the measured core puts an excavator-scale machine at
  2–3 ms before any soil.
- T2 (100 vehicles in mud) and T6 (36 machines) assume ≤ 8 ms, but 100 pickups on rigid ground measure 100–112 ms a
  frame today.

The prototypes found three correctness faults that would make digging feel wrong:
1. The swept-cut rule removes only **63 %** of the soil a bucket sweeps (a geometric decay, `1 − 1/e`).
2. Bank stored in whole millimetres makes a slow or fine cut remove **nothing**.
3. The tangent-stiffness soil row **floats** a load above firm clay, and under a sudden load it commits **2.7×** the
   energy-bound sinkage as a permanent rut.

The relaxation as specified takes **7 s** of game time to settle one bucket dump and **46 s** for a truck load. The
fixes are small: 40 µm bank units with a remainder carry, a swept-volume cut, an elastoplastic row, and a half-excess
relaxation. With them, the prototypes conserve mass exactly, settle a bucket dump in 1.2 s at the right angle, and
stall the hydraulics at relief without chatter, within 0.34 mm of a fine-step reference.

The fidelity gaps against the signed contract are:
- an uncited bucket-fill law;
- no record of what fill material was placed;
- no water in trenches beyond 255 mm puddles (no seepage, no pumps);
- no trench support (shoring);
- no Proctor moisture effect on compaction;
- tipping modelled as orifice flow;
- far vehicles that ignore soft ground;
- ruts that heal only near the player.

---

## 1. Cost

### 1.1 Terrain-only cost per 60 fps frame (4 steps at 240 Hz + one 60 Hz relaxation tick of 2 passes)

From `p5_costs.py`. The unit costs are operation counts on one M4 performance core, cross-checked against p1–p3. The
"parallel" column splits by patch over an effective 5× of the M4's 4 P + 6 E cores, and only where the design's
phases 3 and 4 make writes disjoint.

| Scenario | What is counted | Single-thread | Patch-parallel | Design budget (avg / worst) |
|---|---|---|---|---|
| **Excavator digging a trench** | β solve 1.5–2.5 µs, ~12 swept cells, 3 heel/side + 18 track-station queries, ~150 live parcels while pouring, spoil heap ~1,000 active cells (8-kind ledger), caving on ~40 face cells | **0.44–0.81 ms** | **0.20–0.40 ms** | T1 0.6 / 1.5 ✔ |
| **Dozer pushing a berm** | 4 m blade (~64 swept cells), 20 track stations, the pile ahead and the windrows as ~3,000 active loose cells | 1.13–2.01 ms | **0.41–0.80 ms** | T3 0.8 / 1.8 (≈ at budget) |
| **Dump truck tipping 18 m³** (transient, 4–8 s) | ~300 live parcels, a 25 t heap of ~5,000 active cells (one kind) | 0.73–1.07 ms | **0.25–0.43 ms** | in T6 only |
| **100 vehicles making ruts** | 400 `PatchQuery` at 1.0–2.5 µs, 400 `PatchCommit` at 1.5–3 µs, 8–20k fresh berm cells | 5.8–11.2 ms | **1.16–2.24 ms** | T2 2.0 / 3.5 (low half passes) |
| … plus 400 tyre models (traction's cost, not terrain's) | `tyres.md` 0.4 µs/wheel | 0.64–0.96 ms | 0.13–0.19 ms | — |

**Where the design's own estimates are low** (1–5×, not 10–40×):
- `PatchQuery` is 0.5 µs in the design (§7.2) and **1.0–2.5 µs** here. Each of 9 samples pays:
  - a Morton-directory binary search (about 12 compares) and a cache miss on the first touch of a patch;
  - a bilinear read;
  - a loose height summed over 8 kinds at 4 corners (about 130 operations), unless a height cache is kept;
  - an `exp`/`pow` blend for moisture and frost.
- The β search is ~1.2 µs in the design and **1.5–2.5 µs** with hoisted trigonometry (3.6–6.2 µs without hoisting).
- T2's 60 Hz berm relaxation is 0.40 ms in the design and **1–3 ms single-thread** here (0.6 ms patch-parallel)
  for 8–20k active cells. It is several times that if every cell pays the 8-kind split. Keep a "kinds present"
  fast path and an active-cell set.
- The bucket cut pass is 12–25 µs in the design and ~4 µs here: the design is conservative there.

### 1.2 Whole-simulation context: where the 10–40× mistake is

Measured core (decisions §25, round 10, ×1, ten threads):
- 100 pickup-scale vehicles on rigid ground: **100–112 ms a frame** (~1 ms per 150-body vehicle).
- Scene E's excavator-scale hydraulics: **0.26 ms a network step**, about 1 ms a frame.
- Scene A: **13 ms a frame**.

| Design row | Design "Total Sim avg / worst" | Estimate from measured core + this report |
|---|---|---|
| T1, 1 excavator | ≤ 2.0 / 4.0 ms | **2.3–3.6 ms**: physics 1–2 + network ~1 + terrain 0.2–0.6 |
| T2, 100 vehicles in mud | ≤ 8.0 / 12.0 ms | **~100 ms** at full detail; reachable only with LOD |
| T6, everything at once (36 machines) | ≤ 8.0 / 12.0 ms | **40–60 ms** at full detail today; needs LOD and the stage-1 core work |

PLAN §25 already says the fleet scenes are proven at the end of Phase 1 with LOD on. The terrain design should split
each scene's budget into **terrain-only** (gate for 1c) and **total** (gate at the end of Phase 1 with LOD on), and it
should not claim totals the core cannot reach.

### 1.3 Memory per km² and streaming

| Layer | Per km² (dense where touched) | Notes |
|---|---|---|
| Macro LOD0, 2 m, 8 B/cell | **1.9 MiB** | 4 × 4 km resident = 32 MB; design's ~105 MB macro total checks out |
| Fine patch, design, 16 B/cell | **977 MiB** | `original_mm` is a RAM cache; not saved |
| Fine patch, proposed, ~19–27 B/cell | 1.16–1.65 GiB | adds the puddle byte (`consistency.md`) and a fill layer (§2.3 below) |
| Loose ledger, design `[u32; 8]`, 32 B/cell | **1.95 GiB** | the most expensive layer |
| Loose, proposed 4-kind block palette | ~0.98 GiB | most blocks hold 1–2 kinds |
| **Ploughed field, design** (fine + loose for every furrow slice) | **2.9 GiB** | a 50 ha farm = 1.5 GB if resident |
| Ploughed field, proposed (tilled = bank at κ = 0, parametric furrows) | ~1.16 GiB or less | furrows drawn from (direction, spacing, depth) per field |
| 256 m resident ring (0.206 km²) fully deformed | design **603 MiB**, proposed 441 MiB | worst case; typical < 20 MiB |
| Working sets | 100 m trench + spoil ~2–6 MiB; T2 72 MiB | agree with the design |

**Streaming:** at 40 m/s with a 256 m ring, a mover meets 1,280 new patches a second.
- If all are deformed (a quarry or a farm), decoding them costs 13–38 ms of one core per second, which fits on an
  efficiency core.
- At a realistic 0.5–5 % deformed, it is 0.06–1.9 ms a second.
- Macro tiles cost ~0.3 MiB/s.
- Saving a 100 m trench at 45–120 KB is plausible.

Streaming has one determinism hazard; see §3.

---

## 2. Fidelity

### 2.1 Cutting forces on a bucket edge (`p1_cutting.py`)

- **The equation is right.** The design's §4.1 factors reproduce the exact limits to **2e-11**: Rankine passive
  (`N_γ = K_p/2`, `N_c = 2√K_p`, `β* = 45° − φ/2`) and Coulomb passive with wall friction δ = 0–20°, φ = 10–40°.
- **The fast β search** (16-point bracket plus 16 golden-section steps) agrees with a 20,000-point scan to **5e-5**
  for rake α ≤ 100°. It is wrong by up to **35 %** for α ≥ 110° on narrow tools in low-φ mud. There the planar wedge
  is outside its validity: a bucket dragged on its back is a bearing and sliding problem, not a cut. In 41 of 336
  cases the minimum sat on the edge of the β interval (low rakes, as Chi and Kushwaha noted for 45°). A test must
  cover both.
- **Against field data (ASABE D497, a standard built from field measurements; coefficients as I recall them from
  D497.4, check the current edition):**
  - Chisel tine, 5 cm wide, rake 50°, 8 km/h. With cohesion 8–14 kPa, McKyes–Ali is within ASABE's ±50 % at
    0.15–0.25 m depth (ratio 0.55–1.02). It under-predicts by 2–3× at 0.10 m and in coarse soil.
  - Cohesion is the dominant unknown: from c = 2 to 20 kPa, the ratio to ASABE goes from 0.28 to 1.56.
  - A mouldboard share alone gives 0.45–0.58 of ASABE. The model omits the mouldboard's soil–steel friction and the
    landside, so it must add them before a ±15 % plough test can pass.
- **The original soil-bin tables were not retrievable.** The McKyes & Ali (1977) and Godwin & Spoor (1977) tables
  are in scanned PDFs (see Sources). The implementing agent should obtain them for the design's ±15 % tests #7 and #8.
- **A 1.2 m bucket (20 t class) against ISO 6015-class ratings.** Published spec sheets give bucket digging force
  ~130–160 kN and arm force ~95–115 kN for this class. At rake 45° and 0.5 m/s, the design's default soils
  give draft H of:

  | Soil | d = 0.30 m | d = 0.50 m | d = 0.70 m |
  |---|---|---|---|
  | Sand | 4.7 kN | 13.7 kN | 29 kN |
  | Loam | 8.6 kN | 19.6 kN | 36 kN |
  | Clay (c 28 kPa) | 25 kN | 51 kN | 85 kN |
  | Wong heavy clay 25 % MC | 58 kN | **116 kN (stalls the arm)** | 192 kN |
  | 40 % MC mud | 15 kN | 29 kN | 47 kN |

  Rake matters a lot: in loam at d = 0.3 m, H goes from 8 kN at 30° to 23 kN at 90° and 62 kN at 110°. **So in
  ordinary soil, the edge-cutting force alone never stalls a 20 t excavator.** A real machine stalls from the
  filling bucket, from heaped payload, from tooth penetration in hard ground, and in firm or frozen clay. The
  design's bucket-fill surcharge `q_fill = γ h (f − 0.6)²` is attributed to Blouin et al. (2001), a review, and the
  formula is not in it as far as I can tell. **The feel of a hard dig rests on an uncited formula.** Replace it with
  the surcharge of the soil actually accumulated ahead of the lip, taken from the ledger: the "accumulated soil"
  term of Hemami's and Luengo et al.'s excavation models, and the surcharge-accumulation modification of the FEE for
  wide blades. Add a tooth-tip bearing term (Terzaghi on the tooth area, already in the design as "tip plunging").
- **Depth varies across the lip** on an uneven face. Sum the FEE per cell strip with each strip's own depth: the
  γd² term is nonlinear, so the mean depth underestimates the force. Use the sloped-surface FEE (Wagner 2025, arXiv
  2505.19330, derives it for a blade in sloped terrain) when the bank ahead is not level, as on a trench face.

### 2.2 Soil failure, angle of repose and spoil piles (`p2_pile.py`)

| Load | Scheme | Passes | Game time at 1 / 2 passes a tick | Axial / diagonal slope (target 35°) | Mass |
|---|---|---|---|---|---|
| 1.2 m³ bucket | design (LINK_SHARE 1/16) | 444 | **7.4 s** / 3.7 s | 35.3° / 34.0° | exact |
| 1.2 m³ bucket | one threshold for axial and diagonal links (a common slip) | 373 | 6.2 / 3.1 s | 33.5° / **26.7°** | exact |
| 1.2 m³ bucket | **proposed: half the largest excess, split by excess** | **70** | **1.2 / 0.6 s** | 35.2° / 34.1° | exact |
| 18 m³ truck | design | 2,747 | **45.8 s** / 22.9 s | 35.4° / 34.0° | exact |
| 18 m³ truck | proposed | 446 | 7.4 / 3.7 s | 35.2° / 34.0° | exact |

- The design's relaxation reaches the right angle and conserves mass exactly, but a heap visibly "melts" for
  seconds to most of a minute. Use the half-excess transfer at 2 passes per 60 Hz tick with an **active-cell set**,
  so a settled heap costs nothing.
- The diagonal threshold must use the true √2 run, or diagonal flanks lie at 27°.
- Both schemes keep exact 4-fold mirror symmetry and integer mass.
- **Gaps in this area:**
  - **Static and dynamic repose angles.** Real heaps slump in pulses between θ_start and θ_stop, 2–5° apart.
  - **Clods.** Excavated firm clay stands at 45–60°+ as interlocking clods. The design gives loose soil zero
    cohesion and only lowers the angle with moisture.
  - **Trench support.** Culmann caving (design §4.3) is right for unsupported walls but ignores structures. A trench
    box or shoring must stop a collapse and carry Rankine active pressure. This is central to the owner's
    construction focus (PLAN §23) and is missing.

### 2.3 Compaction and bulking

- **Bulking emerges correctly from the ledger.** A cut moves bank volume into ticks at ρ_bank, and loose height is
  ticks over ρ_loose, so swell = ρ_bank/ρ_loose: loam 1.25, sand 1.12 and gravel 1.12, matching Peurifoy's handbook
  ranges. Clay 1.25 is low; published values are 1.30–1.40.
- **What was placed is lost.** When loose soil consolidates "back into `bank_mm`", its kind is lost: the cell's kind
  comes from the strata palette by depth below the original surface. A compacted gravel road over clay becomes clay.
  **Add a per-cell fill layer** (kind, plus top and base). Placed and compacted material keeps its kind.
- **Proctor is missing.** Compaction depends strongly on moisture: there is an optimum moisture content (Proctor
  1933; ASTM D698). Clay wetter than optimum "pumps" and cannot be compacted. The design's `p_consolidate = 200 kPa`
  threshold ignores this.
- **Tillage costs too much memory.** Tillage stores every furrow slice in the loose ledger; see §1.3 for the cost.
  Treat tilled soil as bank at κ = 0 with swelled height, the same as the design's ripper already does.

### 2.4 Moisture, mud and frozen ground

- The model is good: Wong Table 2.3 anchors for mud by moisture, Green–Ampt-style infiltration, the Stefan frost
  front, and spring thaw over a frozen base.
- **Gap: the frozen-strength formula has no exact source.** `c_frozen = c + k_ice θ_ice ΔT^0.6` is attributed to
  Andersland & Ladanyi 2004 ch. 3 with no equation number. Cite the exact strength–temperature relation used, for
  example the power law in temperature depression they present, or derive k_ice from their data.
- **Gap: ruts heal only near the player.** Rut healing is fed at 1 Hz only to active patches, so ruts heal only
  near the player. The owner's decision (`terrain.md` §10.2 Q5) implies healing everywhere. Apply an elapsed-time
  healing catch-up when a patch loads, from the region's last-update step and the weather history integral. This is
  deterministic.

### 2.5 Sinkage under tracks and tyres (Bekker–Wong; `p4_coupling.py` part a)

A 0.3 × 0.3 m pad, 240 Hz:

| Soil (Wong T2.3) | Load | Static Bekker | Design row, ramped load | Design row, sudden load | Elastoplastic row, ramped | Elastoplastic row, sudden |
|---|---|---|---|---|---|---|
| LETE sand, n 0.79 | 218 kPa | 16.3 mm | 16.3 mm ✔ | **92.9 mm** (energy bound 34 mm) | 16.7 mm | 26.4 mm |
| Heavy clay 25 % MC, n 0.13 | 218 kPa | ≈ 0 | **−1.8 mm: floats above the surface** | **−14.8 mm** | 10.9 mm = elastic p/k_u | 10.9 mm |
| Sandy loam 22 % MC, n 0.20 | 16 kPa | 3.2 mm | 3.2 mm ✔ | 9.2 mm (bound 7.9) | 3.8 mm | 7.8 mm |

The energy bound is the plastic sinkage at which a suddenly applied load's work equals the work of yielding:
`z_s (n + 1)^(1/n)`.

- **The design's compliant row is unsound for real soils.** It takes its stiffness from the Bekker tangent
  `A dp/dz`, which is singular at z → 0 for n < 1 and zero for n > 1, clamps it at a 60 Hz ceiling, and commits z_u
  once a step.
  - The clamp makes the linearised force inconsistent with the curve, and the load is **pushed out of firm clay**.
    Wong's own table has n = 0.10–0.25 for clays and mud.
  - Under a sudden load the dynamic overshoot is committed as a **permanent rut 2.7× the energy bound**.
- **Use one elastoplastic row** for every ground contact: an elastic part `k_u A` (Wong's unloading–reloading law)
  in series with a **one-sided yield cap** `λ ≤ A p_virgin(z) h` (capped by Terzaghi). It needs no tangent of the
  Bekker curve. It matches the static answer to 2 % plus the elastic part, stays within the energy bound under a
  step load, never rises above the surface, and settles to sub-micron motion. It is the same row type as the
  cutting row, so plan §5.3's "digging and driving use the same model" holds literally.
- The reload parameters `k_0` and `A_u` are given as ranges for all soils. Elastic deflection p/k_u dominates on
  stiff soils (10.9 mm on firm clay at 218 kPa), so they need per-soil cited values (Wong's
  repetitive-loading data).

### 2.6 Water in trenches

- **The gap.** Terrain caps puddles at 255 mm (`consistency.md`). `kn-water-surface` owns "open water", but nothing
  says it can host a basin dug during play. A 2.5 m trench below the water table should:
  - fill by seepage (Darcy/Dupuit inflow through the walls and floor at `K_sat`) and by runoff;
  - soften and cave its walls (buoyant unit weight, loss of suction);
  - **be pumped out by a placed pump whose suction hose sits in the water** (`kn-net-fluid`). That is a
    construction-heart task (PLAN §23).
- **Add a "dug basin" water body.** Its volume comes from the heightfield's hypsometry (level from volume). It is
  fed by seepage, rain and runoff. It exposes a fluid port that a placed suction hose can draw from.

### 2.7 Other fidelity gaps against `fidelity.md`

- **"Far away is simpler, never different."** LOD vehicles read Macro LOD0 only (`lod-systems.md`), so a far truck
  in a soaked field never bogs. Give the reduced model lumped terramechanics from the macro cell's soil and moisture
  (Bekker rolling resistance and a bogging threshold). Ruts may be skipped, but the answer may not differ.
- **"Grip from a constant."** `PatchSample` hands tyres `rigid_mu_dry` and `rigid_mu_wet` constants. Give surface
  texture (macro and micro texture depth) plus the water and ice film instead, and let the tyre model own μ.
- **Tipping a dump body** is not orifice flow. Beverloo is for a bucket mouth. A tipper's load slides out as a mass
  once the body angle exceeds the load–steel friction angle, and its CoM shift drives the real rollover hazard of
  tipping on a slope. Add a sliding-load model for bodies.
- **Blade carry is a lumped prism** outside the heightfield. Nothing else can drive on it, see it or collide with
  it. Keep the pile as loose cells in front of the blade, and compute the blade's surcharge from the cells in its
  failure wedge.

---

## 3. Determinism and stability

| Concern | Status | What to do |
|---|---|---|
| Integer ledger, sorted Morton directory, Jacobi gather in fixed order, parcels in id order, `libm` everywhere | ✔ designed right | — |
| **Slow cuts quantised to nothing** (`p3_exchange.py`) | ✘ bank in whole mm: 0 % removed at 0.02 m/s and at 0.005 m/s | Bank in **40 µm units** (i32, ±86 km): one unit of one cell is exactly 625 mm³, so it weighs exactly ρ ticks. Carry the sub-unit remainder per (tool, cell) in a sorted container. Result: 92–98 % at 0.005–0.02 m/s; the rest is the lip still inside its last cell. |
| **Swept-cut rule loses soil** | ✘ removing `f × remaining depth` each step leaves `∏(1 − f) → e⁻¹ = 36.8 %` behind, and the result depends on the step size (75 % at 2 steps a cell, 63 % at 100) | Per cell and stroke, record the depth at first contact D₀ and the swept fraction F; remove `(F_new − F_old) D₀` (the exact swept volume) |
| A commit or cut spanning patch borders | implicit | Split every cut and commit per patch before the phase 3 sort |
| **Async streaming** | ✘ hazard: if a vehicle reaches a patch before its async load completes, the result depends on I/O timing, so runs and thread counts can differ | Keep an always-resident per-region "deformed patch" index. The step that needs a patch **blocks** until it is loaded. Prefetch radius ≥ v_max × lead time. Test with randomised I/O delays |
| Jitter at rest | design row: none, but it floats on firm clay; elastoplastic row: < 0.3 µm peak-to-peak with light material damping | The test bound should be < 1 µm peak-to-peak after 1 s, and no rise above the surface |
| Parked-vehicle creep | elastoplastic yield cap: no plastic flow below yield, so no creep | Commit only when p > p_u |
| Heap dithering | threshold plus integer floor: converges and stops (all runs settled) | Active set empties when settled |
| Tunnelling: bodies through terrain | ✔ cells as solid prisms (§6.2.3) | Keep |
| **Tunnelling: thin soil over bedrock** | ✘ design stiffens by `1/(1 − min(z/H, 0.98)²)`, at most 25×, so a heavy outrigger pad on 5 cm of soil can still sink into rock | Bedrock (and paved slabs outside work sites) as a **rigid heightfield contact** for every body, tools included |
| Fast tools | ✔ a swept quad per step is mm-scale (2 m/s × 4.2 ms = 8 mm), well under a cell | — |

---

## 4. Coupling to the core and the hydraulics (`p4_coupling.py` part b)

- **The present coupling works for a stall.** `kn-couple` gives each joint a drive line (effort and damping), and
  the network is solved implicitly for its step. A cylinder (120 mm bore, 180 L/min, 343 bar relief) pushed a 3 t
  equivalent mass into a cut hardening from 60 to 450 kN, with the world solving the drive line and a **one-sided
  bounded soil row** together. Results:
  - It stalled within **0.34 mm** of a 10 µs reference and at the same time (1.48 s against 1.50 s).
  - Pressure held at **relief + override, 358 bar**, with no velocity reversals.
  - The pump's whole flow went over the relief: **103 kW** of heat into the oil, which the oil-temperature model
    must receive.

  A hard dig really stalls the hydraulics, and the engine then lugs through the pump's torque, emergently.
- **The core needs a one-sided bounded row.** `kn-constraint`'s `Kind::Bounded { max }` is two-sided (`|λ| ≤ max`,
  joint friction). The design calls its cutting row "identical to existing `Kind::Bounded`", but that is wrong: a
  two-sided row would resist pulling the bucket *out* of the cut with the full cutting force. The row must be
  `λ ∈ [0, P_max h]`. `consistency.md`'s planned `ExternalRow { Bounded, Unilateral, Compliant, Crush }` should
  include a **compliant + one-sided bounded** kind, which serves both the cut and the elastoplastic ground row.
- **The vertical force V** is to be applied scaled by the realised fraction `λ/(P_max h)`. Make it a **dependent
  row** tied to λ_H by the FEE ratio, as friction is tied to the normal in a Gauss-Seidel sweep, so it never acts
  explicitly on a stalled bucket.
- **Soil in the bucket.** `World::set_mass` (`kn-physics/src/world/edit.rs`) takes only a diagonal principal
  inertia about the link's existing frame, and sets `self.lone.resident = false`. Called every step for a bucket,
  that would **invalidate the packed loose-body state every step**; check what it costs before relying on it. The
  planned `set_body_payload(body, mass, com, inertia)` (`consistency.md`) is the right hook. It must:
  - carry a CoM offset and a full inertia tensor;
  - leave the packed solver alone;
  - apply the design's momentum impulse `−Δm v`.
- **Ordering:** cutting and commits once per 240 Hz step and impulse caps rescaled on substep splits (design §6.4).
  This is right.

---

## 5. Representation choice, confirmed

- **Option D stays.** The prototype's DEM step needed 87–273 explicit substeps per 240 Hz step for 2 cm grains and
  8–25 for 10 cm clods. A bucket of 2 cm grains (~2×10⁵) costs seconds a frame. Even 5,000 clods solved as rigid
  bodies in the packed solver (scene H's rate) would be ~4 ms a frame per excavator. That rejects Option C and any
  "active particles at the bucket" layer for the simulation.
- **Particles only for the look.** Falling streams are the design's ballistic parcels: 320 live in a bucket pour,
  about 8 µs a step, and exact to the tick. Any finer particles are render-only f32 debris that never feed back
  (`SYNTHESIS.md`: no GPU in the core).
- **Prior art.** Holz et al.'s hybrid heightfield and particle soil (VRIPHYS 2009; later CM Labs work) is the
  published precedent for real-time earthmoving. Its particles live in a coarser real-time solver than ours must be.
  Our determinism and 240 Hz rate push the tool-side physics into analytic FEE + ledger, as the design does.

---

## 6. Recommendations

### 6.1 Exactly what to build

1. **Storage.**
   - Fine patch with bank in **40 µm i32 units**, plus compaction, moisture/frost, snow, strata id, a puddle byte
     and a **fill layer** (kind, top and base).
   - Loose overlay with a **≤ 4-kind palette per block** and a per-cell height cache.
   - Tilled soil kept as bank at κ = 0, and furrows drawn parametrically per field.
2. **One elastoplastic ground row** for tyres, tracks, feet, pads, bucket heels and *any* rigid body on soil: `k_u A`
   in series with the one-sided cap `A min(p_virgin(z), q_u) h`. Bedrock and protected paving become a rigid
   heightfield contact.
3. **One cutting row** per tool, one-sided (`λ ∈ [0, P_max h]`), with V as a dependent row. P_max comes from the FEE:
   - summed over cell strips, each with its own depth;
   - with surcharge from the actual loose mass ahead of the lip;
   - with the sloped-surface variant on faces;
   - with tooth-tip bearing;
   - with no FEE for rakes over 100°.
4. **Swept-volume cut** with D₀ per stroke and a remainder carry.
5. **Relaxation:** half-excess, true √2 diagonals, 2 passes per 60 Hz tick, an active-cell set, and optionally
   θ_start/θ_stop hysteresis.
6. **Bodies that tip** (dump bodies): a sliding-load model with a moving CoM, then parcels.
7. **Water:** dug basins with seepage, rain and runoff, and a fluid port for pumps.
8. **Streaming:** block on any patch the step needs, a resident deformed-patch index, and healing catch-up on load.
9. **LOD:** lumped terramechanics for far vehicles.

### 6.2 Order

1. **Core hooks first** (PLAN §25 and `consistency.md` already put them at the start of 1c): the compliant +
   one-sided bounded row, the dependent row, and `set_body_payload` that leaves the packed solver alone.
2. `kn-terrain-soil`: ledger and units, Bekker/Reece and the elastoplastic law, Janosi–Hanamoto and Wong shear,
   Terzaghi, Culmann. Hand-value tests.
3. `kn-terrain-world`: patches, directory, loose palette, relaxation, caving, save and load, and the determinism hash.
   Bench: bucket and truck dumps.
4. `kn-terrain-tool`: FEE + search, swept cut, bucket ledger, pour and parcels, fill surcharge.
   `kn-couple-terrain`: the cutting rows. **Bench 3 (an excavator with real hydraulics digging a trench)** is the
   first playable proof.
5. Contact seam: `PatchQuery` and `PatchCommit`, multi-pass, ruts and berms. Benches 1–2. T2 terrain-only.
6. Blade (cells, not a prism), dump bodies, trench support.
7. Moisture, frost, snow, basins and pumps, streaming, LOD bake, healing catch-up. T5.
8. Ripper and plough (with the tractor work in PLAN §23).

### 6.3 Acceptance tests (proposed tolerances)

| # | Test | Bound |
|---|---|---|
| A1 | FEE against Rankine and Coulomb passive, φ 0–45°, δ 0–φ | ≤ 1e-9 relative (prototype: 2e-11) |
| A2 | Fast β search against a dense scan, α 15–100°, w 0.03 m–∞, d 0.02–0.7 m, all soils | ≤ 1e-4 relative; edge minima covered |
| A3 | McKyes & Ali (1977) narrow-blade data; Godwin & Spoor (1977) | ≤ 15 % (obtain the tables) |
| A4 | Chisel and plough against ASABE D497 at stated soil strength | inside the standard's ±50 % / ±40 % |
| A5 | One cut pass at 0.002–2 m/s removes the swept volume | within 1 %, and independent of step size |
| A6 | Ledger through cut → bucket → parcel → ground → relax → consolidate | exactly 0 ticks |
| A7 | 1.2 m³ dump settles; 25 t dump settles | ≤ 1.5 s and ≤ 8 s; axial and diagonal flank within ±1.5° of θ |
| A8 | Pad on every Wong Table 2.3 soil, ramped and step load | ramped: Bekker within 2 % plus p/k_u; step: ≤ energy bound plus p/k_u; never above the surface; < 1 µm peak-to-peak after 1 s |
| A9 | Hydraulic stall against a hardening cut | within 1 mm of a 10 µs reference; p = relief + override ± 1 bar; no reversals; relief heat = p Q |
| A10 | 30 t outrigger on 5 cm of loam over bedrock | penetrates bedrock by ≤ 1 mm |
| A11 | Culmann H_c and caving with rain; no caving behind a trench box | closed form 1e-6; event-based |
| A12 | Determinism 1 vs 10 threads, including streaming with random I/O delays | identical hash |
| A13 | Unit micro-benchmarks before the scenes | query ≤ 2.5 µs, commit ≤ 3 µs, β ≤ 2.5 µs, relax ≤ 0.25 µs per cell-pass (8-kind) |
| A14 | 20 t excavator in Wong 25 % MC clay stalls the arm by d ≈ 0.5 m, and never in loose sand at d ≤ 0.5 m with an empty bucket | event-based (prototype: 116 kN at 0.5 m against ~100 kN arm force) |

### 6.4 Corrections to the design documents

`terrain.md` unless stated:

1. **§7.2 budgets.** Split each scene into terrain-only (1c gate) and total. Move T2's and T6's totals to the
   whole-core gate at the end of Phase 1 with LOD on (PLAN §25). Re-derive T1's total from measured core numbers
   (2.3–3.6 ms estimated, against ≤ 2.0).
2. **§7.2 breakdown.** `PatchQuery` is 1.0–2.5 µs, not 0.5. Berm relaxation is 1–3 ms single-thread for 8–20k active
   cells, not 0.40 ms. State the active-cell set and the kinds-present fast path as requirements.
3. **§4.1.** β search is ~1.5–2.5 µs with hoisted trig, not 1.2. It is valid for α ≤ 100°; beyond that, use bearing
   and sliding. Sum over cell strips with their own depths. Add the sloped-surface FEE.
4. **§4.2 A.** Replace "cut incrementally proportional to `f_area`" with the swept-volume rule (D₀ and F). Replace
   `q_fill = γ h (f − 0.6)²` with surcharge from the ledger's accumulated soil (cited model). Add a dump-body
   sliding-load model, distinct from Beverloo.
5. **§2.4.** `bank_mm` becomes bank in 40 µm units (exact ρ ticks per unit), with the remainder carried by the tool.
   Add the fill layer. Use a loose palette instead of `[u32; 8]`. Add the puddle byte (already in `consistency.md`)
   to the layout table.
6. **§3.7 and §4.2 D.** Tilled soil stays bank at κ = 0 (not the loose ledger). Furrows are parametric per field.
   Add Proctor moisture dependence to consolidation.
7. **§3.1 and §6.2.2.** Replace the tangent-stiffness compliant row with the elastoplastic row (`k_u A` in series
   with a one-sided yield cap). Make bedrock and protected paving rigid contacts, not a 25× stiffening.
8. **§6.2.1.** "Identical to existing `Kind::Bounded`" is wrong: that row is two-sided. Require a one-sided
   bounded kind and a dependent V row.
9. **§6.3.** Name `set_body_payload` (CoM offset, full inertia, no packed-solver invalidation), not `set_mass`.
10. **§4.3.**
    - LINK_SHARE 1/16 → half-excess transfer with true √2 diagonals, 2 passes per 60 Hz tick.
    - Add θ_start/θ_stop hysteresis and a clod-cohesion term.
    - Caving must see rigid supports (trench boxes).
11. **§3.6.**
    - Cite the frozen-strength equation exactly.
    - Rut healing catches up on load (elapsed weather integral), so ruts heal everywhere, not only near the player.
    - Per-soil cited `k_0` and `A_u`.
12. **§2.5.** Streaming must not change results: a resident deformed-patch index, the step blocks on missing
    patches, and a randomised-I/O determinism test.
13. **§5.1.** Replace `rigid_mu_dry` and `rigid_mu_wet` with surface texture plus water and ice film (fidelity:
    "grip from a constant"). The tyre owns μ.
14. **§10.2 Q3 and `air-water.md`.** Name the owner of water in dug basins above 255 mm, with seepage and a fluid
    port for pumps.
15. **`lod-systems.md`.** Far vehicles get lumped terramechanics from the macro soil state ("far away is simpler,
    never different").
16. **§3.5.** Clay's default c = 28 kPa against Wong's 68.95 kPa anchor at 25 % MC: say which state the default is.
    Raise clay swell toward the published 1.30–1.40.

---

## Sources

- Reece, A. R. (1964). The fundamental equation of earth-moving mechanics. *Proc. IMechE* 179(3F).
- McKyes, E. (1985). *Soil Cutting and Tillage*. Elsevier. McKyes, E. & Ali, O. S. (1977). The cutting of soil by
  narrow blades. *J. Terramechanics* 14(2), 43–58.
- Godwin, R. J. & Spoor, G. (1977). Soil failure with narrow tines. *J. Agric. Eng. Res.* 22(3).
- Swick, W. C. & Perumpral, J. V. (1988). A model for predicting soil–tool interaction. *J. Terramechanics* 25(1).
- Wong, J. Y. (2008). *Theory of Ground Vehicles*, 4th ed., Wiley (Table 2.3; §2.4 repetitive loading).
- Bekker, M. G. (1969). *Introduction to Terrain-Vehicle Systems*. Univ. of Michigan Press.
- Terzaghi, K. (1943). *Theoretical Soil Mechanics*; Vesić, A. S. (1973), *J. SMFD ASCE* 99(SM1).
- Andersland, O. B. & Ladanyi, B. (2004). *Frozen Ground Engineering*, 2nd ed.
- Proctor, R. R. (1933). Fundamental principles of soil compaction. *Engineering News-Record* 111; ASTM D698.
- ASABE D497 (Agricultural Machinery Management Data), draft coefficients for chisel and mouldboard ploughs.
- ISO 6015, Earth-moving machinery — hydraulic excavators — methods of determining tool forces; ISO 7451.
- Peurifoy, R. L. et al. (2006). *Construction Planning, Equipment, and Methods* (swell factors).
- Musgrave, F. K., Kolb, C. E. & Mace, R. S. (1989). The synthesis and rendering of eroded fractal terrains.
  *SIGGRAPH*; Sumner, O'Brien & Hodgins (1999), *Computer Graphics Forum* 18(1).
- Holz, D., Beer, T. & Kuhlen, T. (2009). Soil deformation models for real-time simulation: a hybrid approach.
  *VRIPHYS*.
- Hemami, A. (1994) and Luengo, O., Singh, S. & Cannon, H. (1998), excavation resistance models with accumulated
  soil (IROS 1998); Blouin, Hemami & Lipsett (2001), review, *J. Aerospace Eng.* 14(3).
- Beverloo, Leniger & van de Velde (1961), *Chem. Eng. Sci.* 15.
- Web sources consulted (search 2026-12-11):
  - [McKyes & Ali 1977 abstract](https://ui.adsabs.harvard.edu/abs/1977JTerr..14...43M/abstract)
  - [Review of models for narrow tillage tools](https://www.researchgate.net/publication/267952113_Review_of_Models_for_Predicting_Performance_of_Narrow_Tillage_Tool)
  - [Ijioma 1986, NIJOTECH 10(1)](https://www.nijotech.com/index.php/nijotech/article/download/394/354/773) (tables
    scanned, not extracted)
  - [Chi & Kushwaha, CSBE 31(2)](https://library.csbe-scgab.ca/docs/journal/31/31_2_135_ocr.pdf)
  - [Horizontal plate length, sandy soil](https://www.researchgate.net/publication/350952437_Effect_of_Horizontal_Plate_Length_on_Cutting_Resistance_of_Blade_Under_Different_Cutting_Depths_in_a_Sandy_Soil)
  - [Missouri S&T thesis, FEM blade–formation](https://scholarsmine.mst.edu/cgi/viewcontent.cgi?article=6133&context=masters_theses)
  - [Wagner 2025, FEE derivation for sloped terrain](https://arxiv.org/pdf/2505.19330) (compressed, not extracted)
  - [Surcharge accumulation, wide blades (2017)](https://www.sciencedirect.com/science/article/abs/pii/S0167198717302039)
  - [Unilorin thesis, inclined chisel](https://api-uilspace.unilorin.edu.ng/server/api/core/bitstreams/d52bbc1e-2b3b-4f8c-8a0c-a85af62c976e/content)
  - [McGill thesis, injection tools in a soil bin](https://www.nlc-bnc.ca/obj/s4/f2/dsk1/tape3/PQDD_0018/MQ53212.pdf)
  - [Iowa State thesis, DEM soil–tool](https://dr.lib.iastate.edu/server/api/core/bitstreams/2cb16439-b0e0-4efe-ac79-13a48fe4aa16/content)
  - [Söhne/McKyes/Perumpral for a duckfoot tool](https://www.preprints.org/manuscript/202510.1614)
  - [Wheel-loader excavation force estimation](https://arxiv.org/pdf/2506.22579)

Clean room: every equation and figure here is from the published sources above. No game's code, data or constants
were used, and no code was copied. The prototypes are original, standard-library Python plus NumPy (BSD).
