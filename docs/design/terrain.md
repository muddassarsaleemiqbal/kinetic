# Terrain and terramechanics design

Design specification for Kinetic's terrain, soil mechanics, earthmoving tools, and soft-ground contact core (Phase 1c;
plan sections 5.3, 12.4, 17.6, 17.6a, 17.7, 20.2 and 23).

**Hardware target:** Apple M4 Mac mini (10 CPU cores: 4 performance, 6 efficiency; 16 GB unified memory), 60 fps
(16.7 ms frame) with the simulation stepped at 240 Hz (4 steps per frame), total game memory under 6 GB.

**Clean-room rule:** Every equation and material table below comes from published terramechanics, geotechnical and
agricultural engineering literature. Nothing is derived from any other game.

---

## 1. Audit of the legacy `kn-soil` crate

The previous game's soil crate (`crates/kn-soil` in the legacy repo) implemented a clean, well-tested dig-site
excavation kernel. Before designing the rebuild's terrain core, each part is classified as keep/extend or drop/replace:

| Legacy module | Verdict | What to keep or extend | What to drop or replace |
| --- | --- | --- | --- |
| `mass.rs` (`SoilMass`) | **Keep & compact** | Exact integer mass conservation ledger across bank, loose soil, buckets and relaxation; proportional deterministic `take()`. | Fixed `[u64; 4]` for 4 kinds (32 B/cell). Replace with `u32` counts in 625 µg ticks under a **≤ 4-kind palette per loose block** (most blocks hold 1–2 kinds), covering 8 soil kinds with exact integer conservation on 0.125 m cells (§2.4). |
| `soil.rs`, `soil/table.rs` | **Extend** | Validated bank/loose densities, swell, cohesion, friction, soil–steel `δ`/`c_a`, angle of repose, grain size. | Only 4 dry static kinds (`Sand`, `Clay`, `Gravel`, `Loam`), no moisture, frost, snow, peat, compaction, or Bekker/Janosi parameters. |
| `cutting.rs` | **Keep & extend** | Reece's Fundamental Earthmoving Equation with McKyes's planar wedge and McKyes–Ali side crescents (verified to 1e-9 against Rankine/Coulomb). | Static-only force (missing Swick–Perumpral speed/inertia term `ρ v² d N_a`, Godwin–Spoor critical depth for narrow rippers, bucket heel/side bearing, and fast warm-started β search: 129 trig evaluations per call is 5× slower than needed). |
| `bearing.rs` | **Keep & wire** | Terzaghi–Prandtl–Reissner–Vesić bearing capacity `q_u`. | Never connected to bucket backs, outrigger pads, or soft-ground deep-shear caps; add rectangular shape factors (`s_c, s_q, s_γ`). |
| `stability.rs` | **Keep & extend** | Exact closed-form Culmann planar-wedge height `H*(L)` and Terzaghi critical height `H_c` without iteration or cancellation. | Static dry strength only; feed moisture- and frost-adjusted `(c, φ, γ)` into `Face`. |
| `discharge.rs`, `bucket.rs` | **Keep & extend** | ISO 7451 struck + 1:1 heaped capacity; Beverloo rectangular/circular granular flow. | No dynamic CoM/inertia shift inside the bucket, no wet-clay adhesion/clumping resistance, and instantaneous ground teleport on pour (replace with conserved ballistic `SoilParcel`s). |
| `site/loose.rs`, `site/relax.rs` | **Keep & extend** | Lazy sparse allocation of loose-soil tiles (empty tiles cost zero) and order-independent Jacobi passes preserving exact bit symmetry. | Hard-coded single bounded `Site` (max 4096×4096, ±1 km elevation, walled edges, single global `Strata`). |
| `site/cut.rs` | **Replace** | Basic swept-edge concept and bedrock clamp. | Lumpy whole-cell-centre cutting (force spikes at 240 Hz), explicit force-only `CutReport` with no solver damping/constraint coupling, single-cell look-ahead surcharge. |
| `site/cave.rs` | **Keep & bound** | Order-independent caving converting failed bank into swelled loose soil. | Unbounded full-tile `MARCH = 8` scans without cross-tile halo exchange. |
| `tests/it/validation.rs` | **Keep** | Analytical validation against Rankine, Coulomb, Terzaghi, Beverloo. | Drop `tests/it/golden.rs` (no golden traces, `CLAUDE.md`) and `kn-hack` dependency. |

**Key lesson:** `kn-soil` solved excavation in isolation on a small fenced sandbox, with zero vehicle terramechanics and
zero multibody stability coupling. The rebuild unifies digging, grading, ploughing, rutting, snow, mud and streaming
into one terrain core (plan 5.3).

---

## 2. Representation and streaming over a 128 km (→ 512 km) world

### 2.1 Requirements

- **Whole-map deformation** (plan 5.3, 12.4, 17.6a): digging, grading, filling, ploughing, ripping, rutting and snow
  compaction anywhere across 128 km × 128 km (16,384 km²; architecture scales to 512 km × 512 km = 262,144 km² using
  64-bit world coordinates in metres and millimetres).
- **Fine resolution for tyres and tools:** tyre patches are 0.18–0.65 m wide; buckets 0.4–1.8 m; plough shares
  0.30–0.45 m; ripper shanks 0.08–0.15 m.
- **Persistence:** deformation saved per tile/region on disk; untouched terrain costs zero disk bytes.
- **Visual continuity** (plan 20.2): dug trenches and spoil heaps stay visible from kilometres away without LOD seams.

### 2.2 Options compared

All figures are for an Apple M4 (4 P + 6 E cores; the simulation has about 4.0 P-units in the game frame, under the background-load harness, `consistency.md` §3.1; 16 GB RAM, 6 GB game budget, 240 Hz step with one substep = 4 steps per 60 fps frame).

| Option | Resolution | Dense memory / km² | Active memory (128 km streamed world + 2,500 rutted/dug patches) | Bucket cut pass (1.2 m edge, 1 step) | 100 vehicles (400 tyres) queries / step | Overhangs & tunnels | 100 m trench save (zstd) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **A. Dense layered heightfield** | 0.125 m everywhere | 64M cells × 48 B = **3.07 GB/km²** (50 TB map) | 4 km² alone = **12.3 GB** (breaks 6 GB budget) | 15–25 µs | 80–150 µs | Static mesh portals | ~100 KB if tiled |
| **B. Sparse 3D voxels / SVO (VDB-style)** | 0.125 m³ voxels, 4 m soil depth | 8.2 GB/km² dense; **0.4–1.2 GB/km²** sparse surface shell | 250–650 MB near active sites; 3–6× slower random height queries & dual-contouring remesh | 80–250 µs (3D CSG + topology update) | 400–900 µs (3D traversal per wheel) | Native overhangs & caves | 5–20 MB |
| **C. Heightfield + local DEM / MPM particles** | 0.125 m field + 50k–200k particles (2–5 cm) per excavator | Base + 64 B/particle → 3–12 MB/excavator | Manageable RAM, **CPU-bound**: 100k DEM particles = **8–25 ms/step** on M4 CPU (blows 16.7 ms frame, breaks 2×–8× scaling) | **2–10 ms** (10× over budget) | Heightfield + particle coupling adds 1–4 ms | Local piles/clods | Hard to persist stably |
| **D. Recommended: Hierarchical layered heightfield + sparse on-demand 0.125 m fine patches + lazy loose overlay** | Macro LOD tiles (2 m → 128 m) + on-demand 4×4 m fine patches (0.125 m) + lazy 2×2 m loose blocks | Macro 2 m: **2.0 MB/km²**; Fine 0.125 m: 1.02 GB/km² if dense, **0 B where untouched** | Macro horizon: **~105 MB**; 2,500 touched fine patches (40,000 m²): **~72 MB**; **Total < 180 MB** | **12–25 µs** (prototype: ~4 µs) | **~80–200 µs** parallel (0.4–1.0 ms 1-thread; estimate at 1.0–2.5 µs a query, §7.2) | Static mesh portals (tunnels, cliffs); soil overhangs cave via Culmann anyway | **45–120 KB** |

### 2.3 Recommendation: Option D

Option D meets every performance, memory, persistence and realism constraint:
- **Why not voxels (Option B)?** Real soil overhangs collapse immediately under Culmann/Terzaghi stability (`H_c` for
  sand/gravel is 0 m; even firm clay caves past ~3.5 m). Hard rock overhangs, cliffs, road tunnels and culverts are
  already authored static meshes with terrain cut-outs (plan 20.2–20.3). Paying 4–6× query cost and 50× save size for
  3D soil voxels buys nothing that real soil mechanics needs.
- **Why not DEM/MPM (Option C)?** At 240 Hz on CPU, particle-particle collision solvers cannot meet the 1–3 ms terrain
  budget at 1×, let alone scale linearly to 8 excavators or 100 vehicles. Instead, soil pouring from a bucket travels as
  lightweight **conserved ballistic `SoilParcel`s** (64 B each, ~50–400 active, < 5 µs/step) carrying exact `SoilMass`
  from bucket mouth to landing cell, giving realistic falling streams without DEM cost.

### 2.4 Exact multi-resolution data layout

#### Coordinate hierarchy (exact power-of-two nesting)

| Level | Footprint | Grid | Cell spacing | Purpose |
| --- | --- | --- | --- | --- |
| **World** | 128 × 128 km (scales to 512 × 512 km) | 128 × 128 regions | — | 64-bit world coords (`i64` mm / `f64` m), floating origin for rendering |
| **Region (save unit)** | 1,024 × 1,024 m | 4 × 4 macro tiles | — | One sparse delta file on disk (`r_<rx>_<rz>.knd`) |
| **Macro LOD 0–3** | 256 m / 1 km / 4 km / 128 km | 128 × 128 per tile | 2 m / 8 m / 32 m / 128 m | Base elevation, geology strata ID, biome moisture, baked fine deltas |
| **Fine Patch (deformable)** | **4.0 × 4.0 m** | **32 × 32 cells** | **0.125 m (125 mm)** | Allocated lazily when deformed or loaded from save; bank, compaction, moisture, frost, snow |
| **Loose Block** | **2.0 × 2.0 m** | **16 × 16 cells** | **0.125 m (125 mm)** | 4 sub-blocks per fine patch; allocated lazily only where loose soil mass > 0, compacted when empty |

**How a float becomes a whole number.** Ticks, units and cell counts are integers, and the physics hands them over
as `f64`. The house rules forbid `as`, which would also round silently, so the whole part is read from the float's
own bits (`relax/share.rs`, `floor_u64`): a finite float is a whole mantissa times a power of two, so its whole
part is that mantissa shifted by its exponent, in integer arithmetic alone. It is exact, it is the same on every
machine, and it costs about ten instructions; the bit-by-bit search it replaced cost about sixty-four, and the
terrain asks for the conversion over a million times a frame in the heaviest scenes (decision §1412).

**Why `0.125 m` (125 mm) cells:**
1. Exact binary float (`2⁻³ m`) — zero rounding drift converting cell indices to world metres.
2. Exact power-of-two subdivision of 1 m / 2 m macro tiles (`16 × 16` fine cells per 2 m macro cell; `32 × 32` per 4 m
   patch; `64 × 64` fine patches per 256 m macro tile) — indexing uses shifts and masks.
3. Exact integer mass conservation: one 125 mm × 125 mm cell has area `15,625 mm² = 25 × 625 mm²`. Measuring loose
   mass in **625 µg ticks** (`u32`), one **40 µm bank unit** of any integer density `ρ` kg/m³ is exactly 625 mm³ and
   weighs **exactly `ρ` ticks** (so 1 mm of bank weighs `25 × ρ` ticks). One `u32` holds up to
   `4,294,967,295 × 625 µg = 2,684.35 kg` per kind per cell — **89.5 m** of loose gravel on a single 12.5 cm column, at
   **28.6 nm** height resolution.
4. **Bank is stored in 40 µm units, not whole millimetres** (pre-validation 2026-12-12). In whole millimetres a slow or
   fine cut removes nothing: the prototype removed **0 %** of the swept soil at 0.02 m/s and at 0.005 m/s. A tool
   carries its sub-unit remainder per `(tool, cell)` in a sorted container and commits whole units; the prototype
   then removed 92–98 % at those speeds, the rest being the lip still inside its last cell.

#### Memory footprint per cell and per streamed ring

- **Macro tile cell (8 B/cell):** `elevation_mm: i32` (4 B) + `strata_id: u16` (2 B) + `base_moisture: u8` (1 B) +
  `flags: u8` (1 B: road overlay, tunnel portal cutout, water mask).
  - LOD 0 (2 m, 4 × 4 km around player): 33.6 MB.
  - LOD 1 (8 m, 16 × 16 km ring): 32.0 MB.
  - LOD 2 (32 m, 64 × 64 km ring): 32.0 MB.
  - LOD 3 (128 m, full 128 × 128 km map): 8.0 MB (LOD 4 at 512 m adds 8 MB for a 512 km map).
  - **Total resident macro terrain: ~105.6 MB.**
- **Fine patch (32 × 32 = 1,024 cells, ~19–27 B/cell ≈ 19–27 KiB/patch with the fill layer and puddle byte):**
  - `original_mm: [i32; 1024]` — 4 KiB (cached from macro bicubic/procedural detail on allocation; **not saved on disk**).
  - `bank: [i32; 1024]` — 4 KiB (current in-situ bank elevation in **40 µm units**, ±86 km range; see note 4 above).
  - `fill: [FillCell; 1024]` — 3–11 KiB, allocated only where material has been placed (kind, plus top and base in
    40 µm units). Placed and compacted material keeps its kind: a compacted gravel road over clay stays gravel, rather
    than taking the strata palette's kind by depth.
  - `puddle_depth_mm: [u8; 1024]` — 1 KiB (thin standing water, 0–255 mm; `consistency.md` §2, §10.2 Q3). As built,
    nanometres in a `u32`, to 4.29 m (`decisions.md` §130, §544), so run-off reads and writes it and a pit fills in it.
  - `compaction: [u16; 1024]` — 2 KiB; as built 24 bits in a `u32` (`decisions.md` §881) (pre-consolidation rut/compaction state; encodes prior max stress `p_u` on a
    log scale from 0 to 10 MPa plus fractional void-ratio compression).
  - `moisture_frost: [u16; 1024]` — 2 KiB (high byte: volumetric moisture fraction `0..255` → `0.0..1.0`; low byte:
    frozen depth from surface `0..255` in 1 cm steps, `0..2.55 m`, or frost index).
  - `snow_mm: [u16; 1024]` — 2 KiB (snowpack thickness in mm, up to 65.5 m).
  - `snow_density: [u8; 1024]` — 1 KiB (linear map `0..255` → `50..900 kg/m³`, fresh powder to compacted ice crust).
  - `strata_id: [u8; 1024]` — 1 KiB (index into the parent macro tile's palette of up to 256 `Strata` profiles, each up
    to 8 soil layers over bedrock).
- **Loose sub-block (16 × 16 = 256 cells, ~16 B/cell = ~4 KiB/block with a 4-kind palette):**
  - `palette: [SoilKind; 4]` plus `mass_ticks: [[u32; 4]; 256]` — exact 625 µg ledger over up to 4 of the 8
    excavatable soil kinds (`Sand`, `Loam`, `Clay`, `Gravel`, `Peat`, `Silt`, `Snow`, `CrushedRock`) present in the
    block; a block that needs a fifth kind splits to a full 8-kind form (rare). The design's first `[[u32; 8]; 256]`
    was 32 B/cell, 1.95 GiB/km² where touched, the most expensive layer.
  - `height_cache: [u16; 256]` — the summed loose height per cell, so a query does not sum every kind at every corner.
  - A "kinds present" fast path: a block holding one kind relaxes and answers queries without the per-kind split.
  - Allocated only on the first deposit/cave/berm write; freed automatically when all 256 cells return to zero.
- **Working-set totals** (estimates, `prevalidate-terrain-digging.md` §1.3):
  - 100 m trench + spoil heap (~50 fine patches, ~100 loose blocks): **~2–6 MiB RAM**.
  - 100 vehicles in 200 m × 200 m mud (~2,500 fine patches, ~4,000 loose blocks): **~72 MiB RAM**.
  - Worst case, a 256 m resident ring fully deformed (a quarry or a farm): ~441 MiB with the palette, against 603 MiB
    with the 8-kind ledger; typical < 20 MiB.

### 2.5 Streaming, persistence and distant LOD delta baking

- **Read-only queries never allocate fine patches.** Driving over asphalt or querying untouched terrain evaluates the
  macro tile's deterministic surface interpolation + micro-detail function directly. A fine patch is allocated only on
  the first plastic deformation (sinkage > 1 mm, cut, rip, plough, deposit, or snow compression).
- **Per-region sparse delta files:** Each 1,024 × 1,024 m region stores only dirty fine patches (patches where
  `max |bank - original| >= 3 mm`, `compaction` changed, `snow_mm` changed, a fill layer exists, or loose mass >
  0.5 kg), encoded as:
  - `(patch_local_morton: u16, bank_delta_rle, compaction_delta_rle, sparse_loose_cells)` compressed with `zstd`
    (level 3, permissive BSD-3-Clause licence).
  - Untouched regions write **0 bytes**. A 100 m trench compresses to **45–120 KB**.
- **Streaming rings:**
  - **0–256 m** around active player/vehicles: fine patches resident in RAM (prefetched asynchronously from disk at
    512 m).
  - **Beyond 256 m:** fine patches flush their delta to the in-memory region cache (and asynchronously to disk on save)
    and evict their 16 KiB/8 KiB buffers.
  - **Distant visibility (Macro LOD delta baking):** Whenever a fine patch changes by ≥ 5 cm mean elevation (e.g., a
    dug trench, quarry cut, or spoil mound), its 16 × 16 cell mean surface delta bakes into the corresponding 2 m cell
    of Macro LOD 0 and propagates up to LOD 1–2. Thus a dug hillside or highway cutting remains visible at 4–16 km with
    zero fine patches loaded in RAM.
- **Streaming must never change results** (pre-validation 2026-12-12). If a vehicle reaches a patch before its async
  load completes, the answer would depend on I/O timing, so runs and thread counts could differ. Therefore:
  - an always-resident per-region **deformed-patch index** says which patches have saved deltas;
  - a step that needs a deformed patch that is not yet loaded **blocks** until it is (the prefetch radius is at least
    `v_max ×` lead time, so in practice it never waits);
  - a determinism test runs with **randomised I/O delays** and compares hashes at 1 and 10 threads.
  Estimated decode cost at 40 m/s with a 256 m ring (1,280 new patches a second): 0.06–1.9 ms of one core a second at a
  realistic 0.5–5 % deformed, 13–38 ms a second if all are deformed (a quarry or a farm), which fits on an efficiency
  core.
- **Healing catch-up on load.** A patch that loads applies the rut healing it missed (§3.6, §10.2 Q5) from its
  region's last-update step and the weather history integral since then, so ruts heal everywhere, not only near the
  player. This is a pure function of saved state and step index, so it is deterministic.
- **Seam-free stitching:** Whenever deformation approaches within 0.5 m (4 cells) of an unallocated fine patch, the
  neighbouring fine patch is allocated immediately; outer perimeter cells of allocated islands clamp to the macro tile's
  exact bilinear boundary elevation so meshes never crack.

---

## 3. Soil mechanics

### 3.1 Pressure–sinkage: Bekker and Reece, with unloading–reloading hysteresis

#### Virgin loading curve

**Bekker's equation** (Bekker, *Theory of Land Locomotion*, Univ. of Michigan Press, 1956; *Introduction to
Terrain-Vehicle Systems*, Univ. of Michigan Press, 1969, ISBN 978-0-472-04144-2):

```text
p_B(z) = (k_c / b + k_φ) · z^n
```

where `p` is normal pressure (Pa), `z` is sinkage (m), square to the ground on a hillside (the ground's cells keep it
straight down; `kn_terrain::Crossed` turns it), `b` is the smaller dimension of the contact footprint (m),
`k_c` is the cohesive sinkage modulus (N/m^(n+1)), `k_φ` is the frictional sinkage modulus (N/m^(n+2)), and `n` is the
dimensionless sinkage exponent.

**Reece's non-dimensional equation** (Reece, "Principles of soil–vehicle mechanics", *Proc. IMechE Automobile Division*
180(9):45–66, 1965, DOI `10.1243/PIME_AUTO_1965_180_009_02`; Wong, *Theory of Ground Vehicles*, 4th ed., Wiley, 2008,
ISBN 978-0-470-17038-0, ch. 2):

```text
p_R(z) = (c · k'_c + γ · b · k'_φ) · (z / b)^n
```

where `c` is cohesion (Pa), `γ = ρ g` is soil unit weight (N/m³), and `k'_c`, `k'_φ` are dimensionless.

**Unified formulation in Kinetic:**
- Published terramechanics datasets (Wong 2008, Table 2.3) tabulate `(k_c, k_φ, n)` in Bekker form directly; using
  Bekker at each soil's reference moisture/compaction state lets our validation suite match Wong's tables with zero
  conversion error.
- When moisture, frost or compaction modifies `(c, γ)` away from the reference state `(c_0, γ_0)`, we scale the two
  moduli using Reece's physical proportionality (and apply Reece's width scaling `(b / b_ref)^(1 - n)` for narrow feet
  and grousers where `b < 0.15 m`, preventing Bekker's well-known failure on narrow plates in cohesionless sand):

```text
k_c_eff = k_c · s_c(θ_w, T, κ)
k_φ_eff = k_φ · s_φ(θ_w, T, κ) · (b_clamp / b_ref)^(1 − n)     [Reece width correction for b < b_ref = 0.25 m]
p_virgin(z) = (k_c_eff / b + k_φ_eff) · z^n
```

- **Finite-depth bedrock floor (plan 17.6a):** Bedrock, and paved slabs outside work sites (§10.2 Q4), are a **rigid
  heightfield contact** for every body, tools included (§6.2.3), not a stiffening of the soil curve. The first design
  stiffened pressure as `p_virgin(z) / (1 − min(z / H_soil, 0.98)²)`, at most 25×, so a heavy outrigger pad on 5 cm of
  soil could still sink into rock (pre-validation 2026-12-12). Soil above the rock keeps its own law; where `z` would
  pass `H_soil`, the rigid contact takes the load.

- **Terzaghi ultimate bearing capacity cap:** For deep sinkage in soft clay, mud or peat where general/local shear
  failure governs before `p_virgin` diverges, normal stress is capped by Terzaghi's bearing capacity with Vesić's
  factors and rectangular shape factors (Terzaghi, *Theoretical Soil Mechanics*, Wiley, 1943; Vesić, "Analysis of
  ultimate loads of shallow foundations", *J. Soil Mech. Found. Div.* ASCE 99(SM1):45–73, 1973):

```text
q_u = c N_c s_c + γ z N_q s_q + ½ γ b N_γ s_γ
N_q = exp(π tan φ) · tan²(45° + φ/2),   N_c = (N_q − 1) cot φ,   N_γ = 2 (N_q + 1) tan φ
s_c = 1 + (b/l)(N_q/N_c),   s_q = 1 + (b/l) tan φ,   s_γ = 1 − 0.4 (b/l)     (b ≤ l)
```

For loose/soft saturated soils (local shear), Terzaghi's reduced parameters `c' = (2/3) c`,
`tan φ' = (2/3) tan φ` are blended smoothly by compaction index `κ`. *As built* (`decisions.md` §880): by the density of the
fill it stands on, two thirds as loose as it falls and all of it from its bank's density up.

#### Unloading–reloading hysteresis (elasto-plastic ruts)

Soil is elasto-plastic, never a bouncy elastic spring (Wong 2008, §2.4, eqs. 2.13–2.14):

```text
k_u(z_u) = k_0 + A_u · z_u
p_unload(z) = max(0, p_u − k_u(z_u) · (z_u − z))
z_plastic = max(0, z_u − p_u / k_u(z_u))
```

where `z_u` is the historical maximum sinkage at that cell, `p_u = p_virgin(z_u)` is its pre-consolidation pressure,
and `k_0` (N/m³), `A_u` (N/m⁴) are the unloading–reloading stiffness parameters (typically `k_0 ≈ 5–30 MN/m³`,
`A_u ≈ 50–300 MN/m⁴` for mineral soils; `k_0 ≈ 0.5–3 MN/m³` for snow/peat). Reloading follows the stiff line `k_u`
until `p > p_u`, where the soil yields again onto `p_virgin(z)`.

**Per-soil cited `k_0` and `A_u` are required before 1c's tests** (pre-validation 2026-12-12). The ranges above
are not a source. Sand, peat and snow have Wong's own measurements (2026-12-22, DTIC AD1100668, `docs/decisions.md` §778:
`A_u` 503, 27 and 68 MN/m⁴); clay, loam, silt, gravel and crushed rock still have none (#109).

**This law is the ground contact row itself** (§6.2.2): an elastic part `k_u A` in series with a one-sided yield cap
`λ ≤ A · min(p_virgin(z), q_u) · h`. It needs no tangent of the Bekker curve, commits plastic sinkage only when
`p > p_u` (so a parked vehicle does not creep), and the same row type serves the cutting row (§6.2.1), so "digging
and driving use the same model" (plan 5.3) holds literally.

### 3.2 Shear stress–displacement: Janosi–Hanamoto and Wong brittle shear

- **Ductile / plastic soils** (loose sand, moist loam, soft clay, fresh snow) — Janosi & Hanamoto ("The analytical
  determination of drawbar pull as a function of slip for tracked vehicles in deformable soils", *Proc. 1st Int. Conf.
  Mechanics of Soil–Vehicle Systems*, Turin, 1961, pp. 707–736; Wong 2008, eq. 2.28):

```text
τ(j) = (c + σ tan φ) · (1 − exp(−j / K))
```

where `j` is cumulative shear displacement along the contact patch (m) and `K` is the shear deformation modulus (m).

- **Brittle / peak-and-residual soils** (undisturbed dense clay, compacted loam, turf/sod, crusted snow, peat mat) —
  Wong & Preston-Thomas ("On the characterization of the shear stress–displacement relationship of terrain",
  *J. Terramechanics* 19(4):225–234, 1983, DOI `10.1016/0022-4898(83)90028-9`; Wong 2008, eqs. 2.22–2.27):

```text
τ(j) = τ_max · K_r · [1 + (1 / (K_r (1 − e⁻¹)) − 1) · exp(1 − j / K_w)] · (1 − exp(−j / K_w))
```

where `K_r = τ_res / τ_peak ∈ (0, 1]` is the residual-to-peak strength ratio and `K_w` is the shear displacement at peak
stress. At `K_r = 1` this reduces smoothly to ductile Janosi–Hanamoto. When a driver spins the wheels past `j > K_w` on
turf, firm clay or snow crust, traction drops sharply to `K_r τ_max` (0.55–0.85×), rewarding throttle control and
differential locks.

- **Peat / muskeg mat tearing** (Wong 2008, §2.2.3): Peat supports moderate loads through its surface root mat until
  contact pressure exceeds the mat's punching shear capacity `p_mat = m_m · (perimeter / area)` (`m_m ≈ 2–6 kN/m`),
  after which `compaction` marks the mat torn and `k_c, k_φ` drop by 60–80% into underlying saturated peat bog. *As
  built* (`decisions.md` §648): peat under a rut deeper than the mat's 0.2 m keeps 30 % of its cohesion.

### 3.3 Multi-pass effect, slip-sinkage and rutting

- **Multi-pass compaction** (Holm, "Multi-pass behaviour of pneumatic tires", *J. Terramechanics* 6(3):47–71, 1969,
  DOI `10.1016/0022-4898(69)90128-1`; Senatore & Sandu, "Off-road tire modeling and the multi-pass effect for vehicle
  dynamics simulation", *J. Terramechanics* 48(4):265–276, 2011, DOI `10.1016/j.jterra.2011.06.002`):
  - Pass 1 compacts the cell from `bank_mm` to `bank_mm − z_p1` and records pre-consolidation stress `p_u1` in
    `compaction`.
  - Pass 2 (rear axle, trailer axle, or trailing track road wheels) reloads along the stiff slope `k_u(z_u1)`. Under the
    same static load it sinks only slightly more (from cyclic/shear reloading softening `p_u_eff = 0.85–0.92 p_u` per
    Holm 1969) and pays **40–70% less compaction resistance** than Pass 1.
- **Memory under a tool** (*as built*, `decisions.md` §663): a cell keeps how far tools have dug it, and what it was pressed
  through is read under that height. A cut `c` within one soil leaves `exp(−c / 0.5 m)` of the remembered pressure; a cut into
  another soil leaves none. Belly pans and blades slide on loose soil and pack none of it.
- **Slip-sinkage** (Reece 1965; Lyasko, "Slip sinkage effect in soil–vehicle mechanics", *J. Terramechanics*
  47(1):21–31, 2010, DOI `10.1016/j.jterra.2009.08.005`):
  - A spinning wheel or track (slip ratio `i = 1 − v / (ω r)`) excavates soil below its static sinkage `z_0`:

```text
z_total = z_0 + z_s,     z_s = min(z_s_max, k_s · z_0 · |i| / (1 − min(|i|, 0.92)))
dz_s/dt ≤ α_exc · |v_slip|     (excavation rate bounded by lug/tread sweep, α_exc ≈ 0.05–0.18)
```

  where `k_s ≈ 0.25–0.55` for sand/loam/mud, `0.15–0.35` for snow, and `0` for rigid surfaces. *As built*
  (`decisions.md` §740): `z_s_max` is 2.78 `z_0`, measured on a model track (Baek et al., *Applied Sciences* 10(9), 2020,
  3175), and the soil comes out behind the tread.
- **Volume-conserving rut displacement (compaction vs lateral berms):**
  - Each soil has a maximum void-ratio compaction fraction `ε_comp_max` (0.04–0.08 for dense bank sand/gravel,
    0.12–0.22 for loose loam/tilled soil, 0.50–0.75 for fresh snow, **0.01–0.03 for saturated undrained mud/clay**
    because pore water is incompressible!).
  - When a wheel or track depresses a cell by `Δz`, the compactable fraction reduces cell void volume (increasing
    compaction `κ` and bank density toward `ρ_comp_max`); **all remaining displaced mass (`(1 − f_comp) · Δz · A · ρ`)
    is pushed sideways into the left and right adjacent cells as loose soil berms** in the exact integer ledger.
    Beyond the rut's edge the soil rolls on out to where the berm's side stands no steeper than its angle of repose,
    in the step that pushed it (`World::heap`), so no berm ever stands as a wall one cell wide.
  - Result: driving through fresh snow leaves crisp sunken tracks with small ridges; driving through saturated clay mud
    squeezes deep parallel berms along both sides of every rut!

### 3.4 Compaction and bulldozing resistance

- **Compaction resistance** (Bekker 1956; Wong 2008, eq. 2.49): work per unit distance compressing the soil column from
  its current surface to sinkage `z_0`, integrating the piecewise reload + virgin curve:

```text
R_c = b · ∫[0..z_0] p(z) dz     (virgin case: R_c = b · (k_c / b + k_φ) · z_0^(n+1) / (n + 1))
```

- **Longitudinal bulldozing resistance** (Hegedus 1960; Bekker 1960; Wong 2008, eqs. 2.57–2.60): passive soil wedge
  pushed ahead of the leading edge whenever ground elevation ahead exceeds the rut floor by `z_ahead > 0`:

```text
R_b = b · (c · z_ahead · K_pc + ½ · γ · z_ahead² · K_pγ)
K_pc = (N_c − tan φ) cos² φ,     K_pγ = (2 N_γ / tan φ + 1) cos² φ
```

  (using local shear `c', φ'` for loose/muddy ground). When reversing back into an already-cut rut, `z_ahead ≈ 0`, so
  `R_b` vanishes naturally. A rolling tyre pays none (`decisions.md` §904): its tread presses the ground down at a flat angle, and the
  forward part of that is in `R_c`.
- **Lateral bulldozing (rut-wall tramlining):** Applying the same passive wedge over contact length `l` and embedded
  sidewall height `z_side` resists lateral motion out of deep ruts and governs crawler skid-steering yaw resistance.
  Built for tyres too (decisions §802): a sunk wheel's walls hold it from the side.

### 3.5 Soil types and published parameter table

Kinetic defines **8 deformable soil kinds** (stored in the 8-slot loose ledger) plus **4 non-diggable rigid surface
materials** (`Bedrock`, `Asphalt`, `Concrete`, `CompactedAggregate`). Parameters below are taken from Wong (*Theory of
Ground Vehicles*, 4th ed., 2008, Table 2.3 & ch. 2), Bekker (1969), McKyes (1985), Peurifoy et al. (2006), Das (2010),
Potyondy (1961) and ISO 14688-1.

| Kind | Reference state (source) | `ρ_bank` / `ρ_loose` (kg/m³) | `n` | `k_c` (kN/m^(n+1)) | `k_φ` (kN/m^(n+2)) | `c` (kPa) | `φ` (°) | `K` (m) | `K_r` | `δ` (°) / `c_a` (kPa) | Repose (°) | Grain / clod (mm) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **Sand** | Dry/damp sand (Wong T2.3; Das) | 1900 / 1690 | 1.10 | 0.99 | 1528.4 | 1.04 | 28–34 (31) | 0.020 | 1.00 | 20 / 0 | 33 | 0.4 |
| **Loam** | Sandy loam, 15% MC (Wong T2.3; McKyes) | 1750 / 1400 | 0.70 | 5.27 | 1515.0 | 1.7–8.0 (5.0) | 28–29 (28) | 0.025 | 0.85 | 15 / 3.0 | 35 | 25 |
| **Clay** | Firm clay; sinkage moduli from heavy clay WES 25% MC (Wong T2.3), strength a softer default (note below) | 2000 / 1480 | 0.13 | 12.70 | 1556.0 | 12–69 (28) | 20–34 (24) | 0.015 | 0.75 | 12 / 6.0 | 40 | 60 |
| **Gravel** | Dense sandy gravel (Das; Peurifoy) | 2150 / 1920 | 1.00 | 0.50 | 4500–6500 (5500) | 0.0 | 38 | 0.015 | 0.95 | 23 / 0 | 37 | 10 |
| **Peat** | Muskeg / peat, unfrozen (Wong T2.3) | 1050 / 820 | 0.35–0.50 (0.40) | 4.0–15.0 (8.0) | 80–250 (140) | 3.0–6.0 (4.5) | 14–20 (16) | 0.100 | 0.60 | 10 / 2.0 | 28 | 40 |
| **Silt** | Alluvial silt, 20% MC (Das; Wong) | 1800 / 1450 | 0.55 | 10.5 | 820.0 | 4.0 | 22 | 0.030 | 0.90 | 12 / 2.0 | 30 | 15 |
| **Snow** | U.S. / Harrison snow (Wong T2.3) | 350 / 220 | 1.44–1.60 (1.50) | 4.37–10.55 (6.5) | 66.1–196.7 (130) | 0.6–1.5 (1.0) | 19–23 (21) | 0.035 | 0.70 | 8 / 0.3 | 38 | 5 |
| **CrushedRock** | Quarry/road aggregate (Das; Peurifoy) | 2300 / 1700 | 1.05 | 0.0 | 7000–10000 (8500) | 0.0 | 42 | 0.012 | 0.95 | 26 / 0 | 39 | 30 |

*Note on ranges:* Where Wong Table 2.3 and geotechnical texts report field ranges (e.g., firm clay cohesion 12–69 kPa
between agricultural firm clay and desiccated WES heavy clay, 12–70 kPa), the default reference value is shown in parentheses and
specific validation tests instantiate the exact Wong Table 2.3 row (e.g., LETE sand `n = 0.79, k_c = 102, k_φ = 5301`;
Heavy clay WES 25% MC `n = 0.13, k_c = 12.70, k_φ = 1555.95, c = 69.95 kPa, φ = 34°` (68.95 kPa is Wong's lean clay
WES at 22% MC, not this row; `docs/research/verified-reference-data-A.md` correction 1); Heavy clay WES 40% MC
`n = 0.11, k_c = 1.84, k_φ = 103.27, c = 20.69 kPa, φ = 6°`; Clayey soil Thailand 38% MC `n = 0.50, k_c = 13.19,
k_φ = 692.15, c = 4.14 kPa, φ = 13°`).

*Clay's default state* (pre-validation 2026-12-12): the default `c = 28 kPa, φ = 24°` is **not** Wong's 25% MC row
(`c = 69.95 kPa, φ = 34°`); it is a softer firm clay within the published 12–70 kPa range, chosen so an ordinary clay
dig does not stall a 20 t excavator (Wong's 25% MC clay does, by `d ≈ 0.5 m`, §8 test 14). Tests that cite Wong use
the exact row. Clay's loose density is 1480 kg/m³, a swell of 1.35, raised from 1.25 to sit inside the published
1.30–1.40 (Peurifoy et al. 2006; check the edition's table before use). Loam 1.25, sand 1.12 and gravel 1.12 already
match it.

#### Mud by moisture content (anchor points from Wong 2008 Table 2.3)

Mud is **not** a separate static material; it is the high-moisture state of `Clay`, `Loam` and `Silt` driven by the
cell's volumetric moisture `θ_w ∈ [0, 1]` (normalized saturation `S_r = θ_w / θ_sat`, where `θ_sat ≈ 0.40–0.55` for
mineral soils):

| Soil & Moisture (`MC` gravimetric / `S_r` saturation) | `n` | `k_c` (kN/m^(n+1)) | `k_φ` (kN/m^(n+2)) | `c` (kPa) | `φ` (°) | `K` (m) | Physical behaviour |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **Heavy clay 25% MC** (`S_r ≈ 0.55`, firm; Wong T2.3) | 0.13 | 12.70 | 1556.0 | 69.95 | 34 | 0.015 | Firm; supports 30 t truck with < 2 cm rut |
| **Clayey soil 38% MC** (`S_r ≈ 0.78`, soft mud; Wong T2.3) | 0.50 | 13.19 | 692.2 | 4.14 | 13 | 0.030 | Moderate mud; 5–12 cm ruts, spinning wheels bog |
| **Heavy clay 40% MC** (`S_r ≈ 0.88`, deep mud; Wong T2.3) | 0.11 | 1.84 | 103.3 | 20.69 | 6 | 0.045 | Sticky mud; very low `φ`, high adhesion, rapid sinkage |
| **Saturated silt/clay slurry** (`S_r → 1.0`, liquefied mud) | 0.10–0.25 | 0.5–1.5 | 25–80 | 1.5–4.0 | 2–5 | 0.060 | Vehicles sink to belly pan; loose repose slumps to 8–12° |
| **Sandy loam 15% MC** (`S_r ≈ 0.35`, moist; Wong T2.3) | 0.70 | 5.27 | 1515.0 | 1.72 | 29 | 0.025 | Good agricultural traction |
| **Sandy loam 22% MC** (`S_r ≈ 0.65`, wet; Wong T2.3) | 0.20 | 2.56 | 43.1 | 1.38 | 38 (drained) / 15–22 (undrained) | 0.040 | Softens sharply in sinkage (`k_φ` drops 35×!) |

### 3.6 Moisture, freezing and weather coupling

Weather feeds each active patch at 1 Hz, each in its own of the second's 60 turns (every 240th physics step for one patch, a sixtieth
of them all in every 4th step; decisions §1272): rainfall rate `R` (m/s), snowfall rate `S` (m/s),
air temperature `T_air` (K), solar/evaporation flux `E` (m/s), and local water-table height `y_wt` (m).

1. **Moisture balance per cell (Green–Ampt inspired infiltration + drainage):**
   - Infiltration into surface soil limited by saturated hydraulic conductivity `K_sat` (`10⁻⁴ m/s` gravel/sand,
     `10⁻⁵ m/s` loam, `10⁻⁷ m/s` clay): excess rain becomes surface water film `h_water` (reducing tyre grip on rigid
     roads and saturating low-lying ruts/trenches).
   - Cells below `y_wt` saturate rapidly (`S_r → 1.0`).
   - Drying follows evaporation `E` plus downward gravity drainage proportional to `K_sat · S_r³`.
   - **Moisture curves:**
     - **Cohesive soils (`Clay`, `Loam`, `Silt`):** `k_φ` and `k_c` decay exponentially past the plastic-limit
       saturation `S_p ≈ 0.55`: `s_φ(S_r) = exp(−α_w · max(0, S_r − S_p))` (with `α_w ≈ 6–9` matching Wong's 15–35× drop
       between 25% and 40% MC clay and 15% and 22% MC loam); effective `φ` drops toward undrained `4°–8°`; `c` peaks
       near `S_r ≈ 0.35` (matric suction) and falls to 15–30% at `S_r = 1.0`; soil–steel adhesion `c_a` peaks near
       `S_r ≈ 0.75` (sticky mud clumping on buckets/tyres) and drops near `S_r = 1.0` (lubricated slurry); loose angle
       of repose drops linearly from `θ_dry` to `8°–12°` above `S_r = 0.80`, for the topsoil's depth of a heap by the
       weather's water and for its core by the ground's own (`docs/decisions.md` §728).
     - **Granular soils (`Sand`, `Gravel`):** Damp sand (`S_r ≈ 0.15–0.45`) gains modest apparent cohesion
       `c_app ≈ 1–3 kPa` from capillary suction (so damp sand castles stand steeper!), then drops back to `c = 0` when
       dry or fully submerged (`S_r = 1.0`, effective unit weight drops to buoyant `γ' = γ_sat − γ_w`!).
   - **Under open water, as built (decision §666):** `γ_sat` and `γ'` from the soil's pores between quartz grains
     (`saturated_density`, `buoyant_density`); clay's and loam's strength by their wet rows (`wet_strength`), sand and gravel
     without cohesion.
2. **Freezing and thaw (Andersland & Ladanyi, *Frozen Ground Engineering*, 2nd ed., Wiley, 2004, ISBN 978-0-471-61549-1):**
   - Frost penetration depth `z_f` (stored in `moisture_frost` low byte, 0–2.55 m in 1 cm steps) advances via the
     modified Stefan equation when `T_air < 273.15 K` and retreats from the surface down during spring thaw:

```text
Δz_f = (k_th · (273.15 − T_air) / (L_f · ρ_w · θ_w · max(z_f, 0.02))) · Δt
```

   - **Frozen strength:** Ice cementation multiplies cohesion and sinkage moduli sharply as a function of frozen
     moisture fraction `θ_ice` and the temperature depression `|θ| = 273.15 − T` (°C below freezing), by Andersland &
     Ladanyi's power law (2004, ch. 3; Ladanyi 1988's data):
     - `σ_c = σ_c0 · (1 + |θ| / θ_0)^k`, with `θ_0 = 1 °C` and a soil-dependent exponent `k ≈ 0.37–1.20`; the frozen
       cohesion follows as `c_frozen = c_unfrozen + (σ_c − σ_c0) / 2`, weighted by the frozen fraction `θ_ice / θ_w`. It
       reaches 0.3–1.5 MPa in solidly frozen wet clay, requiring a **ripper** before a dozer or small excavator can cut
       it.
     - **Fitted to data, not assumed** (`docs/research/verified-reference-data-A.md`, unverifiable item 2): `σ_c0` and
       `k` per soil kind are fitted to Andersland & Ladanyi's and Ladanyi's (1988) published strength–temperature data
       before 1c's frozen-soil test (§8 test 12); the first design's additive `k_ice · θ_ice · ΔT^0.6` term matches no
       published form and is dropped.
     - `k_c, k_φ` scale up 20–100× when `z_f ≥ 0.15 m`, turning an impassable autumn peat bog or mud pit into a solid
       winter haul road!
     - **Spring thaw ("mud season"):** A thawed top layer (`0.05–0.25 m`) trapped over an impermeable frozen base
       prevents downward drainage (`K_sat → 0`), pushing surface `S_r → 1.0` and creating realistic spring mud!
3. **Snowpack:**
   - Accumulates in `snow_mm` at fresh density `100–180 kg/m³` (cold dry vs wet snow).
   - Wheel/track passage compacts snow via Bekker–Reece up to `550–700 kg/m³` (packed snow road) and eventually icy
     glaze (`μ → 0.10–0.18`).
   - *As built* (`decisions.md` §884): the glaze is made by tyres' sliding work, 80 kJ/m² to leave `1/e` of the snow's top as
    snow, and holds 0.14.
  - Dozer/snowplough blades clear `snow_mm` first (low cutting resistance, high volume) into roadside snowbanks that
     relax to `38°–42°` repose and melt back into cell moisture when `T_air > 273.15 K`.

**As built** (`decisions.md` §721): one 0.3 m layer a cell (`kn_terrain_soil::SoilWater`), soaked by Green and Ampt with Rawls's
numbers and drained by Clapp and Hornberger's `K S^(2b+3)` in place of `K S³`; strength by Wong's wet rows
(`wet_strength`); frost by Stefan in Johansen's conductivity, as strong as Sayles's frozen sand, silt and clay in place of the
Ladanyi fit; a layer of its own to whatever presses through it (`kn_terrain::contact::crossed`). Adhesion to steel follows the water, highest at 0.75 (§882). What a rut remembers is kept
by the unfrozen soil's law, so frost neither deepens nor fills it (§881).

### 3.7 Compaction

- Each fine cell tracks compaction state `κ ∈ [0, 1]` (derived from its stored pre-consolidation stress `p_u` in
  `compaction`):
  - `κ = 0.0`: freshly dumped/tilled/ripped loose soil (loose density `ρ_loose`, low `k_c, k_φ`, zero cohesion).
  - `κ = 0.5`: natural undisturbed bank soil.
  - `κ = 1.0`: roller-compacted subgrade / heavy haul-road hardpan (`ρ` up to 1.05–1.12× bank, `k_c, k_φ` 2–4× bank,
    cohesion 1.3–1.8× bank).
- **Consolidating loose soil back into bank:** When a vibratory roller, compactor plate, or repeated heavy wheel passes
  compress a loose layer past threshold `p_u > p_consolidate(w)`, the compressed loose mass commits back into the
  cell's **fill layer** (§2.4) at its compacted density, keeping its kind and conserving exact integer mass, so players
  can **build real compacted embankments and dirt roads** that hold heavy trucks without rutting.
- **Moisture decides compaction (Proctor 1933; ASTM D698).** A soil reaches its greatest dry density at an optimum
  moisture content. The threshold and the density reached depend on the cell's moisture against the soil's optimum:
  dry of optimum it takes more effort and reaches less density; well wet of optimum, clay "pumps" under the roller and
  does not compact at all, so it must dry (or be mixed with drier fill) first. Each soil kind gets an optimum moisture
  and a maximum dry density per compaction effort, from the cited Proctor data (pre-validation 2026-12-12; the fixed
  200 kPa threshold ignored moisture).
  *As built (decisions §644):* a contact makes fill of the loose soil it drives onto and packs it by its pressure, its
  depth and the soil's moisture; the threshold is the pressure at which that density passes the one it has. Packed
  fill takes the cited cohesion and friction of compacted soils, and moduli from 0.25 of its bank's as loose as it falls to 3.9 times
  at Proctor's greatest density (§880, Terzaghi's plates).
- **Loosening by rippers & ploughs:** A ripper shank or plough share resets `κ → 0.0` along its swept furrow. The
  fractured soil **stays bank** at `κ = 0` with its swelled height, rather than moving into the loose ledger: storing
  every furrow slice as loose soil costs 2.9 GiB/km² (a 50 ha farm ≈ 1.5 GB resident), against ~1.16 GiB/km² or less
  this way (estimate, `prevalidate-terrain-digging.md` §1.3). Furrows are drawn parametrically per field from
  (direction, spacing, depth), not stored per cell.

  *As built* (`decisions.md` §944): a 12 t roller with a smooth drum. Its shaking is solved apart from the body that rolls: an eccentric on a drum on
  the soil's own spring and waves, which stays on the ground, leaves it once a turn or lands on every other one only (the double jump), and
  reads the compaction meter's value. The drum sinks until the soil carries its blows, and kneads the lift with them, their pressure spread
  down as an elastic ground carries it. Terrain lab bench 12.

### 3.8 Run-time erosion and deposition on worked ground

Erosion in the world bake (`world.md`) shapes the island once. Players also expect rain to follow the ground they dug:
run-off gathering in a cut, a creek scouring a fresh spoil heap, a dam rerouting a stream (player expectations from
public reviews). So worked ground erodes at run time, from real laws:
- **Water** on active patches is moved by `kn-water-surface`'s `runoff/` solver on this design's own 0.125 m grid
  (`air-water-hydro.md` §2.4): local-inertial shallow water with semi-implicit Manning friction and a Froude limiter
  (Bates, Horritt & Fewtrell 2010; de Almeida et al. 2012), at 30 Hz with deterministic CFL substeps, prototyped in
  `prevalidate-air-water-weather.md` §6. Ponds deeper than about 0.3 m become level pools (the dug basins of §10.2 Q3).
  The grid must be the fine one: at 0.5 m the prototype's incision came out 5× too shallow.
- **Sediment** is terrain's material: WEPP rill detachment `K_r (τ − τ_c)(1 − G/T_c)`, transport capacity `k_t τ^1.5`
  and settling deposition (Nearing et al. 1989; Flanagan & Nearing 1995), with `K_r` and `τ_c` per soil kind from the
  WEPP database scaled by this design's moisture, frost and compaction. Erosion and deposition come back as ledger
  transfers through `PatchCommit`, in 40 µm units with remainders carried, so mass is conserved to the tick (the
  prototype's water and soil ledgers closed with zero error). Undercut banks fail through §4.3's relaxation and Culmann
  caving with the wet repose angle, which turns an incision into a creek with walls.
- **Where and when:** only on flowing cells (depth over about 1 mm, plus a one-cell halo) in the active region, about
  50 × 50 m around active digs and the player. Elsewhere only macro routing runs. Far patches catch up only the healing
  of §3.6 on load.
- **Time skips** (sleeping, fast-forward) heal ruts by the catch-up rule but **carve no new creeks**: the erosion
  above runs only in simulated real time. Accepted by the parent agent under the owner's delegation, 2026-12-12
  (`docs/fidelity.md`, accepted additions; §10.2 Q7).
- **Cost (estimate, not measured):** 40–100 ns a flowing cell a step; the 50 × 50 m site with 10 % of cells flowing at
  30 Hz is **0.06–0.16 ms of wall time**, under its own budget row (surface water and erosion, 0.15 / 0.30 ms;
  `air-water-hydro.md` §2.4). Every cell of a 100 × 100 m area at 60 Hz would be 5–12.6 ms, so the active set is a
  requirement.

### 3.9 Boulders and roots in soil

Real ground holds rocks and roots, and a bucket meets them as hard contacts (player expectations from public reviews).
- **Boulders.** Each stratum (§2.4) carries a boulder density and size distribution. Boulders are **latent**: their
  positions and sizes are a deterministic function of the cell's world coordinates and the stratum seed, so they cost
  nothing until a tool's swept volume or a cut face reaches one. Then the boulder becomes a rigid body in the packed
  loose-body solver, and its rasterised volume leaves the bank as rock (counted in the ledger's rock column, not as
  soil). The bucket meets it as a hard contact; a chain can lift it; a drill and charge can break it (`damage-wear-structure.md`).
  Estimated cost: ~0.8 µs a body a frame at scene H's packed rate (the report's 5,000 clods ≈ 4 ms), so tens of
  boulders on a site are cheap.
  **Built (2026-12-22):** `kn_couple_terrain::{Boulders, Stones}`. A bed names its soil kind, the share of its volume that
  is stone and the least and most size; sizes follow `N(> D) ∝ D^−2.5`. A stone is met when the ground over it is dug down
  to its top: it becomes a body in a pit its own size, stands on the bank under it, and shoved through the ground is held
  by the passive pressure ahead of it. Every scene with its excavator (`Site::stony`) can have them; bench 8 does. A
  breaker's blows and a charge break one (`Boulders::{strike, blast}`, Bond's and Kuznetsov's laws, decisions §846), and
  one no longer than a third of the lip rides in the bucket with the soil (`Boulders::ride`, decisions §847).
  Bench 8's second digger has a hydraulic breaker in its bucket's place and halves the big ones until a bucket takes them
  (`kn_stress::machines::digger`'s `breaker`, `Boulders::{lay, peck}`, decisions §896).
- **Root plates.** A tree's stem, wood strength and breaking are `world-buildings-vegetation.md`'s. Terrain supplies its
  anchorage: the root plate's soil mass and the soil's resistance to overturning, from published tree-pulling tests
  (for example Coutts, "Components of tree stability in Sitka spruce on peaty gley soil", *Forestry* 59(2), 1986;
  values to be verified from the paper). A pushed tree uproots when the overturning moment passes that resistance; its
  plate lifts out with its soil (ledger-exact) and leaves a hole.
  *As built* (`decisions.md` §1207): `kn_tree::Plate` is how far and how deep a plate reaches, from those measured; once a tree's roots are
  past their most it goes over the edge of it, and `kn_couple_terrain::Uprooted` takes the bowl out of the ground and hangs it on the
  butt as a body. Bench 8's winch pulls one over.
- **Roots.** *As built* (`decisions.md` §1206): a stump's main roots run out from it (`kn_tree::laterals`); a bucket's lip that runs into one drags it
  until it parts, and is held back by it as a cable is in soil (`kn_terrain_tool::Snag`, `kn_couple_terrain::Rooted`). Bench 8's trench
  passes three stumps.

### 3.10 Hillsides that slide

Days of rain fill the soil on a hillside with water until it slides off the firm ground under it, runs down as a debris flow
and lies on whatever is at the bottom (decisions §950–§952).

- **When it goes:** the infinite slope (`kn_terrain_soil::Hillside::holds`), its strength the soil's cohesion, the roots' and
  the friction of its weight less the water's lift. Rain fills it as fast as it falls and it drains down the slope
  (`Hillside::rains`, Montgomery and Dietrich 1994). Felled or burnt hillsides lose their roots' share as those rot.
- **How it runs:** `kn_terrain_soil::Debris`, the depth-averaged flow with Voellmy's friction (`Runs`).
- **What it does:** `kn_couple_terrain::Landslide` cuts the soil out of the bank, carries it in its own ledger, pushes on
  bodies in its way and lays it down loose where it stops, to the last unit. Lab bench 11.

### 3.11 Spread footings

A bridge pier's, pylon's or crane base's footing stands on its soil in cells (`kn_couple_terrain::Spread`, decisions §993): Terzaghi's subgrade reaction up to the bearing capacity of §3.2's soils, and
friction sideways. Ground that is washed or dug from under one end lets it lean that way and go.

### 3.12 Slides that dam a stream

A landslide (§3.10) that comes to lie across a stream is a dam of loose soil, and nothing is made for it (decisions §1009): the shallow water of `air-water-hydro.md` §2.4 stands against it, runs over it and
washes it away by its own shear (§3.8). Spread thinly over a broad dam it takes hours; gathered in a channel dug through the top it cuts itself deeper and draws the lake down. Lab bench 13.

### 3.13 Banks that slip on a round surface

Where a bank is clay all through, no thin cover (§3.10) is what gives: a piece of it turns on a round surface deep inside (decisions §1080, §1081).

- **When it goes:** Bishop's simplified method of slices on the worst circle there is (`kn_terrain_soil::Bank`), with the water in the ground lifting it and water that stands against it holding it up. Rain behind it, its foot dug
  away, or a reservoir let down faster than its bank drains bring it under one.
- **How it goes:** what lies over the circle turns, held by what strength the clay there has left, until its head has nothing more to fall by (`Turn`).
- **What it does:** `kn_couple_terrain::Slump` cuts the ground down at the head, which leaves a bare step, and lays it up at the toe, to the last unit. What stands on it goes down with it and leans back. Lab bench 14.

### 3.14 Mud on a road

What a tyre's lugs pick up in sticky clay (`tyres.md` §5.2) they leave on the road beyond the gate (decisions §1083, §1084): `kn_couple_traction::Clods` cuts it from the field and lays it down loose in the wheel's track, to the last
unit. Under a centimetre deep on hard ground it is a film that a tyre stands through, and it takes over a third of a good tyre's grip while it is wet, nearly two thirds of a worn one's (`kn_tyre::road::mud_grip`). Lab bench 16.

---

## 4. Tools in soil: bucket, blade, ripper, plough and spoil heaps

All four tool types share one earthmoving solver (`kn-terrain-tool`) built on **Reece's Fundamental Earthmoving
Equation** (Reece 1964, DOI `10.1243/PIME_CONF_1964_179_134_02`), **McKyes's planar wedge** (McKyes, *Soil Cutting and
Tillage*, Elsevier, 1985, ISBN 978-0-444-42548-5, ch. 4), **McKyes & Ali's 3D side crescents** (1977, DOI
`10.1016/0022-4898(77)90001-5`), **Swick & Perumpral's dynamic inertia term** (1988, DOI
`10.1016/0022-4898(88)90061-4`), and **Godwin & Spoor's narrow-tine critical depth** (1977, DOI
`10.1016/0021-8634(77)90044-0`).

### 4.1 Unified cutting force equation

```text
P(β) = (γ d² N_γ + c d N_c + q d N_q + c_a d N_ca + ρ v² d N_a) · w

D    = cos(α + δ) + sin(α + δ) · cot(β + φ)
r    = d · (cot α + cot β),     cos ρ_c = cot α / (cot α + cot β),     s = (r / w) · sin ρ_c
N_γ  = (r / (2d)) · (1 + (2/3) s) / D
N_c  = (1 + cot β · cot(β + φ)) · (1 + s) / D
N_q  = (r / d) · (1 + s) / D
N_ca = (1 − cot α · cot(β + φ)) / D
N_a  = (tan β + cot(β + φ)) / (D · (1 + tan β · cot α))
```

Minimized over `β ∈ (0.5°, min(89.5°, 180° − α − δ − φ − 0.5°))` to find the least-energy failure plane `β*`, clamped
at `P = max(P(β*), 0)` so adhesion never pulls soil toward the blade. The resolved tool forces are:

```text
H = P sin(α + δ) + c_a d w cot α       (draft force opposing cut direction)
V = P cos(α + δ) − c_a d w             (vertical force: +downward suction, −upward lift)
```

**Fast deterministic `β*` solver:** Instead of `kn-soil`'s 89-degree scan + 40 golden-section steps (129 trig
evaluations, ~6–10 µs), we use a **16-point uniform coarse bracket** over the valid `β` interval followed by **16
golden-section steps** (32 evaluations, `< 1e-4 rad` in `β`; the prototype agreed with a 20,000-point scan to 5e-5).
Estimated cost **~1.5–2.5 µs/call** with the trigonometry of `α`, `δ` and `φ` hoisted out of the loop (3.6–6.2 µs
without hoisting; the first figure of 1.2 µs was low). The search is stateless (no warm-start history drift),
guaranteeing exact determinism. In 41 of 336 prototype cases the minimum sat on the edge of the `β` interval (low
rakes), so the tests cover edge minima.

**Validity and the real lip** (pre-validation 2026-12-12):
- **The planar wedge holds for rake `α ≤ 100°`.** Beyond that the fast search is wrong by up to 35 % on narrow tools in
  low-φ mud, and the physics is different anyway: a bucket dragged on its back is a bearing and sliding problem
  (heel bearing, §4.2 A), not a cut. No FEE is evaluated for `α > 100°`.
- **Depth varies across the lip** on an uneven face. `P` is summed over the lip's cell strips, each with its own depth:
  the `γ d²` term is nonlinear, so the mean depth underestimates the force.
- **A blunt lip bears on the ground too** (`decisions.md` §581): the wedge is a knife's. A tip of radius `r` over `w_t` of the
  width adds `q r w_t (1 + tan δ)` of draft and `q r w_t (1 − tan δ)` of lift, `q` Terzaghi's capacity for a strip `r` wide at
  the tip's depth (`kn_terrain_tool::tip`; teeth that wear, `kn_couple_terrain::Teeth`).
- **Sloped ground ahead.** Where the bank ahead is not level, as on a trench face, use the sloped-surface form of the
  FEE (Wagner 2025, arXiv 2505.19330, derives it for a blade in sloped terrain; verify the derivation before use).
  *As built* (`decisions.md` §1202): `Tool::slope`, the wedge's own triangle under sloping ground, read off the cells ahead for
  buckets and blades.

### 4.2 Tool-specific mechanics

#### A. Excavator and loader buckets (`ToolKind::Bucket`)
- **Continuous swept-volume cut (eliminating `kn-soil`'s cell-centre lumpiness):** Over each 240 Hz step, the cutting
  lip sweeps a quad of width `w` by travel `v Δt`. Every overlapping 0.125 m cell computes its exact **swept fraction**
  `F ∈ [0, 1]` via 2D polygon/segment-square overlap. Per cell and stroke, the tool records the cut depth at first
  contact `D₀`; each step it removes `(F_new − F_old) · D₀`, the exact swept volume, carrying the sub-unit remainder
  (§2.4 note 4). The first rule, "cut `f_area ×` the remaining depth each step", leaves `∏(1 − f) → e⁻¹` behind: the
  prototype removed only 63 % of the swept soil, and the result depended on the step size (pre-validation
  2026-12-12).
- **Additional physical resistances:**
  - *Tip / tooth plunging:* When cutting nearly vertically or into dense soil, Terzaghi bearing capacity on tooth/lip
    area `A_lip` resists plunging.
  - *Heel / side-plate bearing & friction:* Back and side plates contacting the trench floor/walls produce normal
    support (Bekker–Reece / Terzaghi) and soil–steel sliding friction (`tan δ` + `c_a`).
  - *Accumulated-soil surcharge:* The soil actually accumulated ahead of the lip and in the bucket, read from the
    ledger, loads the failure wedge as surcharge `q` in `N_q`: the "accumulated soil" term of the excavation resistance
    models of Hemami (1994) and Luengo, Singh & Cannon (IROS 1998), and the surcharge-accumulation form of the FEE for
    wide blades. This is what makes the last of a heaped bucket hard to force in. (The first design's
    `q_fill = γ h (f − 0.6)²` was attributed to Blouin, Hemami & Lipsett 2001, a review, which does not appear to
    contain it: the feel of a hard dig must not rest on an uncited formula.)
  - **Why this matters:** in ordinary soil the edge-cutting force alone never stalls a 20 t excavator (prototype, 1.2 m
    bucket at 45° rake: 5–36 kN in sand and loam at 0.3–0.7 m, against ~95–115 kN arm force for the class). A real
    machine stalls from the filling bucket, the heaped payload, tooth penetration in hard ground, and firm or frozen
    clay (116 kN at 0.5 m in Wong's 25% MC clay). The surcharge and tooth terms carry that.
- **Carried soil & ISO 7451 capacity:**
  - Struck volume `V_struck` + 1:1 hip-roof heap `V_heap = s² (3 l − s) / 12` (ISO 7451:2007).
  - Exact integer mass `SoilMass` held in the bucket shifts the bucket rigid body's mass, CoM and inertia tensor once
    per 240 Hz step (see §6.3), so a full 1.2 m³ clay bucket (~2,000 kg) genuinely loads the boom cylinders, tilts the
    excavator forward, and reads directly on the hydraulic pressure gauges.
  - Excess past `V_heaped` spills immediately off the lip edges as `SoilParcel`s.
  - **Built (decision §758):** loose soil over the lip's path, the wedge under what the bucket holds, the lip's own bearing and the
    heaped capacity (`Bucket::of`). The lip is read strip by strip, a cell to a strip. Its sides rub along the trench (§843).
- **Pouring & sticky clay:**
  - When bucket floor tilt exceeds `θ_repose_eff = θ_repose + Δθ_stick(c_a, S_r)`, Beverloo rectangular orifice flow
    (Beverloo, Leniger & van de Velde, *Chem. Eng. Sci.* 15:260–269, 1961, DOI `10.1016/0009-2509(61)85030-6`; Nedderman
    1992, ISBN 978-0-521-40435-8) emits ballistic `SoilParcel`s (spawned every 4th step at 60 Hz, carrying exact
    integer mass) that fall under gravity and deposit onto the cell they hit.
  - Wet sticky clay increases `Δθ_stick` up to +25°; rapid bucket acceleration ("shaking the bucket" `|a_bucket| >
    c_a A_inner / m_soil`) breaks the adhesion bond and drops the clod.
  - **Built (2026-12-22):** `Bucket::{open, discharge}`: the load runs once its layer's pull along the floor passes its own
    friction and its cling, and a coat `τ A / a` stays until the bucket is shaken. A bucket's soil keeps the wetness it was dug
    at. The falling rate, the coat and the tilt come from one force balance in place of a set `Δθ_stick`. Lab bench 10.
- **Tipping bodies are not buckets.** A dump truck's or trailer's body does not discharge as orifice flow (Beverloo is
  for a bucket mouth). Its load slides out **as a mass** once the body angle passes the load–steel friction angle (`δ`
  and `c_a` of §3.5), and the moving CoM of the sliding load drives the real rollover hazard of tipping on a slope. The
  sliding load is a body payload (`set_body_payload`, §6.3) moving along the body floor, breaking into parcels at the
  tailgate. **Built:** `BedLoad`; and lab bench 10's two tippers, their beds raised by a four-stage ram on a pump (`decisions.md` §1026); and the same bed on a lorry's springs and tyres
  across a slope, which goes over when its load hangs on (traction lab bench 8, §1071).

#### B. Dozer and grader blades (`ToolKind::Blade`)
- **The carried pile is real terrain** (pre-validation 2026-12-12): the soil ahead of the mouldboard stays loose cells
  in the heightfield, not a lumped prism held outside it, so other machines can drive on it, see it and hit it, and
  it spills past the blade's ends as it does in life. Blade capacity `V_blade_max = k_blade · w · h_blade² /
  (2 tan θ_repose)` (`k_blade ≈ 0.8` straight blade, `1.0` semi-U, `1.25` full U-blade) is now an outcome to check,
  not a stored bound.
- **Forces:**
  1. Reece–McKyes cutting force at the cutting edge, with surcharge from the loose cells in its failure wedge;
  2. Sliding friction of the pile over the ground ahead: `F_push = m_wedge g · tan φ_loose + c_loose · A_base`, from the
     loose cells pushed this step;
  3. Mouldboard soil–steel upward lift & friction along the curved face.
- **Spill & side-casting:**
  - Soil that the relaxation (§4.3) carries past the blade's ends forms **windrows** on the ground.
  - If the blade is angled by yaw `ψ` (motor grader or angle-dozer), the mouldboard pushes cells laterally across the
    blade and off the trailing wing in proportion to `sin ψ`, forming a clean continuous roadside windrow.
    **Built (2026-12-22):** soil leaves the blade's way by `ψ − δ`, its turn less the soil's friction on the face, and
    not at all below that. The ground pushes the blade aside by `tan(ψ − δ)` of its draft (`decisions.md` §903).
  - When the blade lifts clear or reverses, the pile is simply left where it stands, conserving exact mass.
- **A blade over loose soil (built, `decisions.md` §664):** it moves what stands above its edge and leaves the rest where it lay;
  its underside bears on the ground as a belly pan does, so a blade pressed down lifts the machine's nose.

#### C. Rippers (`ToolKind::Ripper`)
- Narrow deep shanks (`d / w > 2`, e.g., `w = 0.08–0.14 m`, `d = 0.4–1.0 m`).
- **Godwin & Spoor (1977) two-zone failure:**
  - Solve critical depth `d_c ∈ (0, d]` where incremental crescent failure force equals lateral horizontal flow force.
  - **Upper zone (`0..d_c`):** 3D McKyes–Ali crescent failure to the surface (`H_upper`, `V_upper`).
  - **Lower zone (`d_c..d`):** Horizontal lateral bearing failure around the shank (`H_lower = w (d − d_c) · (c N'_c +
    q_mid N'_q)` using Prandtl–Terzaghi lateral factors, `V_lower = H_lower tan δ`).
- **Terrain effect:** Fractures compacted, hardpan or frozen cells along the swept slot — resetting `compaction → 0`,
  halving frozen cohesion locally along the ripped groove, and swelling the fractured bank strip in place (exact mass
  conservation) so dozers and scrapers can cut it on the next pass.

#### D. Mouldboard ploughs (`ToolKind::Plough`)
- Each furrow body is modelled as a narrow-to-medium share (`w_s = 0.30–0.45 m`, `d = 0.18–0.30 m`, rake `α ≈ 22°–30°`)
  followed by a lateral turning mouldboard (angle `ψ ≈ 35°–45°`).
- **Draft & side force:** Reece–McKyes + Swick–Perumpral speed term (`ρ v² d N_a`, contributing 15–30% of draft at
  2.0–3.0 m/s) + mouldboard turning momentum `ρ v² w_s d (1 − cos ψ)` and lateral reaction `ρ v² w_s d sin ψ` (which
  a real plough's landside balances against the furrow wall!).
- **Mouldboard friction and landside** (pre-validation 2026-12-12): the share alone gives 0.45–0.58 of ASABE D497's
  draft in the prototype. The soil–steel friction along the mouldboard and the landside's friction against the furrow
  wall must be added before the ±15 % plough test (§8 test 10) can pass.
- **The slice's weight** (`decisions.md` §1268): the board tips the slice over its lower far corner to its balance, `atan(w / d)` round, and lifts its middle by `(√(w² + d²) − d) / 2`, which is draft. On the way it carries
  `cos θ − (d / w) sin θ` of the slice's weight, which rubs along it, and half the slice's weight bears the body down.
- **Packed ground** (`decisions.md` §1268): a body, like every other digging tool, meets fill as dense as its passes have rolled it.
- **A board that does not scour** (`decisions.md` §902): sticky clay, soaked loam or a rusty board hold the slice, which shears over
  soil instead of steel and is pushed along its furrow instead of turned.
- **Terrain effect:** Cuts bank strip at the share, resets compaction `κ → 0`, and leaves the inverted furrow slice as
  swelled bank at `κ = 0` shifted laterally by `w_s` (§3.7), with the furrow pattern drawn parametrically per field.
  Draft forces transmit straight through the tractor's three-point hitch links for real draft-control hydraulics
  (plan 23.2).
- **Legs, stones and wear** (`docs/decisions.md` §909, §980 to §982): a body may stand on a leg of its own that a shear bolt, a spring or an oil
  ram holds, and that lets it over a stone. Its share's edge wears back, and up from its landside's heel, which rides on the floor the share cut.

#### E. Hand shovel (`ToolKind::Shovel`)
- A person on foot digs tight spots with a hand shovel (player expectations from public reviews): the same swept-volume
  cut and FEE at the shovel's own blade width (0.15–0.30 m by its parameters, `docs/catalogue/tools.md` `shovel`) and
  the person's push, with the same ledger. **The cut decides a shovelful's mass**: it is whatever soil the swept cut
  took, never a fixed figure (decided 2026-12-12, `docs/decisions.md` §27); `person-motion-interaction.md` PER-20 checks
  the output at a stated stroke rate. The forces go into the person's body and balance (`person*.md` owns the action and its animation;
  terrain owns the cut).
- **Built (2026-12-22):** `kn_couple_terrain::Shovel`. The blade goes in along its own face against its edge's bearing and
  its faces' skin, and is held by McKyes's wedge in front and the bank behind once it is levered: a bucket's cutting row
  would have it shear the bank all the way in. What the edge sweeps is on the blade; more than a heaped blade falls off.
  Bench 9 digs PER-20's trench with it, by pulls no stronger than a person's two hands and boot. Bench 19 digs a
  hole of six bites with a person's own limbs (`docs/decisions.md` §1117, §1270). The wedge breaks out as it is pushed: past 0.05 of its
  depth its cohesion goes, and its weight and friction are left. Left: a hole deeper than some 0.25 m, a pick, and shovelling a loose heap.

### 4.3 Spoil heaps and cut-wall caving

- **Repose relaxation (Jacobi, order-independent):** Carried over from `kn-soil` (Musgrave et al. 1989; Sumner, O'Brien
  & Hodgins, *Computer Graphics Forum* 18(1):17–26, 1999, DOI `10.1111/1467-8659.00299`), extended across streaming
  fine-patch boundaries with a 1-cell halo read and deterministic gather pass (`SETTLE_TOLERANCE = 1 mm`).
  - **Transfer rule: half the largest excess, split between the downhill links by their excess** (pre-validation
    2026-12-12). The first rule (`LINK_SHARE = 1/16`) reached the right angle and conserved mass, but a heap visibly
    "melted" for seconds: 7.4 s of game time to settle a 1.2 m³ bucket dump and 46 s for an 18 m³ truck load, at one
    pass a tick. The half-excess rule settled them in 1.2 s and 7.4 s (0.6 s and 3.7 s at two passes) with exact
    integer mass and 4-fold mirror symmetry.
  - **Diagonal links use the true `√2` run.** One threshold for axial and diagonal links leaves diagonal flanks at 27°
    instead of 35°.
  - **An active-cell set:** only cells whose neighbourhood changed are relaxed, and a settled heap leaves the set, so
    it costs nothing.
  - **Static and dynamic repose:** real heaps slump in pulses between a starting angle `θ_start` and a stopping angle
    `θ_stop`, 2–5° apart. Relaxation starts a cell only above `θ_start` and moves it down to `θ_stop`.
  - **Clods:** excavated firm clay stands at 45–60°+ as interlocking clods. Loose cohesive soil keeps a clod-cohesion
    term, decaying with handling and moisture, instead of zero cohesion.
    *Decided otherwise* (`decisions.md` §1209): loose clay lies at 40° in its own moisture and flatter as it is wetted; there is no
    account of its handling.
- **Cadence:** Runs at **60 Hz** (every 4th fixed 240 Hz step, strictly step-indexed — never frame-rate dependent),
  **2 passes per tick**.
- **Cut-wall caving (Culmann planar wedge):** Runs at 60 Hz on patches whose `bank` changed, whose moisture rose
  above a softening threshold, or which carry a new surcharge (below). Looks up to `MARCH = 8` cells (1.0 m horizontal
  run; extended to `16` for tall >2 m faces via two-stage coarse check) across patch halos, lowers unstable bank to
  `H*(L)`, and converts the collapsed bank into swelled loose soil at exact integer mass.
  - **What is looked at, as built** (decision §1470): what changed is kept by the cell, and only the crests that have it on one of the eight lines
    they march are checked, those of them that stand higher over a toe than any face of their soil holds whatever its water.
  - **Water, as built (decision §666):** a face beside open water, or where it has just stood, is soaked through as far up as the water
    reached: it holds there by its wet strength, by its buoyant weight for the share of it under water and its saturated weight
    above, and by the weather's ground over that (decision §721). A flooded trench stands and caves as it is
    drained.
  - **Supports stop it.** A trench box, sheet piles or shoring placed against a face is a rigid support: caving does
    not cross it, and the support carries the face's Rankine active pressure as a load on its structure. This is
    central to construction (plan §23); without it every deep trench in loose soil caves.
- **Edge failure under load.** A loaded truck near a fresh cut face must be able to tip over the edge (player
  expectations from public reviews). The caving check includes surcharge: each `PatchCommit`'s pressure (§5.2) and
  outrigger or pad loads within the face's wedge reach are a surcharge `q` on the crest, in Culmann's wedge with
  surcharge, and in Bishop's simplified method of slices (Bishop, "The use of the slip circle in the stability
  analysis of slopes", *Géotechnique* 5(1), 1955) for faces taller than 2 m, where curved slips govern. When the face
  fails, the failed soil becomes loose and the ground row under the wheel loses its support, so the truck tips.
  *As built* (`decisions.md` §643): every wheel, track shoe and pad tells the terrain step what it bears down with
  (`Edit::Bear`), and `bear_pass` asks the slips through each toe within 4 m of it, by Bishop's method at a factor of one,
  whose plane is Culmann's wedge, for faces of every height. Supports are `kn_terrain_world::Shore` for the ground and
  `kn_couple_terrain::Shoring` for the body that holds them. Rain running off a crest fills the crack behind it, which
  brings a face down at about half its height (§755).

### 4.4 Design surfaces and machine guidance

Real sites are worked to a design: survey pegs, design levels, grade-following and automatic blade control. In Kinetic
the guidance is **player-built** from sensors, computers and hydraulics. Terrain supplies the data:
- **`DesignSurface`:** a site-frame triangulated surface (or a grid) in world millimetres, saved with the region,
  drawn on screens and read by computers. It is the shape the player wants, never a force.
- **`cut_fill(x, z)`:** a read-only query giving design level minus the **true** current surface. It serves the
  **engineering view only**: production tracking and the career's measures of finished work (decided 2026-12-12,
  `docs/decisions.md` §27). **Programs never call it, and screens driven by programs never show it:** a machine's
  computer computes cut and fill from its own sensors (its sensed tool position against the `DesignSurface` in its
  design storage, `computers-hardware.md` §4.1), as the fidelity contract requires ("a program reading the game's state
  directly" is never faked). A surveyor's reading comes from a placed instrument that measures (a laser receiver on a
  staff, a GNSS rover), never from this query.
- **Production tracking** comes from the ledger exactly: bank cubic metres cut (bank units), loose cubic metres moved,
  compacted cubic metres placed (fill layer), and tonnes, so swell and compaction show honestly.
  *As built* (`decisions.md` §1208): `World::worked` and `kn_terrain_world::Design`, in the terrain lab's panel.
- The guidance **parts** (GNSS and laser receivers, tilt and angle sensors) belong to the computer hardware design
  (`computers-hardware.md`), which must list them; this design only fixes the data they read.

---

## 5. Interface to wheels, tracks and feet (`docs/design/tyres-tracks-rail.md` seam)

Terrain (`kn-terrain-contact`) knows **nothing** about tyre carcasses, tread patterns, suspensions, or track chains;
likewise, the upcoming tyre/track/rail design (`docs/design/tyres-tracks-rail.md`) knows **nothing** about fine-patch
storage or heightfield tiles. They communicate exclusively through three unit-typed, allocation-free structs.

### 5.1 What terrain gives a contact patch (`PatchQuery` → `PatchSample`)

```rust
/// Input from a wheel, track shoe, outrigger pad or foot (stack-allocated, <= 16 sample points).
pub struct PatchQuery {
    pub owner: ContactOwner,              // opaque u64 the coupler maps to BodyId (terrain uses foundation only)
    pub sub_id: u16,                      // wheel/shoe index for deterministic commit sorting
    pub centre: DVec3,                    // 64-bit world metres
    pub forward: DVec3,                   // unit horizontal/patch heading
    pub right: DVec3,                     // unit lateral axis
    pub length: Meters,                   // patch length l
    pub width: Meters,                    // patch width b
    pub grouser_height: Meters,           // 0 for road tyres, 0.015–0.08 m for ag lugs / track grousers
    pub sample_offsets: [(Meters, Meters); 16], // local (fwd, right) sample coords
    pub sample_count: u8,                 // e.g., 9 (3x3) for tyres, 3 (1x3) per track shoe, 1–4 for feet
}

/// Output from terrain (read-only, zero heap allocation, safe in parallel).
pub struct PatchSample {
    pub surface_height: Meters,           // weighted mean surface elevation under patch
    pub surface_normal: DVec3,            // area-averaged geometric normal
    pub point_heights: [Meters; 16],      // exact elevation at each requested sample (kerbs, steps, ruts!)
    pub point_loose: [Meters; 16],        // loose thickness at each sample
    pub ahead_step: Meters,               // ground height ahead of leading edge minus patch floor (for R_b)
    pub side_rut_left: Meters,            // left rut-wall rise above patch floor (for lateral tramlining)
    pub side_rut_right: Meters,           // right rut-wall rise above patch floor
    pub bedrock_clearance: Meters,        // remaining deformable depth H_soil above bedrock
    pub water_depth: Meters,              // standing surface water depth (hydroplaning / drag)
    pub snow_depth: Meters,               // snowpack depth above soil
    pub surface_temp: Kelvin,             // road/soil surface temperature (weather-radiation's T_road/T_ground; asked by tyres-tracks-rail.md §10)
    pub deck_velocity: DVec3,             // velocity of a moving deck under the patch (zero on ground; tyres-tracks-rail.md §10 Q5)
    pub surface_class: SurfaceClass,      // Rigid | Deformable | SnowOverSoil | Submerged
    pub texture: SurfaceTexture,          // macrotexture depth (m) and microtexture class of a rigid surface
    pub ice_film: Meters,                 // ice or glaze thickness over the surface (weather-precip.md)
    pub bekker: BekkerLocal,              // effective (k_c, k_phi, n, k_0, A_u, z_u, p_u)
    pub shear: ShearLocal,                // effective (c, phi, K, K_r, K_w, c_adhesion)
    pub bearing: BearingLocal,            // Terzaghi q_u cap, unit weight gamma, local-shear blend
    pub slip_sinkage_k: f64,              // Lyasko k_s
    pub viscous_drag: f64,                // mud/water squeeze & hydrodynamic damping coefficient
    pub abrasiveness: f64,                // dimensionless wear rate factor for tyre/track wear (plan 5.3b)
}
```

**The tyre owns μ** (pre-validation 2026-12-12; fidelity: "grip from a constant"). Terrain hands the surface's
texture and its water and ice films, never a friction coefficient. The first design's `rigid_mu_dry` and
`rigid_mu_wet` constants are removed.

**Why multi-sample `point_heights[16]` matters:** A tyre or track never casts a single ray (plan 17.6a). Sampling a
`3 × 3` (or `5 × 3`) grid across the real footprint width and length captures kerbs, steps, road crowns, rocks, and
asymmetric one-sided ruts directly in the patch normal and wheel-climbing geometry.

### 5.2 What a contact patch gives back (`PatchCommit`)

After the tyre/track/foot model solves its internal contact distribution (using `kn-terrain-contact` helper functions for
Bekker–Reece sinkage, Janosi–Hanamoto/Wong shear, and Hegedus bulldozing), it emits a `PatchCommit`:

```rust
pub struct PatchCommit {
    pub owner: ContactOwner,
    pub sub_id: u16,
    pub centre: DVec3,
    pub forward: DVec3,
    pub right: DVec3,
    pub length: Meters,
    pub width: Meters,
    pub peak_pressure: Pascals,           // max normal pressure applied this step (updates p_u / compaction)
    pub plastic_sinkage: Meters,          // target rut floor depression (static z_0 + slip-sinkage z_s)
    pub slip_displacement: DVec2,         // (longitudinal, lateral) shear slip over dt (scour & berm bias)
    pub lateral_berm_bias: f64,           // [-1, 1] left/right berm split from steering/crabbing
}
```

### 5.3 How each ground-engaging machine uses the seam

- **Tyres (brush model on soft ground):**
  - Compares tyre ground pressure `p_g = p_inflation + p_carcass` against `bekker.pressure(z)`.
  - If `p(z_max) ≤ p_g`: **rigid-wheel mode** (Wong & Reece 1967, radial/tangential integration over entry/exit arc).
  - If `p(z)` reaches `p_g`: **elastic-wheel mode** (Wong 2008, §2.5.2, flat bottom chord at uniform pressure `p_g`,
    lower sinkage and compaction drag) — airing down tyres physically enlarges the patch and reduces rutting!
  - Longitudinal/lateral brush bristles evaluate `shear.tau(j)` (Janosi–Hanamoto or Wong hump) and add `R_c` + `R_b`.
- **Crawler tracks:**
  - Evaluates one `PatchQuery` per track pad or road-wheel contact span; front road wheel commits `p_u` so trailing
    road wheels ride on pre-compacted soil (automatic multi-pass within one vehicle!).
  - Grouser height `h_g` activates Bekker side-wall shear `2 h_g l (c + K_0 σ tan φ)` (Wong 2008, eqs. 2.41–2.44),
    giving tracked machines 2–3× higher tractive effort in mud and snow than tyres.
- **Feet and outrigger pads:**
  - Pure Bekker–Reece sinkage capped by Terzaghi `q_u` (`bearing.q_ult`). Overloading a narrow crane outrigger on wet
    clay exceeds `q_u`, punching into the ground; placing a wide timber/steel cribbing mat lowers `p` below `q_u`.
- **Getting stuck and unstuck (100% emergent):**
  - Excessive wheelspin drives `z_s` down via Lyasko slip-sinkage while Wong's hump drops shear from peak to residual
    `K_r τ_max`; once rut depth exceeds axle/belly clearance, the rigid chassis hull contacts the centre crown of the
    heightfield, unloading the tyres (`σ → 0`, traction collapses) — genuine **high-centring**.
  - Recovery works by real physics: lowering tyre pressure, locking diffs & feathering throttle to stay near `K_w`,
    rocking backward/forward in the compacted rut (`z_ahead ≈ 0 ⇒ R_b ≈ 0`), winching, or digging out the centre ridge.

---

## 6. Coupling to the multibody solver at 240 Hz

### 6.1 Why explicit forces fail at 240 Hz

Kinetic's multibody solver (`kn-physics`) steps at `Δt = 1/240 s` (4.167 ms) using Featherstone reduced coordinates,
RKMK4 free motion, exact active-set blocks for joints/loops/couplings, and soft PGS for contacts (`docs/decisions.md`
entries 2, 4, 10, 14). Applying terrain forces explicitly via `World::apply_force` fails two ways:
1. **Unloading stiffness explosion:** Compacted loam/sand has `k_u ≈ 5–50 MN/m³`. Over a 0.09 m² tyre patch or 0.24 m²
   bucket heel, vertical stiffness `K_z = 1–12 MN/m`. On a 40 kg wheel hub, `ω_n Δt = √(5e6 / 40) / 240 = 1.47` — an
   explicit spring diverges within 3 steps.
2. **Cutting chatter:** Reece's cutting force `P_max` is dry plastic yield. Applying `P_max = 30 kN` explicitly to a
   500 kg bucket moving at 0.02 m/s reverses velocity by `0.25 m/s` in one step, causing violent 120 Hz ringing.

### 6.2 Implicit and constraint-based coupling (`kn-couple-terrain`)

Following the exact implicit-port architecture proven in `kn-couple` (`docs/decisions.md` entry 4), `kn-physics` gains
three minimal, terrain-agnostic hooks (zero dependency on `kn-terrain`):

1. **One-sided bounded plastic resistance rows (`ExternalRow::Bounded` / `Unilateral`):**
   - Tool cutting resistance (`H_cut` along cut direction, `R_b` bulldozing, and tyre/track peak static traction) enters
     `kn-constraint` as a **one-sided bounded velocity constraint row**, `λ ∈ [0, P_max h]`, opposing advance only.
     This is **not** the existing `Kind::Bounded`: that joint-friction row is two-sided (`|λ| ≤ max`), and as a cutting
     row it would resist pulling the bucket *out* of the cut with the full cutting force (pre-validation 2026-12-12).
     `ExternalRow` needs a compliant + one-sided bounded kind, which serves both this row and the ground row below.
   - When hydraulic cylinder force `< P_max`, the row holds the bucket **motionless against the bank with zero creep
     and zero chatter** while cylinder pressure climbs to relief. When cylinder force `> P_max`, the row saturates at
     `P_max h`, the bucket cuts smoothly at hydraulic flow speed `Q/A`, and the full reaction appears in boom/stick
     joint loads and structural stress (`kn-structure`).
   - Vertical cutting suction/lift `V` is a **dependent row** tied to `λ_cut` by the FEE ratio `V/H`, as friction is
     tied to the normal in a Gauss-Seidel sweep, so it never acts explicitly and a stalled bucket is never pulled
     downward by phantom cutting forces.
   - The prototype (a 120 mm cylinder, 180 L/min, 343 bar relief, against a cut hardening from 60 to 450 kN) stalled
     within 0.34 mm of a 10 µs reference, held relief + override (358 bar) with no velocity reversals, and sent the
     pump's whole flow over the relief: ~103 kW of heat that the oil-temperature model must receive.
2. **Elastoplastic soil normal rows & implicit spatial damping (`ExternalRow::Compliant` + one-sided bound,
   `BodyDamping`):**
   - Soft-ground normal support (tyres, tracks, feet, pads, bucket heels and *any* rigid body on soil) is one
     **elastoplastic row**: an elastic part `k_u A` (Wong's unloading–reloading law, §3.1) in series with a one-sided
     yield cap `λ ≤ A · min(p_virgin(z), q_u) · h`, committing plastic sinkage only when `p > p_u`.
   - It replaces the first design's row, which took its softness from the Bekker tangent `A dp/dz` clamped at a 60 Hz
     ceiling (pre-validation 2026-12-12). That tangent is singular at `z → 0` for `n < 1` and zero for `n > 1`; with the
     clamp the prototype **floated a load above firm clay** (Wong's clays and muds have `n = 0.10–0.25`), and under a
     sudden load it committed a permanent rut **2.7×** the energy bound. The elastoplastic row matched static Bekker to
     2 % plus the elastic part, stayed within the energy bound `z_s (n + 1)^(1/n)` under a step load, never rose above
     the surface, and settled to < 0.3 µm peak-to-peak with light material damping.
   - Dynamic velocity terms (Swick–Perumpral `ρ v² d N_a`, mud viscous drag, mouldboard turning force) are linearised
     about current velocity `v_0` as an implicit symmetric positive semi-definite spatial damping wrench
     `F(v) = F_0 − C (v − v_0)` applied inside the articulated-body pass (mirroring `Drive { effort, damping }`).
3. **Rigid-body heightfield contacts (belly pans, rocks, mats, bedrock, and paving outside work sites):**
   - `kn-couple-terrain` queries the AABB of every awake dynamic body overlapping terrain surface + 0.05 m margin and
     feeds analytic local height-column contacts into `kn-physics`'s PGS manifold cache. Because each cell is tested as
     a solid vertical prism down to `−∞` (never a thin triangle sheet), thin parts (keels, outrigger legs, forks) cannot
     tunnel through terrain (plan 17.6a).

### 6.3 Conservative dynamic mass transfer (soil in buckets & blades)

At the start of each 240 Hz step (outside RKMK4 substeps), `kn-couple-terrain` updates each bucket's `MassProperties`
via `World::set_body_payload(body, payload_mp)` from its `Bucket::mass()` and fill-dependent local CoM/inertia tensor.
It must be this hook, not `World::set_mass`: today `set_mass` (`kn-physics/src/world/edit.rs`) takes only a diagonal
principal inertia about the link's existing frame and marks the packed loose-body state non-resident, so calling it
every step would invalidate the packed solver every step (pre-validation 2026-12-12). `set_body_payload` carries a CoM
offset and a full inertia tensor and leaves the packed solver alone.
When mass `Δm` enters from the stationary bank (`v_soil = 0`), an impulse `−Δm · v_bucket` accounts for accelerating
the picked-up soil to bucket speed; when mass pours out, it leaves at the bucket's current velocity (no recoil kick).

### 6.4 Substep splitting safety

When `kn-physics` splits a 240 Hz step into `N ∈ [1, 16]` substeps (e.g., because of a whipping crane sling), terrain
cutting and `PatchCommit`s execute **once per 240 Hz step** using the full step displacement, while the bounded
constraint rows rescale their impulse caps `P_max · h` automatically alongside `World::rescale_impulses`. No soil is
double-cut.

### 6.5 Strict determinism (bit-identical at 1 and N threads)

Every 240 Hz step executes five strictly ordered phases:

```text
Phase 1 [Parallel, Read-Only]   Query terrain for all tools, tyres, tracks, feet and awake rigid bodies.
                                Output stored in pre-indexed slots by (BodyId, SubId).
Phase 2 [Parallel, Locked Order] Step kn-net, kn-couple, kn-couple-terrain rows, and kn-physics (240 Hz).
Phase 3 [Parallel by Patch]     Split every ToolCut & PatchCommit that spans patch borders into per-patch
                                pieces, then sort by (patch_morton, BodyId, SubId).
                                Each fine patch applies its own commits in sorted order (disjoint writes).
                                Deposit any landed SoilParcels from Phase 5 into the same sorted stream.
Phase 4 [Parallel, 60 Hz only]  If step % 4 == 0: Jacobi repose relaxation + Culmann caving.
                                Pass A (read-only): each active patch computes outflows/caves from pre-pass
                                snapshot + halo reads into its own flow buffer.
                                Pass B (write-disjoint): each patch gathers incoming integer ticks from its
                                8 neighbours in fixed order 0..8 and adds them (integer sum is exact).
Phase 5 [Serial/Parallel, Det.] Advance ballistic SoilParcels in sorted ParcelId order; if step % 240 == 0,
                                run weather/moisture/frost of the patches whose turn it is (each 1 Hz), in Morton patch order.
```

- **No `HashMap`/`HashSet` iteration:** Fine patches are stored in a flat vector indexed via a deterministic sorted
  Morton directory (`Vec<(u64, u32)>` / B-tree lookup) and iterated strictly in ascending Morton key order.
- **Math:** Every `pow`, `exp`, `sin`, `cos`, `tan`, `atan`, `sqrt` calls `kn_math::det` (`libm`).
- **Proof:** `just stress terrain` hashes `(bank, fill, compaction, loose_ticks, bucket_masses, body_poses)` at 1
  thread and at 10 threads, including a run with randomised streaming I/O delays (§2.5), and asserts bit equality.

---

## 7. Monster scenes and budgets

In the style of plan 17.2 and 17.3, every terrain subsystem is built against six monster scenes from day one, measured
in release mode on the Apple M4 Mac mini (4 P + 6 E cores; the simulation has about 4.0 P-units in the game frame, under the background-load harness, `consistency.md` §3.1; 60 fps = 16.7 ms frame, 240 Hz = 4 steps/frame, all terrain phases
included: queries, cutting, commits, relaxation, caving, streaming and coupling).

### 7.1 Scene definitions

| ID | Scene | Size at 1× | What it stress-tests |
| --- | --- | --- | --- |
| **T1** | **100 m Trench** (plan 17.7) | 1 full hydraulic crawler excavator digging a 100 m × 2 m × 2.5 m trench in 3-layer loam/clay/sand to bedrock, swinging & pouring a continuous 100 m spoil heap | Continuous Reece–McKyes cutting, hydraulic relief coupling, ISO 7451 spill + Beverloo parcels, Culmann caving, Jacobi repose, exact mass ledger |
| **T2** | **100 Vehicles in Mud** (plan 17.7) | 100 4×4 vehicles (400 tyre patches + occasional belly-pan contacts) driving continuously across 200 × 200 m saturated clay/loam mud (40% MC) | Parallel `PatchQuery` throughput, multi-pass rutting, Lyasko slip-sinkage, incompressible lateral berm displacement, 2,500 fine patches in RAM |
| **T3** | **Dozer Pushing 50 m³ Pile** | 1 heavy tracked bulldozer (40 t, 4 m semi-U blade, 14 road wheels) pushing a 50 m³ (~80 t) loose loam/gravel heap 40 m across uneven ground | High-surcharge blade carry, windrow spilling, crawler grouser shear + multi-pass under one track, high-flux Jacobi relaxation across 100+ active loose blocks |
| **T4** | **Tractors Ploughing & Ripping** | 4 farm tractors pulling 6-furrow ploughs (24 shares, 16 tyres) + 2 dozers pulling 3-shank deep rippers (6 shanks, 4 tracks) at 2.5 m/s across 100 × 100 m compacted clay/loam | Godwin–Spoor critical depth, Swick–Perumpral speed forces, furrow lateral inversion, compaction reset, rapid on-demand fine-patch allocation |
| **T5** | **128 km Streaming & Storm Front** | 10 high-speed movers (40 m/s) traversing a 128 × 128 km world with 200 saved deformed regions while a rain/freeze weather front sweeps across active tiles | Async zstd region delta load/save, fine-to-macro LOD delta baking, 1 Hz moisture/frost/snow tick, zero streaming hitches |
| **T6** | **Construction Site Everything-at-Once** | 4 excavators + 4 dozers + 4 dump trucks + 4 ploughing tractors + 20 mud trucks + active rainfront turning loam to mud, all coupled with `kn-physics` & `kn-net` | Full core integration at 240 Hz: terrain + multibody + hydraulics + weather together |

**As built.** Every scene is in `kn_stress::terrain::TerrainKind`. T1 to T6 move their machines by ideal drives (plan
1.10). Two of them are built again with real machines (plan 1.19): **T1-digger**, the trench dug by a load-sensing
hydraulic excavator with its diesel, valves, rams and tracks, and **T6-engines**, the whole site with each of its 36
machines on its own engine and driveline: the excavators, dump trucks on tyres that run on rolled gravel roads, dozers
with hydrostatic transmissions, tractors, and pickups in wet clay. Both share T1's and T6's budgets.

### 7.2 Per-frame budgets (at 1×) and 1× / 2× / 4× / 8× scaling targets

Times are **per rendered 60 fps frame** (4 fixed 240 Hz steps + 1 fixed 60 Hz relaxation/caving tick).

**Two gates per scene** (pre-validation 2026-12-12). The **terrain-only** budget is Phase 1c's gate. The **total**
(physics, networks and terrain together) is gated at the end of Phase 1 with LOD on (PLAN §25), and is stated here
only as an estimate from the measured core. The first version of this table claimed totals of ≤ 2 ms for T1 and
≤ 8 ms for T2 and T6, which the measured core cannot reach: an excavator-scale machine is 2–3 ms before any soil, and
100 pickup-scale vehicles on rigid ground measure 100–112 ms a frame at ×1 on ten threads (decisions §25, round 10;
~1 ms per 150-body vehicle).

| Scene | Terrain Avg (1×), 1c gate | Terrain Worst (1×) | Terrain estimate, patch-parallel (pre-validation) | Total sim estimate (1×, measured core + terrain; gated end of Phase 1 with LOD) | Peak Terrain RAM (1×) | Scaling 2× (target) | Scaling 4× (target) | Scaling 8× (target) | Linear ratio `8× / 1×` |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **T1 — 100 m Trench** | ≤ 0.6 ms | ≤ 1.5 ms | 0.20–0.40 ms (0.44–0.81 1-thread) | **2.3–3.6 ms**: physics 1–2 + hydraulic network ~1 (scene E: 0.26 ms a network step) + terrain 0.2–0.6 | ≤ 6 MB | ≤ 1.2 ms | ≤ 2.5 ms | ≤ 5.5 ms | ≤ 9.2× |
| **T2 — 100 Vehicles in Mud** | ≤ 2.0 ms | ≤ 3.5 ms | 1.16–2.24 ms (5.8–11.2 1-thread); the low half passes | **~100 ms at full detail**; reachable only with vehicle LOD | ≤ 90 MB | ≤ 4.2 ms | ≤ 8.5 ms | ≤ 17.5 ms | ≤ 8.8× |
| **T3 — Dozer 50 m³ Pile** | ≤ 0.8 ms | ≤ 1.8 ms | 0.41–0.80 ms (1.13–2.01 1-thread); at budget | not estimated; re-derive from the measured core before 1c | ≤ 15 MB | ≤ 1.6 ms | ≤ 3.3 ms | ≤ 7.0 ms | ≤ 8.8× |
| **T4 — Tractors Plough & Rip** | ≤ 1.0 ms | ≤ 2.2 ms | not estimated | not estimated; re-derive from the measured core before 1c | ≤ 45 MB | ≤ 2.1 ms | ≤ 4.3 ms | ≤ 9.0 ms | ≤ 9.0× |
| **T5 — 128 km Streaming + Weather** | ≤ 0.5 ms | ≤ 2.0 ms (no frame > 16.7 ms) | decode 0.06–1.9 ms of one core a second (§2.5) | not estimated | ≤ 220 MB (incl. macro) | ≤ 1.0 ms | ≤ 2.1 ms | ≤ 4.5 ms | ≤ 9.0× |
| **T6 — Everything-at-Once** | ≤ 3.0 ms | ≤ 5.0 ms | not estimated | **40–60 ms at full detail today**; needs LOD and the stage-1 core work | ≤ 250 MB | ≤ 6.2 ms | ≤ 12.8 ms | ≤ 26.0 ms | ≤ 8.7× |

**Budget breakdown check (Scene T2 at 1×, 400 tyres, 4 steps/frame on the M4; estimates from
`docs/research/prevalidate-terrain-digging.md` §1.1; wall time is the work over `consistency.md` §3.1's one divisor,
4.0 P-units; it was written over an effective 5× of the 4 P + 6 E cores, the idle bench):**
- 400 `PatchQuery` at **1.0–2.5 µs** each, not the first estimate's 0.5 µs. Each of 9 samples pays a look in the
  Morton-keyed table of places (§1272) and a cache miss on a patch's first touch, a bilinear read, the loose height (from the height cache,
  not summed over kinds) and an `exp`/`pow` moisture and frost blend.
- 400 `PatchCommit` at 1.5–3 µs each, plus 8–20k fresh berm cells.
- Rigid belly-pan heightfield narrow phase + compliant row assembly (~60 µs) × 4 steps = **0.24 ms**.
- 60 Hz berm relaxation over 8–20k active cells: **1–3 P-ms, 0.25–0.75 ms of wall at 4.0 P-units**, not 0.40 ms. It is
  several times that if every cell pays the 8-kind split, so the **active-cell set and the kinds-present fast path are
  requirements**, not optimisations.
- **Estimated total: 1.45–2.80 ms of wall a frame at 4.0 P-units** (5.8–11.2 P-ms), against the 2.0 ms average
  budget: the low part of the range passes, the upper part does not. Plus 0.13–0.19 ms of tyre models (traction's cost,
  `tyres.md`).
- Micro-benchmarks gate the scenes: query ≤ 2.5 µs, commit ≤ 3 µs, `β*` ≤ 2.5 µs, relaxation ≤ 0.25 µs per cell-pass
  with all 8 kinds (§8 test 23).

**Gate invariants (plan 17.4):**
- **Mass conservation:** exact `0` ledger-tick error across all runs.
- **Determinism:** 1-thread and 10-thread state hashes bit-identical on T1–T6.
- **4-hour soak on T6:** flat resident memory, zero NaN/panics, steady frame times.

---

## 8. Validation against published data

Each physics law gets a small, fast unit/integration test against either an exact analytical formula or published
experimental rig data, with stated tolerances (`CLAUDE.md` rule: no golden traces).

| # | Test case | Published reference | Quantity checked | Tolerance |
| --- | --- | --- | --- | --- |
| 1 | **Bekker–Reece plate sinkage** | Wong (2008), Table 2.3 (LETE sand, Sandy loam 15%, Heavy clay 25% (`c = 69.95 kPa`) & 40%, Snow) | `p(z)` at 5 depths, plus unloading–reloading residual rut `z_p` | `≤ 1e-6` relative |
| 2 | **Janosi–Hanamoto & Wong hump shear** | Janosi & Hanamoto (1961); Wong & Preston-Thomas (1983) | `τ(j)` across `j ∈ [0, 0.3 m]`; peak at `K_w` and residual `K_r τ_max` | `≤ 1e-6` relative |
| 3 | **Driven & towed rigid wheel on sand** | Wong & Reece (1967), Parts I & II (*J. Terramechanics* 4(1–2)), 1.24 m × 0.15 m rigid wheel | Analytical integration vs Wong–Reece: sinkage, motion resistance, drawbar pull, torque (`i ∈ [0, 60%]`); vs test-rig measurements | `≤ 1%` analytical; `≤ 15%` rig data |
| 4 | **Tracked vehicle on loam & snow** | Wong (2008), ch. 3 worked examples (sandy loam & snow) | Compaction drag `R_c`, grouser thrust `F(i)`, net drawbar pull vs slip | `≤ 2%` vs analytical |
| 5 | **Four-pass wheel rutting** | Holm (1969); Senatore & Sandu (2011) | Multi-pass sinkage ratio `z_N / z_1` (passes 1–4) and rolling resistance drop | `≤ 15%` vs Holm rig data |
| 6 | **Rankine & Coulomb passive walls** | Terzaghi (1943); Das (2010), ch. 13 | `N_γ`, `N_c`, `N_q`, failure angle `β = 45° − φ/2` over `φ ∈ [0°, 45°]` | `≤ 1e-9` relative |
| 7 | **Narrow blade 3D cutting** | McKyes & Ali (1977), *J. Terramechanics* 14(2) | Draft `H` and vertical `V` for `w = 0.05–0.15 m`, `α = 30°–90°` in sandy loam | `≤ 1e-6` analytical; `≤ 15%` measured |
| 8 | **Narrow tine critical depth** | Godwin & Spoor (1977), *J. Agric. Eng. Res.* 22(3) | Critical depth `d_c` and draft curve across `d / w = 1..8` | `≤ 15%` vs measured |
| 9 | **Excavator bucket breakout & cut** | Blouin, Hemami & Lipsett (2001), *J. Aerospace Eng.* 14(3) | 1.1 m bucket, 0.3 m cut in firm loam/clay: draft force trajectory & peak | `≤ 20%` vs published instrumented cuts |
| 10 | **Chisel and mouldboard plough draft** | ASABE Standard D497 (Agricultural Machinery Management Data; check the current edition's coefficients, the report recalled D497.4's); Swick & Perumpral (1988) | Draft per unit width in medium loam at `0.15–0.25 m`, `5–10 km/h`, at stated soil strength (cohesion dominates: 2–20 kPa moves the ratio from 0.28 to 1.56) | Inside the standard's own range (±50 % chisel, ±40 % plough); the plough only with mouldboard friction and landside (§4.2 D) |
| 11 | **Slope stability, bearing & discharge** | Culmann (1866); Terzaghi (1943); Vesić (1973); Beverloo et al. (1961); ISO 7451 | `H_c`, `H*(L)`, `q_u`, Beverloo `W`, ISO heap volume; relaxed cone repose angle | `≤ 1e-6` closed form; `±1.0°` relaxed cone |
| 12 | **Frozen soil & mud transition** | Andersland & Ladanyi (2004); Wong (2008) Table 2.3 (clay 25% vs 40% MC) | Sinkage jump at 40% MC mud; cohesion/stiffness jump at −5 °C frozen clay | Matches Wong 40% MC within `≤ 10%`; frozen `c` within published range |
| 13 | **Conservation, determinism & save** | Internal invariants | Exact `0` integer tick mass error; 1 vs 10 thread bit-identical hash; save/restore bit-identical | Exact (`0` diff) |
| 14 | **Fast `β*` search** | Dense scan | `α` 15–100°, `w` 0.03 m–∞, `d` 0.02–0.7 m, all soils; edge minima covered | `≤ 1e-4` relative |
| 15 | **Swept-volume cut** | Exact swept volume | One pass at 0.002–2 m/s | Within 1 %, independent of step size |
| 16 | **Ledger round trip** | Internal invariant | Cut → bucket → parcel → ground → relax → consolidate → erode → deposit | Exactly 0 ticks |
| 17 | **Dump settling** | Repose angle | 1.2 m³ and 25 t dumps settle; axial and diagonal flanks | ≤ 1.5 s and ≤ 8 s; flanks within ±1.5° of `θ` |
| 18 | **Elastoplastic pad** | Wong (2008) Table 2.3, every soil | Ramped and step loads on a 0.3 × 0.3 m pad | Ramped: Bekker within 2 % plus `p/k_u`; step: ≤ energy bound plus `p/k_u`; never above the surface; < 1 µm peak-to-peak after 1 s |
| 19 | **Hydraulic stall against a hardening cut** | 10 µs reference run | Stall position, pressure, reversals, relief heat | Within 1 mm; `p` = relief + override ± 1 bar; no reversals; relief heat = `p Q` |
| 20 | **Outrigger on thin soil** | Rigid bedrock | 30 t outrigger on 5 cm of loam over bedrock | Penetrates bedrock by ≤ 1 mm |
| 21 | **Caving, supports and edge failure** | Culmann; Bishop (1955) | `H_c` closed form; caving with rain; no caving behind a trench box; a loaded truck beside a fresh cut face tips when the surcharged face fails | Closed form `1e-6`; the rest event-based |
| 22 | **Excavator stall feel** | Wong T2.3; ISO 6015-class ratings (spec sheets ~95–115 kN arm force, ~130–160 kN bucket force for a 20 t class, as published) | 20 t excavator in Wong 25% MC clay; in loose sand with an empty bucket | Stalls the arm by `d ≈ 0.5 m` in clay; never in sand at `d ≤ 0.5 m` |
| 23 | **Micro-benchmarks before the scenes** | Budget | Query, commit, `β*`, relaxation per cell-pass (8 kinds) | ≤ 2.5 µs, ≤ 3 µs, ≤ 2.5 µs, ≤ 0.25 µs |
| 24 | **Erosion** | WEPP rill model; `air-water-hydro.md` RO-1 … RO-8 | No detachment below `τ_c`; water and every soil kind to the unit over a 1 h storm; incision rate against a published rill-flume measurement for one soil | Threshold exact; 0 units; ±30 % |

Tests 7 and 8 need the original soil-bin tables of McKyes & Ali (1977) and Godwin & Spoor (1977), which exist only as
scanned papers: the implementing agent must obtain them before claiming the ±15 % bounds.

---

## 9. Crates in the layer table and `--lab terrain`

### 9.1 Crate architecture (`crates/kn-guard/layers.txt`)

Following plan 19.2 and `docs/decisions.md` entry 9 (deep crates, feature folders, ~400-line target / 800-line limit,
index-only root files, no Bevy outside `game`/`app`), terrain forms its own parallel solver group at Layer 2 —
completely decoupled from `physics` and `networks`, meeting `physics` only in `group couple`:

```text
# Additions to crates/kn-guard/layers.txt
group terrain uses foundation
# couple, stress, game, app and tool: one set of group lines for every design, in consistency.md §1.2

# crate                GROUP    RANK
kn-terrain-soil        terrain  10
kn-terrain-tool        terrain  11
kn-terrain-contact     terrain  11
kn-terrain-world       terrain  12
kn-terrain             terrain  13
kn-couple-terrain      couple   21
kn-lab-terrain         game     32
```

| Crate | Purpose | Feature folders (all files ≤ 800 lines) |
| --- | --- | --- |
| `kn-terrain-soil` | Soil kinds, exact 625 µg `SoilLedger`, Bekker–Reece sinkage + unloading hysteresis, Janosi–Hanamoto & Wong hump shear, moisture/frost/compaction state modifiers, Terzaghi bearing, Culmann stability. | `soil/`, `ledger/`, `sinkage/`, `shear/`, `state/`, `bearing/`, `stability/` |
| `kn-terrain-tool` | Reece–McKyes–Ali–Swick cutting solver, Godwin–Spoor critical depth, ISO 7451 bucket + Beverloo discharge, dozer/grader blade carry & windrow, ripper fracturing, mouldboard plough. | `cutting/`, `bucket/`, `blade/`, `ripper/`, `plough/`, `discharge/` |
| `kn-terrain-contact` | `PatchQuery`, `PatchSample`, `PatchCommit`, multi-pass compaction, Lyasko slip-sinkage, Hegedus–Bekker longitudinal & lateral bulldozing (clean interface for `tyres-tracks-rail.md`). | `patch/`, `multipass/`, `bulldoze/` |
| `kn-terrain-world` | Macro LOD tiles (2–128 m), sparse 4×4 m fine patches (0.125 m), lazy 2×2 m loose blocks, Morton directory, parallel Jacobi relaxation & Culmann caving with halos, ballistic `SoilParcel`s, zstd region delta save/load, macro LOD delta baking. | `macro_tile/`, `patch/`, `loose/`, `relax/`, `cave/`, `parcel/`, `stream/`, `save/` |
| `kn-terrain` | Thin facade: `TerrainWorld`, 5-phase deterministic step, 1 Hz weather/moisture/frost tick, profiler scopes, re-exports. | `world/`, `weather/` |
| `kn-couple-terrain` | Joins `kn-physics` & `kn-terrain`: tool bounded plastic cutting rows, implicit damping wrenches, soil-compliant contact rows, rigid heightfield contacts, conservative bucket payload updates, sorted commit dispatch. | `tool_rows/`, `ground_rows/`, `payload/`, `step/` |
| `kn-lab-terrain` | Bevy `--lab terrain` visual benches, dynamic terrain chunk/displacement rendering, diagnostic overlays, live F3 budget panel. | `benches/`, `mesh/`, `overlay/`, `hud/`, `sim/` |

**Incremental build speed impact:** Changing a soil curve or cutting formula rebuilds only `kn-terrain-*`,
`kn-couple-terrain`, `kn-lab-terrain` and `kinetic` — never `kn-physics` or `kn-net`. Changing an electrical or
hydraulic element never touches any terrain crate.

### 9.2 `--lab terrain` for the agent player

`kinetic --lab terrain` boots into ten interactive benches (keys `1`–`9` and `0`, `[`/`]` scale, `R` reset, `V` cycles visual
overlays, `M` cycles moisture dry/moist/saturated, `F` toggles freeze/thaw, `F3` performance & budget panel, hover
point-and-read on every cell/tool):

1. **Bench 1 — Bevameter (Sinkage & Shear Rig):** Eight hydraulic plates and shear rings testing all 8 soil kinds side
   by side, plotting live loading/unloading `p(z)` hysteresis and `τ(j)` curves against the analytical reference.
2. **Bench 2 — Wheel & Track in Mud, Sand, Peat & Snow:** Driven test wheel (adjustable load, inflation pressure, slip)
   and crawler track making 4 consecutive passes across strips of sand, loam, 40% MC clay mud, peat and snow — showing
   multi-pass hardening, slip-sinkage, belly-out high-centring, and airing-down recovery.
   As built (`docs/decisions.md` §820): a 650/65R38 on a 120 kW tractor's load and the excavator's two tracks, each on a
   carriage that holds its speed, line and level and leaves it to sink, four passes a lane and then fresh ground beside
   it; `I`/`K` load, `J`/`L` air, `Y`/`H` slip while they run, and each pass's sinkage, pull and efficiency on the panel.
3. **Bench 3 — Excavator Trench & Spoil Heap:** Coupled hydraulic crawler excavator (`kn-net-fluid` + `kn-physics` +
   `kn-terrain`) with manual controls (its levers on keys, `G` back to the scripted dig cycle) excavating layered loam/clay/sand
   to bedrock, pouring ballistic streams onto a repose-angle spoil heap, and demonstrating sand caving vs vertical clay
   walls.
4. **Bench 4 — Dozer, Ripper & Tractor Plough:** Three parallel test lanes: a 40 t dozer (its levers on keys, `G` gives them back) pushing a 50 m³ pile with
   windrows, a ripper fracturing frozen/compacted clay ahead of a blade, and a tractor with 3-point hitch draft control
   pulling a 4-furrow mouldboard plough.
5. **Bench 5 — Outrigger Bearing & Rain-Induced Slope Failure:** Narrow crane outrigger punching through wet clay
   beside a spread cribbing mat holding steady, next to a clay cut bank that caves when rain saturates it.
6. **Bench 6 — Monster Stress Preview:** Live view of T1 (100 m trench) and T2 (100 vehicles in mud) at 1×–8× with
   green/red F3 budget lines and live `Δmass = 0` ledger readout.
7. **Bench 7 — Rain and Running Water (`air-water-hydro.md` §2.4):** A cloudburst on three spoil heaps of sand, loam and
   clay beside their pits, a stream let out on top of each: the water cuts gullies, runs brown and fills the pits. A spade
   (`X` digs, `C` lays, in any bench) leads it off or banks it up.
8. **Bench 8 — Stony Clay (§3.9):** T1's excavator trenches through clay a thirtieth of which is boulders of 0.25 to 0.6 m,
   each hidden until the bucket or the spade (`X`) comes down to it.
9. **Bench 9 — Hand Shovel (§4.2 E):** a shovel digs a trench in loam at ten strokes a minute with a person's strength; the
   panel reads the kilograms on it, the bank dug an hour and the watts it takes.
10. **Bench 10 — Tipped Buckets (§4.2 A):** dry sand, moist loam, sticky clay and slurry in four like buckets, turned over,
   held and shaken; the panel reads the tilt each ran at and what is left in it.
11. **Bench 11 — Hillsides (§3.10):** a felled hillside and a wooded one over a gravel road in days of rain, an hour of it a second. The felled one
    comes down over the road and takes a hut with it; the wooded one, as wet, holds.
12. **Bench 12 — Rollers (§3.7):** two 12 t rollers side by side on loam laid loose 0.3 m thick over a bed that trucks have packed, one shaking its drum
    at 30 Hz and one not: each goes up its ramp, over the lift and back, and the panel tells its blows, its meter and how its drum goes.
13. **Bench 13 — A Slide That Dams a Stream (§3.12, `Backspace`):** a sandy hillside over a stream in flood lets go after two days of rain, an hour of it a second, or at once
    where it starts saturated (`M`). The bed below falls dry and a lake rises above until it runs over; the spade (`X`) digs it a channel.
14. **Bench 14 — Clay Banks (§3.13, `\`):** two pieces of a clay bank over a gravel road, a hut on each, in days of rain, an hour of it a second. The bare one slips on a round surface deep in the clay and takes its
    hut down with it; the one with a berm of gravel on its foot, as wet, stands.
15. **Bench 15 — Wheel loader (decisions §1052 to §1058):** a 16 t loader on a rolled gravel yard takes a stockpile away bucket by bucket and tips it on a heap
    beside, on its own engine and oil; its driver loads on a Y, or a person has it (`Y` `H` drive, `B` `N` steer, `I` `K` arms, `J` `L` bucket, `Z` parking brake, `O` engine off or on, `G` back to its driver).
16. **Bench 16 — A Field's Gate (§3.14, `'`):** tractors bring wet clay out onto a dry road, and three pickups behind them brake from 50 km/h at one line: on the clean lane, on the mud, and on the mud with worn tyres.
20. **Bench 20 — A Concrete Yard Driven Over (`decisions.md` §1269, `;` three times):** the wheel loader goes back and forth over a yard of twelve bays that lie level with rolled gravel, its wheels on the slabs and not on the ground under them.

**Visual overlays (`V`):** PBR surface → soil kind & loose depth → moisture & frost depth → compaction/pre-consolidation
stress → live tool force vectors (`H`, `V`, McKyes failure wedge `β*`, Terzaghi `p / q_u`).

**Agent-player visual checklist (`docs/agent-player.md`):** zero cracks or Z-fighting at 4 m fine-patch seams; visible
sunken ruts and lateral berms; realistic repose-angle spoil heaps; no sinking through bedrock; green F3 budget bars and
`Δmass = 0` across all ten benches.

**As built** (`decisions.md` §1230): bench 5 has a trench that stands while its box is in it.

---

## 10. Risks and open questions

### 10.1 Technical risks

1. **GPU terrain update cost in Scene T2 (100 vehicles in mud):** Rebuilding CPU triangle meshes for 200+ dirty 4 m
   patches at 60 Hz could bottleneck rendering. *Mitigation:* Physics stays purely data-oriented in `kn-terrain`; the
   renderer should upload dirty 32×32 height/material patches into a GPU displacement atlas (`queue.write_texture`:
   200 × 32 × 32 × 8 B = 1.6 MB/frame, < 0.2 ms on M4 unified memory) rather than rebuilding CPU index/vertex buffers.
2. **Stiff hydraulic + plastic cutting coupling at 240 Hz:** An excavator bucket hitting bedrock or frozen clay couples
   a stiff hydraulic cylinder (`kn-net-fluid`) with a bounded plastic cutting row (`kn-couple-terrain`) on an
   articulated tree (`kn-physics`). *Mitigation:* Use `kn-constraint`'s existing active-set/PGS bounded rows with
   implicit hydraulic damping and test directly in the fuzzer with 1e8 stiffness ratios and abrupt bedrock impacts.
3. **Sub-cell aliasing on narrow rippers (`w = 0.08 m < 0.125 m`):** Cutting forces use exact tool width `w` in
   Godwin–Spoor/Reece (never quantized to cell width), while cell fracture/compaction applies fractional overlap
   weighting `f_area ∈ (0, 1]` to prevent sawtooth force ripples.
4. **Fine-to-macro LOD visual popping:** Excavated quarries and deep trenches must blend seamlessly from 0.125 m fine
   patches into 2 m macro tiles. *Mitigation:* Auto-allocate a 1-patch guard ring when deformation nears a patch edge,
   clamp outer vertices to macro bilinear height, and bake ≥ 5 cm mean deltas into Macro LOD 0–2.
5. **Save-file bloat over long careers:** Driving hundreds of kilometres on dirt tracks could dirty tens of thousands
   of patches. *Mitigation:* Persist only patches exceeding a significance threshold (`|Δbank| ≥ 3 mm` or loose mass >
   0.5 kg) with RLE + zstd per 1 km² region.

### 10.2 Open questions

1. **Cell size confirmation (`0.125 m` vs `0.10 m` vs `0.0625 m`):** We recommend `0.125 m` (power-of-two macro alignment,
   exact binary float, exact 625 µg integer ledger, 16 KiB/patch). `0.0625 m` quadruples memory (~360 MiB in T2) and
   relaxation cost; `0.10 m` breaks power-of-two tile nesting. Confirm `0.125 m` before implementation.
2. **`kn-physics` external row & payload hooks (decided 2026-12-11, `machines.md` §9.2 Q1 and [`consistency.md`](consistency.md) §2: they land in the physics core at the start of Phase 1c):** `kn-physics` exposes
   terrain-agnostic `ExternalRow` with a **one-sided** bounded kind for soil (`consistency.md` §2; `Bounded` itself is
   two-sided), `BodyDamping` **folded into the link's articulated inertia** (its symmetric positive part, never solver
   rows; `consistency.md` §2), and `set_body_payload` so `physics` and `terrain` remain strictly decoupled.
3. **Surface water / water-table ownership: decided (2026-12-11, `air-water.md` §9.2; amended 2026-12-12, `docs/decisions.md` §27):** terrain keeps soil moisture and thin puddles (`puddle_depth_mm`, 0–255 mm) **everywhere except on active patches**, where `kn-water-surface`'s `runoff/` owns the water depth (about 50 × 50 m around active digs and the player, `air-water-hydro.md` §2.4) and terrain's byte is only a cache for tyres; `kn-water-surface` (Phase 1f) also owns open water and merges puddles on query; the road water film is weather's (`weather-precip.md` §1.1). `PatchSample.water_depth` is composed by `kn-couple-terrain` in one order: open water, then run-off on active patches, then terrain's puddle, then weather's film ([`consistency.md`](consistency.md) §2).
   **Dug basins** (pre-validation 2026-12-12): water deeper than 255 mm in ground dug during play is a **dug-basin
   water body owned by `kn-water-surface`** (`air-water-hydro.md` §2). Its level comes from its volume through the
   heightfield's hypsometry. It fills by seepage through the walls and floor (Darcy, with Dupuit's approximation, at
   the soil's `K_sat`), by rain and by run-off; it softens and caves its walls (buoyant unit weight, loss of suction,
   §4.3); and it exposes a fluid port that a **placed pump's suction hose** in the water draws from (`kn-net-fluid`).
   A trench below the water table therefore floods and must be pumped out, a construction task (plan §23).
4. **Destructibility of paved roads: decided (owner, 2026-12-11): only at work sites.** Rippers, breakers and
   excavators can tear up asphalt and concrete only inside work sites (quarries, building sites, farms, and land the
   player owns or has a contract to work, PLAN §20 and §23). Elsewhere a paved road is not diggable, so the world's road
   network stays drivable. The strata palette still gets a road-surface layer with its own strength (asphalt and
   concrete slabs over a compacted base) for the work sites, where broken material becomes rubble or loose soil
   parcels. (The owner's first answer said anywhere; their later answer, given with the other three, says work sites,
   and that is the one recorded.)
   Built for concrete laid in bays, which a breaker or its own weight breaks up (`docs/decisions.md` §1262).
5. **Rut healing: decided (owner, 2026-12-11): shallow ruts heal slowly with weather.** Unpaved ruts under 5 cm
   smooth over simulated weeks of rain and freeze-thaw. Healing moves soil within the cell's neighbourhood (a slow
   diffusion driven by rain and frost cycles), so the mass ledger stays exact; deeper ruts and dug ground stay until
   graded. **Healing applies everywhere** (pre-validation 2026-12-12): a patch that was not resident catches up on load
   from its region's last-update step and the weather history integral (§2.5), so ruts do not heal only near the
   player. **Built** (`decisions.md` §695): `Terrain::heal` by WEPP's law for the rain on bare soil, laid on by the weather's
   feed, which keeps what rain a patch has yet to be given. Each thaw slumps them too, by Gatto's frozen ruts, and
   loosens their floors (§883).
6. **Tyre contact sample budget (`docs/design/tyres-tracks-rail.md`):** Confirm whether the fixed 16-sample stack array
   in `PatchQuery` covers all planned tyre brush models (including wide agricultural/flotation tyres and duals) and
   multi-link crawler shoes without needing dynamic allocation.
7. **Time skips and erosion: decided (accepted by the parent agent under the owner's delegation, 2026-12-12;
   `docs/fidelity.md`, accepted additions):** a time skip heals ruts by the catch-up rule, with the weather, but carves
   no new creeks; run-time erosion (§3.8) runs only in simulated real time.
8. **Far vehicles on soft ground** (pre-validation 2026-12-12, for `lod-systems.md`): LOD vehicles read Macro LOD 0
   only, so a far truck in a soaked field never bogs, against the fidelity rule "far away is simpler, never
   different". The reduced model needs lumped terramechanics from the macro cell's soil and moisture (Bekker rolling
   resistance and a bogging threshold); ruts may be skipped. **Done:** `lod-systems.md` §1 gives far vehicles one
   lumped Bekker sample per wheel on the macro soil state at LOD2.

---

## 11. References

- Andersland, O. B., & Ladanyi, B. (2004). *Frozen Ground Engineering* (2nd ed.). John Wiley & Sons. ISBN `978-0-471-61549-1`.
- Bekker, M. G. (1956). *Theory of Land Locomotion*. University of Michigan Press.
- Bekker, M. G. (1969). *Introduction to Terrain-Vehicle Systems*. University of Michigan Press. ISBN `978-0-472-04144-2`.
- Beverloo, W. A., Leniger, H. A., & van de Velde, J. (1961). The flow of granular solids through orifices. *Chemical Engineering Science*, 15(3–4), 260–269. DOI `10.1016/0009-2509(61)85030-6`.
- Blouin, S., Hemami, A., & Lipsett, M. G. (2001). Review of resistive force models for earthmoving processes. *Journal of Aerospace Engineering* (ASCE), 14(3), 102–111. DOI `10.1061/(ASCE)0893-1321(2001)14:3(102)`.
- Culmann, K. (1866). *Die graphische Statik*. Meyer & Zeller, Zürich.
- Das, B. M. (2010). *Principles of Geotechnical Engineering* (7th ed.). Cengage Learning. ISBN `978-0-495-41130-7`.
- Godwin, R. J., & Spoor, G. (1977). Soil failure with narrow tines. *Journal of Agricultural Engineering Research*, 22(3), 213–228. DOI `10.1016/0021-8634(77)90044-0`.
- Holm, I. C. (1969). Multi-pass behaviour of pneumatic tires. *Journal of Terramechanics*, 6(3), 47–71. DOI `10.1016/0022-4898(69)90128-1`.
- ISO 7451:2007. *Earth-moving machinery — Volumetric ratings for hoe-type and grab-type buckets of hydraulic excavators and backhoe loaders*.
- Janosi, Z., & Hanamoto, B. (1961). The analytical determination of drawbar pull as a function of slip for tracked vehicles in deformable soils. *Proc. 1st International Conference on the Mechanics of Soil–Vehicle Systems*, Turin, pp. 707–736.
- Lyasko, M. (2010). Slip sinkage effect in soil–vehicle mechanics. *Journal of Terramechanics*, 47(1), 21–31. DOI `10.1016/j.jterra.2009.08.005`.
- McKyes, E. (1985). *Soil Cutting and Tillage* (Developments in Agricultural Engineering, Vol. 7). Elsevier. ISBN `978-0-444-42548-5`.
- McKyes, E., & Ali, O. S. (1977). The cutting of soil by narrow blades. *Journal of Terramechanics*, 14(2), 43–58. DOI `10.1016/0022-4898(77)90001-5`.
- Nedderman, R. M. (1992). *Statics and Kinematics of Granular Materials*. Cambridge University Press. ISBN `978-0-521-40435-8`.
- Peurifoy, R. L., Schexnayder, C. J., & Shapira, A. (2006). *Construction Planning, Equipment, and Methods* (7th ed.). McGraw-Hill. ISBN `978-0-07-296420-2`.
- Potyondy, J. G. (1961). Skin friction between various soils and construction materials. *Géotechnique*, 11(4), 339–353. DOI `10.1680/geot.1961.11.4.339`.
- Reece, A. R. (1964). The fundamental equation of earth-moving mechanics. *Proc. Institution of Mechanical Engineers: Conference Proceedings*, 179(3F), 16–23. DOI `10.1243/PIME_CONF_1964_179_134_02`.
- Reece, A. R. (1965). Principles of soil–vehicle mechanics. *Proc. Institution of Mechanical Engineers: Automobile Division*, 180(9), 45–66. DOI `10.1243/PIME_AUTO_1965_180_009_02`.
- Senatore, C., & Sandu, C. (2011). Off-road tire modeling and the multi-pass effect for vehicle dynamics simulation. *Journal of Terramechanics*, 48(4), 265–276. DOI `10.1016/j.jterra.2011.06.002`.
- Sumner, R. W., O'Brien, J. F., & Hodgins, J. K. (1999). Animating sand, mud, and snow. *Computer Graphics Forum*, 18(1), 17–26. DOI `10.1111/1467-8659.00299`.
- Swick, W. C., & Perumpral, J. V. (1988). A model for predicting soil-tool interaction. *Journal of Terramechanics*, 25(1), 43–56. DOI `10.1016/0022-4898(88)90061-4`.
- Terzaghi, K. (1943). *Theoretical Soil Mechanics*. John Wiley & Sons.
- Vesić, A. S. (1973). Analysis of ultimate loads of shallow foundations. *Journal of the Soil Mechanics and Foundations Division* (ASCE), 99(SM1), 45–73.
- Wong, J. Y. (2008). *Theory of Ground Vehicles* (4th ed.). John Wiley & Sons. ISBN `978-0-470-17038-0`.
- Wong, J. Y. (2010). *Terramechanics and Off-Road Vehicle Engineering* (2nd ed.). Butterworth-Heinemann. ISBN `978-0-7506-8561-0`.
- Wong, J. Y., & Preston-Thomas, J. (1983). On the characterization of the shear stress–displacement relationship of terrain. *Journal of Terramechanics*, 19(4), 225–234. DOI `10.1016/0022-4898(83)90028-9`.
- Wong, J. Y., & Reece, A. R. (1967). Prediction of rigid wheel performance based on the analysis of soil–wheel stresses. Part I: Performance of driven rigid wheels; Part II: Performance of towed rigid wheels. *Journal of Terramechanics*, 4(1), 81–98 & 4(2), 7–25. DOI `10.1016/0022-4898(67)90105-X`.
- Bishop, A. W. (1955). The use of the slip circle in the stability analysis of slopes. *Géotechnique*, 5(1), 7–17.
- Coutts, M. P. (1986). Components of tree stability in Sitka spruce on peaty gley soil. *Forestry*, 59(2), 173–197.
- Bates, P. D., Horritt, M. S., & Fewtrell, T. J. (2010). A simple inertial formulation of the shallow water equations for efficient two-dimensional flood inundation modelling. *Journal of Hydrology*, 387, 33–45.
- Hemami, A. (1994). Modelling, analysis and preliminary studies for automatic scooping/loading in a mining machine. Ph.D. thesis, McGill University (accumulated-soil resistance).
- Luengo, O., Singh, S., & Cannon, H. (1998). Modeling and identification of soil–tool interaction in automated excavation. *Proc. IEEE/RSJ IROS*.
- Nearing, M. A., Foster, G. R., Lane, L. J., & Finkner, S. C. (1989). A process-based soil erosion model for USDA-Water Erosion Prediction Project technology. *Transactions of the ASAE*, 32(5), 1587–1593.
- Flanagan, D. C., & Nearing, M. A. (eds.) (1995). *USDA Water Erosion Prediction Project: Hillslope Profile and Watershed Model Documentation*. NSERL Report 10.
- Proctor, R. R. (1933). Fundamental principles of soil compaction. *Engineering News-Record*, 111; ASTM D698, Standard test methods for laboratory compaction characteristics of soil using standard effort.
- Wagner (2025). Derivation of the fundamental earthmoving equation for sloped terrain. arXiv `2505.19330` (verify before use).

---

## Pre-validation (2026-12-12)

Applied from `docs/research/prevalidate-terrain-digging.md` (§6.4, corrections 1–16) and the digging-bar note
(player expectations from public reviews). Every cost figure added is the report's estimate from operation counts and
Python prototypes, priced against the measured core (decisions §25, round 10: ~1 ms per 150-body vehicle, scene E's
0.26 ms network step); none was measured in the real code.
- §2.4: bank in 40 µm units with a carried remainder; a fill layer; the puddle byte; a ≤ 4-kind loose palette with a
  height cache; memory re-estimated (corrections 5, 6).
- §2.5: streaming blocks on missing deformed patches, with a resident index and a randomised-I/O test; healing
  catches up on load (corrections 11, 12).
- §3.1, §6.2.2: the elastoplastic ground row replaces the tangent-stiffness row; bedrock and protected paving are rigid
  contacts; per-soil cited `k_0`, `A_u` (corrections 7, 11).
- §3.5: clay's default state stated; clay swell 1.35 (correction 16). §3.6: the frozen-strength form flagged
  unverified (correction 11). §3.7: Proctor moisture; tilled soil stays bank (correction 6).
- §3.8, §3.9, §4.2 E, §4.3, §4.4 (new): run-time erosion (aligned with the prototyped run-off design of
  `prevalidate-air-water-weather.md` §6: local-inertial water, WEPP soil, 30 Hz, 0.06–0.16 ms), boulders and root plates, the hand shovel, trench supports,
  edge failure under load, repose hysteresis and clods, design surfaces and production tracking (digging bar;
  corrections 10). The guidance parts themselves belong to `computers-hardware.md`, trees' stems to
  `world-buildings-vegetation.md`, the shovel action to `person*.md`.
- §4.1: `β*` cost 1.5–2.5 µs; validity `α ≤ 100°`; strip-summed depth; sloped-surface FEE (correction 3).
- §4.2: swept-volume cut; ledger surcharge replacing the uncited `q_fill`; tipping bodies as sliding loads; blade pile as
  terrain cells; plough mouldboard friction and landside (correction 4).
- §6.2.1: a one-sided bounded row and a dependent `V` row, not `Kind::Bounded` (correction 8). §6.3: why
  `set_body_payload` and not `set_mass` (correction 9).
- §5.1: `rigid_mu_*` removed; texture and films instead, the tyre owns μ (correction 13).
- §7.2: terrain-only (1c) and total (end of Phase 1, LOD on) budgets split; totals re-estimated from the measured core;
  query and relaxation costs corrected (corrections 1, 2).
- §8: tests 14–24 added; test 10 bounded by the standard's own range.
- §10.2: dug-basin water owned by `kn-water-surface` (correction 14); healing everywhere; Q7 time skips (owner to
  confirm, since accepted); Q8 far-vehicle terramechanics for `lod-systems.md` (correction 15, outside this file, since done).

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`, `docs/research/verified-reference-data-A.md`,
`docs/decisions.md` §27): `cut_fill` limited to the engineering view (production tracking, the career's measures);
programs and their screens read their own sensors (C8, N5's survey side); a shovelful's mass is the cut's, the blade
width from the catalogue (C9, N2); heavy clay WES 25% MC at `c = 69.95 kPa` (C11); the frozen strength by Andersland &
Ladanyi's power law, fitted to data (reference A, unverifiable item 2); T2's breakdown on the one divisor, 4.0 P-units,
and the scene headers name them (C2, S10); Q2 matches the seam table and Q8 is marked done (S6); Q3 gives run-off the
depth on active patches (C13); Q7 accepted; the report cited at `docs/research/` (N1).
