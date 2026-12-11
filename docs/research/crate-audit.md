# Build-vs-buy audit: are we reinventing wheels? (2026-12-11)

Scope: every current and planned subsystem of the rebuild (`kinetic-rebuild`, read only), against the best permissive
Rust crates. Rules applied: permissive licences only (`deny.toml`), bit-identical simulation on 1 and N threads and
across machines, safe Rust outside audited boundary crates, macOS on an M4 now, portable code. Crate facts (version,
last release, 90-day downloads, licence) are from crates.io on 2026-12-11. The sparse solver claims are measured; the
bench is in `kinetic-research/crate-audit/faer-bench/` (its own crate and `target/`), and the raw output is in
`results.txt` and `results-ldlt-*.txt` there.

## Verdict

**Mostly not.** Where it matters most, building our own is right and measured: the multibody core (decisions §1,
Rapier rejected with numbers), the multi-domain network solver, the space-frame solver, the constraint blocks'
rank-revealing LDLᵀ, `kn-units`, the libm-backed `Complex`, and the deterministic FFT for the simulated ocean. No
permissive crate does these jobs, or does them deterministically. We already use the best crate for collision
(parry3d-f64), maths (glam + libm), threading (rayon), SIMD (wide), serialisation (serde), the UI and text stack
(Bevy's `bevy_ui`, taffy, parley and swash), audio I/O (cpal, rtrb) and scripting (mlua + Luau).

**For sparse LU, faer is not the answer for our networks.** On a scene-E-like 629-unknown hydraulic matrix, faer's
sparse LU refactorises in about 63 µs, which is **4.3× slower than today's kn-sparse (14.7 µs)** and 11× slower than
kn-sparse with the planned op-list (5.7 µs, bit-identical to today's factors). faer redoes partial pivoting and the
reach search on every refactorisation and has no fixed-pivot "refactor" mode. faer wins only where the factor is
heavy, and only in its supernodal path, whose dense kernels (`gemm`) choose code at run time from the CPU brand and
cache sizes and use fused multiply-add. That path is not bit-portable across Mac models.

**We are reinventing in three planned places, and one small current one:**
1. **The exact geometric predicates, constrained Delaunay triangulation and 2D booleans** planned in
   `kn-geom`/`kn-mesh`. These exist as `robust`, `spade` and `i_overlay`.
2. **The minimum-degree ordering in kn-sparse.** AMD (the `amd` crate, BSD-3, pure safe Rust) orders a 10k mesh in
   1–1.5 ms instead of 140–164 ms, with 22 % fewer flops.
3. **kn-structure solves a symmetric stiffness matrix with a general LU.** A simplicial LDLᵀ (faer, pinned to its
   scalar path, or our own) halves the work: 3.5 ms against 7.6–8.2 ms on the 10k mesh.
4. **Binary saves and profiling are not chosen yet.** postcard and Tracy are the answers. Do not use bincode: its
   3.0.0 release is a `compile_error!` tombstone, and the project has been unmaintained since December 2025.

## The table

Verdicts: **best** = using the best; **own ✓** = rightly our own; **switch** = reinventing; **add** = a gap a
crate fills.

| Subsystem | What we use or plan | Best permissive crate(s) | Verdict | Action |
|---|---|---|---|---|
| Multibody physics | Own: `kn-physics`, `kn-articulation` (Featherstone), `kn-constraint`, `kn-rope` | Rapier 0.36 (Apache-2.0), Avian 0.8 (MIT/Apache) | **own ✓** | Decisions §1 measured it: no physical joint forces, chains drift, no gear torque readout. Rapier has moved from 0.31 to 0.36, but those faults come from its maximal-coordinate impulse joints, so a re-test would not change the verdict. |
| Collision, narrow phase | parry3d-f64 0.31.1, `enhanced-determinism` | parry3d-f64 (Apache-2.0, active, 1.3 M dl/90d) | **best** | Keep it. Keep `enhanced-determinism`: it is what turns off parry's SIMD and routes its maths through libm. |
| Collision, broad phase | Own persistent uniform grid (`kn-contact/src/broad.rs`) | parry's BVH | **own ✓** | It takes 0.5 ms of the 10k-box step, is simple and deterministic, and is tuned for settling piles. Re-measure against parry's BVH only if it grows. |
| Sparse LA, networks (MNA) | Own `kn-sparse` (minimum degree, symbolic once, no-pivot LU) | faer 0.24.4 (MIT, active); nothing else credible (below) | **own ✓**, with 2 fixes | Build the op-list refactorisation: measured 2.3–2.6× and bit-identical. Order by AMD for large or meshy networks. Do not switch to faer LU (bench). |
| Sparse LA, structure (space frame) | `kn-sparse` LU on a symmetric stiffness `K` | faer sparse LDLᵀ/Cholesky | **switch, in part** | Use a symmetric LDLᵀ: faer's simplicial path (pin `FORCE_SIMPLICIAL`, `Par::Seq`) or our own up-looking LDLᵀ in kn-sparse. 2.2× faster factor, half the storage (2.08 M entries today). |
| Sparse ordering | Own exact minimum degree on `BTreeSet`s | `amd` 0.2.2 (BSD-3, pure Rust, 0 `unsafe`, needs only num-traits; a port of SuiteSparse AMD, itself BSD-3); faer's `amd` module (MIT) | **switch** | Use the `amd` crate. It is mature but no longer updated (2022), and AMD is a finished algorithm. It is integer-only except one `sqrt` for the dense threshold, so it is deterministic. Hashes change once. |
| Dense small LA | glam `DVec3`/`DMat3`/`DQuat` (f64, libm); own 6-D spatial algebra (`kn-body/spatial.rs`); own rank-revealing LDLᵀ (`kn-constraint/dense.rs`) | nalgebra 0.35 (Apache-2.0), faer dense | **best** + **own ✓** | glam is right and matches Bevy. The block LDLᵀ's pivot rule (largest share of its free-body `reference`, minimum-norm answer) exists in no crate. faer dense uses NEON FMA chosen at run time. Keep everything. |
| Network solver (all domains) | Own `kn-net*` | None: no permissive multi-domain MNA library in Rust; SPICE engines are C and electrical only | **own ✓** | Keep it. |
| Structure model | Own `kn-structure` (direct stiffness, McGuire et al.) | No mature permissive Rust frame FEM | **own ✓** | Keep it; change only its linear solve (row above). |
| Procedural world: geomorphology, erosion, hydrology | Own, planned | None of quality in Rust | **own ✓** | Keep it. |
| Noise | None on the CPU (terrain is erosion-based; cloud and texture noise are GPU shaders) | `noise` 0.9 (MIT/Apache, last release 2024), `fastnoise-lite` 1.1.1 (MIT, 2024) | **own ✓** if needed | If simulation-side noise is ever needed, write about 100 lines of value or simplex noise on `kn_math::det`, or check a crate for std transcendentals first. |
| Exact predicates and CDT (roads, junctions, body designer, meshgen) | Own, planned ("Shewchuk-style", `kn-geom`, `builder-meshgen.md` §5) | `robust` 1.2 (MIT/Apache; Shewchuk's public-domain predicates); `spade` 2.15.1 (MIT/Apache, `#![forbid(unsafe_code)]`, CDT plus quality refinement, 7.8 M dl/90d) | **switch** | Use `robust` + `spade`. Before adopting, add a two-run and 1-vs-N hash test: spade uses std `HashSet`s for membership. Ours would be months of hard, bug-prone code. |
| 2D booleans (profiles, openings, bevels) | Own, planned ("made robust by integer coordinates") | `i_overlay` 9.3 (MIT/Apache, integer-snapped, active, used by `geo`) | **switch** | Use `i_overlay` and check its determinism the same way. `kurbo` (Apache/MIT) for Bézier and arc edges; clothoids stay ours (`kn-align`). |
| 3D CAD kernel | None, by design (`builder-meshgen.md` T2) | truck (Apache-2.0, last release 2024), fornjot (early); mature kernels are LGPL | **own ✓** | Constructive generators are the right call. |
| Terrain and heightfields | Own layered heightfield + terramechanics; parry `HeightField` for rigid contacts | None for terramechanics | **own ✓** | Keep it. |
| Water, ocean spectrum FFT | Own radix-2 FFT, about 120 lines (`air-water.md` §4) | rustfft 6.4 / realfft 3.5 (MIT/Apache) | **own ✓** (simulation) | rustfft takes its twiddles from std `sin`/`cos` (the platform libm) and picks SIMD at run time on x86: not bit-portable. Ours uses libm. |
| Audio DSP | Own small DSP set; realfft for HRTF convolution | kira 0.12 (MIT/Apache), fundsp 0.23 | **own ✓** | Justified by determinism, offline rendering and the exact parameter model (`sound.md` §7.3). Not simulation state, so realfft is fine here. |
| Audio I/O and codecs | cpal (device), rtrb (rings), hound (WAV), claxon (FLAC), lewton (Vorbis) | Same | **best** | claxon has had no release since 2020; it is stable, finished code, so keep it. symphonia is MPL-2.0 and rightly excluded. |
| Scripting | mlua 0.12.3 (MIT) + vendored, patched `luau0-src` | Same; wasmi 2.0 (MIT/Apache, pure Rust, built-in fuel metering) is the alternative | **best** for the owner's choice of Luau | Keep it. The patch set (P1–P4) is the long-term cost. wasmi would remove both the `unsafe` boundary and the patches, but the language is the owner's call. |
| UI | `bevy_ui` + `bevy_ui_widgets` + own `kn-ui` look; no egui in the game | Same | **best** | Keep it. |
| Text and fonts | Bevy's `bevy_text`: parley 0.11, swash, taffy | Same | **best** | Keep it. |
| Localisation | `fluent-bundle` (Apache/MIT) | Same | **best** | Keep it. |
| Data files | RON (families, balance, contracts, input map) | ron 0.12.3 (MIT/Apache) | **best** | Canonical output needs our own sorting (`BTreeMap`) and fixed float formatting on top; ron's pretty printer does not sort. |
| Agent protocol | serde + serde_json | Same | **best** | serde_json writes floats with ryu (shortest round-trip), which is deterministic. |
| Binary saves | Not chosen | postcard 1.2 (MIT/Apache, documented stable wire format); rkyv 0.8 (MIT) for zero-copy | **add** | postcard for saves. rkyv only if world packs are memory-mapped; `memmap2` needs `unsafe`, so put it in a boundary crate. **Not bincode** (tombstone release, unmaintained since 2025-12). |
| Compression | zstd for the world pack (planned) | zstd 0.14 (BSD-3, C via FFI), ruzstd 0.9 (MIT, pure Rust), lz4_flex 0.14 (MIT, pure Rust) | **best** | zstd for the offline bake; ruzstd to decode at run time if we want pure Rust; lz4_flex where decode speed matters most. |
| Profiling | memory-stats + own overlay; Tracy planned (`PLAN.md` §8.3) | tracy-client 0.19 / Bevy's `trace_tracy` feature (MIT/Apache); puffin 0.20 | **add now** | Turn on Bevy's `trace_tracy` and add `tracing` spans in the solver crates behind a `profile` feature. The research synthesis asks for per-step counters first. |
| Tests | nextest, cargo-deny, own scenario tests | insta 1.49 (Apache-2.0) for golden traces | **best** | Optional: insta for §17's "test-bench golden traces" if they become files. |
| Property tests and fuzzing | Own seeded fuzzer (`kn-stress`, SplitMix64, replay by seed) | proptest 1.12 (shrinking); cargo-fuzz + arbitrary; bolero | **own ✓** + **add** | Keep the scene fuzzer, which is structured and deterministic. Add proptest for unit-level invariants: our fuzzer cannot shrink a failure. Add cargo-fuzz for parsers (RON loader, save loader, Luau host API, which `computers.md` already wants under ASan). |
| Benchmarking | Own examples with `Instant` + the `kn-stress` budget gate | criterion 0.8, divan 0.1.21 | **own ✓** + **add** | The scene budgets are rightly ours. Add divan for per-kernel micro-benchmarks (the research's "≤ 4 ns per evaluate-and-stamp" acceptance). |
| Threading | rayon 1.12 (+ Bevy task pools) | Same; crossbeam-channel | **best** | Keep it. Rule: never use rayon's float `sum`/`reduce`, whose split points vary with stealing. Today's use (`for_each`, `collect`) keeps order. |
| Maths and transcendentals | libm 0.2 behind `kn_math::det`; glam `libm` feature | Same | **best** | Keep it. Stay on Bevy's glam (0.33); 0.34.3 is out. |
| Units | Own `kn-units` (914 lines) | uom 0.38 (Apache/MIT) | **own ✓** | uom costs heavy compile time and gives opaque errors; ours fits and is small. |
| Complex numbers | Own `kn_math::Complex` (133 lines, libm) | num-complex 0.4.6 | **own ✓** | num-complex's `abs`/`arg`/`exp` go through std (the platform libm), so they are not bit-portable. |
| Portable SIMD | wide 1.7.1, behind `kn-constraint/src/lone/wide.rs` | Same | **best** | Our wrapper avoids wide's `mul_add`. Keep it that way (see small wheels). |

**Not credible, checked:** `sprs` 0.11 (no LU; its `sprs-ldl` is **LGPL-2.1**); `rsparse` (a port of CSparse,
which is LGPL, so its MIT licence is doubtful); `nalgebra-sparse` (Cholesky only, slow); `russell_sparse`, `metis` and
the SuiteSparse bindings (C, `unsafe`; KLU and UMFPACK are LGPL or GPL). faer is the only credible pure-Rust
permissive sparse LU.

## Sparse linear algebra in depth

### What faer does, from its source (faer 0.24.4, pulp 0.22.3, gemm 0.19.0)

- **Sparse LU** (`sparse/linalg/lu.rs`):
  - a COLAMD column order;
  - a symbolic bound from the column elimination tree of AᵀA;
  - a numeric factor that is either **simplicial** or **supernodal**, picked by a flop-ratio threshold (`AUTO`) or
    forced.
  - The simplicial factor is Gilbert–Peierls left-looking with **partial pivoting chosen afresh on every numeric
    factorisation**. Every refactorisation redoes the depth-first reach and the pivot search.
  - There is no KLU-style "refactor with the previous pivots" entry point. This is why it loses on small, repeated
    network refactorisations.
- **Sparse Cholesky / LDLᵀ** (`cholesky.rs`): AMD order and the same simplicial/supernodal split. The symbolic step
  runs once; the numeric step is a true refactorisation.
- **Determinism:**
  - **Simplicial paths (LU and LDLᵀ):** plain scalar Rust (`x[li] -= lx * xi`). No SIMD, no FMA (Rust does not
    contract `a*b+c`), and no threading inside the factor. **Bit-portable**, given the same order.
  - **Supernodal paths:** dense blocks through `gemm`/`nano-gemm` and pulp SIMD.
    - pulp's `mul_add` is `vfmaq_f64` (fused) on NEON.
    - On x86, pulp and gemm pick V3 (AVX2+FMA) or V4 (AVX-512) **at run time**.
    - gemm reads cache sizes through `sysctl` and checks the CPU brand string for `M1|M2|M3` (Apple's AMX path) at
      run time (`gemm-common/src/cache.rs`).
    - The blocking and kernels, and so the summation order, **can differ between Mac models**, not only between
      architectures.
    - None of this can be pinned from faer's API: there is no "scalar only" or "no FMA" switch. Only
      `FORCE_SIMPLICIAL` avoids it.
  - **Threads:** `Par::Seq` against `Par::rayon(8)` gave identical bits in every configuration here, and every run
    repeated bit for bit. For these sizes the supernodal factor's tree parallelism does not change the summation
    order. That is not a cross-machine guarantee.
- **Cost of the dependency:** faer pulls in gemm (×6 crates), pulp, dyn-stack, equator, reborrow, bytemuck,
  num-complex and private-gemm-x86. A release build of the bench with one job took about a minute, mostly faer and
  gemm. All are MIT or Apache, and all their `unsafe` sits inside the dependency, as with wgpu or cpal.

### The bench

**Matrices:**
- **Scene-E-like hydraulic network,** 629 unknowns, 2,205 entries:
  - one shared tank node and 4 pump circuits;
  - each circuit has a relief, a manifold and 10 cylinders on directional valves;
  - each cylinder has a counterbalance pilot (non-symmetric values), 7-segment hoses to each chamber and a rod
    coupling;
  - each circuit has a 15-segment return line;
  - every node has a C/dt shunt.

  Its fill comes to **2,700 multiply-subtracts**, against the research's 2,820 for the real scene E. Today's timing
  matches the research's 15.5 µs, so the matrix is representative.
- **10k resistive ladder** (9,999 multiply-subtracts).
- **100 × 100 resistive mesh** (10k nodes; heavy fill).

**Each factor time is a numeric refactorisation with the symbolic work fixed,** alternating between two value sets
(two Newton iterates) so that kn-sparse's same-matrix shortcut never fires. Each time is the best of 5 averages.

Conditions: release build, Apple M4, `nice -n 10`, 1-minute load under 6 before each run. One 2-second incremental
build started at load 7.4.

| Factor (µs) | Hydraulic 629 | Ladder 10k | Mesh 10k |
|---|---|---|---|
| kn-sparse today | **13.3–15.4** (4.9–5.7 ns per multiply-subtract) | 130–146 | 7,576–8,160 |
| kn-sparse, op-list (new; **factors bit-identical to today's**) | **5.7–5.8** | 55–63 | 7,130–7,430 |
| kn-sparse, AMD order + op-list | 7.1 (same 2,700 flops) | 76–83 | **5,730–5,870** (11.7 M flops vs 14.9 M) |
| faer LU, simplicial, Seq / rayon 8 | 63–65 / 63–64 | 245–247 / 244–246 | 29,500–30,200 / 30,200–30,700 |
| faer LU, supernodal, Seq / rayon 8 | 61–64 / 60–62 | 703–729 / 709–725 | 4,840–5,080 / 5,900–6,680 |
| faer LU, AUTO | 63–65 (picks simplicial) | 244–264 (simplicial) | 4,860–5,330 (supernodal) |
| faer LDLᵀ, simplicial, Seq (symmetric only) | (not symmetric) | 126 | **3,490** |
| faer LDLᵀ, supernodal, Seq / rayon 8 | (not symmetric) | 370 / 370 | 2,350 / 2,990 |

| Solve, 1 right-hand side (µs) | Hydraulic 629 | Ladder 10k | Mesh 10k |
|---|---|---|---|
| kn-sparse | 5.0–5.4 | 80–89 | 243–255 |
| faer LU simplicial / supernodal | 5.8–6.1 / 10.7–10.9 | 91–95 / 183–188 | 265–272 / 263–281 |
| faer LDLᵀ simplicial / supernodal | | 93 / 183 | 181 / 336 |

| Symbolic work (µs) | Hydraulic 629 | Ladder 10k | Mesh 10k |
|---|---|---|---|
| kn-sparse minimum degree + symbolic | 613–1,970 | 2,080–2,810 | **139,600–163,900** |
| AMD (faer's module) + kn-sparse symbolic | 458 + 97 | 340–4,200 + 840–950 | **1,020–1,480 + 2,420–2,660** |

**Accuracy:**
- Relative residuals: 7.5e-15 (hydraulic), 5.2e-15 (ladder) and 2.3e-14 (mesh) for kn-sparse; faer's are 1.7e-14 to
  3.0e-14.
- Largest difference between faer's and kn-sparse's answers: 1.4e-14 of the largest value.
- Peak resident memory: 278 MB (mesh run).

**Reading the numbers:**
- **For the network solver, keep kn-sparse and build the op-list.**
  - At scene E's size, the op-list takes the factor from about 15 µs to 5.7 µs, with **bit-identical factors**, so
    no hash changes.
  - faer is 4× slower than today and 11× slower than the op-list there. It also cannot give a fixed-pivot
    refactorisation.
  - The op-list measured here still has bounds checks on every slot, as safe code will. The research's ≤ 4 µs target
    probably needs chunked iteration or a two-level (Schur) factor, its idea #1.
  - On the mesh, the op-list gains little (0.5 ns per flop already): long rows amortise the bookkeeping. The 40×
    figure applies only to short-row networks.
- **AMD:** take it for ordering.
  - It is about 100× faster symbolically on meshy patterns and gives 22 % fewer flops. Our minimum degree breaks
    ties by lowest index, which fills worse on grids.
  - It is neutral on chain-like hydraulics (same flops). Hydraulic refactorisation is 1.2× slower under AMD's
    order, from memory order: measure on the real scenes before making it the default for small networks.
  - Use the `amd` crate, not faer, to avoid faer's dependency weight.
- **Symmetric systems** (kn-structure's `K u = f`, and any symmetric conductance-only network):
  - LDLᵀ does half the work of LU. faer's simplicial LDLᵀ is 2.2× faster than kn-sparse LU on the mesh and is
    bit-portable.
  - Supernodal is 3.2× faster but not portable across Mac models.
  - Either adopt faer pinned to `FORCE_SIMPLICIAL` + `Par::Seq` (enforce with a clippy `disallowed-methods` or a
    wrapper), or write our own up-looking LDLᵀ in kn-sparse: a few hundred lines from Davis, *Direct Methods for
    Sparse Linear Systems* (SIAM 2006) ch. 4. The paper's algorithm is public; the LDL package's code is LGPL, so do
    not read the code.
  - **Recommendation:** our own LDLᵀ in kn-sparse, reusing its symbolic machinery and AMD, so the foundation layer
    keeps one small dependency. faer is the fallback if it is not worth the time.
- **faer's parallel supernodal factor was slower than sequential** at 10k (5.9–6.7 ms vs 4.8–5.1 ms). Parallelism
  across independent networks (already done with rayon) is the right level.

## Small wheels in our crates

| Wheel | Where | Crate that does it | Verdict |
|---|---|---|---|
| RNG (SplitMix64, about 15 lines) | `kn-stress/src/rng.rs` | rand_core 0.10, rand_pcg 0.10, rand_xoshiro 0.8 (MIT/Apache) | **own ✓**: a published algorithm with portable bits. Do not use `rand_distr` for distributions in the simulation: it uses std `ln`/`exp`. Write any distributions on `kn_math::det`. |
| Determinism hash (FNV-1a) | `kn-stress/src/hash.rs` | `fnv` | **own ✓**: 20 lines, and it must hash bits exactly as written. |
| Union-find, **three copies** | `kn-physics/src/world/islands.rs`, `kn-constraint/src/part/split.rs`, `kn-stress/src/scenes/vehicle/groups.rs`; plus an inline one in `kn-constraint/src/block.rs` | `disjoint-sets` (last release 2018), petgraph's `UnionFind` (heavy) | **own, but deduplicate**: one tested union-find in the foundation layer (`kn-math`, or a small `kn-collections`). Not worth a dependency. |
| Graph colouring (bit masks, counting sort) | `kn-constraint/src/lone/constraint.rs` | none needed | **own ✓** |
| Minimum-degree ordering | `kn-sparse/src/order.rs` | `amd` 0.2.2 (BSD-3) | **switch** (above). |
| 3×3 inverse, 6×6 spatial inverse by Schur blocks | `kn-body/src/spatial.rs`, `kn-articulation/src/dynamics.rs` | glam, nalgebra | **own ✓**: thin wrappers over glam with checks for singular and non-finite input. |
| Rank-revealing dense LDLᵀ | `kn-constraint/src/dense.rs` | faer dense, nalgebra | **own ✓**: its pivot rule and minimum-norm answer are specific to our self-stress cases (#58, #61). |
| Deterministic `min`/`max`/`clamp`, libm wrappers | `kn-math/src/det.rs` | libm | **own ✓**: required for NaN handling and portability. |
| SIMD wrapper | `kn-constraint/src/lone/wide.rs` | wide | **own ✓, with a guard.** `wide::f64x2::mul_add` is `vfmaq_f64` (fused) on aarch64 but plain multiply-then-add on x86 without `target_feature="fma"`, which gives different bits across platforms. We do not call it today. Add `disallowed-methods` for wide's `mul_add`, `mul_sub` and `mul_neg_add` in solver crates. `f64::mul_add` itself is fused everywhere and portable. |
| Rotation vector / angle about an axis | `kn-math/src/rotation.rs` | glam | **own ✓**: 28 lines over glam. |
| Persistent broad phase grid | `kn-contact/src/broad.rs` | parry BVH | **own ✓** (table). |
| Quaternion integration (RKMK) | `kn-articulation/src/rk4.rs` | none | **own ✓**: Munthe-Kaas on Lie groups is ours by design. |

## Ranked actions

1. **Op-list numeric refactorisation in kn-sparse.**
   - Measured 2.3–2.6× on network-shaped matrices: 15 → 5.7 µs on the scene-E-like matrix.
   - **Factors bit-identical**, so no hash changes.
   - Done entirely in our code; no new dependency.
2. **Use `robust` + `spade` + `i_overlay`** for the planned predicates, constrained Delaunay triangulation and 2D
   booleans, instead of writing them. These are the largest avoidable builds in the plan, and the easiest to get
   subtly wrong. Gate adoption on a two-run and 1-vs-N hash test of each.
3. **AMD ordering from the `amd` crate** (BSD-3, safe, pure Rust):
   - about 100× faster symbolic work on large or meshy patterns;
   - 22 % fewer flops on a mesh;
   - neutral on hydraulic chains.

   Hashes change once (no backward compatibility is needed). Check small-network refactor speed under its order on
   the real scenes before making it the default everywhere.
4. **A symmetric LDLᵀ for kn-structure:**
   - **Preferred:** our own simplicial up-looking LDLᵀ in kn-sparse.
   - **Alternative:** faer pinned to `FORCE_SIMPLICIAL` + `Par::Seq`.
   - Measured 2.2× faster factor and about half the storage on a 10k symmetric mesh.
   - **Never let faer pick `AUTO`/supernodal for simulation state.**
5. **Tracy now:** Bevy's `trace_tracy` feature plus `tracing` spans in the solver crates behind `profile`. Every
   performance claim in the research synthesis needs it.
6. **postcard for binary saves** when saves arrive. Not bincode.
7. **Test tooling:**
   - proptest for unit-level invariants (shrinking);
   - cargo-fuzz for parsers and the Luau host API;
   - divan for per-kernel micro-benchmarks.

   Keep the `kn-stress` scene fuzzer and budget gate.
8. **Small hygiene:**
   - deduplicate the three union-finds;
   - add clippy `disallowed-methods` for wide's fused-multiply methods and rayon's float reductions in solver
     crates.

**Do not switch:**
- the physics core to Rapier or Avian;
- the network solver's LU to faer;
- the ocean FFT to rustfft;
- the units to uom;
- the `Complex` type to num-complex;
- the audio DSP to kira or fundsp.

Each of these is rightly ours, and the reasons are above.
