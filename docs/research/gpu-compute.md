# GPU Compute Evaluation for Kinetic's Simulation Core

## Verdict

**Do not move Kinetic's deterministic simulation core onto the GPU.** Keep the GPU exclusively for rendering and read-only, non-coupled visual compute already planned in `docs/design/rendering/` (FFT ocean Band 2 visual harmonics, `DeformCage` vertex skinning, flow-view instancing, GPU culling, DDGI, SSR, volumetric clouds/fog, particles). For the failing core stress scenes—**I** (154 ms vs 8 ms), **G** (24 ms vs 6 ms), **A** (10.3 ms vs 1 ms), and fleets **B/F** (56–98 ms vs 6–8 ms)—GPU compute yields **negative to negligible net gain** on the Apple M4 while threatening bit-identical determinism and directly competing with a renderer that already consumes **13.1 ms target / 14.0 ms cap** of the 16.67 ms GPU frame. Five hard architectural walls reinforce this conclusion: **(1)** Apple M4 Metal and WGSL have **zero native `f64` hardware**, whereas Kinetic's space-frame welds ($\kappa \approx 2.9\times 10^8$–$6.4\times 10^8$) and MNA networks (conservation $\le 10^{-10}$–$10^{-14}$, closed-breaker pivots under $10^{-10}$ shunts) fail numerically in `f32`; **(2)** `wgpu 30.0.2` / `naga 30.0.2` compiles all Metal shaders with **fast-math enabled by default** (`MTLCompileOptions::new()` leaves `fastMathEnabled = YES` / `MTLMathModeFast` active) with no safe API to disable it, breaking double-double emulation and cross-vendor/driver bit-identity; **(3)** Kinetic's actual bottlenecks are **serial algorithmic dependencies** (a single 360-link tree in I, unconverged hydraulic Newton steps in A, an energy-gaining oblique contact forcing 28 substeps in G), not lack of parallel FLOPS—and Scene I's 100,080 welded parts collapse to only **1,644 rigid bodies**, far too small to saturate a GPU; **(4)** coupling CPU and GPU at 240 Hz (4 steps/frame, 4–28 substeps/frame) incurs **1.2–9.6+ ms/frame** of command-buffer submit/completion sync latency even over unified memory; and **(5)** Bevy's pipelined rendering overlaps CPU simulation with GPU rendering, so shifting simulation to an already 94%-loaded M4 GPU destroys frame overlap and starves the shared 90 GB/s memory bus. **Confidence: High (90%+)** for the core solvers (physics, networks, space-frame stress, ropes); **Medium-High (80%)** that GPU compute could only become net-positive in a hypothetical future scenario of **50,000+ simultaneously awake, ungrouped loose `f32` debris bodies** running an entire broadphase + narrowphase + solver pipeline GPU-resident at 60 Hz with relaxed cross-vendor determinism.

---

## 1. Where the Time Actually Goes (Round 7 Ground Truth)

Before evaluating GPU offload candidates, every candidate must be measured against where Kinetic's simulation core actually spends time (`docs/decisions.md` §§12–22, Round 7, Apple M4, 10 CPU threads, 60 Hz frame = four 240 Hz coupled steps):

| Scene | Actual Sim Scale at ×1 | Round 7 Time | Budget | Status | Dominant Bottleneck (Measured) |
| --- | --- | --- | --- | --- | --- |
| **I (100k vehicle)** | 100,080 welded parts → **360 rigid bodies** (1 tree) + 1,284 hydraulic bodies (**1,644 total**); 31,299 net nodes, 56,832 elements | **154.0 ms** (frame) | 8 ms | Miss (19×) | **Physics 112.6 ms** (serial O(depth=360) wheel contact sweeps on 1 tree), **Networks 30.5 ms** (16× E sharing one tank node = 1 serial component), **Welds 8.4 ms** (72 chassis SpTRSV at 60 Hz), Coupling 0.7 ms |
| **G (collapse)** | 1,940 welded members in 1 tree (20-level mast + 80 arms of 24), 60 Hz | **24.0 ms** (frame) | 6 ms | Miss (4×) | **7.2–28 substeps/step** caused by bug #60 (oblique ground strike spins a loose member to 441 rad/s) + world-wide substep splitting |
| **A (machine)** | **112 bodies**, 118 joints (ropes now 12 spans in `kn-rope`), 1 hydraulic/DC network | **10.3 ms** (frame) | 1 ms | Miss (10×) | **Networks 6.9 ms** (unconverged solves under hoist load), **Physics 3.4 ms** (0.8 ms/step × 4) |
| **B (fleet)** | 20× Scene A (2,240 bodies, 20 networks; moved to LOD gate, PLAN §25) | **56.0 ms** (frame) | 6 ms | LOD gate | Same as A × 20 across 5.66 cores (67% networks) |
| **B (pickups)** | 100 pickups: 14,600 bodies (100 × 40-link chains + 9,600 crates), 100 DC nets (31k nodes) | **98.0 ms** (frame) | 6 ms | LOD gate | 100 articulated chains + 100 DC nets; 7.40 cores busy |
| **F (everything)** | 21× A + C + D + E | **75.2 ms** (frame) | 8 ms | LOD gate | Dominated by 21× A |
| **C (DC harness)** | 10,623 nodes, 15,067 elements, 44 independent zones | **0.435 ms** (step) | 0.5 ms | **Met** | 8.3 CPU cores; scales 6.5× at ×8 |
| **D (AC grid)** | 20,628 nodes (5,000 buses), 10,308 elements, 4 radial components, `Complex<f64>` | **0.976 ms** (step) | 1.0 ms | **Met** | Linear; factored once, 4.1 CPU cores |
| **E (hydraulics)** | 84 bodies, 637 nodes, 1,682 elements, 1 component | **0.295 ms** (step) | 0.3 ms | **Met** (tight) | 6 Newton stamps/step; LU factor is only 15.5 µs (2,820 MACs) |
| **H (loose pile)** | 10,000 loose 1 m wooden boxes, 60 Hz × 4 substeps | **1.84 ms** (step) | 4.0 ms | **Met** | Broad 0.32 ms, narrow 0.38 ms, wide 4-lane SIMD colored PGS ~1.1 ms |

**Key structural observation:** Every scene that *naturally* maps to data-parallel GPU workloads—10,000 loose boxes (**H**), 44 parallel DC zones (**C**), 20k-node AC grid (**D**)—**already meets its budget on the CPU**. Conversely, every scene that misses its budget (**I**, **G**, **A**) is bottlenecked by serial chain depth, Newton convergence bugs, or single-component topology—structural bottlenecks that GPU hardware cannot parallelize without first changing the algorithm on the CPU.

---

## 2. Determinism on the GPU (`wgpu 30.0.2` + `naga 30.0.2` on Apple Metal)

Kinetic enforces strict bit-identical determinism across 1 and $N$ threads (`docs/PLAN.md` §17.4), deterministic saves/replays (`§17.6a`), headless CLI forge parity (`§24.2`), and cross-platform portability (`§11.3`: macOS only until release, portable code).

### 2.1 Primary-Source Audit of `wgpu 30.0.2` and `naga 30.0.2` on Metal

Direct inspection of the locked crate sources (`Cargo.lock`: `wgpu 30.0.2`, `wgpu-hal 30.0.2`, `naga 30.0.2`) reveals four decisive facts:

1. **Metal fast-math is unconditionally ON in `wgpu 30.0.2`, and cannot be turned off via safe `wgpu`.**
   - In `wgpu-hal 30.0.2` (`src/metal/device.rs:272-278`), WGSL-to-MSL pipelines compile with:
     ```rust
     let options = MTLCompileOptions::new();
     options.setLanguageVersion(self.shared.private_caps.msl_version);
     if available!(macos = 11.0, ios = 13.0, tvos = 14.0, visionos = 1.0) {
         options.setPreserveInvariance(true);
     }
     ```
     The passthrough MSL path (`src/metal/device.rs:1303`) likewise calls `MTLCompileOptions::new()` with no math-mode override.
   - Per Apple's Metal specification, `MTLCompileOptions::new()` defaults to **`fastMathEnabled = YES`** (deprecated in macOS 15 in favor of **`mathMode = MTLMathModeFast`** and **`mathFloatingPointFunctions = MTLMathFloatingPointFunctionsFast`**).
   - `setPreserveInvariance(true)` **only** constrains vertex expressions tagged `[[position, invariant]]`; it has **no effect on compute kernels**.
   - `naga 30.0.2` (`src/back/msl/writer.rs`, `const NAMESPACE: &str = "metal"`) translates WGSL built-ins (`sqrt`, `rsqrt`, `sin`, `cos`, `exp`, `log`, `fma`, etc.) to `metal::*` without `metal::precise::*` qualification. Under `MTLMathFloatingPointFunctionsFast`, these resolve to `metal::fast::*` approximations, and `MTLMathModeFast` permits IEEE-754-violating reassociation (`(a + b) - a -> b`), FMA contraction, denormal flushing, and No-NaN/No-Inf assumptions.
   - Safe `wgpu` exposes **no API** to set `MTLMathMode::Safe` or `MTLMathFloatingPointFunctions::Precise` (tracked upstream as `gfx-rs/wgpu` issue #10867).

2. **Apple M4 GPUs and Metal Shading Language have NO native `f64`.**
   - Apple Silicon GPUs (M1–M4) have zero FP64 ALUs; MSL supports only `half` (`f16`) and `float` (`f32`).
   - `wgpu-hal 30.0.2` (`src/metal/adapter.rs`) does **not** advertise `Features::SHADER_F64`, and `naga 30.0.2` (`src/back/msl/writer.rs:1934`) rejects `Literal::F64` with `Error::CapabilityNotSupported(Capabilities::FLOAT64)`.
   - **Software double-double (`vec2<f32>`) emulation is broken by Metal's default fast-math.** Error-free transformations (`TwoSum` / `Fast2Sum`, Knuth 1969; Dekker 1971) compute the rounding error as `e = (a - (s - bb)) + (b - bb)` where `s = a + b` and `bb = s - a`. Under `MTLMathModeFast`, the compiler is permitted to algebraically fold `bb = (a + b) - a -> b` and `e -> 0.0`, silently collapsing double-double back to `f32`. Even with fast-math disabled via an `unsafe` Metal patch, double-double costs ~15–20× more FP32 instructions and 2× register pressure, and only provides ~48 bits of mantissa (still narrower than `f64`'s 53 bits and still limited to `f32`'s exponent range $10^{\pm 38}$, which underflows Kinetic's `1e-20` hydraulic `gmin` squared!).

3. **Atomics on Metal (`wgpu-hal 30.0.2`, `src/metal/adapter.rs:1263-1285`).**
   - `SHADER_FLOAT32_ATOMIC` is supported (MSL 3.0+), **but floating-point `atomicAdd` is inherently non-deterministic** because thread arrival order varies run-to-run across GPU shader cores.
   - `SHADER_INT64_ATOMIC_MIN_MAX` is supported, **but `SHADER_INT64_ATOMIC_ALL_OPS` (including 64-bit integer `atomicAdd`) is NOT exposed on Metal.** Deterministic 64-bit fixed-point accumulation via atomics therefore requires software carry-chain emulation over pairs of 32-bit `atomic<u32>`.

4. **Run-to-run determinism on one machine vs across GPUs/OS updates/CPU fallback.**
   - **Same machine, same macOS driver, same compiled shader binary:** Pure FP32 compute kernels with **zero floating-point atomics**, canonical input/output ordering, and fixed tree reductions **are bit-identical run-to-run** on a single M4.
   - **Across macOS updates or `wgpu`/Naga upgrades:** **Not guaranteed.** Any Metal compiler change to FMA contraction, fast-math algebraic reassociation, or `metal::fast::*` approximations alters the low bits and invalidates saved replays and regression hashes.
   - **Across GPU models/vendors (M1 vs M4 vs future NVIDIA/AMD/Intel on Windows/Linux):** **Not bit-identical for floating point.** The W3C WGSL specification explicitly allows `fma(a, b, c)` to execute as fused single-rounding OR unfused `(a * b) + c` double-rounding, allows implicit FMA contraction, permits multiple ULP variance on transcendentals (`sin`/`cos`/`exp`/`sqrt`/`rsqrt`), and leaves subnormal flushing implementation-defined.
   - **CPU vs GPU parity (1-thread reference & headless forge):** Kinetic's CI and `kn-stress` verify `1-thread == N-thread` bit-for-bit, and `PLAN.md` §24.2 promises a headless CLI forge without graphics. A floating-point GPU solver **cannot match a CPU `f64` (or even `f32`) fallback bit-for-bit** under Metal fast-math. For saves/replays, either (a) saves store full state snapshots rather than input-only replays (limiting replays to same-hardware/driver sessions), or (b) any GPU-computed simulation output must use **pure integer / fixed-point arithmetic**. For any hypothetical future multiplayer lockstep, floating-point GPU physics is strictly disqualifying.

### 2.2 Prototype Verification of Precision & Determinism Failures

Two single-threaded pure-Python prototypes in `/Volumes/External SSD/kinetic-research/gpu-compute/` verified these exact mechanisms against Kinetic's parameters:

#### Prototype A — Precision & Conditioning (`precision_check.py`)

1. **Euler–Bernoulli Space Frame (`kn-structure/src/frame.rs`, McGuire et al. eq. 4.34, Scene I's exact `0.1 m` pitch, `60 mm` square steel welds, $E = 200\text{ GPa}$):**

   | Structure | DOFs | $\kappa_2(K)$ | `f32` LU Tip Disp. Err | `f32` LU Root Moment Err | `f32` LU Root Shear Err | Diag-PCG Iters (`f64` / `f32`) |
   | --- | ---: | ---: | ---: | ---: | ---: | --- |
   | 10 bays (1.0 m) | 60 | $8.98 \times 10^5$ | 0.00% | 0.00% | 0.01% | — |
   | 20 bays (2.0 m) | 120 | $4.01 \times 10^6$ | 0.05% | 0.05% | 0.04% | 49 / 231 |
   | 35 bays (3.5 m) | 210 | $2.31 \times 10^7$ | 3.08% | 3.25% | 3.62% | — |
   | 50 bays (5.0 m) | 300 | $8.15 \times 10^7$ | 5.22% | **6.21%** | **8.57%** | — |
   | **70 bays (7.0 m, Scene I length)** | 420 | **$2.86 \times 10^8$** | **3.84%** | 1.48% | **5.10%** | 384 / **DNF (>2,000, res $1.85\times 10^{-2}$)** |
   | **Mixed mast+arm (Scene G: 20×0.4 m + 24×0.05 m)** | 264 | **$6.37 \times 10^8$** | 0.88% | 1.29% | 1.36% | — |

   - Direct `f32` LU loses **5–9% on weld shear and up to 6.2% on bending moment** on a uniform 5–7 m chassis—right at the weld fracture boundary ($\sigma_{\text{vm}} \ge \sigma_u$), causing spurious fractures or missed breaks.
   - Matrix-free diagonal-preconditioned CG in `f32` **fails to converge** after 2,000 iterations on the 70-bay beam (`rel_res = 1.85e-2`), ruling out naive GPU iterative solvers for stiff frames.
   - Mixed-precision iterative refinement (`f64` residual on CPU + `f32` LU solve) *does* recover $3.87\times 10^{-6}$ error in 3 steps on the 70-bay beam (and $6.53\times 10^{-9}$ on the mixed mast+arm), **but** requires 3–4 CPU–GPU sync round-trips per frame (1.2–4.8 ms sync overhead alone) while still failing cross-vendor determinism.

2. **MNA Nodal Admittance (`kn-net-core`, Doolittle LU without pivoting):**

   | Test Case (Exact Kinetic Parameters) | `f64` Max Conservation Error | `f32` Outcome & Max Error | Kinetic Tolerance |
   | --- | --- | --- | --- |
   | **Closed breaker $2\times 10^4\text{ S}$ + `1e-10` diag shunt** (issue #22, `component.rs:22`) | $1.11 \times 10^{-16}\text{ A}$ | **SINGULAR (`NaN`)** — pivot cancels to exact `0.0` | $\le 10^{-9}\text{ A}$ |
   | **Scene C bus + open switch $10^{-9}\text{ S}$ + lamp** | $1.20 \times 10^{-16}\text{ A}$ | **$9.52 \times 10^{-4}\text{ A}$** ($\sim 10^6\times$ over tol) | $\le 10^{-9}\text{ A}$ |
   | **Scene E hydraulic chambers (150 bar) + shut valve leak** | $3.53 \times 10^{-17}\text{ m}^3/\text{s}$ | **$1.16 \times 10^{-8}\text{ m}^3/\text{s}$** ($116\times$ over tol) | $\le 10^{-10}\text{ m}^3/\text{s}$ |

   `f32` is **mathematically disqualifying** for `kn-net*`: Newton cannot converge to Kinetic's conservation tolerances, and closed-breaker unearthed islands become singular (`NaN`).

#### Prototype B — Reduction Order, Fast-Math & FMA Drift (`determinism_check.py`)

1. **Experiment 2A (256 mixed-sign contact impulses, 100 random GPU thread schedules):**
   - `f32` atomic/shuffled accumulation: **82 distinct bit patterns**, max drift **3,211,264 ULPs**, max error `9.67e-2` (20% error on exact sum `-0.4912`).
   - `f64` atomic/shuffled accumulation: **78 distinct bit patterns**, max error `1.94e-10` (still non-deterministic).
   - `f32` fixed binary-tree reduction: **1 bit pattern** (same-machine deterministic), error `2.86e-3`.
   - `i64` fixed-point ($2^{24}$ scale): **1 bit pattern**, **strictly order-invariant** across arbitrary atomic schedules, error `5.09e-8`.
2. **Experiment 2B (Double-double `TwoSum` summing $10^4 \times 10^{-4}$ onto $10^5$):**
   - Plain `f32`: loses **100%** of updates (`100000.0`, error `1.0`).
   - Strict IEEE-754 double-double: recovers `100001.0` (error `1.56e-7`).
   - Fast-math folded double-double (`MTLMathModeFast`): silently collapses to `100000.0` (error `1.0`).
3. **Experiment 2C (Cross-vendor WGSL `fma32` vs unfused `(a*b)+c` on a 240 Hz double pendulum with identical `sin`/`cos`):**
   - First bit mismatch at **step 79 (0.33 s)**; by 5 s (step 1,200) $\Delta\theta = 7.82\times 10^{-4}\text{ rad}$ (108 ULPs); by 10 s (step 2,400) **$\Delta\theta = 6.50\times 10^{-2}\text{ rad}$ (3.72°, 58,164 ULPs)**—guaranteeing divergent contacts and fractures across vendors or compiler revisions.

### 2.3 What Design Keeps a GPU Path Deterministic?

If any future workload *must* run on the GPU with strict determinism:
1. **No floating-point atomics; fixed canonical ordering.** Sort inputs by deterministic IDs (e.g., `(body_a, body_b)`), use **graph coloring** (as `kn-constraint/src/lone/` already does on CPU) so concurrent threads never write the same body, or write per-edge outputs and reduce in a **fixed-topology binary tree** per body (same-machine deterministic).
2. **Fixed-point integer accumulation for cross-vendor bit-identity.** Convert impulses/forces/positions into scaled integers (`i32` or emulated 64-bit split `u32` carry-add, or Kulisch/binned reproducible accumulators per Demmel & Nguyen 2013 and Collange et al. 2015). Pure integer shaders (`i32`/`u32`) are 100% bit-identical across Metal, Vulkan, DX12, and CPU fallbacks.
3. **Disable Metal fast-math** if floating-point Error-Free Transformations (`TwoSum` / binned summation) or exact IEEE-754 rounding are required—which on `wgpu 30.0.2` forces an `unsafe` Metal HAL boundary or a forked `wgpu-hal`.

---

## 3. Cost, Latency, Unified Memory, and the M4 Render Budget

### 3.1 Dispatch Overhead and CPU–GPU Sync Inside a 16.67 ms Frame

In `wgpu-hal 30.0.2` (`src/metal/mod.rs:681-766`, `src/metal/device.rs:2017-2051`), every synchronous CPU readback from GPU compute traverses:
1. Command encoding (`MTLComputeCommandEncoder`) + `MTLCommandBuffer::commit()` (under `commit_lock`);
2. Kernel driver submission + GPU hardware scheduler wakeup + compute execution;
3. `addCompletedHandler` callback firing on a macOS GCD thread (plus `MTLSharedEvent` signal), acquiring a Rust `Mutex` and calling `Condvar::notify_all()` to wake `device.poll(PollType::Wait)` for `buffer.map_async(MapMode::Read)`.

**How much does Unified Memory (UMA) help?**
- `wgpu-hal 30.0.2` enables `Features::MAPPABLE_PRIMARY_BUFFERS` (`src/metal/adapter.rs:1186`), allocating `MAP_READ | MAP_WRITE` buffers with `MTLResourceOptions::StorageModeShared` (`src/metal/device.rs:472`).
- **What UMA eliminates:** PCIe staging copies (~0.1–0.5 ms per MB on discrete GPUs). Zero-copy shared physical pages mean a 4 MB buffer does not cross a PCIe bus.
- **What UMA does NOT eliminate:**
  1. **Submission + completion round-trip latency:** ~**0.15–0.40 ms** minimum on an idle Apple Silicon GPU, rising to **1.0–3.0+ ms** when queued behind active graphics passes.
  2. **Cache coherency overhead:** CPU and GPU have separate L1/L2 caches; crossing between them flushes/invalidates dirty lines through the System Level Cache / LPDDR5X.
  3. **Write-combined CPU reads:** Note `wgpu-hal 30.0.2` (`src/metal/device.rs:476`) sets `CPUCacheModeWriteCombined` whenever `MAP_WRITE` is present—reading back a `MAP_READ | MAP_WRITE` shared buffer from the CPU is uncached unless separate read/write buffers are managed.

**Multiplication by substeps (the fatal latency trap):**
- Kinetic's coupled scenes (**A, B, C, D, E, F, I**) step at **240 Hz = 4 steps per 60 Hz frame** (and **G** runs 4–28 substeps/frame; **A** runs ~5.6 substeps/frame).
- Syncing CPU↔GPU once per 240 Hz step costs **4 × (0.3–1.2 ms) = 1.2–4.8 ms/frame** of pure stall before any useful work executes.
- Syncing per substep (8 substeps in I, 7–28 in G) costs **2.4–9.6+ ms/frame**—consuming the entire 8 ms simulation budget in synchronization alone.
- Syncing per Newton iteration in MNA networks (4 steps × 4–6 stamps = **16–24 syncs/frame**) costs **4.8–28.8 ms/frame**.

### 3.2 M4 GPU Throughput vs Kinetic's Render Budget

From `docs/design/rendering.md` (§1.3, §3.3, §3.4):
- **Hardware:** Apple M4 10-core GPU, **~3.6–4.3 TFLOPS FP32** (**0 TFLOPS FP64**), **120 GB/s peak / ~90 GB/s usable** LPDDR5X unified memory **shared with all 10 CPU cores**.
- **Render GPU budget (1080p High, 60 fps):** **13.10 ms target / 14.00 ms cap** (DDGI ray queries 1.0 ms, CSM+PCSS+local shadows 1.9 ms, prepass 1.0 ms, forward+ PBR 2.2 ms, GTAO+contact 0.6 ms, SSR 0.6 ms, sky+clouds 1.5 ms, froxel fog 0.7 ms, FFT ocean 1.0 ms, transparents 1.1 ms, TAA/post 1.2 ms, culling 0.3 ms). Only **2.67 ms** remains in the 16.67 ms frame for the macOS WindowServer compositor and frame-to-frame variance.
- **Pipelined overlap (`rendering.md` §3.3.3):** Bevy pipelines frame $N$'s GPU rendering in parallel with frame $N+1$'s CPU simulation, so wall-clock frame period is $\max(\text{CPU}_{\text{main}}, \text{CPU}_{\text{render}}, \text{GPU})$.
  - With sim on CPU: $\max(8\text{ ms}, 6\text{ ms}, 13.1\text{ ms}) = \mathbf{13.1\text{ ms}}$ (holds 60 fps!).
  - Moving even **3 ms** of simulation onto the GPU pushes GPU time to $13.1 + 3.0 = \mathbf{16.1\text{ ms}}$ (+ compositor = **>17 ms, drops below 60 fps!**), while leaving CPU cores idle waiting on GPU readbacks and saturating the shared 90 GB/s memory bus (where rendering already burns ~4 ms of pure full-screen bandwidth!).

---

## 4. Safe Rust and Crate Layering Impact

- **Pure `wgpu` compute:** `wgpu` itself is **100% safe Rust**. Writing WGSL compute shaders and dispatching through `wgpu::Device` / `wgpu::Queue` requires **zero `unsafe`** and satisfies `[workspace.lints.rust] unsafe_code = "forbid"`.
- **Where `unsafe` becomes unavoidable:**
  1. **Disabling Metal fast-math** (`MTLMathMode::Safe` + `MTLMathFloatingPointFunctions::Precise`) cannot be done through safe `wgpu 30.0.2`. It requires an audited `unsafe` boundary crate using `wgpu::Device::as_hal::<wgpu_hal::api::Metal>()` + `objc2-metal` (creating custom `MTLLibrary` objects) or a forked `wgpu-hal`—estimated **~150–300 lines of `unsafe`**, identical in governance to the proposed `kn-render-metalfx` boundary (`rendering.md` §6.1) and Luau's `mlua` boundary (`PLAN.md` §6.4).
  2. **Low-latency zero-copy shared-memory sync** (avoiding `wgpu`'s `map_async` state machine and `CPUCacheModeWriteCombined` trap via raw `MTLBuffer::contents()` + `MTLSharedEvent`) adds another **~150–250 lines of `unsafe`** in that same boundary crate.
- **Crate layering (`crates/kn-guard/layers.txt`):** Today `foundation`, `physics`, and `networks` crates have **zero Bevy or GPU dependencies** (`PLAN.md` §5: pure headless Rust library). Introducing GPU compute into the core would require a new audited boundary crate (e.g., `kn-compute-gpu`, group `foundation` or `physics` rank 5, allowed `unsafe` via explicit `kn-guard` exemption) exposing a safe trait, with a headless CPU fallback—which immediately creates the dual-codepath bit-identity problem established in §2.

---

## 5. Candidate-by-Candidate Evaluation

Every candidate is assessed against Kinetic's actual stress scenes, M4 hardware roofline (`roofline_model.py`), determinism contract, and engineering cost (1 agent round = 3–6 hours).

### Summary Matrix

| # | Candidate | Suits GPU? | Expected Gain (Actual ×1 Scenes) | Determinism Risk | Eng. Cost (Rounds) | Verdict |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | **Broad-phase collision** | Only at ≥50k loose bodies | **Negative** on I/A/G (`<0.2 ms` CPU); **−0.2 to +0.1 ms** on H (`0.32 ms` CPU) | Medium (canonical sort needed; `f32` origin loss past 10 km) | 3–5 | **Reject** (CPU fat-AABB grid is already 0.32 ms on 10k boxes) |
| 2 | **Narrow-phase & contact generation** | Only homogeneous primitives + GPU solver | **Negative** on all scenes (`<0.1 ms` on I; `0.38 ms` on H; 1.2–4.8 ms sync) | High (`f32` clipping flips face features; breaks `parry3d-f64` parity) | 8–15 | **Reject** (body-pair cache + `parry3d-f64` dominates) |
| 3 | **Weld stress & space-frame checks** | **No** (on M4 without `f64`) | **Negative to marginal** (8.4 ms CPU → 2–5 ms GPU only with `f32` + 3-step refinement, losing accuracy/determinism) | **Critical** (`f32` 5–9% stress error at $\kappa=2.9\times 10^8$; `MTLMathModeFast`) | 6–10 | **Reject** (CPU symmetric `LDLᵀ` + supernodal BLAS-3 reaches ~1.5–2.5 ms in exact `f64`) |
| 4 | **Jacobi / XPBD constraint solves** | Only for ≥50k loose piles | **Negative** on A/G/I (wrong solver physics); **0 to +0.5 ms** on H (already met at 1.84 ms) | High (`f32` + fast-math + FMA divergence; breaks Featherstone accuracy) | 10–20 | **Reject** for core (violates §1 solver criteria & steals render GPU) |
| 5a | **Physical ropes & `DeformCage`** | **No** | **Negative** (12 rope spans in A = nanoseconds; `DeformCage` = <8 µs/panel) | Medium (`f32` drift) | 2–4 | **Reject** (`kn-rope` solved ropes algorithmically!) |
| 5b | **Visual-only compute** (FFT ocean Band 2, `DeformCage` skinning, flow view, particles) | **Yes (already planned)** | Keeps visual FX inside render budget with zero CPU cost | **None** (read-only visual, zero sim feedback) | Already budgeted | **Keep** (outside deterministic sim core) |
| 6 | **Network element evaluation (`kn-net*`)** | **No** | **Negative** (16–24 syncs/frame = 4.8–28.8 ms vs 0.3–7.6 ms CPU) | **Critical** (`f32` KCL error $10^6\times$ over tol; heavy warp divergence) | 8–14 | **Reject** (even CPU intra-component threading was slower, `decisions.md` §21) |
| 7 | **Sparse linear solves (`kn-sparse::Lu`)** | **No** (too small + no `f64`) | **Negative** (E LU = 15.5 µs CPU; C zones = 240 DOFs; D factored once) | **Critical** (closed-breaker pivot → `NaN` in `f32`) | 10–16 | **Reject** (GPU sparse LU only beats CPU past ~50k–500k high-fill nodes in `f64`) |

---

### Candidate 1: Broad-Phase Collision (for 100k Parts)

- **Reality check on Scene I:** Scene I has 100,080 *welded parts*, which `kn-stress::scenes::vehicle` groups into **360 rigid bodies** (72 chassis + 288 wheels), plus 1,284 hydraulic bodies = **1,644 rigid bodies total**. `kn-contact/src/broad.rs` uses an incremental fat-AABB (`0.1 m` margin) spatial hash grid with a cache-resident cell directory: on 10,000 awake boxes (Scene H), broad-phase takes only **0.32 ms** on CPU (`decisions.md` §8); on Scene I's 1,644 bodies it is **< 0.1 ms/step** (< 0.4 ms/frame).
- **Hypothetical 100,000 ungrouped loose bodies:** GPU Morton-code LBVH (Karras 2012) or spatial-hash radix sort moves ~28.8 MB (`roofline_model.py`), giving a **~0.32 ms** bandwidth floor (~0.5–1.0 ms actual compute) vs ~2–4 ms on CPU. However, reading back ~200k–500k candidate pairs to the CPU adds 0.3–1.2 ms/step sync latency plus PCIe-free but cache-polluting memory scans, wiping out the win unless narrowphase and solver also live on the GPU.
- **Expected gain:** **Negative (−0.3 to −1.2 ms/step)** on all current scenes (A, G, I, H); **2–4×** only on hypothetical ≥50k ungrouped loose bodies inside a full GPU pipeline.
- **Determinism risk:** **Medium.** AABBs computed in `f32` lose precision past 10 km from world origin (at 128 km, `f32` ULP is **7.8 mm**, causing missed or phantom pairs unless shifted to a camera/island-local `f64` anchor); output pair lists must be canonically sorted by `(min(a,b), max(a,b))` via deterministic radix sort.
- **Engineering cost:** **3–5 agent rounds** (radix sort + LBVH/spatial hash WGSL + local-origin shift + canonical readback).
- **Public sources:**
  - T. Karras, *"Maximizing Parallelism in the Construction of BVHs, Octrees, and k-d Trees"*, High Performance Graphics (HPG), 2012.
  - E. Coumans, *"Exploring MLCP and Featherstone Algorithms in Bullet 3 / OpenCL Rigid Body Pipeline"*, GDC, 2015 (and Bullet3 `b3GpuSapBroadphase` / `b3GpuGridBroadphase`, zlib).
  - NVIDIA PhysX 5 SDK Documentation, *GPU Rigid Bodies / Multi-Box Pruning Broadphase*, BSD-3, 2022–2024.
- **Small decisive experiment:** Benchmark a standalone Metal/wgpu compute spatial-hash + radix-sort broadphase on 1,644 and 100,000 AABBs **including `queue.submit` + `map_async` + `poll(Wait)`** while a synthetic 12 ms render pass runs concurrently on the M4 GPU. **Pass bar:** total wall-clock time (including sync) must beat CPU `kn-contact::Broad::refresh` by ≥ 2× without pushing total GPU frame time over 14.0 ms.

---

### Candidate 2: Narrow-Phase Collision & Contact Generation

- **Workload analysis:** Kinetic's narrowphase (`kn-contact/src/narrow.rs`) wraps `parry3d-f64` for cuboids, cylinders, capsules, compound rigid groups, and future `DeformCage` triangle-soup patches, guarded by Jolt's body-pair cache (`KEEP_SLACK = 2 mm`, skipping narrowphase entirely on resting pairs) and persistent manifold feature matching (`KEEP_DISTANCE = 1 cm`). On 10,000 boxes (Scene H), CPU narrowphase takes **0.38 ms** (`decisions.md` §8); on Scene I (~288 wheel-ground pairs), it takes **< 0.1 ms/step**.
- **Why GPU fails here:** Arbitrary convex/compound GJK/EPA + face clipping in WGSL suffers severe warp divergence when mixed shapes (cylinders, capsules, convex hulls, compound groups, heightfields) collide in one dispatch. Rewriting `parry3d-f64` in `f32` WGSL drops `f64` precision (microradian face tilts already caused reference-face swaps in `decisions.md` §6 #16, which `f32` amplifies by $10^9\times$!) and still requires a 4×/frame CPU readback into the CPU Featherstone constraint solver (**1.2–4.8 ms** sync penalty).
- **Expected gain:** **Negative** across every Kinetic scene (0.1–0.38 ms CPU work replaced by 1.2–4.8 ms sync + divergent `f32` kernels).
- **Determinism risk:** **High.** `f32` SAT/GJK clipping thresholds are notoriously sensitive to `MTLMathModeFast` and FMA contraction: a 1-ULP normal flip swaps the clipping reference face, changing contact point ordering and breaking warm-start hashes on step 1.
- **Engineering cost:** **8–15 agent rounds** (custom WGSL SAT/GJK/EPA for box, cylinder, capsule, convex hull, compound, heightfield + persistent feature cache).
- **Public sources:**
  - E. Coumans & T. Harada, *"GPU Rigid Body Simulation in Bullet 3 (OpenCL SAT/GJK Narrowphase)"*, SIGGRAPH / GDC, 2013–2015.
  - M. Macklin, *"Warp: A High-Performance Python Framework for GPU Simulation and Graphics"*, NVIDIA GTC, 2022.
  - NVIDIA PhysX 5 SDK, *GPU Contact Generation*, BSD-3, 2022–2024.
- **Small decisive experiment:** Port only box-box SAT manifold generation to WGSL (`f32`) for Scene H's 25,000 pairs and compare (a) wall-clock time including readback against `kn-contact`'s `0.38 ms` CPU narrowphase, and (b) contact-point parity against `parry3d-f64` over 40 settling steps of a 4-box column (`decisions.md` §6 #16 sleep test). **Pass bar:** < 0.2 ms total including readback AND columns sleep within 31–37 steps with zero rocking.

---

### Candidate 3: Weld Stress & Space-Frame Checks (`kn-structure::Frame`)

- **Workload analysis:** In Scene I, 72 identical chassis groups share one factorized Euler–Bernoulli space frame (`1,330` nodes = `7,974` DOFs, `1.04M` stored LU entries = `12.5 MB` in `f64`, plus 288 tiny 84-DOF wheel frames). Solved at 60 Hz (once/frame, plus immediate sharp-load checks), `Frame::member_loads_many` runs `Lu::solve_block::<8>` across 9 batches of 8 right-hand sides: **150 MFLOPs** for the triangular solves + **18.9 MFLOPs** for 189,432 weld stress checks = **8.4 ms/frame on CPU** today (`decisions.md` §21).
- **Why GPU fails on M4:**
  1. **Precision wall (proven in `precision_check.py`):** The 70-bay steel chassis has $\kappa_2(K) = 2.86\times 10^8$ (mixed mast+arm: $6.37\times 10^8$). Single-precision direct LU incurs **5–9% error on weld shear and up to 6.2% on bending moment**—unacceptable when stress directly triggers irreversible structural fracture (`σ_vm ≥ σ_u`). Matrix-free `f32` diagonal-PCG fails to converge even after 2,000 iterations (`rel_res = 1.85e-2`).
  2. **Mixed-precision iterative refinement (`f64` CPU residual + `f32` GPU SpTRSV):** Converges in 3 steps (`3.87e-6` error), **but** incurs 3–4 CPU–GPU sync round-trips (**1.2–4.8 ms** stall) PLUS GPU SpTRSV level-set latency: minimum-degree ordering on a 70×19 plate has hundreds of sequential elimination-tree levels, making Naumov (2011) level-scheduled or Liu et al. (2016) sync-free SpTRSV latency-bound at only 72 RHS.
  3. **CPU alternative is strictly superior:** `K` is **symmetric positive definite** (`K = Kᵀ`), yet `kn-sparse::Lu` currently stores both $L$ and $U$ (2× memory, 2× FLOPs). Switching to symmetric `LDLᵀ`/Cholesky + supernodal BLAS-3 triangular solve (`TRSM`) across 10 M4 CPU cores cuts memory traffic from `121.5 MB` to ~`12 MB` (0.14 ms bandwidth floor) and runs 150 MFLOPs in exact `f64` in **~1.5–2.5 ms/frame**—faster than GPU + sync, zero render contention, bit-identical!
- **Expected gain:** **Negative to marginal (+0–3 ms max only with lossy `f32` or 3-sync refinement, vs +6 ms from CPU symmetric supernodal `f64`)**.
- **Determinism risk:** **Critical** in `f32` (stress threshold crossings flip fractures under `MTLMathModeFast` or across vendors).
- **Engineering cost:** **6–10 agent rounds** (level-set SpTRSV or sync-free SpTRSV in WGSL + iterative refinement bridge + `unsafe` Metal safe-math patch).
- **Public sources:**
  - M. Naumov, *"Parallel Solution of Sparse Triangular Linear Systems in the Preconditioned Iterative Methods on the GPU"*, NVIDIA Technical Report NVR-2011-001, 2011.
  - W. Liu, A. Li, J. Hogg, I. S. Duff, & B. Vinter, *"A Synchronization-Free Algorithm for Parallel Sparse Triangular Solves"*, Euro-Par, 2016.
  - A. Buttari, J. Dongarra, J. Kurzak, P. Luszczek, & S. Tomov, *"Using Mixed Precision for Sparse Matrix Computations to Enhance the Performance while Achieving 64-bit Accuracy"*, ACM TOMS 34(4), 2008.
  - E. Carson & N. J. Higham, *"Accelerating the Solution of Linear Systems by Iterative Refinement in Three Precisions"*, SIAM J. Sci. Comput. 40(2), 2018.
- **Small decisive experiment:** Export Scene I's actual `7,974`-DOF chassis stiffness matrix and its exact `f64` LU factors (1.04M entries) from a headless dump, run (a) simulated `f32` triangular solve error check on all 189k welds (checking max relative von Mises error and false fracture flips), and (b) a standalone Metal/wgpu level-scheduled `f32` SpTRSV for 72 RHS timed end-to-end with readback. **Pass bar:** max weld stress error < 0.1% without multi-trip CPU refinement AND end-to-end time < 1.5 ms under concurrent rendering. (Our 1D 70-bay prototype already predicts failure at 5.1% shear error.)

---

### Candidate 4: Jacobi-Style Constraint Solves (XPBD / Mass Splitting / Colored PGS vs Featherstone)

- **Workload analysis:**
  - **Where Kinetic is slow (A, G, I, B-fleet, B-pickups):** These are **Featherstone reduced-coordinate articulated trees** with gear ratio couplings (`27:1`–`30:1`), hard stops, closed hydraulic cylinder loops, mass ratios up to `10,000:1` (`kn_physics::limits`), and exact physical joint torques (`decisions.md` §§1–2).
  - Replacing Featherstone + exact active-set blocks (`dense.rs` LDLᵀ) with GPU Jacobi, Tonge mass-splitting, or XPBD ("Small Steps", Macklin et al. 2019) **directly reintroduces the exact failures that caused Kinetic to reject Rapier in `decisions.md` §1** (49–157 mm chain drift, 6–97 mm boom sag, gear ratio drift, non-physical cantilever stress). Jacobi convergence rate scales as $1 - O(1/\kappa)$; at `10,000:1` mass ratios and stiff gear trains, pure Jacobi/XPBD requires hundreds to thousands of substeps to match reduced coordinates.
  - **What about GPU-batched Featherstone (Brax / MJX / MuJoCo Warp / PhysX GPU Articulations)?**
    - Brax (Freeman et al. 2021) and MuJoCo XLA / MJX (DeepMind 2023–2024) achieve massive throughput by `vmap`-ing **1,024–16,384 parallel independent worlds** for reinforcement learning. For **1 environment (Scene A: 1 crane; Scene I: 1 road train; Scene G: 1 mast)**—or even **20 cranes (Scene B-fleet)** or **100 pickups (Scene B-pickups)**—single-world/small-batch GPU Featherstone is **slower than CPU** because each tree's inward/outward recursion is sequential along tree depth, leaving M4's 1,280 FP32 ALUs massively under-occupied while paying kernel launch + sync latency! (MuJoCo's own MJX documentation explicitly warns that CPUs beat GPUs at small batch sizes and high single-world complexity.)
    - Furthermore, Scene I's 112.6 ms physics cost comes from 288 wheels sitting on **one 360-link chain**; splitting the train into 72 wagon trees joined by loop couplings (or branch-local contact blocks) is an algorithmic O(360) → O(5) CPU fix (~30× speedup) that works in exact `f64` with 10 CPU cores!
  - **Where GPU Jacobi/colored PGS *does* shine (Scene H loose piles):** Scene H (10,000 loose boxes) has ~25k manifolds × 4 substeps × 3 sweeps = **144 MFLOPs/step** (`roofline_model.py`). Compact `f32` bandwidth floor is ~0.85 ms (256 B/manifold) to 2.67 ms (800 B/manifold) + 0.3–1.2 ms sync = **1.15–3.87 ms**—barely matching or slower than Kinetic's **already-passing 1.84 ms CPU `f64` 4-wide SIMD colored PGS** (`kn-constraint/src/lone/`), while breaking `f64` determinism and stealing GPU frame time from rendering. GPU loose-body solving only becomes net-positive past **~50,000+ simultaneously awake loose bodies** when broadphase + narrowphase + solve all stay GPU-resident at 60 Hz.
- **Expected gain:** **Negative** on A, G, I, B-fleet, B-pickups; **0 to +0.5 ms** at best on H (already met at 1.84 ms vs 4.0 ms); **3–8×** only on hypothetical ≥50k loose debris scenes.
- **Determinism risk:** **High.** FP32 + fast-math + FMA divergence (`determinism_check.py` Exp. 2C: 3.7° in 10 s); Jacobi with floating-point `atomicAdd` is non-deterministic even on one machine (`determinism_check.py` Exp. 2A: 82/100 distinct bit patterns). Requires graph coloring or split-`u32` fixed-point accumulators.
- **Engineering cost:** **10–20 agent rounds** (full GPU physics pipeline + coloring/mass-splitting + fixed-point determinism + CPU/GPU island handoff).
- **Public sources:**
  - M. Macklin, K. Storey, M. Lu, P. Terdiman, N. Chentanez, S. Jeschke, & M. Müller, *"Small Steps in Physics Simulation"*, ACM SIGGRAPH / Eurographics Symposium on Computer Animation (SCA), 2019.
  - R. Tonge, F. Benevolenski, & A. Voroshilov, *"Mass Splitting for Jitter-Free Parallel Rigid Body Simulation"*, ACM Transactions on Graphics (SIGGRAPH), 31(4), 2012.
  - C. D. Freeman, E. Frey, A. Raichuk, S. Girgin, I. Mordatch, & O. Bachem, *"Brax — A Differentiable Physics Engine for Large Scale Rigid Body Simulation"*, NeurIPS Datasets and Benchmarks Track, 2021.
  - E. Todorov et al. / Google DeepMind, *MuJoCo XLA (MJX)* documentation & benchmarks (Apache-2.0), 2023–2024; *MuJoCo Warp*, 2025.
  - M. Macklin, *"Warp: A High-Performance Python Framework for GPU Simulation and Graphics"*, GTC, 2022.
  - NVIDIA PhysX 5 SDK, *TGS / PGS GPU Rigid Body & Articulation Solvers*, BSD-3, 2022–2024.
- **Small decisive experiment:** Implement a standalone WGSL colored PGS or Tonge mass-split Jacobi kernel for Scene H's 10,000 boxes (4 substeps, 100% GPU-resident for all 4 substeps, 1 readback at 60 Hz) and measure (a) wall-clock time including readback while a 13 ms render workload runs on M4, (b) whether 1–8 box columns settle in 31–37 steps without sinking/rocking, and (c) bit-identity against CPU `f64`. **Pass bar:** total wall-clock < 0.8 ms without pushing GPU frame > 14.0 ms AND passing all column sleep tests.

---

### Candidate 5: Cloth- or Rope-Like Elements (and Visual-Only Secondary Compute)

- **Physical ropes (`kn-rope`, `decisions.md` §22):** Round 7 replaced 890 capsule rope links with **straight tangent spans between sheaves/drums** (Servin et al., *IEEE TVCG* 2011). Scene A now has **12 rope spans total** (nanoseconds on CPU; zero GPU parallelism). Even a fleet of 20 cranes has only ~240 spans.
- **Deformable body panels (`DeformCage`, `docs/design/damage-wear-impacts.md` §4):** Coarse plastic cages of **32–192 vertices per panel**, solved in closed form (`1 sqrt`, zero iterations, `< 8 µs/panel`) **only when impacted**, capped at 16 LOD0 vehicles near the player (`≤ 2.8 ms/frame` even in a 100-car pile-up). Nothing here benefits from GPU simulation or survives CPU readback latency.
- **Visual-only compute (KEEP ON GPU — already in `docs/design/`):**
  - `DeformCage` barycentric vertex skinning of high-res panel meshes (`rendering-materials-geometry.md`);
  - Visual FFT ocean Band 2 ripples & 256×256 cascades (`air-water-hydro.md` §1.2 — while CPU runs exact deterministic `f64` 64×64 Band 0+1 for buoyancy in `0.07 ms`!);
  - Flow-view instanced cable/hose splines and fluid/pulse shaders (`rendering-atmosphere-effects-flow.md` §5.3);
  - Exhaust smoke puffs, rain/snow particles, vegetation wind sway.
  - None of these feed back into the simulation state, so they require **zero CPU readback** and **zero cross-vendor bit-identity**.
- **Hypothetical future physical cloth / 21,300 swaying cables & hoses:** If Kinetic ever added simulated dynamic sag on 12,800 cables + 8,500 hoses (~200k–400k XPBD vertices) strictly as **one-way coupled** (read vehicle poses → GPU XPBD visual sag → render directly from GPU buffer, zero readback to rigid bodies), GPU compute using Vivace graph-colored Gauss-Seidel (Fratarcangeli et al. 2016) or XPBD (Macklin et al. 2016/2019) would take ~0.5–1.0 ms GPU—**however**, Kinetic's R21 ("no magic") and `PLAN.md` §18.4a already specify static/clipped routed spline curves with analytic sag in the vertex shader, avoiding both the 0.5–1.0 ms GPU render tax and any sim/visual divergence.
- **Expected gain:** **Negative** for `kn-rope` and `DeformCage` physics; **already captured** for visual-only rendering passes.
- **Determinism risk:** **None** for read-only visual compute; **Medium–High** if any XPBD cable/cloth tension feeds back into rigid bodies.
- **Engineering cost:** **0 extra rounds** (visual compute is already in the Phase 2–3 rendering plan); **4–6 rounds** if one-way GPU XPBD cloth/cables were ever added.
- **Public sources:**
  - M. Servin, C. Lacoursière, F. Nordfelth, & K. Bodin, *"Hybrid, Multiresolution Wires with Massless Frictionless Contacts"*, IEEE TVCG 17(7), 2011.
  - M. Fratarcangeli, V. Tibaldo, & F. Pellacini, *"Vivace: A Practical Gauss-Seidel Method for Stable Soft Body Dynamics"*, ACM TOG (SIGGRAPH Asia), 35(6), 2016.
  - M. Macklin, M. Müller, & N. Chentanez, *"XPBD: Position-Based Simulation of Compliant Constrained Dynamics"*, ACM SIGGRAPH Motion in Games (MIG), 2016.
- **Small decisive experiment:** None needed for `kn-rope` (12 rows cannot saturate a GPU). If dynamic cloth/tarp simulation is ever scoped in Phase 5+, prototype a 50k-vertex one-way GPU XPBD pass in Bevy's render graph and verify it fits inside the `14.0 ms` GPU cap with zero CPU readback.

---

### Candidate 6: Network Element Evaluation (`kn-net*`)

- **Workload analysis:**
  - Scenes **C** (`0.435 ms/step`, 44 zones, 15,067 elements), **D** (`0.976 ms/step`, 4 radial grids, 10,308 elements), and **E** (`0.295 ms/step`, 1 component, 1,682 elements) **already meet their ×1 CPU budgets** (`decisions.md` §22).
  - Scene **I's** `30.5 ms/frame` (`7.6 ms/step` across 56,832 elements) is high primarily because `hydraulics::build` shares **one** non-reference `tank` node across all 64 pump groups (`hydraulics.rs:92`), forcing 16× Scene E into a single serial component on 1 CPU core! Splitting independent hydraulic circuits or grounding the atmospheric tank at reference immediately unlocks 10-core CPU parallelism (cutting ~25 ms → ~3–4 ms on CPU alone!).
  - **Why GPU fails for element evaluation:**
    1. **Operation count is tiny:** Even Scene I's 56,832 elements take only ~**4.55 MFLOPs per stamp** (`roofline_model.py`); Scene E's 1,682 elements take **0.13 MFLOPs**.
    2. **Sync killer:** Newton + backtracking line search + commit checks require **4–6 stamps per 240 Hz step = 16–24 stamps/frame**. Syncing GPU element evaluation with CPU sparse LU costs **4.8–28.8 ms/frame** of pure sync overhead!
    3. **Already disproven even for CPU threads (`decisions.md` §21):** Parallelizing element evaluation within one component across sibling CPU cores in shared L2 cache was **slower** than serial (E: `0.66 ms` vs `0.52 ms`; D: `1.28 ms` vs `1.22 ms`) because each element takes tens of nanoseconds.
    4. **Precision & warp divergence:** Polymorphic elements (`Diode` `pnjlim` exponentials, `Lamp` adaptive 1–64-substep Rosenbrock thermal ODE, `Hose` Colebrook-White Newton loops, `CounterbalanceValve` knee limiting, `Cylinder` cavitation softplus) cause heavy SIMD divergence and **require `f64`** (conductances spanning $10^{-20}$ to $10^6$, conservation $\le 10^{-10}$–$10^{-14}$).
- **Expected gain:** **Strongly negative** (2×–20× slowdown from sync latency + divergence, plus numerical failure in `f32`).
- **Determinism risk:** **Critical** (`f32` KCL residual is $10^6\times$ above tolerance in `precision_check.py`; `metal::fast::exp`/`log10`/`pow` break SPICE junction/filament convergence and bit-identity).
- **Engineering cost:** **8–14 agent rounds** (SoA element flattening by type + WGSL ports of every electrical/hydraulic/thermal element + deterministic slot reduction).
- **Public sources:**
  - K. Gulati, J. F. Croix, S. P. Khatri, & R. Shastry, *"Fast Circuit Simulation on Graphics Processing Units"*, ASP-DAC, 2009 (GPU model evaluation only paid off for **100k–1M identical BSIM3/BSIM4 MOSFETs** costing thousands of FLOPs per transistor, not simple 50-FLOP linear/diode/hose elements).
  - L. W. Nagel, *"SPICE2: A Computer Program to Simulate Semiconductor Circuits"*, UC Berkeley ERL-M520, 1975.
- **Small decisive experiment:** Time a single empty `wgpu` compute dispatch + `map_async` + `poll(Wait)` repeated 24 times per frame (matching Scene E/I's 4 steps × 6 stamps) on the M4. **Pass bar:** 24 round-trips must take < 0.5 ms total while rendering is active. (At ~0.3–1.2 ms/round-trip, 24 round-trips cost 7.2–28.8 ms, falsifying GPU element offload immediately.)

---

### Candidate 7: Sparse Linear Solves (`kn-sparse::Lu`)

- **Workload analysis:** `kn-sparse::Lu` serves two domains:
  1. **MNA networks:** Small, ultra-sparse, near-tree matrices (`241` unknowns per zone in C; `629` unknowns / `2,820` MACs / **15.5 µs** per factorization in E; `5,157` unknowns linear radial trees in D factored once; `~10,000` unknowns in I's 16× E).
  2. **Space-frame stress (`kn-structure`):** `7,974` unknowns, `1.04M` stored entries, factored once at load or asynchronously on a background CPU thread (`FRAME_DELAY = 480` steps, zero frame hitch); runtime is batched SpTRSV (analyzed in Candidate 3).
- **Why GPU sparse LU fails here:**
  - Published GPU sparse LU solvers for SPICE (**He et al., GLU, DAC 2015**; **Peng & Tan, GLU 3.0, IEEE TCAD / arXiv 2019–2020**; **Chen et al., NICSLU, IEEE TCAD 2013**) demonstrate that GPU sparse LU **loses to single- and multi-core CPU sparse LU** on matrices below **~50,000–500,000 nodes with substantial fill-in**, because elimination-tree dependencies expose low concurrency at each level and kernel-launch overhead dominates microsecond factorizations (Scene E's entire CPU LU factorization is **15.5 µs**—20× shorter than one Metal command-buffer round-trip!).
  - Crucially, **every** production GPU circuit LU solver (GLU, cuDSS, KLU-GPU) requires **hardware IEEE-754 `f64` (CUDA `double`)**. On Apple M4's FP32-only GPU, our prototype (`precision_check.py` Exp. 1B) proved that `kn-sparse::Lu`'s non-pivoting Doolittle LU immediately produces **`NaN` (zero pivot)** on Kinetic's issue #22 closed-breaker circuit in `f32`!
- **Expected gain:** **Strongly negative** (10×–50× slower on MNA matrices due to 15.5 µs work vs 300+ µs dispatch; broken in `f32`).
- **Determinism risk:** **Critical** (`NaN` pivots in `f32`; non-deterministic floating-point updates if right-looking scatter uses atomics; fast-math breaks cancellation).
- **Engineering cost:** **10–16 agent rounds** (level-scheduled / right-looking sparse LU in WGSL + impossible-on-Metal `f64` requirement).
- **Public sources:**
  - K. He, S. X.-D. Tan, H. Wang, & G. Shi, *"GPU-Accelerated Parallel Sparse LU Factorization Method for Fast Circuit Analysis"*, IEEE Transactions on VLSI Systems (and DAC), 2015–2016.
  - S. Peng & S. X.-D. Tan, *"GLU 3.0: Fast GPU-Based Parallel Sparse LU Factorization for Circuit Simulation"*, IEEE Design & Test / arXiv:1909.05184, 2019–2020.
  - X. Chen, Y. Wang, & H. Yang, *"NICSLU: An Adaptive Sparse Matrix Solver for Parallel Circuit Simulation"*, IEEE TCAD 32(2), 2013.
  - N. Bell & M. Garland, *"Implementing Sparse Matrix-Vector Multiplication on Throughput-Oriented Processors"*, ACM/IEEE SC '09, 2009.
- **Small decisive experiment:** Run `precision_check.py` (already executed above, reproducing exact `NaN` on issue #22's `2e4 S` breaker in `f32`) plus dump one Scene E matrix (629 DOFs, 2,820 MACs) and check its elimination-tree width: average concurrency per level is < 16 independent rows—far below even a single 32-wide Apple GPU SIMDgroup.

---

## 6. Expected Gain Per Scene: GPU vs CPU Options

| Scene | Round 7 CPU (×1) | Budget | Best GPU Compute Path (Est.) | Why GPU Loses / Ceiling | Expected CPU Algorithmic Path (For Comparison) |
| --- | --- | --- | --- | --- | --- |
| **I (100k vehicle)** | **154.0 ms** (Phys 112.6, Net 30.5, Weld 8.4) | 8 ms | **~150–170 ms** (worse or flat) | 112.6 ms is serial 360-link tree; 30.5 ms is `f64` MNA; 8.4 ms weld SpTRSV fails `f32` precision & adds syncs | Break 360-link chain into 72 wagon trees + loops (~112 → ~3–5 ms); split hydraulic components (~30.5 → ~2–3 ms); symmetric `LDLᵀ` supernodal welds (~8.4 → ~1.5 ms) → **~7–10 ms on CPU in exact `f64`** |
| **G (collapse)** | **24.0 ms** | 6 ms | **~28–40 ms** (worse) | 7–28 substeps/frame caused by bug #60; GPU sync per substep adds 3–12 ms | Fix #60 energy-gaining oblique strike + per-island substeps → **~3–5 ms on CPU** |
| **A (machine)** | **10.3 ms** (Net 6.9, Phys 3.4) | 1 ms | **~14–20 ms** (worse) | Only 112 bodies & 1 tiny `f64` hydraulic net; sync alone exceeds 1 ms budget | Fix 6 unconverged hydraulic solves + stamp cost (~6.9 → <0.5 ms) + tighten 112-body tree (~3.4 → ~0.5 ms) → **≤ 1 ms on CPU** |
| **B (fleet, 20× A)** | **56.0 ms** | 6 ms (LOD) | **~60–80 ms** (worse) | 20 cranes = batch size 20 (50× below MJX/Brax GPU crossover); 67% `f64` networks | Inherits A's fixes (20× / 6 cores ≈ ~3.5 ms) + Phase 1 LOD |
| **B (pickups, 100)** | **98.0 ms** | 6 ms (LOD) | **~85–110 ms** (marginal/worse) | 100 × 40-link chains still below GPU batch crossover; 100 `f64` DC nets stay on CPU | LOD1 reduced vehicle model (`PLAN.md` §25) + packed chain/crate tuning |
| **F (everything)** | **75.2 ms** | 8 ms (LOD) | **~80–100 ms** (worse) | Sum of 21× A + C + D + E | Inherits A's fixes + LOD |
| **C (DC harness)** | **0.435 ms/step** | 0.5 ms | **~3–10 ms/step** (much worse) | 44 zones of 241 nodes in `f64`; already met on 8.3 CPU cores | **Already met** |
| **D (AC grid)** | **0.976 ms/step** | 1.0 ms | **~2–6 ms/step** (worse) | `Complex<f64>`, 4 radial trees factored once; already met | **Already met** |
| **E (hydraulics)** | **0.295 ms/step** | 0.3 ms | **~4–12 ms/step** (much worse) | 637 nodes, 15.5 µs LU, 6 Newton stamps/step in `f64` | **Already met** (CPU stamp vectorization adds headroom) |
| **H (10k boxes)** | **1.84 ms/step** | 4.0 ms | **~1.2–2.1 ms/step** (full GPU `f32`, 60 Hz) | Marginal best-case win only by dropping `f64`, breaking CPU bit-identity, and stealing 1–2 ms from the 13.1 ms render budget | **Already met** (2.2× under budget in exact `f64`) |

---

## 7. Decisive Validation Protocol (If Re-Evaluated Later)

Before ever reopening GPU compute for simulation (for example, if a future Phase 5+ gameplay feature introduces >50,000 simultaneously awake loose debris objects, or if future Apple Silicon hardware adds native FP64 and `wgpu` exposes `MTLMathMode::Safe`):

1. **Gate 1 — Sync & Render-Contention Microbenchmark (1 day, 1 round):**
   Measure a minimal `wgpu 30.0.2` compute pass + `map_async` + `poll(Wait)` at 1×/frame (60 Hz) and 4×/frame (240 Hz) **concurrently with a synthetic 13.1 ms High-tier render loop** on the M4. If 4×/frame round-trip latency + render-frame dilation exceeds **1.5 ms** or pushes GPU frame time above **14.0 ms**, any CPU-coupled GPU sim offload is physically infeasible on M4.
2. **Gate 2 — Determinism & Fast-Math Probe (0.5 day):**
   Run our `determinism_check.py` `TwoSum` and `fma` probes as a WGSL compute shader on Metal through `wgpu 30.0.2`. Confirm whether `MTLMathModeFast` folds `TwoSum` to `0.0` on Apple's M4 compiler; require either pure fixed-point integer math or an audited `unsafe` `MTLMathMode::Safe` boundary before any deterministic simulation code touches the GPU.
3. **Gate 3 — Precision Gate:**
   Any candidate solver running in `f32` must pass the existing `kn-physics` / `kn-structure` / `kn-net` hand-value tests (cantilever 34.180098 MPa, 27:1 gear train, column sleep in 31–37 steps, hydraulic conservation $\le 10^{-10}\text{ m}^3/\text{s}$) with zero loosened tolerances.

---

## 8. Prototype Artifacts

All prototypes were run single-threaded with `env -u HOME nice -n 10 python3` (pure Python stdlib, < 2 s runtime, < 20 MB RSS):
- `gpu-compute/precision_check.py` — Euler–Bernoulli 12-DOF beam stiffness (`kn-structure` eq. 4.34) condition numbers, `f64` vs `f32` LU stress errors, diagonal-PCG convergence, mixed-precision iterative refinement, and MNA `kn-net-core` issue #22 / Scene C / Scene E conservation residuals.
- `gpu-compute/determinism_check.py` — Parallel reduction order (`f32`, `f64`, fixed tree, `i64` fixed-point), `TwoSum` double-double failure under fast-math, and cross-vendor WGSL `fma32` vs unfused multiply-add chaotic divergence.
- `gpu-compute/roofline_model.py` — M4 FLOP, bandwidth, and sync-latency roofline verification across all stress scenes.

---

## 9. References

- Apple Inc., *Metal Shading Language Specification* (v3.x) and *`MTLCompileOptions` / `MTLMathMode` Documentation* (`fastMathEnabled` default `YES`, replaced by `MTLMathModeFast` and `MTLMathFloatingPointFunctionsFast` in macOS 15).
- Bell, N., & Garland, M. (2009). *Implementing Sparse Matrix-Vector Multiplication on Throughput-Oriented Processors*. Proc. ACM/IEEE Supercomputing (SC '09).
- Buttari, A., Dongarra, J., Kurzak, J., Luszczek, P., & Tomov, S. (2008). *Using Mixed Precision for Sparse Matrix Computations to Enhance the Performance while Achieving 64-bit Accuracy*. ACM Transactions on Mathematical Software (TOMS), 34(4).
- Carson, E., & Higham, N. J. (2018). *Accelerating the Solution of Linear Systems by Iterative Refinement in Three Precisions*. SIAM Journal on Scientific Computing, 40(2), A817–A847.
- Chen, X., Wang, Y., & Yang, H. (2013). *NICSLU: An Adaptive Sparse Matrix Solver for Parallel Circuit Simulation*. IEEE Transactions on Computer-Aided Design of Integrated Circuits and Systems (TCAD), 32(2), 261–274.
- Collange, S., Defour, D., Graillat, S., & Iakymchuk, R. (2015). *Numerical Reproducibility for the Parallel Reduction on Multi- and Many-Core Architectures*. Parallel Computing, 49, 83–97.
- Coumans, E. (2015). *Exploring MLCP and Featherstone Algorithms in Bullet 3 / OpenCL Rigid Body Pipeline*. Game Developers Conference (GDC).
- Dekker, T. J. (1971). *A Floating-Point Technique for Extending the Available Precision*. Numerische Mathematik, 18(3), 224–242.
- Demmel, J., & Nguyen, H. D. (2013). *Fast Reproducible Floating-Point Summation*. Proc. 21st IEEE Symposium on Computer Arithmetic (ARITH), 163–172.
- Fratarcangeli, M., Tibaldo, V., & Pellacini, F. (2016). *Vivace: A Practical Gauss-Seidel Method for Stable Soft Body Dynamics*. ACM Transactions on Graphics (SIGGRAPH Asia), 35(6), 214.
- Freeman, C. D., Frey, E., Raichuk, A., Girgin, S., Mordatch, I., & Bachem, O. (2021). *Brax — A Differentiable Physics Engine for Large Scale Rigid Body Simulation*. Advances in Neural Information Processing Systems (NeurIPS), Datasets and Benchmarks Track.
- Gulati, K., Croix, J. F., Khatri, S. P., & Shastry, R. (2009). *Fast Circuit Simulation on Graphics Processing Units*. Proc. Asia and South Pacific Design Automation Conference (ASP-DAC), 403–408.
- He, K., Tan, S. X.-D., Wang, H., & Shi, G. (2016). *GPU-Accelerated Parallel Sparse LU Factorization Method for Fast Circuit Analysis*. IEEE Transactions on Very Large Scale Integration (VLSI) Systems, 24(3), 1140–1150 (also DAC 2015).
- Karras, T. (2012). *Maximizing Parallelism in the Construction of BVHs, Octrees, and k-d Trees*. Proc. ACM SIGGRAPH / Eurographics High Performance Graphics (HPG), 33–37.
- Knuth, D. E. (1969). *The Art of Computer Programming, Vol. 2: Seminumerical Algorithms* (`TwoSum`). Addison-Wesley.
- Liu, W., Li, A., Hogg, J., Duff, I. S., & Vinter, B. (2016). *A Synchronization-Free Algorithm for Parallel Sparse Triangular Solves*. Proc. Euro-Par, LNCS 9833, 617–630.
- Macklin, M., Müller, M., & Chentanez, N. (2016). *XPBD: Position-Based Simulation of Compliant Constrained Dynamics*. Proc. ACM SIGGRAPH Motion in Games (MIG), 49–54.
- Macklin, M., Storey, K., Lu, M., Terdiman, P., Chentanez, N., Jeschke, S., & Müller, M. (2019). *Small Steps in Physics Simulation*. Proc. ACM SIGGRAPH / Eurographics Symposium on Computer Animation (SCA), Article 2.
- Macklin, M. (2022). *Warp: A High-Performance Python Framework for GPU Simulation and Graphics*. NVIDIA GPU Technology Conference (GTC).
- McGuire, W., Gallagher, R. H., & Ziemian, R. D. (2000). *Matrix Structural Analysis* (2nd ed., eq. 4.34). Wiley.
- Nagel, L. W. (1975). *SPICE2: A Computer Program to Simulate Semiconductor Circuits*. Memorandum ERL-M520, UC Berkeley.
- Naumov, M. (2011). *Parallel Solution of Sparse Triangular Linear Systems in the Preconditioned Iterative Methods on the GPU*. NVIDIA Technical Report NVR-2011-001.
- NVIDIA Corporation (2022–2024). *PhysX 5 SDK Documentation: GPU Rigid Bodies, TGS/PGS Solvers, and Articulations* (BSD-3).
- Peng, S., & Tan, S. X.-D. (2019–2020). *GLU 3.0: Fast GPU-Based Parallel Sparse LU Factorization for Circuit Simulation*. IEEE Design & Test / arXiv:1909.05184.
- Servin, M., Lacoursière, C., Nordfelth, F., & Bodin, K. (2011). *Hybrid, Multiresolution Wires with Massless Frictionless Contacts*. IEEE Transactions on Visualization and Computer Graphics (TVCG), 17(7), 970–982.
- Todorov, E. et al. / Google DeepMind (2023–2025). *MuJoCo XLA (MJX)* and *MuJoCo Warp* Documentation & Benchmarks (Apache-2.0).
- Tonge, R., Benevolenski, F., & Voroshilov, A. (2012). *Mass Splitting for Jitter-Free Parallel Rigid Body Simulation*. ACM Transactions on Graphics (SIGGRAPH), 31(4), 105.
- W3C GPU for the Web Working Group (2024–2026). *WebGPU Shading Language (WGSL) Specification*, §Floating Point Evaluation.
- `wgpu-hal 30.0.2` (`src/metal/adapter.rs`, `src/metal/device.rs`, `src/metal/mod.rs`) and `naga 30.0.2` (`src/back/msl/writer.rs`, `src/back/msl/mod.rs`), MIT OR Apache-2.0; upstream `gfx-rs/wgpu` issue #10867.
