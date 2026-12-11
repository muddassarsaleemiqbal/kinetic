# Pre-validation: the whole frame on the M4 (rendering, simulation, sound, streaming, UI and scripting together)

Research agent report, 2026-12-12. This is a read-only review. No product code was touched and nothing was built.

**Documents read:**
- in `docs/design/`: `rendering.md`, `rendering-lighting.md`, `rendering-materials-geometry.md` and
  `rendering-atmosphere-effects-flow.md`; `sound.md` and `sound-runtime.md`; `computers.md` and `computers-vm.md`;
  `interface.md`; `world.md` (and its siblings' budgets); `consistency.md` §3 and §5; `lod.md`;
- `PLAN.md` §3.1, §17, §21.3, §22.4 and §25;
- `fidelity.md`;
- `decisions.md` §12, §21 and §25;
- in the research folder: `SYNTHESIS.md`, `spikes/reduced/RESULTS.md`, `kernels-and-fleets.md`, `gpu-compute.md`, and
  the two earlier pre-validations;
- the core's thread code (`crates/kn-physics/src/world/pool.rs`), read only.

I also checked these sources in the cargo registry: `bevy_app 0.20.1` (task pools), `bevy_render 0.20.1` (pipelined
rendering, the upload limiter, the mesh slab allocator) and `wgpu-hal 30.0.2` (Metal drawables, indirect draws).

Prototypes are in `prevalidate-frame-budget/`. Each runs in under 15 s with
`env -u HOME KINETIC_SILENT=1 nice -n 10 /usr/bin/python3 -I <file>`, and its output is saved beside it as `<file>.out`.

| File | What it does |
|---|---|
| `frame_timeline.py` | A frame-timeline simulator. It plays a scripted 20-minute session (72,000 frames) and models these pieces: the main thread, the simulation as a serial chain plus parallel work on the cores left free, Bevy's pipelined render thread with drawable back-pressure, the GPU, vblank presentation, the events, P/E placement, lost time slices and input-to-photon latency. It runs three architectures, with sensitivity sweeps |
| `gpu_budget.py` | `rendering.md` §3.4's passes, split by how much of each scales with resolution, checked against shipped games on the same GPU, derated for heat. It covers MetalFX render scales, the order of drops, and M4 against M4 Pro and M4 Max |
| `memory_peak.py` | Every memory pool, the rows no design holds, and the transients that can coincide with them; the peak for the process and for the whole machine |

**Every number here is an estimate**, except where it is quoted as measured from `decisions.md`, Spike R or a cited
public review. Placement probabilities and time-slice losses in the simulator are assumptions. They are varied in
§5.3, not hidden.

---

## Verdict

**The whole frame can fit on the M4, but not as the designs have it.** Three conflicts break the frame, and each has
a fix. The 13.1 ms GPU budget is the one place where photographic realism and 60 fps meet, and something must give.

1. **The CPU budgets assume the simulation has the machine to itself.** The stress gate's "8 ms" is measured with the
   other cores idle. `lod.md`'s calibration says "10,000 WU ≈ 1.0 ms on 10 cores", which is the same assumption. In
   the game, other work holds about 1.1–2.9 of the M4's 6.4 P-core-equivalents: the render thread, Bevy's pools,
   real-time audio (up to 0.72 of a P core in S-M1), streaming (up to 3 E cores at highway speed) and the OS. The
   simulation is left about **3.2–4.0 P-core-equivalents, against the 5.1 the bench gives it**. So the 8 ms gate
   becomes **10–13 ms of wall time in play**.
   - Run serially on Bevy's main thread with no thread-placement policy, as `rendering.md` §3.5 has it, the
     simulator misses vblank on **12 % of all frames**. The site and 100,000-part segments miss on 12.5 % and 57 %
     of theirs.
   - With a dedicated simulation thread running beside the game systems, and one QoS-classed thread plan, the misses
     fall to **0.07 %**, with a **p99 frame of 16.5 ms**.
2. **The GPU's 13.1 ms is not credible for this feature set at native 1080p.** Shipped games at High on this exact
   GPU run at 26–32 fps native: Cyberpunk 2077's 2025 Mac port and Baldur's Gate 3, both GPU-bound. Under combined
   CPU and GPU load, the Mac mini also cuts GPU power from 18 W to 14.8 W (measured by Notebookcheck).
   - Central estimate: **≈ 20 ms native, hot** (range 16–27).
   - Holding 60 fps needs a **temporal upscale from about 77 % (MetalFX)** plus four early quality drops, which gives
     **≈ 13.8 ms**.
   - That makes the MetalFX `unsafe` boundary crate (`rendering.md` §9.2 Q3) a decision to take now, not after
     step 2.0.
3. **Hitches.** These events break 16.7 ms as designed:
   - a full-copy autosave: 53 ms;
   - a fracture cascade: 47–64 ms;
   - Bevy's default unlimited asset uploads;
   - its mesh-slab growth, which copies up to 512 MiB;
   - E-core placement of the serial island.

   Each has a cheap, deterministic fix (§3).

**Answers in brief:**
- **Latency:** lock-step simulation on its own thread gives **≈ 82 ms p50 and 90 ms p99, input to photon**,
  fullscreen. That is acceptable for driving and for operating machines, and marginal for a helicopter's hover.
  Running the simulation a frame ahead buys little slack and costs 16 ms, so keep it only as a fallback.
- **Memory:** typical play is **≈ 4.4 GB**, the likely worst **≈ 5.5 GB**, and the unmitigated worst (a full-copy
  save, slab growth, live VMs for the world's grid controllers) **up to 9.3 GB**.
- **Thermals:** the Mac mini holds its clocks steady, with no runaway throttling, but at a lower level when CPU and
  GPU are both loaded.
- **Bigger chips:** an M4 Pro runs High natively at 1080p and an M4 Max runs Ultra at 60 fps. On the base M4, the
  "RDR2, Death Stranding 2, MSFS 2024, FH5" look at 60 fps is honestly reachable only in their last-generation
  console form, upscaled. The current-generation look belongs in photo mode.

### The cost table: one heavy frame, in the game, on the M4 (estimates)

P-units: one P core at the all-core clock = 1. An E core = 0.4 (`kernels-and-fleets.md` §1.1). The machine has 6.4,
or 5.1 after scheduling efficiency, and about 4.9 hot.

| Item | Design figure | Estimate in the game (this report) | Where it runs | P-units taken from the simulation |
|---|---|---|---|---|
| Simulation, G1 shared frame | 8.0 ms avg / 12 worst wall (`consistency.md` §3.1) | The 8 ms gate (machine idle) = 41 P-ms of work. In the game that is **10–13 ms wall** at 3.2–4.0 P-units. The serial chain (the player's or the largest island) runs ×1.19 slower than measured alone (all-core clock 3.93 GHz against a 4.46 GHz boost, plus heat) | Rayon pool, every core | — |
| Game systems + extraction | 2.0 / 3.0 ms (`consistency.md` §3.2) | 2.0–2.8 ms; extraction blocks both threads | Main (P) | 0.17 |
| Render thread: prepare, queue, encode | ≤ 6 / 9 ms (`rendering.md` §3.5) | 5–6.5 ms, unmeasured. On Metal, each multi-draw-indirect entry is a separate Metal draw issued from a CPU loop (wgpu-hal `metal/command.rs:1589`), and there is no indirect count, so culled draws still cost a call each | Render thread (P) + Bevy compute pool | 0.36 + 0.15 |
| GPU | 13.1 target / 14.0 cap | **≈ 20 ms native hot (16–27)**; 16.3 with MetalFX from 77 %; 13.8 after four drops | GPU | — |
| Audio render | ≤ 35 % of a P core per worker; S-M1 ≈ 1.93 ms per 2.67 ms block | **0.2 (typical) to 0.72 (S-M1) of a P core, continuously**: 3–12 P-ms per frame | Core Audio's real-time thread + 1 worker (P) | 0.20–0.72 |
| Audio director, ray queries | 0.6 + 0.4 ms | 1.0 ms | E + job system | 0.05 |
| Luau computers, G1 | 0.40 / 0.80 ms | Inside the simulation's work. S1 (1,000 computers) is 8.6 core-ms. computers.md divides it by "eight workers" to get 1.1 ms; in the game the simulation has 3.2–4.0 P-units, so S1 is **2.2–2.7 ms wall** | Simulation pool | (in the simulation's work) |
| Streaming and generation | ≤ 2–3 cores (`world.md` §7.2 W2–W4); uptake ≤ 1.0 ms on main | 0.3–3.0 E cores busy | Bevy async-compute pool (E) | 0.12–1.2 |
| Screens and glyph rasterising | ≤ 1.5 core-ms (S5); 0.2 ms slices | 0.5–1.5 core-ms | Workers | 0.05 |
| macOS, WindowServer, drivers | not budgeted | ≈ 0.15 P + 0.3 E; plus compositing ≈ 0.5 ms GPU and one frame of latency when windowed | OS | 0.27 |
| **Left for the simulation** | assumed 5.1 (the whole machine) | **3.2 (designs as written) to 4.0 (recommended thread plan)** | | |

---

## 1. Can the whole frame fit?

### 1.1 How the frame is laid out today

From the designs and the Bevy 0.20.1 source:
- Bevy's `PipelinedRenderingPlugin` runs the render app on its own thread. The main schedule of frame N+1 overlaps
  the render schedule of frame N. Extraction runs on the main thread once both have finished, so it stops both
  threads (`bevy_render/src/pipelined_rendering.rs`).
- `rendering.md` §3.5 puts the simulation *on the main thread*. `consistency.md` §3.2 gives "main thread total
  ≤ 10 / 15 ms" (simulation 8/12 plus game systems 2/3).
- The surface uses FIFO with `desired_maximum_frame_latency` 2, which means three drawables
  (`wgpu-hal/src/metal/surface.rs:331`, `maximumDrawableCount = latency + 1`).
- **Threads.** Bevy's default pools on this 10-core Mac (`bevy_app/src/task_pool_plugin.rs`) are IO 3, async compute 3
  and compute 4, plus the main and render threads. The core's `pool.rs` uses rayon's global pool (10 threads) and
  builds two more pools lazily: `HALF` with 5 and `FULL` with 10. Audio adds Core Audio's real-time thread, a render
  worker and a director. Computers and streaming add workers. That is **about 35–40 runnable threads on 10 cores
  with no QoS class set**.
  - Bevy's `TaskPoolThreadAssignmentPolicy::on_thread_spawn` hook exists and is unused.
  - `pool.rs`'s own doc comment already records the symptom: "when other work holds the cores, a thread handed a
    step can wait a whole time slice for one".
  - `decisions.md` §25 records it too: with one other agent's benchmark holding a core, scene C read 0.741 ms
    instead of 0.41 and scene G's worst frame read 57–220 ms.

### 1.2 The frame timeline, and where it conflicts

Steady state for the recommended layout, heavy site segment, in ms from the start of frame N's main schedule
(central estimates):

```text
          0        2        4        6        8       10       12       14       16.7     20       24       28       33.3
main N    |G 2.0 |·················(sim N runs beside G on the sim thread)··········|X 0.8|
sim  N    |ser|=========== max(chain 5.4, work 38/4.0 = 9.5) ============|j|      (≈ 11.3)
render N-1|===== R 5.5 =====|                                            (encoding the previous frame, beside main)
GPU  N-1           |==================== 13.8 (after drops, hot) =================|
present                                                                            ▲ N-2 shown   ▲ N-1 shown
audio     |▒ RT thread: 0.72 of a P core in S-M1, preempting whatever shares its core ▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒|
streaming |░ 0.5–3 E cores (generation, decode) ░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░|
```

**The conflicts:**
1. **The simulation against extraction.** Extraction needs the render app back, so the main thread cannot finish
   frame N until the render thread has finished frame N−1. With R at 6 ms, this is never the binding constraint. It
   becomes one only if R grows past the main thread's frame, for example with 30,000 ECS mesh entities. The thing to
   avoid is per-entity extraction of simulation state. `rendering.md` §3.5's rule to copy flat snapshots, not
   entity by entity, is right. Keep it a gate: extraction ≤ 0.8 ms with the 100,000-part vehicle and 1,000 vehicles
   in view.
2. **The simulation serial with the game systems** (design A). Main = G + S + X. In the game S is 10–13 ms, so main
   is 13–16.6 ms and p99 frames miss. Running the simulation on its own thread *beside* the game systems makes main
   = max(G, S) + X, and this alone recovers about 2.5 ms of critical path.
3. **The simulation's islands against Bevy's pools.** Rayon (10 + 5 + 10 threads) and Bevy (10 threads) share the
   same 10 cores. Both use work stealing. Neither knows the other or the render thread exists. When the serial island
   (a crane, the player's truck, scene I's train) is on an E core, it runs about 2.5× slower. When a worker it joins
   on loses a time slice, the step waits. The simulator's sensitivity sweep (§5.3) shows placement alone moves design
   A from 3 % to 18 % missed frames.
4. **E-core placement.** macOS places threads by QoS class. Threads at user-interactive and user-initiated QoS
   prefer P cores; utility and background threads go to E cores (Apple, *Tuning your code's performance for Apple
   silicon*, developer documentation; summarised from memory, verify the exact wording). Nothing in the game sets a
   class today, so every pool competes at the default.
5. **Real-time audio against the simulation's P cores.** Core Audio's IO thread is time-constraint scheduled and
   preempts. S-M1's 1.93 ms per 2.67 ms block holds 72 % of one P core all the time, about a fifth of the P cluster.
6. **Streaming against the simulation's E cores.** W3 allows "≤ 3 cores" of generation at highway speed: half the E
   cluster, or 1.2 P-units.
7. **Memory bandwidth.** The GPU's full-screen passes move ≈ 360 MB a frame (`rendering.md` §3.4: ≈ 4 ms at
   90 GB/s), about 22 GB/s on average with bursts at the full 120 GB/s. The simulation's working sets are mostly
   cache-resident (Spike R's peak RSS is 18.7 MB; scene E's matrices fit in L2). The risk is low but should be
   measured, because the four P cores share one 16 MB L2 with the render thread, the main thread and audio.

### 1.3 The recommended thread plan (one plan, set at boot)

| Thread or pool | Count | macOS QoS | Lands on | Work |
|---|---|---|---|---|
| Main (Bevy) | 1 | user-interactive (main-thread default) | P | Input, game systems, extraction |
| **Simulation thread** = worker 0 of the hot pool | 1 | user-interactive | P | Starts each frame's steps at frame start; runs the critical island first (longest-first order, `kernels-and-fleets.md` K3b) |
| Simulation hot workers | 2 | user-interactive | P | Large islands, the largest network components |
| Simulation cold pool | 5 | utility | E | Light islands, LOD1–LOD3, computers' ticks, weld checks, the statistical world |
| Render thread (Bevy) | 1 | user-interactive | P | Prepare, queue, encode |
| Bevy compute pool | 2 | user-initiated | P/E | The render schedule's and main schedule's parallel systems |
| Bevy async compute | 3 | utility | E | Streaming generation, mesh generation, decoding |
| Bevy IO | 1 | utility | E | File reads (the memory-mapped world pack) |
| Audio | IO thread + 1 worker | real-time / user-interactive | P | Voices (see §1.4, item 4) |
| Audio director | 1 | utility | E | 120 Hz control |

About 17 threads instead of 35–40. **No extra rayon pools.** `pool.rs`'s `HALF` and `FULL` pools become the
hot and cold pools: one global plan, each pool's size fixed at boot. Results never depend on the pool
(`tests::one_thread_and_many_give_the_same_bits`), so this changes no hash.

Setting QoS needs `pthread_set_qos_class_self_np`, an `unsafe` FFI call, which belongs in an audited boundary crate.
That is the same crate `kernels-and-fleets.md` K3c asks for, called from rayon's `start_handler` and Bevy's
`on_thread_spawn`. It is an owner decision on the same terms as `kn-luau`.

### 1.4 The CPU budget restated

1. **State the simulation budget as work and chain, not wall time with the machine idle.** In the game, the
   simulation gets about 4.0 P-units with the thread plan, or 3.2 without it. The stress gate should report:
   - **busy CPU time per thread**, summed as P-ms, with E-core time scaled ×0.4. `SYNTHESIS.md` already asks for P
     against E residency.
   - **the longest serial chain** at the all-core clock.

   Budget, G1 shared frame: **work ≤ 40 P-ms avg / 50 worst; chain ≤ 6 ms avg / 8 worst**. With the thread plan the
   simulator holds these with 0.07 % missed frames; at 1.5× the work, 32 % miss (§5.4). Without the thread plan, work
   must stay ≤ about 30 P-ms.
2. **Run the gate under game-like contention.** Add a background-load harness to `just stress`:
   - one P-core thread busy 36 % of each 16.7 ms (the render thread);
   - one real-time-like thread at 0.3–0.7 of a P core in 2.67 ms bursts (audio);
   - two utility threads saturating E cores (streaming).

   The gate passes only with that load running. This is the "machine to itself" trap, closed.
3. **`lod.md`'s `SIM_BUDGET_WU` must not be calibrated "on 10 cores".** LOD choices change simulation results, so the
   budget is a constant: it can never follow measured frame time (determinism). Set it for the worst concurrent load
   (highway streaming plus S-M1 audio). That means about 4.0 P-units instead of the whole machine: roughly
   **65,000 → 50,000 WU** until the bench calibrates it. Per quality setting, it may be larger on an M4 Pro or Max.
4. **Audio.** S-M1's 1.93 ms a block is 12 P-ms a frame on the P cluster. Either cap the rendered-voice tiers so S-M1
   stays ≤ 1.0 ms a block, or render audio two blocks ahead (+5.3 ms of latency) on a non-real-time P-core worker
   that the device callback only copies from. That tolerates scheduling jitter without the `unsafe` audio-workgroup
   join `sound.md` defers. *Recommendation:* both. Keep the voice caps, and render ahead.
5. **Streaming.** Cap generation at 2 E cores at utility QoS. Get the throughput back from a deeper prefetch horizon:
   `512 m + 20 s × speed` instead of `+ 10 s`, which at 130 km/h is about 1.2 km. Also pre-bake more per tile:
   building HLODs, road ribbons at coarse rings.
6. **Computers.** `computers.md` §7.3's "~1.1 ms across eight workers" has no eight free workers to run on. Restate S1
   as ≤ 2.7 ms wall in the game (8.6 core-ms over 3.2–4.0 P-units), or halve S1's mix. The interpreter on an E core
   runs about 0.4× the speed of a P core, so computers belong in the cold pool *only* with that slowdown counted.

### 1.5 GPU (`gpu_budget.py`)

**The reality anchor.** Base M4 (10-core GPU), 1080p, GPU-bound, no upscaling:
- Cyberpunk 2077's native Mac port (2025) at High: 26.2 fps, or 38 ms, and 39 fps with MetalFX Quality (Tsai, via
  Tom's Hardware, 2025);
- Baldur's Gate 3 native at high: 32.3 fps, or 31 ms (Notebookcheck, 2024).

Neither has ray-traced GI. `rendering.md`'s High has more features (DDGI with ray queries, raymarched clouds, froxel
fog, an FFT ocean) at 13.1 ms. A Bevy forward+ renderer with half-resolution effects can be leaner than those games,
but not 2.4–2.9× leaner. I take a **design optimism factor of 1.45** (range 1.15–1.9): comparable work costs about
half of those shipped frames.

**Heat.** In Notebookcheck's combined stress test, GPU power fell from 18 W to 14.8 W. With frequency roughly
proportional to the cube root of power near the top of the curve (a rule of thumb, not an Apple figure), the GPU
runs about ×0.937.

| Case, base M4, 1080p output, High features | low | central | high |
|---|---|---|---|
| Design as written (100 %, TAA, fullscreen, cool) | 13.1 | 13.1 | 13.1 |
| Design, hot (CPU loaded), fullscreen | 16.1 | **20.3** | 26.6 |
| … windowed (compositor) | 16.6 | 20.8 | 27.1 |
| MetalFX temporal from 85 % (918p), hot | 14.2 | 17.7 | 22.9 |
| MetalFX temporal from 77 % (831p), hot | 13.1 | **16.3** | 21.1 |
| MetalFX temporal from 67 % (720p), hot | 11.9 | 14.8 | 19.1 |
| 77 % + the first four drops (§5.2) | | **13.8** | |

61 % of the design's frame scales with resolution: shading, AO, SSR, clouds, transparents and post. Shadows, the DDGI
update and culling do not. So upscaling buys about 30 %, not 44 %. MetalFX's cost at 1080p on this GPU is estimated
at 0.8 ms; Apple does not publish it.

**Conclusion:** plan for MetalFX temporal at 77–85 % on the base M4 from Phase 2. Bevy's TAA at 100 % stays the
reference for beauty shots. `rendering.md` §3.1 point 2 says upscaling comes "only if the measured budget needs it".
The anchor says it will.

### 1.6 Memory (`memory_peak.py`; 16 GB unified, shared with the GPU and macOS)

| | GB |
|---|---|
| Design budget / cap | 4.08 / 5.70 |
| Typical play (pools at typical, small transients) | **4.40** |
| Likely worst (typical + the two largest pool excursions: live Luau VMs +0.65, simulation +0.45) | **5.50** |
| … plus one full-copy autosave | 6.70 |
| Every pool at its peak + every transient, unmitigated | 9.25 |
| Building with the world loaded: typical / worst | 5.25 / 10.25 |
| Machine total, typical (macOS and services ≈ 3–4 GB, from memory) | 7.4–8.4 of 16 |
| GPU-resident peak (render pools + pipelines + slab transient) | ≈ 4.2, far below Metal's working-set limit (≈ 10.7–12) |

**Peaks by pool** (typical / peak):
- world CPU data: 0.32 / 0.40, with the road graph ≤ 60 MB resident and rings ≤ 200 MB;
- terrain: macro 106 MB plus fine patches ≤ 120 MB (`prevalidate-terrain-digging.md` confirms the macro figure);
- textures: 1.20 / 1.60;
- meshes and geometry: 0.55 / 0.75;
- simulation state: 0.75 / 1.20 (scene F measured at 457 MB RSS at ×1, scene I at 255 MB, `lod.md` L1 ≤ 420 MB).

**What the pools miss:**
1. **Luau.** The "0.15 GB" Luau pool against `computers.md` S2's 750–800 MB for 10,000 live VMs. The world's
   8,000 grid controllers must be *dormant blobs* (10–20 KiB) at LOD3, not sleeping VMs (~75 KiB).
2. **Pipelines and fragmentation.** No pool holds Metal pipeline states (0.1–0.3), allocator fragmentation and
   page rounding (0.25–0.5), or the render world's copies.
3. **Mesh slab growth.** Bevy's mesh slab allocator grows a slab by 1.5× up to 512 MiB, keeping old and new until the
   copy ends (`bevy_render/src/slab_allocator.rs:187-193`). That is up to +0.5 GB and a GPU copy of up to ~340 MB
   (≈ 7 ms of bandwidth) in one frame.
4. **Autosave.** A full snapshot copy of the simulation, the world's deltas and the Luau heaps is +0.5–1.2 GB and
   ≈ 10 ms of `memcpy` on the frame. `PLAN.md` §22.4 asks for saves without a hitch but names no method.

---

## 2. Pipelining and latency

**What Bevy does.** The render thread draws frame N while the main thread simulates N+1. The GPU starts frame N after
the render thread submits it, and FIFO presents at the next vblank. Three drawables keep about three frames in flight.
The simulator found that **two drawables cannot sustain 60 fps**: they miss 99 % of vblanks. The pipeline (main
≈ 14 ms, render 6 ms, GPU ≈ 14 ms) is deeper than two frames.

**Should the simulation run a frame ahead and interpolate?** The simulator compared three layouts (§5.1):

| Layout | Missed vblanks (drop-first GPU case) | p99 frame cost | Input to photon, fullscreen, p50 / p99 |
|---|---|---|---|
| A: simulation on main, serial with the game systems (as designed) | 11.65 % | 41.2 ms | 79 / 95 ms |
| **B: simulation thread beside the game systems, lock-step** | **0.07 %** | **16.5 ms** | **82 / 90 ms** |
| C: as B, simulation one frame ahead | 0.05 % | 16.0 ms | 98 / 107 ms |

A's latency looks lower only because its slow frames are dropped, not delayed.

**Recommendation: B.**
- Each frame's four 240 Hz steps run on the simulation thread from the frame's start, with the input sampled then.
- There is no extra frame.
- At 60 Hz there is no interpolation: 240/60 is a whole number of steps, and `lod-mechanical.md`'s Hermite poses
  already cover the 30 Hz tier.
- Interpolate (Hermite, between the last two steps, +≤ 4.2 ms) only for display rates that 240 Hz does not divide,
  such as 144 Hz.
- C's queue buys slack only where B already holds. It costs 16 ms of latency, so keep it as an option.

**Is ≈ 82–90 ms acceptable?**
- **Driving.** Typical for 60 fps console games, many of which measure 60–100+ ms end to end (published latency
  tests; from memory, verify). A real vehicle's own response also lags: the tyre's relaxation length of about
  0.3–0.6 m is 20–40 ms at 15 m/s (Pacejka 2012, ch. 7). Acceptable, not class-leading.
- **Operating machines.** Real pilot-hydraulic machines respond in 100–300 ms through the pilot circuit and the spool.
  Fully acceptable.
- **Helicopter hover.** This is the sensitive case. Added time delay degrades handling qualities and invites pilot-
  induced oscillation above about 100 ms (ADS-33E-PRF's phase-delay criteria; FAA 14 CFR Part 60 limits transport
  delay to about 100 ms for Level C/D simulators. Both from memory; verify).
- **Three cheap reductions:**
  1. Fullscreen with a direct-to-display (unscaled, opaque) `CAMetalLayer`: −16 ms against windowed (simulated: 98 →
     82 ms p50).
  2. Sample input per 240 Hz step, not per frame. A Bevy input thread timestamps the samples, and step *i* reads the
     newest at its start: about −6 to −10 ms average for the later steps.
  3. Never catch up (below).

**Catch-up after a missed frame.** Doubling the steps after a miss turns one slow frame into a run of them. In the
native-GPU case the worst frame went from 25.9 to 49.1 ms. Recommend **no catch-up**: one frame always advances
exactly four steps, and real time slips by a frame when a frame is missed. Determinism is untouched, because steps are
fixed and the inputs are recorded per step. `fidelity.md`'s "no dropped steps" is honoured: no step is dropped, they
are only late.

---

## 3. Hitches: a plan for no frame over 16.7 ms

Worst frame cost per event in the simulator (drop-first GPU case), as designed (A) and with the fixes (B):

| Event | A | B | Cause and fix |
|---|---|---|---|
| Autosave | **53.4** | 14.4 | A full snapshot copy (≈ 10 ms of `memcpy` for 0.5 GB). **Fix:** double-buffered or incremental snapshots. The simulation writes the inactive buffer's dirty ranges a few MB per frame, and the save serialises it on a utility thread. `computers-vm.md` §9 already does this for VMs. Gate: no frame over 16.7 ms during a save of scene L5 |
| Fracture cascade (60 frames, +25 P-ms) | **63.5** | **47.2** | The work exceeds any frame. `PLAN.md` §17.3 allows "no frame over 33 ms" for the collapse, which contradicts §22.4's "no stutters". **Fix:** fragments enter the packed loose-body solver (scene H's rate) and sleep; the deterministic WU budget demotes far entities *in the same frame* to pay for them; no catch-up (§2). Make the collapse scene's worst ≤ 16.7 ms in the game frame, or accept and state a ≤ 33 ms exception for cascades only (owner) |
| Breaker trip on an AC fault | 22.4 | 14.6 | Scene D's measured 4.1 ms hitch on top of a heavy frame. Low-rank updates (`PLAN.md` §17.5) bring it under 1 ms; until then the B layout absorbs it |
| 100,000-part vehicle promoted to LOD0 | 22.8 | 15.0 | `lod.md`'s `MAX_TRANSITION_WU` (1.2 ms) holds only if chunks, `Frame` and `Lu` are prepared off-thread and bound in one frame (§17.2). Gate it in L2 |
| Weld break (crane, road train) | 17.4–19.3 | 13.6–16.8 | The re-split and weld-check update on the island's serial chain. Keep the break exact at its tick (the body splits by an O(piece) mass-property update). Rebuild the influence matrices off-thread and join at a **fixed tick offset** (for example +240 ticks), with a direct dense check of the affected group meanwhile. That is deterministic and costs no frame. A deadline missed by the worker must stall (determinism), so size the offset generously and count stalls in the soak |
| Fuse, hose burst, lightning | 13.6–17.4 | 14.5–14.7 | Topology refactors (scene C measured 2.5–2.8 ms). Fine in B |
| Vehicle spawn | 18.6 | 14.6 | Binding merged chunks: ≤ 4 meshes and ≤ 2 MB a frame (`rendering.md` §3.3) |

**Hitch sources the simulator does not time,** with their rules:
1. **Shader compilation.**
   - Bevy's `PipelineCache` compiles asynchronously. A pipeline that is not ready makes its draw *skip*: the object
     pops in, the frame does not hitch.
   - wgpu has no binary archive on Metal, so the first launch after an install or OS update compiles every pipeline
     from MSL (`newLibraryWithSource`).
   - At 40 material pipelines × prepass, shadow and main variants, plus the compute passes, that is 200–600
     pipelines at 20–100 ms each: 1–8 s over 8 threads (estimate). It can break the 5 s menu budget cold.
   - **Rules:**
     - the manifest pre-warm (`rendering.md` §3.3);
     - the menu stays interactive while compiling;
     - a world load waits for the manifest;
     - first-launch time is measured and shown as real progress;
     - in play, the agent player counts any skipped draw as a `visual` bug.
2. **Asset uploads.**
   - Bevy's `RenderAssetBytesPerFrame` defaults to **no limit** (`bevy_render/src/render_asset.rs:510`). Set it at
     boot to the `consistency.md` §3.4 ring (8 MB).
   - Pre-size the mesh slabs (`SlabAllocatorSettings`) for the world and the 100,000-part vehicle so no slab grows in
     play. Or route world geometry through our own pre-allocated buffers.
   - Creating textures for streamed KTX2 mips: ≤ 2 a frame.
3. **Streaming.** Uptake ≤ 1.0 ms on main and ≤ 4 MB of upload (`world.md` §4.3) is sound. On unified memory a 4 MB
   copy is ≈ 0.05 ms of bandwidth. The cost is creating the objects, not the bytes. The prefetch horizon in §1.4
   item 5 keeps generation ahead with 2 E cores.
4. **Garbage collection in the VMs.** Bounded by allocation per tick (`computers-vm.md` §6). A full collection runs
   only in the VM that passed 90 % of its cap. Fine.
5. **Scheduling.** The largest unmodelled source in design A: the critical island on an E core, or a joined worker
   losing a slice. §5.3 shows it alone moves misses from 3 % to 18 %. The thread plan (§1.3) is the fix.
6. **The OS.** Spotlight, Time Machine and App Nap. Mark the process with
   `NSProcessInfo.beginActivity(.userInitiated | .latencyCritical)` while playing (from memory; verify), in the same
   boundary crate. Disable App Nap while the window is unfocused in agent runs (the window runs in the background on
   a second display).

---

## 4. Thermals: does the Mac mini M4 hold its clocks?

Public measurements (Notebookcheck, *Apple Mac Mini M4 im Test*, 2024, fetched 2026-12-12; figures quoted, not
reproduced from memory):
- **CPU-only.** PL1 = PL2 = 21.5 W, "sustainable long-term without problems". P cores reach 4.464 GHz on one core
  and **3.93 GHz with all cores loaded**. E cores reach 2.89 GHz.
- **Combined (Cinebench R23 + 3DMark Wild Life Extreme).** SoC power peaks at 37.5 W and settles at **34–35 W,
  nearly constant**. CPU averages 18.5 W and GPU 14.8 W (the GPU alone reaches 18 W). The SoC sits at **102 °C
  constantly** while the fan reaches 2,950 rpm of a 4,900 rpm maximum. Wall power is 62.5 W, settling at 57–58 W.
- **Noise.** 24.9 dB(A) gaming (Cyberpunk at about 40 W), 30.3 dB(A) at full CPU load, **45.1 dB(A) in the
  stress test**.

**Reading.** The Mac mini does not throttle progressively. It holds a steady, lower operating point at its thermal
target. For Kinetic that means:
1. **Measured simulation chains must be derated.** A serial island timed on a quiet machine runs at up to 4.46 GHz.
   In the game, with every core busy, it runs at ≤ 3.93 GHz, and a little lower again with the GPU loaded (CPU power
   21.5 → 18.5 W). Estimate ×1.19 longer (`frame_timeline.py`).
2. **GPU budgets measured in a render-only lab must be derated** ×1.07 when the simulation loads the CPU.
3. **Noise.** Kinetic's load (CPU nearly full and GPU full) resembles the stress test more than Cyberpunk (GPU-bound,
   CPU light). Expect the fan at 2,000–3,000 rpm and **30–45 dB(A)** in heavy scenes. That should be stated in
   `sound.md`'s ear-comfort context and checked in the soak.
4. **High Power Mode.** As I recall, it is offered on the Mac mini with M4 Pro, not with the base M4 (from memory;
   verify).

Step 2.0 and the stress gate should both record `powermetrics` clocks and power over a 30-minute run of the
everything-at-once scene with the renderer on, and report the steady-state P-core clock.

---

## 5. Prototype results

### 5.1 `frame_timeline.py`: architectures against GPU cases (20 minutes, 72,000 frames)

| GPU case | A: as designed | B: simulation thread, QoS plan | C: B + a frame ahead |
|---|---|---|---|
| Design's 13.1 ms-class figures, native | 11.69 % missed; p99 41.3 ms | 0.07 %; p99 16.6 | 0.05 %; p99 16.2 |
| Central reality ×1.45, native | 29.3 %; p99 41.8 | 22.9 %; p99 27.5 | 22.8 %; p99 23.5 |
| ×1.45 with MetalFX from 77 % | 13.1 %; p99 41.4 | 1.42 %; p99 19.2 | 1.40 %; p99 18.9 |
| ×1.45, MetalFX 77 % + four drops (13.8 ms hot) | 11.65 %; p99 41.2 | **0.07 %; p99 16.5** | 0.05 %; p99 16.0 |

**By segment, drop-first case** (missed frames out of the segment's frames):

| Segment | A missed | B p99 cost / missed |
|---|---|---|
| Town, night, rain | 0 | 16.0 ms / 0 |
| Highway 130 km/h | 0 | 14.8 / 0 |
| Site: excavator, crane, S-M1 sound | 2,256 of 18,000 | 16.8 / 51 (the collapse) |
| Genset, breaker trip | 0 | 14.8 / 0 |
| 100,000-part road train | 6,132 of 10,800 | 20.7 / 0 |
| Coastal storm, helicopter | 0 | 16.6 / 0 |

### 5.2 `gpu_budget.py`: what drops first on the base M4

Starting from 77 % + MetalFX, hot (16.3 ms central), in the order of least quality lost per millisecond:

| Drop | Saves | Frame after |
|---|---|---|
| 1. Clouds: 1 in 8 pixels a frame, 32 steps | ≈ 0.8 | 15.5 |
| 2. Froxels 128 × 72 × 48, the sun + 32 nearest lamps | ≈ 0.4 | 15.1 |
| 3. DDGI at 128 k rays a frame (it converges in twice the frames) | ≈ 0.6 | 14.5 |
| 4. Far cascades every 4th and 8th frame, a 32-tile local atlas | ≈ 0.6 | **13.8** |
| 5. SSR at quarter resolution (the probes fill) | ≈ 0.4 | 13.4 |
| 6. Smoke 2,048 puffs, 6 k precipitation | ≈ 0.5 | 12.9 |
| 7. Vegetation density 70 % beyond 60 m | ≈ 0.6 | 12.4 |

Never dropped, because they define the look and are cheap: light calibration, materials and their layering, exposure,
AgX and grading, specular AA, TAA quality on edges, and contact shadows.

### 5.3 Sensitivity: placement (design A, drop-first GPU case)

| P(serial island on an E core) / P(lost slice) a frame | Missed vblanks | p99 |
|---|---|---|
| 0 / 0 (perfect placement) | 2.97 % | 32.5 ms |
| 0.05 / 0.003 | 6.44 % | 35.3 |
| 0.15 / 0.010 (the default assumption) | 11.65 % | 41.2 |
| 0.30 / 0.020 | 18.29 % | 44.9 |

Even with perfect placement, A misses 3 %, because the serial main thread is the problem. Placement then multiplies
it.

### 5.4 Sensitivity: how much simulation work fits (design B)

| Every segment's work and chain × | Missed | p99 | Max |
|---|---|---|---|
| 0.75 | 0 | 16.1 ms | 21.9 |
| 1.0 (site 38, road train 40 P-ms) | 0.07 % | 16.5 | 47.2 (the collapse) |
| 1.25 | 0.09 % | 19.4 | 56.8 |
| 1.5 | 32.1 % | 43.6 | 74.1 |

The edge is about 45–50 P-ms of simulation work a frame with a ≤ 7 ms chain. That is the number to gate on (§1.4).

---

## 6. Quality tiers: M4, M4 Pro, M4 Max

Chip figures from Apple's specifications, from memory (verify): M4 10-core GPU, 120 GB/s. M4 Pro 16- or 20-core GPU,
273 GB/s, CPU 8P+4E or 10P+4E. M4 Max 32- or 40-core GPU, 410 or 546 GB/s, CPU 10P+4E or 12P+4E. GPU throughput is
scaled crudely as the lesser of the core ratio and the bandwidth ratio to the power 0.8.

| Chip | High, native 1080p | High, 77 % + MetalFX | High, native 1440p | Ultra, native 1080p | CPU for the simulation | Tier on that chip |
|---|---|---|---|---|---|---|
| **M4** (owner) | ≈ 20.3 ms | 16.3 (13.8 after drops) | 28.8 | 38.7 | ≈ 4.0 P-units in the game | **High = 77–85 % + MetalFX + drops 1–4**; Ultra is photo mode at about 25 fps |
| **M4 Pro** (20c) | 11.0 | 8.8 | 15.6 | 20.9 | ≈ 8–9 P-units (8–10 P cores) | High native at 1080p, or High at 1440p with MetalFX; Ultra photo mode at about 48 fps; LOD0 radius and `SIM_BUDGET_WU` about 2× |
| **M4 Max** (40c) | 6.0 | 4.8 | 8.5 | 11.4 | ≈ 10–12 P-units | Ultra at 60 fps at 1080p, or High at 1440p–4K with MetalFX; texture pool 3–4 GB |

**What drops first on the base M4:**
- **GPU:** render scale through MetalFX, then the order of §5.2.
- **CPU:**
  1. streaming generation cores (from 3 to 2 E cores, with a deeper prefetch);
  2. sound voice tiers (E-A → E-B → E-C);
  3. `SIM_BUDGET_WU` (LOD0 count and radius);
  4. computer tick rates (`consistency.md` §6, with warnings);
  5. last, the 2–8 km ring's density.

**The honest gap (`PLAN.md` §21.5).** The owner's references set the bar:
- Red Dead Redemption 2 shipped at 1080p and 30 fps on a PS4: about 1.84 TFLOPS and 176 GB/s, from memory.
- Death Stranding 2 targets a PS5: about 10.3 TFLOPS and 448 GB/s.
- MSFS 2024 and FH5 at their PC Ultra settings sit far above both.

The base M4 has about 2× a PS4's compute but **about 0.7× its bandwidth**. Its tile memory helps forward rendering
only partly, because wgpu exposes memoryless attachments, not tile shaders (`rendering.md` §1.3).

**What that means for the look:**
- **Within reach at 60 fps on the M4:** the look of those games' *last-generation console* versions (RDR2 on PS4 or
  One X, FH5 on Series S), with upscaling and strong art direction.
- **Photo mode only on the M4:** the current-generation look (DS2, MSFS 2024 Ultra). That look runs at 60 fps on an
  M4 Pro or Max.
- **Beauty-shot comparisons:** compare at Ultra, as `rendering.md` §4 already does. The High gameplay gate should be
  judged against the last-generation versions.

---

## 7. Determinism notes for the frame

1. The steps-per-frame rule (four at 60 Hz, never catch-up) and per-step input sampling are both deterministic. The
   replay records the input per step, never per frame or by time.
2. `SIM_BUDGET_WU` and every LOD decision use constants, never measured frame time (§1.4, item 3).
3. Deferred heavy work (weld-check rebuilds, `Frame`/`Lu` preparation for promotions, autosave serialisation) joins
   at **fixed tick offsets**. A worker that misses its deadline makes the simulation wait, never proceed without it,
   so a slow machine changes the frame rate and not the results. The soak counts such waits; the budget is zero.
4. QoS and pool sizes never change results (`tests::one_thread_and_many_give_the_same_bits`). The thread plan is
   free to tune.
5. The renderer and sound read snapshots only. Interpolation at non-divisor display rates is render-side and never
   feeds back.

---

## 8. Recommendations

### 8.1 Build order (once the core gate passes; some items belong to step 2.0)

1. **Step 2.0 measures the whole frame, not passes alone.** A lab scene with the renderer on, plus the stress gate's
   G1 frame and the background-load harness, run for 30 minutes on the owner's Mac. Record:
   - GPU timestamps per pass;
   - each thread's busy time;
   - P/E residency (`powermetrics --samplers cpu_power`);
   - steady-state clocks and fan speed;
   - presentation intervals;
   - input-to-photon latency, with a photodiode or a high-speed phone camera on a key-to-lamp test.
2. **The thread plan and the boundary crate** (QoS for pools, `on_thread_spawn`, rayon `start_handler`, the activity
   assertion). Then the simulation thread, layout B. Hashes unchanged.
3. **MetalFX temporal** behind the boundary crate (owner decision), with Bevy TAA as the reference path.
4. **The hitch fixes:**
   - an upload limiter set at boot;
   - pre-sized mesh slabs;
   - double-buffered save snapshots;
   - fixed-offset joins for weld-check rebuilds;
   - no catch-up.
5. **Calibrate `SIM_BUDGET_WU`** under the background load, for each chip class.

### 8.2 Acceptance tests (new or changed)

| ID | Test | Pass |
|---|---|---|
| FB-01 | The G1 frame + renderer at High + S-M1 sound + W3 streaming, 30 min, owner's Mac, fullscreen | p99 presentation interval ≤ 16.7 ms; missed vblanks ≤ 0.1 %; no interval > 33.4 ms |
| FB-02 | Stress gate under the background-load harness (§1.4, item 2) | Every §17.3 budget, stated as wall time *under load*; busy work ≤ 40 P-ms avg, chain ≤ 6 ms |
| FB-03 | Each scene's 1-thread vs N-thread hash with the thread plan, QoS on and off | Bit-identical |
| FB-04 | Autosave of L5 every 10 s for 10 min | No frame over 16.7 ms; resident memory rises ≤ 64 MB during a save |
| FB-05 | Input-to-photon, key to lamp, 100 samples, fullscreen | p50 ≤ 85 ms, p99 ≤ 100 ms (target after per-step input: p50 ≤ 75 ms) |
| FB-06 | A 30 min steady-state thermal run of FB-01 | GPU frame and simulation chain within 8 % of their first-minute values; fan ≤ 3,000 rpm |
| FB-07 | Memory soak of FB-01 + L2 + an autosave, then the builder opened | Peak ≤ 5.7 GB playing, ≤ 5.7 GB building (with ring unloading); flat over 4 h |
| FB-08 | Cold first launch after clearing the Metal shader cache | Menu interactive ≤ 5 s; world ≤ 15 s with the manifest compiled; zero skipped draws in play |
| FB-09 | 100,000-part vehicle promoted, edited, weld broken (L2) under FB-01's load | No frame over 16.7 ms; no fixed-offset join stalls |

### 8.3 Corrections to the design documents (numbered; file and section)

1. **`rendering.md` §3.5 (CPU budget per frame):**
   - Move the simulation off the main thread onto a simulation thread that runs beside the game systems (layout B,
     §2).
   - Main = max(game systems, simulation) + extraction.
   - Add audio, streaming and OS rows.
   - State that the 8 ms simulation figure holds only with 4.0 P-units.
2. **`rendering.md` §3.3 point 3:** "the frame period is max(main, render thread, GPU)" holds only with three
   drawables and no serial simulation on main. Add the drawable count (3; two cannot sustain this pipeline) and the
   no-catch-up rule.
3. **`rendering.md` §3.1 point 2 and §9.2 Q3:** plan MetalFX temporal at 77–85 % for High on the base M4 from
   Phase 2. Take the owner's decision on the boundary crate now. 13.1 ms at native 1080p is optimistic by about 1.45×
   (§1.5).
4. **`rendering.md` §2.1 tier table:** change High's render scale to "77–85 % + MetalFX temporal (M4); 100 % + TAA
   (M4 Pro and above)". Add M4 Pro and M4 Max columns or notes (§6).
5. **`rendering.md` §3.4:** add a heat derate (×1.07 for GPU timings measured without CPU load) and the macOS
   compositor (≈ 0.5 ms GPU when windowed). Prefer direct-to-display fullscreen.
6. **`rendering.md` §3.3 point 2:**
   - Set Bevy's `RenderAssetBytesPerFrame` at boot; its default is unlimited.
   - Pre-size the mesh slab allocator: 1.5× growth copies up to 512 MiB in a frame.
   - Note that Metal has no indirect count, so culled multi-draw entries still cost a draw call each.
7. **`rendering.md` §3.6 and `consistency.md` §3.5 (memory):**
   - add rows for Metal pipelines (0.1–0.3 GB), allocator fragmentation (0.25–0.5 GB) and render-world copies;
   - add the save-snapshot transient (≤ 64 MB with double buffering, not a full copy);
   - add the mesh-slab transient (zero with pre-sizing).
8. **`consistency.md` §3.1:**
   - Restate the simulation budget as **busy work ≤ 40 P-ms avg / 50 worst and a serial chain ≤ 6 / 8 ms**, measured
     under the background-load harness.
   - Note that the 8 ms wall figure assumes 4.0 P-units.
   - Add a row for audio's real-time load on the P cluster.
9. **`consistency.md` §3.2:** extraction stays ≤ 0.8 ms with the 100,000-part vehicle and 1,000 vehicles in view, as a
   gate.
10. **`consistency.md` §5 item 2:** island-parallel solving is assumed by the person and LOD budgets. Add "with the
    thread plan of `prevalidate-frame-budget.md` §1.3".
11. **`PLAN.md` §17.3:**
    - Add the background-load harness to the gate's method.
    - Report busy CPU time and the serial chain beside wall time.
    - Make the collapse's "no frame over 33 ms" either ≤ 16.7 ms in the game frame or an explicit, owner-approved
      exception (it conflicts with §22.4).
12. **`PLAN.md` §22.4:** name the save method (double-buffered incremental snapshots) and the no-catch-up rule.
13. **`lod.md` §3.3:**
    - "10,000 WU ≈ 1.0 ms on 10 cores" becomes "≈ 1.25–1.6 ms in the game frame (4.0–3.2 P-units)".
    - `SIM_BUDGET_WU` becomes about 50,000 on the base M4 until calibrated under load. It is a constant per quality
      setting and chip class, never driven by measured frame time.
14. **`lod.md` §2 (LOD0 row):** "~250–600 µs/frame" a vehicle at LOD0 is still there. `SYNTHESIS.md` already flags it:
    about 7–10 ms is measured today, and the target after Part 1 is about 1.2 P-ms a pickup (`kernels-and-fleets.md`).
15. **`sound.md` §4 and `sound-runtime.md` §2.1:**
    - S-M1's 1.93 ms a block is 72 % of a P core all the time: about 12 P-ms a frame taken from the simulation.
    - Cap voice tiers so S-M1 stays ≤ 1.0 ms a block, and render two blocks ahead on a non-real-time P worker.
    - "Director runs on an efficiency core" needs a utility QoS class to be true; macOS does not pin threads.
16. **`sound-runtime.md` §1.4:** the video latency the audio offset must match is ≈ 80–90 ms (layout B, fullscreen),
    not one frame. Set `L` from FB-05's measurement.
17. **`computers.md` §7.3:** "~1.1 ms across eight workers" has no eight free workers. S1 is ≤ 2.7 ms wall in the game
    (8.6 core-ms over 3.2–4.0 P-units). Computers on E cores run about 0.4× as fast.
18. **`computers.md` §7.2 and `consistency.md` §3.5:** S2's 750–800 MB of live VMs against a 0.15 GB Luau pool. The
    world's grid controllers at LOD3 are dormant blobs (10–20 KiB), waking to VMs only within LOD1. Give S2's memory
    its own line, or cap live VMs.
19. **`world.md` §4.3 and §7.2:**
    - Cap generation at 2 E cores at utility QoS (W3's "≤ 3 cores" takes 1.2 P-units from the simulation).
    - Deepen the prefetch horizon to `512 m + 20 s × speed`.
20. **`interface.md` §6:** add a fullscreen, direct-to-display mode as the default for play (−16 ms latency, no
    compositor GPU cost). Add a latency readout to the `F3` overlay.
21. **The rebuild's `CLAUDE.md` / design §2 boundary list:** add the thread-QoS and activity boundary crate, alongside
    `kn-luau` and MetalFX, if the owner accepts it.

---

## 9. References

- Apple Inc. *Tuning your code's performance for Apple silicon*; *Energy Efficiency Guide for Mac Apps* (quality of
  service classes); *CAMetalLayer* (`maximumDrawableCount`, direct-to-display); *MetalFX*. Developer documentation.
  Summarised from memory; verify the wording before citing in code.
- Bevy contributors (2026). `bevy_app` 0.20.1 `task_pool_plugin.rs`; `bevy_render` 0.20.1 `pipelined_rendering.rs`,
  `render_asset.rs`, `slab_allocator.rs`, `batching/gpu_preprocessing.rs`. MIT/Apache-2.0. Read in the local cargo
  registry.
- wgpu contributors (2026). `wgpu-hal` 30.0.2, `src/metal/surface.rs` and `src/metal/command.rs`. MIT/Apache-2.0.
- Blumofe, R. D. and Leiserson, C. E. (1999). Scheduling multithreaded computations by work stealing. *JACM* 46(5).
- Graham, R. L. (1969). Bounds on multiprocessing timing anomalies. *SIAM J. Appl. Math.* 17(2).
- Notebookcheck (2024). *Apple Mac Mini M4 im Test: Kleiner, schneller und lauter.*
  notebookcheck.com/Apple-Mac-Mini-M4-im-Test-Kleiner-schneller-und-lauter.918247.0.html (fetched 2026-12-12).
- Tom's Hardware (2025). *Cyberpunk 2077 has been tested on several Apple Silicon generations* (Andrew Tsai's
  measurements). tomshardware.com (fetched 2026-12-12 via search).
- Beebom (2025). *I tested Cyberpunk 2077 on an M4 Mac* (Mac mini M4 figures). beebom.com.
- Pacejka, H. B. (2012). *Tire and Vehicle Dynamics*, 3rd ed. Butterworth-Heinemann, ch. 7 (relaxation length).
- US Army (2000). ADS-33E-PRF, *Handling Qualities Requirements for Military Rotorcraft* (phase delay). From memory;
  verify.
- FAA. 14 CFR Part 60, *Flight Simulation Training Device Initial and Continuing Qualification* (transport delay).
  From memory; verify.
- ITU-R BT.1359-1 (1998). *Relative timing of sound and vision for broadcasting* (as cited in `sound-runtime.md`).

**Figures reproduced from memory, to verify before use:**
- the PS4 and PS5 throughput figures;
- the M4 Pro and M4 Max core counts and bandwidths;
- High Power Mode availability;
- the QoS placement rules and the `NSProcessInfo` activity options;
- macOS's resident memory on 16 GB;
- the ADS-33E and Part 60 delay limits;
- the 60–100 ms console latency range.

The Notebookcheck and Cyberpunk figures were fetched and are quoted. Clean room: no code or data from any game. The
shipped games are used only as public frame-rate measurements.
