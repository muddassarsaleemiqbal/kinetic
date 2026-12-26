# What games and physics engines do for speed, and what Kinetic is missing (step 1.45, 2026-12-26)

The user asked for "any other tricks games do or phyiscs engines do to make imrpove perfomance to max without
play er noticing", with Stormworks' screens, which it does not draw while nobody looks at them, as their example.
This page is that list, read against Kinetic as it stands at `597cf0be`.

It does not repeat the 38 ideas of `open-engines-2026-12.md`, which are the arithmetic inside our own solvers.
These are the systemic tricks: what a frame skips, defers, coarsens or shares. Where one of the 38 covers a trick,
its number is given instead of the argument.

**The short answer.** Kinetic has most of them already, by design rather than by luck: five simulation tiers with
a deterministic budget (`docs/design/lod.md`), sleeping trees, locked joints on a parked machine, a network's
cadence and its exact Kron reduction, warm starts in the solver, islands in the block solver. Six are missing, and
three of those are worth real time in the scenes still over their goals. The sharpest, by fresh
samples, is not a physics trick at all: the two machines scenes still over their goals spend more of their own time
copying memory and allocating than on any single piece of physics.

## 1. The tricks, who uses them, and where we stand

"Saves" is what the source claims, not what Kinetic would gain. "Notices" is what a player could see if it were
done badly.

| # | Trick | Who, and what they say it saves | Notices | Kinetic |
|---|---|---|---|---|
| 1 | **Don't update what nobody sees** (screens, gauges, dials) | Foundry's screen panels took "up to a third of frame render time"; cached into one atlas, re-rendering one screen a frame, the benchmark went 27 to 32 fps, a 16 % gain, and screen rendering 33 % faster (Foundry dev blog 70). Stormworks does the same, by the user's own account | A screen that lags or pops when you turn to it | **Missing, and it belongs to drawing.** Gate: no lab or app draws a screen today, so there is nothing to mend; the rule goes in `roadmap/look-and-sound.md` before the look phase builds one |
| 2 | **Switch off what has nothing to do** | Factorio turned idle roboports off and their tick went "from an average of 1ms to 0.025ms per tick"; lamps held always-on saved 1.2 ms (FFF-421) | A thing that wakes a tick late | **In:** `kn-articulation` `rest.rs` sleeps a tree whose every point moves under 0.05 m/s; `kn-lod-mech`'s `Locker` locks a parked machine's joints |
| 3 | **Spread work over frames in buckets** | Factorio puts shared radar chunks in buckets and does one bucket a tick, "improved the overall game performance by 3.6%"; Foundry re-renders one screen a frame | Something that changes a few frames late | **In, for one thing only:** the LOD manager's transition queue is amortised that way (`lod.md` §4.1). **Missing for the rest** (see §2.3) |
| 4 | **Update far things more slowly, and move them between updates** | Factorio's robots keep a move intention so drawing predicts them while the simulation updates them at most every 20 ticks moving, 60 stationary: about 15 % of the office save, 10 to 25 % of robot-heavy saves (FFF-421) | A thing that moves in steps, or slides | **In:** tiers LOD1 to LOD3 are 60, 30 and 10 Hz (`kn-lod-core` `tier.rs`), and `kn-lod-net`'s `Cadence` does it for a network |
| 5 | **Sleep whole regions and networks** | PhysX ships stabilization for piles that will not sleep (`PxSceneFlag::eENABLE_STABILIZATION`, "safe to enable for objects like debris") | A pile that settles too readily | **In:** regions stream and catch up in one step (idea 16); `Cadence` for networks |
| 6 | **Swap a machine for a simple stand-in** | Carlson and Hodgins' simulation levels of detail (Graphics Interface 1997) is the first published form of it | Popping as the model changes | **In:** LOD2 lumps a tree into a generic reduced one, LOD3 drops bodies for route dynamics; `lod.md` §3.4 forbids popping with hysteresis |
| 7 | **Weld what does not move into one body** | Box2D and Jolt both merge static compounds; the user's own ask for walls as whole pieces until they break | A wall that breaks in the wrong shape | **In for machines** (`kn-articulation` `composite.rs`: a subtree joined by fixed joints rides one link, exactly). **Open for the collapse**, with the user's word of 2026-12-25 |
| 8 | **Keep last frame's answer and start from it** | Warm starting; Roblox lists it as its own mitigation, Box2D's solvers all use it | Nothing, where it is exact | **In:** `kn-constraint` `solve.rs::warm_start`, and `held.rs` says plainly that it "changes no answer" |
| 9 | **Fewer solver passes where nothing shows** | PhysX: raise position iterations only for jointed bodies; Box2D's solver2d study compares iteration counts | Soft or jittery stacks | **In, and the lever is spent:** idea 26 took the sweeps to 4 in the pushing-out pass (collapse, 2026-12-25); fewer still made a held ladder creep |
| 10 | **Lower precision where nothing shows** | Box2D and Jolt are single precision by default; Jolt offers double "for large worlds" | Jitter far from the origin; a different hash | **Being built:** `docs/design/loose-contacts.md`, loose bodies in single precision (tenth session) |
| 11 | **Wide (SIMD) arithmetic over blocks** | Box2D: contacts in "4 or 8 constraint blocks", SSE2 about 2× scalar, AVX2 14 % over SSE2, though "all collision is done with scalar math" | Nothing; the answer must be the same | **Partly:** normal rows run four wide. **Missing for friction rows** (idea 7) |
| 12 | **Lay memory out for the cache** | Box2D calls random body access "ultimately the bottleneck in game physics"; Factorio's electrical network would not thread because it is memory-bound (FFF-421) | Nothing | **Partly:** ideas 17 and 18 are open |
| 13 | **Tables and cheap fits for costly curves** | Standard in engine work; Heywood's own charts are tables | A curve that steps between its samples | **Missing, and it is where the time is** (see §2.1) |
| 14 | **A hard limit on work per frame** | PhysX's "Well of Despair": substepping after a spike keeps a frame budget from ever recovering, so drop time instead | Slow motion under load | **In, deterministically:** `SIM_BUDGET_WU` and `WORST_FRAME_WU` in `kn-lod-core` `budget.rs`, spent by work units and never by wall clock |
| 15 | **Only the pairs that can touch** | Every engine's broad phase; PhysX adds `PxPairFilteringMode::eKILL` for pairs that need no test | Something that falls through | **In:** idea 5 (only pairs a cut parts) landed; the collapse session is on the search for touching bodies |
| 16 | **Don't pay for what only the camera needs** | PhysX: a query-only shape turns its simulation flag off and the other way round, which "helps both memory usage and performance" | Nothing | **In by construction:** the solver knows nothing of drawing (`kn-guard/layers.txt`) |
| 17 | **Push work to the graphics card** | PhysX's GPU rigid bodies; `rubble` steps broken pieces there | Nothing to look at, but the answer moves | **Turned down** (idea 38): the gate asks for the same bits on any machine |
| 18 | **Build with a recorded profile** | Idea 22's own sources | Nothing | **Open, untried** (idea 22) |
| 19 | **Read only the threads' own counts** | Box2D reuses one count a block per substep; Jolt warns that waking bodies on load "cause performance problems" | Nothing | **In:** idea 18's padded counts are on the list; islands are in `kn-constraint` `block.rs` |
| 20 | **Keep the list, not the search** | LISFLOOD's wet-cell list (idea 14); Factorio's reference-counted chunks | A cell that wets a tick late | **In:** idea 14 landed for the flood; idea 15 for caving |

## 2. What is missing, ranked by what it could save

Ranked on fresh samples of the two machines scenes still over their goals, taken at `597cf0be` on a four-core
cloud machine: **M1, the thousand engines, 21.1 ms a frame against a 5.5 ms goal** (1.1 threads busy), and **M4,
the field machines, 16.3 ms against 5.0** (1.0 threads busy). 150 samples each.

A warning about an older figure: on 2026-12-24 the same sampling put a third of M3's own time and a fifth to a
quarter of M4's inside `pow`. The ground and tyre work of 2026-12-25 has changed that. M3 now passes its budget
outright (1.282 ms worst against 5.000), and M4's `pow` is 8.8 % of its own time. The ranking below uses today's
numbers, not December 24th's.

### 2.1 Memory movement and allocation (biggest, and measured)

In M1 the largest single thing the engine does is **copy memory**: `__memcpy_avx512_unaligned_erms` is 7.6 % of
self time, ahead of every piece of physics, and the allocator is in the top five beside it (`__rust_alloc` 5.1 %
of everything below it, `mi_block_set_nextx` 3.2 % self). The row-laying bookkeeping around it, `set_external_row`
and `span_of` in `kn-physics` `world/notes`, is about 10 % more. M4 reads the same way, with memcpy at 5.4 %.

Box2D's own post says exactly this of its solver: random body access is "ultimately the bottleneck in game
physics". PhysX's guide answers it with presized pools (`PxSceneDesc::limits`, 16K contact blocks, a scratch
buffer); Factorio found its electrical network would not thread at all because it is memory-bound.

What it means here: the rows the solver lays each step are copied rather than written where they will be read,
and the per-step allocation is not pooled. Ideas 17 and 18 are the same thing from the other end.

**Estimate:** of the 12 to 13 % that copying and allocation take, a pool and a layout that writes rows in place
should take back half, so about 1.3 ms of M1's 21.1 and 1 ms of M4's 16.3. Both scenes need far more than that, so
this is a step and not the answer. **Owner: free; it touches `kn-physics` `world/notes`, so best taken by whoever
holds the world's step.**

### 2.2 Tables and cheap fits for `pow` (measured, smaller than it was)

M4 still spends **8.8 % of its own time in `pow`** (4.1 % in `pow` itself, 2.7 % in its closure, 2.0 % in
`power_of_e`), from the soil and tyre laws: `rut`, `ledge::felt`, `press::prepare` and Bekker's `z^n`. The engines
scene no longer shows `pow` among its top entries at all, so this is now the ground's trick, not the engine's.

Those calls take a handful of shapes at a handful of exponents, and a table with an interpolation is what a
published engine does. The error can be made much smaller than the constants' own uncertainty. The hash changes,
so it carries a tolerance, a table and a test that the fit is inside it.

**Estimate:** about 1.4 ms of M4's 16.3, and nothing in M1 or M3. **Owner: session 6 (mine).**

### 2.3 Friction rows four wide (idea 7)

Box2D's own figure for the same change is about 2× on its constraint solve, and our normal rows are already four
wide, so the shape is known and the risk is low. It is on the list as idea 7 with no owner.

**Estimate:** Box2D's 2× applies to the friction part of the solve alone, which the samples do not separate from
the rest of `run_kkt_passes` (12.2 % of M4's work with everything it calls). **Owner: free, best taken by whoever
holds the block solver.**

### 2.4 Spread the work that need not run every tick

The LOD manager amortises its own transitions, but nothing else in the engine has a bucket. Candidates, each
named by what reads it: the soil's settling pass (§1650 asked the user about one pass a tick for the whole
engine), the ledger's balance check, a region's cave pass, the weather's synoptic step. Factorio's figures for
exactly this shape of change are 3.6 % overall for radars and 10 to 25 % for robots.

**Estimate:** unmeasured. The probe is to count how often each of those four runs with nothing to do. **Owner: I
will take the four counts and hand the list out by scene.**

### 2.5 The three smaller ones

- **A profile-guided build** (idea 22): nothing in the engine changes, only the compiler's layout. Untried.
- **Screens and gauges** (trick 1): nothing exists to mend yet, so it is a rule for the look phase
  (`roadmap/look-and-sound.md` §5b), not a saving.
- **The single thread** is the real ceiling in both scenes: 1.0 and 1.1 threads busy of four. No trick on this
  page changes that, and the scenes' own thread rules are where their next large gain is.

## 3. What this page cannot say

It cannot say what any of these is worth on the user's Mac: every figure here is from a four-core cloud machine or
from someone else's published work. It cannot say whether a table for `pow` keeps the gate's cases inside their
tolerances; that is the test the change has to carry. And it takes no figure from a game's marketing: where a
claim has no measurement behind it, the row says who said it and nothing more.

## 4. What was read

- Foundry, dev blog 70 (screens, the atlas, the 16 % and 33 % figures).
- Factorio, Friday Facts 421 (idle roboports, radar buckets, robot update rates, the electrical network that
  would not thread) and 204.
- Box2D: the SIMD post of 2024-08 (the 4 and 8 wide blocks and its fps figures) and the solver2d study of 2024-02.
- Jolt Physics' README (single and double precision, waking on load, SIMD levels, determinism).
- PhysX 5.4's Best Practices (stabilization, iteration counts, query-only shapes, contact blocks, the Well of
  Despair).
- Roblox's advanced physics solver post of 2020-08 (islands as jobs, warm starting).
- Carlson and Hodgins, "Simulation Levels of Detail for Real-time Animation", Graphics Interface 1997.
- Kinetic's own `docs/design/lod.md`, `lod-mechanical.md`, `lod-networks.md`, `lod-systems.md`,
  `research/open-engines-2026-12.md` and the crates named in the table.
