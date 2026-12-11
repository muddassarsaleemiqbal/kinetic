# Parent agent's decisions, 2026-12-12

The owner has delegated every game decision to the parent agent: "make the best decision according to yourself… you don't need me". That includes gate budgets (PLAN §17.1) and fidelity-contract additions. Record each decision below in `docs/decisions.md`, with its reasoning and evidence.

## Budgets and the gate
1. **Scene A is two tiers.**
   - **A:** a realistic big machine, about 250 dynamic bodies (a welded group counts as one), ≤ 30 working cylinders, ≤ 10 winches, real ropes and real hydraulics. Budget **≤ 2 ms a frame**.
   - **A-monster:** the same machine family, about 1,000 dynamic bodies. Budget **≤ 5 ms a frame**.
   - **Evidence:** `spikes/a1000/RESULTS.md` (994 bodies: 1.22 ms a step, physics only, no thread gain) and `spikes/a250/RESULTS.md` (250 bodies: 0.359 ms a step, physics only). Crane hydraulics run about 0.12–0.15 ms a step (`spikes/net`, `spikes/net2`). The LOD study already assumed a working machine at 1.4–2.6 ms. The owner's 100× bar applies to scene I (100,000 parts), the cables and the hoses. Those are unchanged.
2. **What the sim budget means.** The 8 ms is **in-game wall time**, measured under a background-load harness that stands in for the render thread, audio and streaming. That equals work ≤ 32 P-core-ms (4.0 P-units × 8 ms) plus a serial chain ≤ 6 ms. "40 P-ms" is dropped. The gate also still reports the idle-bench number.
3. **Work units:** 1 WU = 1 P-core µs. Re-derive every WU figure. The budget is about 32,000 WU on the base M4, a constant per chip and quality setting, never measured time.
4. **Budgets assume 1 substep at 240 Hz.** Moving the core's default from 4 to 1 wherever the accuracy tests hold is a core-round item (the spikes ran at 1 substep with every accuracy test passing).
5. **The 2 ms per-vehicle computer threshold** is core work, from a deterministic cost model (instruction counts), never measured time.

## Product decisions
6. **Fidelity additions, accepted** (move them from "proposed" to accepted in `docs/fidelity.md`, signed by the parent agent under the owner's delegation, 2026-12-12):
   - **the climb assist:** automatic three-point sequencing, re-grabbing a nearby hold when one slips, and a higher grip cap. Never holding on without a hold, and never a step over 0.40 m;
   - **stamina recovery** is faster **only while resting** (seated or idle), never during play;
   - **time skips** heal ruts with the weather, but carve no new creeks;
   - **on-foot feel** is real but responsive: real acceleration, but an instant visible start, an instant camera response, and a stop within one step.
7. **The visual target:**
   - **base M4:** 60 fps at "High", with MetalFX at 77–85 %, about the last-generation console look (state it without naming games);
   - **M4 Pro and Max:** "Ultra" is photographic;
   - **photo mode** is photographic on every chip.

   Remove every "owner to confirm" marker.
8. **Tracks:** real links on rollers at full detail, with the analytic belt only as a LOD tier.
9. **Full-detail vehicle count:** `lod.md` is the single source: at most 4 pinned, then by priority, about 8–12 pickups or 5–10 machines in a dense scene. The plan's "100" means vehicles in the world, not at full detail.
10. **Blender** is for hand-made part assets only (engines, pumps, valves, gauges, seats…), kept as Blender Python scripts in text. Vehicle bodies stay in the in-game designer. Parametric families keep generated meshes.

## Architecture
11. **The dedicated sim thread** plus one QoS thread plan. Streaming and the director run at **background** QoS, which is the only class kept on E-cores (corrected from "utility").
12. **`kn-platform-mac`:** a small audited `unsafe` boundary crate for thread QoS, the activity assertion and MetalFX. Add it to the boundary-crate list in `CLAUDE.md` and to `consistency.md` §6.
13. **The core method:** keep the reduced-coordinate core plus Ω batching (§26). Maximal coordinates are recorded as a future path only, if a bounded-cost pile path and a vehicle-in-pile under 2 ms appear. A hybrid with maximal sub-machines only makes sense for over 50–100 loops in one tree.

## Design consistency resolutions (from `design-consistency-check.md`)
14. **`cut_fill`** is the engineering view only. Programs read their own sensors.
15. **Shovelful mass:** the cut decides, so drop the fixed figures. PER-20 states a stroke rate.
16. **Surface water:** the run-off solver (`kn-water-surface`) owns active patches; terrain owns moisture and puddles elsewhere. Add the seam row.
17. **Weather and run-off:** rebalance within 8.00 ms. Run-off runs only at active patches at 30 Hz; the weather tick is spread over 240 steps.
18. **P3 and scene I** are stress scenes, not the shared frame G1.
19. **Tracks' link-chain cost** goes into `lod-systems.md` and the traction row.
20. **Memory while building:** reconcile with the mitigations (incremental autosave, pre-sized slabs, dormant VMs) and fit the 5.70 GB cap.
21. **Stale items:** test counts, the "MVEM" name, sound latency (80–90 ms), interface 2.0 ms, and so on.

## Reference corrections (from `verified-reference-data-A.md` and `-B.md`)
- Wong's heavy clay (WES) at 25 % MC has c = 69.95 kPa; 68.95 kPa is lean clay at 22 %.
- ISO 8528-5 recovery is measured into the related band αf = 2 %, not βf.
- The frozen-soil strength follows Andersland & Ladanyi's power law σc = σc0·(1+|θ|/θ0)^k. Savkoor's 0.78–0.84 is untraced, so fit it to data.
- Lean-and-release recovery: 32.5° (young men) and 30.7° (young women), ±3°.
- ISO 2631 W_k at 40 Hz is −10.05 dB.
- EN 1993-1-9 continuous longitudinal fillet weld: 100 manual, 125 automatic, 112 with stop/starts. 80 is intermittent.
- Aluminium has a fatigue cut-off at 1e8 cycles (EN 1999-1-3).
- Crane wind: ISO 4302's 20 m/s is the in-service design gust, not a stow limit. The working limit comes from each crane's load chart; out-of-service is 24–36 m/s by region.
- Cowper–Symonds 6844/3.91 is for mild steel. Cite MIL-F-8785C for the Dryden filters. The IMO free-surface rule is IS Code §3.1.
