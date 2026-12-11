# Design consistency check after the pre-validation edits (2026-12-12)

Scope: every file in `kinetic-rebuild/docs/design/`, read against `docs/PLAN.md` §3.1, §17, §22 and §25,
`docs/fidelity.md` (including its "Proposed additions"), the eight `docs/research/prevalidate-*.md` reports and
`kinetic-research/verified-reference-data-A.md`. Review only: nothing in the repo was changed and nothing was built.
Paths below are relative to `kinetic-rebuild/docs/`. Section numbers are the files' own.

Method: the closing "Pre-validation (2026-12-12)" note of each edited file, then targeted reads of every budget, LOD,
seam and test section that the notes touch, plus repo-wide searches for the figures that changed (work units, P-units,
substeps, LOD0 counts, test IDs, reference values). The doc commits are `b8ce5cc..aec0934` on the rebuild's `main`.

## Counts

| Severity | Count |
| --- | ---: |
| Contradiction (two statements that cannot both hold, or a breach of the fidelity contract) | 17 |
| Stale (old figure, heading, link or test range left beside the new one) | 12 |
| Nit | 7 |
| **Total findings** | **36** |
| Owner-pending items listed (§5) | 19 |

Budget arithmetic: `consistency.md` §3.1's rows **still sum to 8.00 ms**, and the reserve is **0.05 ms**. History:
0.35 (first cross-check) → 0.20 (people 0.45 → 0.60) → 0.05 (surface water and erosion 0.15). The worst column sums
to 13.75 ms (13.25 before), which the table caps at 12 by stating that worsts never coincide. The sum holds. What is
wrong is what a row's millisecond means (C1, C2) and several designs whose own estimates exceed their rows (C3, C6,
C16).

---

## 1. Contradictions

### C1. A work unit is a P-core µs, but the conversions and caps still use the old unit
- **Files:** `lod.md` §3.3 and §4.1; `consistency.md` §2 (`WorkUnits` row) and §3.1; `rendering.md` §2.1.
- **Conflict:** `lod.md` §3.3 defines a work unit as "a P-core µs of work". By that definition:
  - "10,000 WU is about 1.25–1.6 ms of wall at 4.0–3.2 P-units" is wrong: 10 P-ms ÷ 4.0 is 2.5 ms, and ÷ 3.2 is
    3.1 ms. The sentence is the frame-budget report's restatement of the *old* unit ("10,000 WU ≈ 1.0 ms on 10
    cores", report item 13).
  - `SIM_BUDGET_WU ≈ 50,000` would be 50 P-ms. That is the *worst-frame* work cap, above the 40 P-ms average that
    `consistency.md` §3.1 sets, and it comes before the fixed loads are subtracted.
  - `MAX_TRANSITION_WU = 12,000`, "calibrated to ≤ 1.2 ms/frame", is 12 P-ms, about 3 ms of wall. Demotions get
    "≤ 4,000 WU".
- **Fix:** keep WU = P-core µs and restate the numbers from it:
  - `SIM_BUDGET_WU` ≈ 40,000 minus the fixed loads, with 50,000 only as the worst-frame cap;
  - the transition cap ≈ 4,800 WU for 1.2 ms of wall at 4.0 P-units;
  - correct the conversion sentence.
  
  Or define the unit as wall time at a stated P-unit count. Do not mix the two.
- **Severity:** contradiction.

### C2. "8 ms of wall time at 4.0 P-units" and "work ≤ 40 P-ms" cannot both hold; designs use different divisors
- **Files:** `consistency.md` §3.1 (pre-validation bullet); `rendering.md` §3.5; `prevalidate-frame-budget.md` §1.4.
  Wall-time estimates in `machines.md` §5.2, `terrain.md` §7.2, `air-water-hydro.md` §2.4, `weather.md` §5.2 and
  `weather-synoptic.md` §6.2.
- **Conflict:**
  - 40 P-ms of busy work over 4.0 P-units is 10 ms of wall, not 8. The report itself says "the 8 ms gate = 41 P-ms;
    in the game that is 10–13 ms wall at 3.2–4.0 P-units".
  - `rendering.md` §3.5 says "≤ 8.0 ms wall only with about 4.0 P-units; 10–13 ms with the 3.2 left without it". That
    disagrees with both the report and the arithmetic.
  - The designs turn work into wall time with different divisors:
    - `machines.md`: about 5.1 effective P-cores;
    - `terrain.md` T2: "an effective 5× of the 4 P + 6 E cores";
    - run-off and weather: about 5;
    - `computers.md` and `lod.md`: 3.2–4.0.
  - So the same work is reported as different wall times, and the rows are compared with figures on different
    bases.
- **Fix:** pick one pair and state it once in `consistency.md` §3.1. Either 8 ms of wall ⇔ 32 P-ms at 4.0 P-units,
  or 40 P-ms ⇔ 10 ms. State each row as P-ms of work as well, and restate every design's wall estimate on that one
  divisor. A gate budget changes only with the owner's word (PLAN §17.1; see §5, item 14).
- **Severity:** contradiction.

### C3. Tracks at full detail are real link chains, but the LOD tables and the traction row still price the belt
- **Files:** `tracks.md` §2 (the parent agent's ruling); `lod-systems.md` §1, Tracks row; `lod.md` §2 LOD0 column;
  `consistency.md` §3.1, traction row.
- **Conflict:**
  - `tracks.md` puts real links on real rollers at LOD0, at about 0.4–1.0 ms a step, or **1.6–4 P-ms a frame for one
    machine**. The analytic belt is "only a LOD tier".
  - `lod-systems.md` §1 still gives LOD0 as "real sprocket/idler/rollers + 16–20 NTVPM road-wheel stations" (the
    belt) and LOD1 as "6 lumped stations".
  - `lod.md` prices a whole working machine at LOD0 at 1.4–2.6 P-ms, less than one machine's tracks alone.
  - One full-detail excavator's links (about 0.4–1.0 ms of wall) fill the whole traction row (0.40 / 0.70), which is
    sized "for about ten vehicles".
- **Fix:**
  - Update `lod-systems.md` §1: LOD0 links on rollers, LOD1 the analytic belt, LOD2 one band per side.
  - Add tracked machines to `lod.md` §2's per-entity costs.
  - State in `consistency.md` §3.1 which row the link bodies count against (physics or traction), and how many
    full-detail tracked machines the G1 frame holds (`tracks.md` says the player's plus about two).
- **Severity:** contradiction.

### C4. How many vehicles are at full detail near the player: five answers, and the plan's 100
- **Files:** PLAN §3.1 ("Detailed vehicles at full fidelity, near the player: 100"); `lod.md` §2 and §8.3;
  `machines.md` §5.2; `tracks.md` §2; `consistency.md` §3.1 and §4.3; `lod.md` §5.4 (LV-7).
- **Conflict:**

  | Source | Vehicles at full detail near the player |
  | --- | --- |
  | `lod.md` | 8–12 pickup-class or 5–10 machine-class |
  | `machines.md` | about 4 machines or 12 pickups in the G1 frame |
  | `tracks.md` | the player's tracked machine and about 2 others |
  | `consistency.md` traction row | about ten vehicles |
  | LV-7 gate | at least 6 rigs or at least 4 machines |
  | `consistency.md` §4.3 | 24 LOD0 within 120 m (stale) |
  | PLAN §3.1 | 100 |

  The plan governs (`consistency.md`, rule of precedence), yet `lod.md` §8.3 says its 8–12 was "decided as
  recommended".
- **Fix:** put one LOD0 count, per class, in `consistency.md` §3.1, and cite it from the others. Take the plan's 100
  to the owner, or reinterpret it explicitly (for example, LOD0 + LOD1 within the LOD1 band).
- **Severity:** contradiction. Owner-pending (§5, item 12).

### C5. The G1 shared frame includes `person.md` P3, but P3's people do not fit G1's people row
- **Files:** `consistency.md` §3.1 ("G1 … shared by … `person.md` P3"); `person.md` §5.1–5.2.
- **Conflict:** P3 has 25 LOD0 and 75 LOD1 active workers, 1,000 LOD2 and 10,000 LOD3, with a ≤ 0.9 ms average. The
  G1 people row is the player plus 6 at full detail, at 0.60 ms.
- **Fix:** define G1's people as the player plus 6 workers (the rest at LOD1 and LOD2). Either drop P3 from the G1
  list or add a G1 variant of P3.
- **Severity:** contradiction.

### C6. The weather and run-off rows are below their own designs' estimates
- **Files:** `consistency.md` §3.1, weather row (0.15 / 0.40) and surface-water row (0.15 / 0.30); `weather.md` §5.2;
  `weather-synoptic.md` §1, §6.2; `air-water-hydro.md` §2.4 item 7; `terrain.md` §3.8.
- **Conflict:**
  - **Weather.** The grid tick is 26–78 ms of work a second, which `weather.md` gives as "0.09–0.25 ms of wall time a
    frame, at the weather row's limit". The upper end is above the 0.15 average, and W1's own average is ≤ 0.15. At
    4.0 P-units it is 0.11–0.33 ms.
  - **Run-off.** 50 × 50 m at 0.125 m is 160,000 cells, 10 % of them flowing, at 30 Hz. At 40–100 ns a cell that is
    0.32–0.8 P-ms a frame, so 0.08–0.20 ms at 4.0 P-units (0.06–0.16 only at about 5), before the CFL substeps
    (`air-water-hydro.md` §2.4 item 4).
  - The reserve is 0.05 ms, so neither row can grow without displacing another.
- **Fix:**
  - Make weather's caching lever (update only the cells that changed) a requirement with a test, or raise the row.
  - Count the CFL substeps in the run-off estimate and restate both rows on C2's divisor.
- **Severity:** contradiction.

### C7. Memory while building now exceeds the process cap
- **File:** `consistency.md` §3.5.
- **Conflict:** "Whole process, building" is still 5.08 GB, which is 4.08 GB plus the builder's 1.00. The new
  playing figures in the row above are about 4.4 GB typical and about 5.5 GB likely worst. With the builder that is
  about 5.4–6.5 GB: over the 5.70 GB cap, and in the worst case over the plan's 6 GB ceiling.
- **Fix:** recompute the building row. Then decision (2) of §6 (unload distant world rings within 10 % of the cap)
  is the default, not a contingency. Recheck open item 5.6.
- **Severity:** contradiction.

### C8. Terrain lets computers read the true cut and fill; the fidelity contract forbids it
- **Files:** `terrain.md` §4.4; `computers-hardware.md` §4.1; `fidelity.md`, Computers row ("A program reading the
  game's state directly" is never faked).
- **Conflict:** `terrain.md` §4.4 says `cut_fill(x, z)` is "for screens, computers and production tracking".
  `computers-hardware.md` §4.1 says a program "never calls the terrain's `cut_fill`, which reads the true surface",
  and computes cut and fill from its own sensed tool position.
- **Fix:** in `terrain.md` §4.4, limit `cut_fill` to production tracking, the career's measures and placed survey
  instruments. Computers and screens read the `DesignSurface` from the controller's design storage, as
  `computers-hardware.md` §4.1 says.
- **Severity:** contradiction (fidelity breach).

### C9. A shovelful is 2–4 kg in terrain and 5–10 kg in person
- **Files:** `terrain.md` §4.2 E; `person-motion-interaction.md` §3.4 and PER-20; `catalogue/tools.md` `shovel`;
  `prevalidate-person.md` §5.
- **Conflict:**
  - `terrain.md` says a real 2–4 kg; person says "a real soil parcel of about 5–10 kg"; `tools.md` says the mass is
    the cut's, "never a constant". The three disagree.
  - PER-20's 0.5–1.5 m³/h output is consistent with the lower band at a normal stroke rate (about 10 strokes a
    minute), and too low for 5–10 kg unless the stroke rate is stated.
- **Fix:**
  - Make the parcel mass an outcome in both designs, as `tools.md` does. Give one expected band, from a cited
    shovel-load source, and mark it "verify".
  - Add the stroke rate to PER-20 so the output band and the mass band agree.
- **Severity:** contradiction.

### C10. The 2 ms threshold for a vehicle's computers: wall time or work, measured or estimated?
- **Files:** `consistency.md` §5 item 10 and §6 (settled item (1); question 1, option (a)); `computers.md` §7.2–7.3;
  `computers-vm.md` §7.
- **Conflict:**
  - **Units.** S1 (the plan's 100× bar) costs 8.6 P-core ms, about 2.2–2.7 ms of wall, so as written it would run
    throttled, with the warning (`computers.md` closing note).
  - **Determinism.** If the threshold were measured wall time it would break determinism (`lod.md` §3.3's own rule).
    §5 item 10 implies a static estimate.
  - **Trigger.** §6, question 1 option (a) says ticks slow "when over the share" (0.40 ms). Settled item (1) says
    "above 2 ms per vehicle". A vehicle under 2 ms can still be 5× the whole computers row.
- **Fix:**
  - State the threshold as the static sum of the vehicle's cycle caps, in work units (P-core µs a frame), never
    measured time.
  - Decide whether S1 is exempt or is defined at that cost.
  - Say how the per-vehicle rule and the frame row interact.
- **Severity:** contradiction.

### C11. The two corrected reference values did not reach the designs
- **Files:** `terrain.md` §3.5, lines 363, 368 and 382, and §8 test 1; `validation.md` MECH-06 and line 178;
  `machines-engines.md` §3.5, lines 346–348.
- **Conflict:**
  - **Clay cohesion.** `verified-reference-data-A.md` correction 1: Wong's heavy clay (WES) 25 % MC has c =
    **69.95 kPa**. The 68.95 kPa figure is lean clay at 22 %. Terrain still uses 68.95 in three places.
  - **Recovery band.** Correction 2: ISO 8528-5 recovery is measured into the related tolerance band
    **α_f = 2 %**, for G2 and G3. `validation.md` MECH-06 and `machines-engines.md` still say recovery into
    "β_f ≤ 1.5 % (0.5 %)". `validation.md` line 178 also reads β_f as a total width of ±0.75 %, while the verified
    sheet gives the steady band as ±1.5 %.
- **Fix:** apply both corrections, and settle β_f's width (total or ±) in one place.
- **Severity:** contradiction.

### C12. The budgets assume one substep; the core defaults to four
- **Files:** `consistency.md` §3.1, traction row ("holds only with LOD and a one-substep core"); `tyres-tracks-rail.md`
  §6.2 ("the core's default four substeps"); `prevalidate-tyres-tracks.md` ("`Settings::default()` is 4 substeps");
  `machines.md` §5.2 and `lod-systems.md` §2.1 (priced "one substep"); `decisions.md` §25 (scene A runs 1–2
  adaptively).
- **Conflict:** only the traction row states the condition. The physics, machines and LOD rows assume one substep
  without saying so. The core's default is 4, and at 4 the traction cost alone is 1.8–2.3 ms of wall.
- **Fix:** state one substep assumption for the whole G1 frame in `consistency.md` §3.1's header. Make the core's
  default (or the adaptive rule) a recorded decision, in place of a condition on one row.
- **Severity:** contradiction.

### C13. Surface water has a new owner on active patches, but the seam table and terrain still say terrain owns puddles
- **Files:** `air-water-hydro.md` §2.2 (last bullet) and §2.4; `weather-precip.md` §1.2; `terrain.md` §10.2 Q3
  ("puddles … for good"); `air-water.md` §2 and §9.2; `consistency.md` §1.1 and §2 (`PatchSample.water_depth`
  composed from "terrain's puddles on soil").
- **Conflict:**
  - On active fine patches the depth is now `kn-water-surface`'s `runoff/`, and terrain's byte is only a cache for
    tyres. Elsewhere terrain owns it.
  - `consistency.md` §2 has no row for `runoff/`. Its `water_depth` composition does not include run-off.
  - "For good" in terrain Q3 and `air-water.md` now contradicts the hydro design.
- **Fix:**
  - Add a seam row: `runoff/` in `kn-water-surface`, driven by `kn-couple-terrain`, which owns the depth on active
    patches and level pools in dug basins.
  - Order `water_depth`'s composition: open water, then run-off depth on active patches, then terrain's puddle, then
    weather's film on paving.
  - Amend terrain Q3 and `air-water.md` §9.2.
- **Severity:** contradiction (two owners for one state).

### C14. DW1's damage memory can be larger than the process total in the same row
- **File:** `damage-wear.md` §5.2, DW1.
- **Conflict:** the row gives damage-and-wear RAM as "0.15–1.0 GB (estimate)" and total process RAM as "≤ 380 MB".
  The memory paragraph below it still says "≤ 72 MB … well under 2.5 GB".
- **Fix:** restate DW1's process total with the estimate, or make the cap or substructuring (over about 300 nodes) a
  requirement and keep 72 MB.
- **Severity:** contradiction.

### C15. The visual target on the base M4 ("last-generation console") against the plan's "photographic realism"
- **Files:** `rendering.md` (top, §9.2 Q5, closing note); PLAN §25 (Look: photographic realism), §3.5 and §21.
- **Conflict:** High on the owner's Mac is now written as about the last-generation-console look, upscaled. Only
  Ultra on an M4 Pro or Max is photographic. The plan's owner decision is photographic realism, and the plan
  governs.
- **Fix:** keep it explicitly pending, as `rendering.md` does. Add it to `consistency.md` §6, so the plan is not
  silently overridden.
- **Severity:** contradiction. Owner-pending (§5, item 5).

### C16. Scene I's weld checks are placed "inside" a physics row they nearly fill
- **Files:** `consistency.md` §3.1 (damage bullet); `damage-wear.md` §5.2 and §8.3 (1g.1, "checks ≤ 1.8 ms a
  frame"); `rendering.md` §3.5 (weld checks in the cold pool).
- **Conflict:** 0.6–1.8 ms of weld checks would leave the physics row (2.30) 0.5–1.7 ms for all multibody, contact
  and structure work. It is also unclear whether scene I (the 100,000-part vehicle) is part of G1. The extraction gate
  includes that vehicle; the G1 list does not.
- **Fix:** say whether the 100,000-part vehicle is in G1. If it is, give the weld checks their own share. If not,
  call scene I standalone, as B and F are.
- **Severity:** contradiction.

### C17. The play-scaled recovery covers all rest in `fidelity.md`, seated rest in the design
- **Files:** `fidelity.md` (Proposed additions, row 2); `person-physiology-camera.md` §1.1.
- **Conflict:** the proposal says W′ refills at 25–45 s "in play". The design says it is "scaled gently for seated
  rest/cab driving". These differ for standing rest, which is what the owner would be signing.
- **Fix:** state the same scope in both before the owner signs.
- **Severity:** contradiction (minor).

---

## 2. Stale text

| # | Files and sections | What is stale | Fix |
| --- | --- | --- | --- |
| S1 | `consistency.md` §4.3 | "LOD's 24 LOD0 vehicles within 120 m" as the frame for damage's sub-cap; LOD0 is now 8–12 / 5–10 | Restate against C4's count |
| S2 | `interface.md` §6 (line 251) | "Inside `rendering.md` §3.5's 1.5 ms game-systems line and §3.4's 0.85 ms post-and-UI line" (now 2.0 ms, split in `consistency.md` §3.2) | Cite the 2.0 / 3.0 ms and the UI share of 0.30 ms |
| S3 | `air-water.md` §7.1; `air-water-aero.md` §7.1; `air-water-atmosphere.md` §7.1; `air-water-hydro.md` §9.1; `weather.md` §7.1; `weather-synoptic.md` §7.1 | Case counts and ranges predate the new tests: "26 cases", AERO-01–10, ATMO-01–06, HYDW-01–10, "18 cases", WTH-01–06. ATMO-07, AERO-04b/c and 11–14, HYDW-08b/c, 11 and 12, RO-1–8 and WTH-19 are missing from the summaries (anchors too) | Recount, and update the headings and anchor links |
| S4 | `lod-systems.md` §1 and §2.1; `lod.md` §2 LOD0 row; `machines.md` §6.1 and §8 crate tables | "Hybrid MVEM + crank-angle firing-pulse kernel"; `machines-engines.md` §1 replaced the pre-normalised pulse with the event-resolved per-cylinder cycle | Rename, and say what LOD1 drops (the event-resolved cycle) |
| S5 | `sound.md` §4 | Output latency "≈ 20 ms, matched to the picture within ±20 ms"; `sound-runtime.md` §1.4 now sets the offset to the 80–90 ms video latency, and says no catch-up | Point the budget row at `sound-runtime.md` §1.4 |
| S6 | `terrain.md` §10.2 Q2, Q8 | Q2 describes `ExternalRow` as "(bounded/compliant)" and `BodyDamping` as an "implicit 6×6 PSD wrench"; `consistency.md` §2 now gives terrain a one-sided kind and folds `BodyDamping` into the articulated inertia. Q8 says `lod-systems.md` "must take this up", which it has | Update Q2; mark Q8 done |
| S7 | `consistency.md` §6; `decisions.md`; the rebuild's `CLAUDE.md` | The numbered questions 1–5 re-ask what the paragraph above settled. Item 4 says the mass ratio is "still open", while (4) says it stands. Item 3 names MetalFX "on the same terms", but `kn-platform-mac` (QoS + MetalFX) was decided on 2026-12-12 and is in neither `decisions.md` nor CLAUDE.md's boundary-crate list | Mark items 1–5 settled, record the boundary crate in `decisions.md` and CLAUDE.md, and add the 2026-12-12 decisions to §6 |
| S8 | `person-motion-interaction.md` §3.2 and closing note; `person-physiology-camera.md` §1.1 | "To be recorded in `fidelity.md` (outside this design's scope; flagged)"; it is now in the Proposed additions. The motion note also calls the grip assist "three physical things, terrain ledge holds, soil giving way and trench egress", which mixes §3.2 with §3.2a | Point to `fidelity.md` Proposed additions; correct the note |
| S9 | `weather.md` §5.2, W4 row | 1× is "re-set from the skip method", but the 2×/4×/8× columns still hold the old per-day figures (1.6 / 3.3 / 6.8 ms/d) | Re-set them with 1× |
| S10 | Scene headers in `weather.md`, `terrain.md`, `lod.md`, `person.md`, `tyres-tracks-rail.md`, `career.md`; `terrain.md` §7.2 T2 breakdown | "M4 Mac mini (10 cores)" and "patch-parallel over an effective 5× of the 4 P + 6 E cores"; the game frame has about 4.0 P-units | One sentence citing the thread plan; restate T2's wall estimate (C2) |
| S11 | `tyres.md` §2.3 | "The first Savkoor values (μ∞/μ0 = 0.78–0.84)"; the verified sheet finds no such ratio in Savkoor's work | Attribute it to the first design, not to Savkoor |
| S12 | `person.md` §5, §5.2 | "A player plus 8 workers on fixed ground is about 0.2 ms of wall" beside "player + 6 … 0.55–0.6 ms" without saying the rest is the LOD1/LOD2 crowd; "(owner's parent agent, 2026-12-12)" is a garbled attribution | Say what the 0.6 ms covers; write "the parent agent" |

## 3. Nits

| # | Files | Point |
| --- | --- | --- |
| N1 | Pre-validation notes of `terrain.md`, `air-water*.md`, `machines*.md`, `tyres*.md`, `tracks.md`, `rail.md`, `weather*.md` | They cite `kinetic-research/prevalidate-*.md`, a path outside the repo; the others cite `docs/research/` (the copies are byte-identical). Use `docs/research/` |
| N2 | `catalogue/tools.md` (blade 0.15–0.30 m), `person-motion-interaction.md` (0.22 × 0.28 m), `terrain.md` §4.2 E (0.2–0.3 m) | Shovel blade widths differ slightly; cite the catalogue |
| N3 | `consistency.md` §4.3, `person-body-balance.md` (LOD2 from 80 m), `lod.md` §3.3 (LOD2 from about 70 m by pixel error) | Person LOD bands are 70 against 80 m |
| N4 | `lod.md` §2 (LOD1 0.30–0.38 × LOD0), `lod-systems.md` §2.1 (about 40 % of the slow-network LOD0) | Different bases (whole vehicle, machine only); say so |
| N5 | `computers-hardware.md` §4.1 | "for production tracking and surveying tools": a surveying tool should be a placed instrument that measures, not a reader of the true surface |
| N6 | `lod.md` §8.3 | The original Option A (24 LOD0, "65,000 WU cap") is kept as "the original wording"; fine, but it is the only place 65,000 WU still appears unlabelled in its sentence |
| N7 | `lod-systems.md` §1 (engine LOD1 drops the per-cylinder cycle) and `sound-engines.md` | LOD1 starts at 25–30 m, where engines are clearly heard; check that sound gets firing events at LOD1, or that sound's engine source pins LOD0 while it is audible |

---

## 4. Fidelity contract and "no magic"

Introduced by the edits and in breach: **C8** (`cut_fill` for computers). Breaches recorded honestly as proposals
pending the owner: the grip assist (1.5× grip cap, half the wet derating), play-scaled W′ recovery, "time skips carve
no new creeks" and on-foot feel. These are proper departures under the contract's own rule, provided C17 is fixed
before signing. Checked and consistent:
- tracks keep the signed contract at full detail (links on rollers), with the belt only as a tier and TR-07 for
  agreement;
- far vehicles now get a lumped Bekker sample on the macro soil (`lod-systems.md` §1), which closes terrain's Q8;
- the per-load-class background damage rate ("wear on a timer") is removed;
- `teleport` keeps an engine's thermodynamic state;
- the tyre owns μ, and terrain's `rigid_mu_*` constants are gone;
- frame pacing advances exactly four steps a frame with no catch-up, so no step is dropped.

## 5. Owner-pending items (so none is lost)

1. **Grip assist**: three-point sequencing, re-grasp, a raised grip cap of about 1.5× with half the wet derating
   (`fidelity.md` Proposed additions; `person-motion-interaction.md` §3.2; PER-21).
2. **Play-scaled W′ recovery**: 25–45 s against the published 316–862 s. Fix the scope first (C17).
3. **Time skips heal ruts but carve no new creeks**: `terrain.md` §3.8 and §10.2 Q7; `air-water-hydro.md` §2.4 item
   8; `weather.md` §5.2; `weather-synoptic.md` §5.1; `weather-precip.md` §1.2.
4. **On-foot feel, "real but responsive"**, with no assisting force (`person.md` §9.3 Q5;
   `person-physiology-camera.md` §2.3; PER-19).
5. **The visual target by chip**: High on the base M4 ≈ last-generation console, upscaled; Ultra photographic on
   M4 Pro and Max (`rendering.md` §9.2 Q5). It conflicts with PLAN §25 until confirmed (C15).
6. **The `kn-platform-mac` audited `unsafe` boundary crate** (thread QoS, activity assertion, MetalFX), decided by the
   parent agent on 2026-12-12 (`rendering.md` §6.1; `consistency.md` §1.5). Not yet in `decisions.md` or CLAUDE.md
   (S7).
7. **`kn-luau` as an audited `unsafe` boundary crate** (`consistency.md` §6 (3)), settled by the parent agent; the
   owner may override.
8. **Computers above 2 ms per vehicle**: a warning and slower ticks (§6 (1)). Its unit must be fixed first (C10).
9. **Unloading distant world rings** within 10 % of the 5.70 GB cap (§6 (2)). It is now likely the default (C7).
10. **The 10,000 mass ratio** (§6 (4); `decisions.md` §19).
11. **Scene ids stay** and are cited with their design's prefix (§6 (5); §4.8).
12. **The LOD0 count near the player**: 8–12 pickups or 5–10 machines in `lod.md`, against PLAN §3.1's 100 at full
    fidelity. It was taken "as recommended", but it contradicts the plan (C4).
13. **The player plus 6 full-detail workers in the shared frame**: the parent agent's choice (`person.md` §5.2;
    `consistency.md` §3.1).
14. **The re-stated gate budgets.** PLAN §17.1 says a budget changes only when the owner says so. The edits restate or
    redefine several:
    - the simulation budget as work ≤ 40 / 50 P-ms and chain ≤ 6 / 8 ms under a background-load harness (the parent
      agent's decision);
    - M1 as 1,000 engines at LOD1, or about 50 at full detail;
    - M2's size to be tested;
    - S3 held only by throttling;
    - terrain's totals split into a 1c gate and an end-of-Phase-1 gate;
    - weather's W4 re-set;
    - `lod.md`'s L1–L5 totals marked "without basis".
    
    The B/F fleet gate under LOD is already the owner's (§25).
15. **Three catalogue families to add**: rotating laser transmitter, laser receiver, guidance mast
    (`computers-hardware.md` §4.1, "for the catalogue's owner").
16. **Damage and wear's five questions** (`damage-wear.md` §9.3): answered where PLAN §25 speaks; elsewhere the
    recommendations stand until the owner overrides them.
17. **Older owner questions taken as recommended** (PLAN §25: "anything not listed was taken as each design
    recommended"), still worded as open in their designs:
    - interface §13.3 Q3 (third-person view default) and Q4 (launch languages);
    - flow view §10.2 questions 2 and 4 (career gating, photosensitivity, liquid colours);
    - career §14.2 Q1, Q2 and Q5;
    - builder Q5 (a sharing service);
    - sound's recordings (questions 2 and 4);
    - the computer library's licence (`computers-programming.md`);
    - a playtest arrangement (`interface-screens.md`).
18. **The tracks ruling** (`tracks.md` §2): the parent agent kept the signed contract. No owner action is needed;
    listed so that the 1.6–4 P-ms a machine it implies is seen (C3).
19. **Values "from memory: verify"** are not owner items, but many test values rest on them (person, machines,
    damage, terrain). The verified sheet settles 17 of them; two corrections are still unapplied (C11).

## 6. Top 15 (most consequential first)

1. **C2**: 8 ms of wall at 4.0 P-units and 40 P-ms of work cannot both hold, and the designs convert work to wall
   with divisors from 3.2 to 5.1.
2. **C1**: work units are P-core µs, but the 10,000 WU conversion, the 50,000 WU cap and the 12,000 WU transition
   cap still use the old unit.
3. **C3**: tracks at full detail are real link chains at 1.6–4 P-ms a machine. The LOD tables still price the belt,
   and the traction row cannot hold even one machine.
4. **C4**: five different full-detail counts, and PLAN §3.1's 100.
5. **C7**: memory while building is about 5.4–6.5 GB, over the 5.70 GB cap; the table still says 5.08.
6. **C8**: `terrain.md` §4.4 lets computers read the true `cut_fill`; the fidelity contract and
   `computers-hardware.md` forbid it.
7. **C10**: the 2 ms per-vehicle computer threshold has no unit; as measured wall time it would break determinism,
   and S1 already exceeds it.
8. **C12**: every budget assumes one substep, but only the traction row says so; the core defaults to four.
9. **C6**: weather's grid (0.09–0.25 ms) and run-off (0.08–0.20 ms at 4.0 P-units) exceed their 0.15 ms rows, with a
   0.05 ms reserve.
10. **C13**: surface water on active patches belongs to `runoff/`, but the seam table, terrain Q3 and `air-water.md`
    still give the puddles to terrain "for good".
11. **C11**: the two corrected reference values (69.95 kPa heavy clay; ISO 8528-5 recovery into α_f = 2 %) are not
    applied in terrain, validation or engines.
12. **C9**: a shovelful is 2–4 kg against 5–10 kg, and PER-20's output band fits only one of them.
13. **C5**: G1 includes P3 (25 LOD0 + 75 LOD1 workers, ≤ 0.9 ms), but G1's people row is the player plus 6 at
    0.60 ms.
14. **C16**: scene I's weld checks (0.6–1.8 ms) are put inside the 2.30 ms physics row, and whether the
    100,000-part vehicle is in G1 is undefined.
15. **C15**: the High visual target ("last-generation console") conflicts with PLAN §25's photographic realism until
    the owner confirms it.
