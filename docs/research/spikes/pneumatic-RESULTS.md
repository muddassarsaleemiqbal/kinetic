# Spike: pneumatics (air brakes) on the real network core

**Pneumatics runs on the real `kn-net-core` with the design's two small core additions. The crane's air brakes match
the reference: every FMVSS 121 and ECE R13 timing lands within 7.5 ms of the reference's 24 kHz run. There are zero
substeps, zero unconverged steps and zero singular parts, even on a 0.5 mL volume. Exact latency has 0 misses and is
bit for bit; state hashes are identical on 1, 4 and 10 threads. Of the criteria, 7 of 8 pass as written.**

The two failures:
- **5b fails as written.** The trace shows its premise is wrong.
- **The fleet's wall-time budget fails on this shared machine.** It is met for one crane, and for all-braking on 8
  threads. It is not met for the realistic mix: best 82 µs a step against 62.

Run on an Apple M4 (4 P-cores, 6 E-cores), release build with thin LTO. The 1-minute load was 5 to 10 throughout,
from round 22 and the rotor spike running at the same time. Every build and timed run was started under a load of 6,
except one small mutant build, noted in `NOTES.md`.

Raw outputs are in this folder:
- `final-criteria.txt`, `final-cost-4t.txt`, `final-cost-8t.txt`: the numbers below;
- `run1-criteria.txt`: the first run, before any change;
- `cost-*-run*.txt`: the cost history;
- `experiment-flowtol-1e-12.txt`;
- `mutants/`;
- `NOTES.md`: the log.

## What was built

**Source.** `git archive 0d744a9` (round 21). The workspace is cut to `kn-units`, `kn-math`, `kn-sparse`,
`kn-net-core`, the new `kn-net-pneumatic` and the bench `pneu-bench`.

**Core changes (all three are additions; nothing existing changed):**
1. `Domain::Pneumatic` (`element.rs`): potential tolerance 1e-2 Pa; flow tolerance 1e-10 kg/s; gmin 1e-18 kg/(s·Pa);
   shunt 1e-10 of the diagonal; conserving, so shunts are matrix-only.
2. `stamp::asymmetric_branch` (`stamp.rs`).
3. `kn_units::SonicConductance`, ISO 6358's `C` in m³/(s·Pa), so element constructors stay typed.

**`kn-net-pneumatic`** has 18 public types, laid out as ADR 0102 asks:
- **`GasVolume`**: the energy-per-volume first law, closed form.
- **Passages:** `Orifice` (ISO 6358, with a C¹ laminar bridge and an unsymmetric Jacobian); `Pipe`
  (Darcy–Weisbach with Haaland friction and a sonic cap); `Line` (Bergeron transmission line, half its friction lumped
  at each end).
- **Supply:** `Compressor`, with its governor and unloader, and a **rotary port on the engine through the core's
  existing port mechanism**: the drive reads about −28 N·m at 7 bar (unit test). `AirDryer`, with its outlet check,
  purge valve, regeneration orifice and desiccant state.
- **Valves:** `CheckValve`, `ReliefValve`, `ProtectionValve` (circuit protection and tractor protection),
  `DoubleCheckValve`.
- **Brake valves:** `FootValve` (treadle, and the parking control), `RelayValve`, `QuickReleaseValve`.
- **Chambers:** `BrakeChamber` and `SpringBrakeChamber`, each with its pushrod solved implicitly inside the element.
  **`HubBrake`** is a stub: it turns the chambers' forces into the hub hinge's brake-row bound,
  `T = F (l_slack/r_cam) C* r_drum`, using the larger force (anti-compounding). A brake is a bounded friction row, not
  an effort–rate drive, so the port mechanism is the wrong shape for it, and the row belongs to the physics core.

The library code is safe Rust: no `unwrap`, `expect`, `panic`, indexing or `as`; `libm` through `kn_math::det`;
`kn-units` types in every public constructor and readout. The sources are cited in the module docs: ISO 6358 and ISO
8778; Beater, *Pneumatic Drives*; FMVSS 121; ECE R13; the Bosch *Automotive Handbook*; White; Haaland; Auslander;
Krus et al.; Limpert. Bendix and WABCO public data are used for component behaviour only.

**The rig** is the reference's five-axle crane exactly (`crane_brakes.py`: 27 nodes, 54 elements), with the
reference's scenarios. They run at 240 Hz, and at 24 kHz on the same Rust code as a second reference.

**Unit tests (9, all passing):**
- every element's Jacobian against central differences, in several regimes;
- ISO 6358 choked and subsonic flow, checked by hand;
- an adiabatic fill against `T = p/(p₀/T₀ + (p−p₀)/(γT_in)) = 388.0 K`;
- an isentropic discharge;
- the rest-state fixed points;
- the double check valve;
- the hub brake, checked by hand (17.6 kN·m at 10 kN);
- the compressor's port drive.

Three of these failed on their first run, each on a wrong expectation of mine, recorded in `NOTES.md`.

## Criteria (§7.2): 240 Hz against the reference

"Python 24k" is the reference's own 24 kHz output (`crane_brakes.out`, `line_wave_and_small_vol.out`). "Rust 24k" is
this code at 24 kHz.

### 1. FMVSS 121 / ECE R13: PASS

| Metric | Limit | 240 Hz | Python 24k | Rust 24k | Δ vs Python 24k |
| --- | --- | --- | --- | --- | --- |
| Front apply 100→60 psi (QRV, 4× T24) | ≤ 0.45 s, ±10 ms | 237.50 ms | 235.8 | 235.79 | **+1.70 ms** |
| Rear apply 100→60 psi (relay, 6× T30) | ≤ 0.45 s, ±10 ms | 208.33 ms | 202.8 | 202.79 | **+5.53 ms** |
| ECE R13, 75 % of settled | ≤ 0.60 s | 212.50 ms | 212.5 | 212.50 | +0.00 ms |
| Front release 95→5 psi | ≤ 0.55 s, ±12 ms | 366.67 ms | 359.3 | 359.33 | **+7.37 ms** |
| Rear release 95→5 psi | ≤ 0.55 s, ±12 ms | 441.67 ms | 434.2 | 434.17 | **+7.47 ms** |
| Settled rear p / force / stroke | within 0.2 % | 82.068 psi / 10.179 kN / 38.66 mm | 82.07 / 10.18 / 38.7 | 82.073 / 10.180 / 38.66 | worst 0.10 % (the reference printed 3 digits); 0.007 % vs Rust 24k |
| No-relay ablation, rear to 60 psi | > 0.45 s | 904.17 ms | (240 Hz: 904.17) | | |

Waveform RMSE, 240 Hz against Rust 24k: front 0.219 psi, rear 0.188, trailer 0.344, front release 0.355, rear release
0.338. These are the reference's own numbers to three digits.

### 2. The trailer line's wave: PASS

15 m by 10.5 mm, driven 0→7 bar in 40 ms into FMVSS's 50 in³ test reservoir, against the reference's 60-cell
compressible line at 24 kHz:
- **arrival at 1 psi: 50.00 ms against 47.50 (+2.50 ms;** limit ±5);
- **60 psi: 158.33 ms against 151.54 (+6.79 ms;** limit ±10).

This uses 2 nodes, 3.21 iterations a step and 0 substeps. In the crane rig the line arrives 3.2 ms after the Python
24k run.

### 3. Spring brakes, protection and the governor: PASS

- **Tractor protection valve:** shuts 33.3 ms after the parking supply is cut, at **44.0 psi** pilot (limit 20–45).
  Rust 24k: 45.7 psi, at 31.3 ms.
- **Spring brakes:** engage at 133.3 ms and reach 90 % at 241.7 ms (Python 24k: −1.17 and +2.27 ms). Each gives 9.65
  kN, 38.6 kN in all.
- **The intact service reservoirs hold 8.0000 / 8.0000 bar** (limit ±0.05).
- **Governor:** cuts out at **8.6001 bar** (8.60 ± 0.02) and cuts in at **7.5996 bar** (7.60 ± 0.02). The purge
  sneeze peaks at 94.7 g/s (Rust 24k 96.5; Python 24k 96.5). **The wet manifold's lowest while purging is 8.5541
  bar** (limit ≥ 8.55).
- **Build-up 85→100 psi:** 9.713 s (Python 2.4 kHz 9.712).
- Desiccant 0.150 → 0.093; shaft torque 28.1 N·m loaded, 3.0 N·m unloaded. All as the reference.

Note that the cut-out and the wet manifold's low both pass by small margins: 0.0001 bar and 0.0041 bar.

### 4. The smallest volumes and Newton's work: PASS

- **Across every crane scenario: 0 unconverged, 0 singular, 0 substeps, 0 gave up.** That covers apply and release
  (at 240 Hz and 24 kHz), the no-relay case, the spring loss, a 45 s recharge and the purge.
- **The slam,** 60 L at 8 bar into a small volume through `C = 2e-7`, from 1 L down to **0.5 mL** (`dt/τ` = 233):
  0 substeps at every size, at most 11 iterations, no overshoot. The peaks match 24 kHz to 4 decimals.
- **Mean iterations while braking: 4.02 apply, 3.86 release** (limit 4.5).

### 5. Mass conservation: 5a PASS, 5b FAIL as written (traced)

- **5a:** the sealed circuit, 1,000 steps, its orifice opening and shutting: **2.77e-13** relative (limit 1e-11).
  Python: 2.76e-13.
- **5b, the same at 1e-13 "with shunts disabled": 2.77e-13, FAIL.** The bar assumes the shunts leak mass. In this
  core they are matrix-only for a conserving domain, so this run *is* the shunt-free run.
  - **Trace:** I summed every node's residual at each commit, between solve and commit
    (`scenarios::mass_audit_traced`). The residuals account for **2.762e-13 of the 2.766e-13**, with rounding
    **4.3e-16**. The largest residual left was 0.96 of the 1e-10 kg/s tolerance. **The drift is exactly what Newton's
    stopping rule allows, and nothing else.**
  - **Experiment** (`experiment-flowtol-1e-12.txt`, reverted): with the flow tolerance at **1e-12 kg/s, every
    criterion passes, 5b included (9.99e-15).** It costs **+11 %** iterations across the crane scenarios (2.84 → 3.16)
    and +2 % on the apply. Latency and determinism are unchanged.

### 6. Exact latency: PASS

All three gates run latency on with the check on, beside latency off, and compare every element's committed state and
every potential **at every step**:

| Gate | Skipped | Misses | Steps differing |
| --- | --- | --- | --- |
| The reference's cruise check (engine off, reservoirs full), 480 steps | **478 (99.6 %)** | **0** | **0** |
| Quiet 1 s, braked 1 s, released, quiet 2 s | 239 / 960 | 0 | 0 |
| The realistic 20-crane fleet, 10 s | 11.36 of 20 parts a step (the 12 cruisers 94.7 %, ramp-up included; 100 % once settled) | 0 | 0 |

**The gates can fail** (`mutants/`, planted behind cargo features):
- A treadle valve whose stamp key ignores its target gives **1 and 2 misses**.
- The same valve falsely claiming `steady` gives **1 and 2 misses**.
- A volume falsely claiming `steady` is not caught, and is harmless: a volume goes latent only at its fixed point,
  where skipping its commit changes nothing, and Newton keeps a relaxing volume's part awake.

Round 21's tank-store fault does not arise: this design uses no `Store`.

### 7. Determinism: PASS

FNV-1a over `Network::write_state` is identical on 1, 4 and 10 threads:
- bench 1 (one crane, apply then release, latency on): `96899be986b1c77e`;
- bench 2 (the realistic fleet, 1,200 steps): `4f0909175ea7a5cf`.

### 8. Wall time: one crane PASS; fleet FAIL here (the machine is shared)

Best of five runs of 2,400 steps each (`final-cost-*t.txt`; start load 5.5–5.8). A frame is four steps.

| Case | Budget (µs/step) | 4 threads | 8 threads | Iterations / step |
| --- | --- | --- | --- | --- |
| One crane braking (1 s apply/release cycle) | ≤ 45 | **28.6 (PASS)** | **27.1 (PASS)** | 4.12 |
| One crane charging | | 9.3 | 9.0 | 3.00 |
| One crane cruising (latent) | | 1.16 | 1.31 | 0 |
| 20 cranes, realistic mix (4 braking staggered, 4 charging, 12 cruising) | ≤ 62 | **81.5 (FAIL)** | **97.8 (FAIL)** | 28.5 |
| 20 cranes, all braking together | ≤ 200 | **209.1 (FAIL)** | **167.4 (PASS)** | 82.4 |
| 20 cranes, all cruising | | 13.4 | 15.8 | 0 |

**Per frame:**
- one crane braking 0.11 ms;
- the mix 0.33 ms (4 threads);
- all braking 0.67 ms (8 threads);
- all cruising 0.05 ms.

The mass account (stored air against everything that crossed each rig's boundary) holds to 1.5e-11 in every case.

**Why the mix fails:**
- **Its CPU is 159 µs a step:** 4 × 28.6 + 4 × 9.3 + 12 × 1.2, from the clean single-crane rows (p99 close to the
  median). An uncontended 4-P-core machine would bound its wall at about 40 µs.
- **Four independent braking cranes alone,** on this machine: 110 µs on 1 thread (exactly 4 × 27.5), 71.5 µs on 2
  threads, 87–96 µs on 4. They do not scale past two threads here. The other agents hold the P-cores, and rayon's
  workers run on the E-cores. This is not serialisation in the core: one task a part, as designed.
- So the budget's assumption of 4 free P-units does not hold on this machine today. **Whether the mix meets 62 µs on
  a free machine is not shown by this spike.** Rerun `pneu-bench cost 4` when nothing else is running.

**Where a crane's step goes** (`pneu-bench micro`): a pass over its 54 elements costs 6.6 µs, and a step averages
4.1 passes plus LU.
- **The 14 short hoses are 49 % (230 ns each).** That is the Haaland-Darcy law solved for Re to 1e-13, 3 to 7 Newton
  iterations, each with a `log10`.
- The trailer line is 16 % (1.1 µs).
- The chambers are 15 %; the 13 volumes 9 %.

**Changes made during the spike** (each leaves every criterion's output the same, to the 15th digit of one pressure):
- **The line's end solve** was 4.1 µs. Each of its outer Newton steps had re-solved the pipe's Re (27–42 inner
  iterations). Written in the law's explicit inverse (`PipeLaw::drop2`: given the inner pressure, the wave gives the
  flow and the needed `p₁² − p₂²` is closed form), it takes 1.1 µs.
- **Stamp keys** on the stateful elements, and an **exact idempotent commit**: a volume or chamber whose last commit
  at the same `(p, dt)` changed nothing skips the work. These took a latent crane from 3.6 to 1.1 µs a step.

## Departures from the design (same physics)

1. **The gas spaces store the mass change, cancellation-free.** `d = m − m₀` comes from
   `c(p) = m₀·[α(p−p₀) + γp₀ΔV/(γ−1)] + hAΔt·[(V₁(p−p₀) + p₀ΔV)/R + (V₀p₀/R − m₀T_amb)]`, rather than from `m(p)`.
   It is the reference's closed form algebraically; the branch test is `c < 0`. At rest, `d` is below half an ulp of
   `m₀`, so `m₀ + d == m₀` bit for bit. That is the true fixed point the core's bit-exact latency needs. The Python
   mirror compared at 1e-11 relative.
2. **The pushrod's inner Newton iteration does not take a step below 1e-13 m,** the core's own rule. A settled stroke
   is then a fixed point.
3. **The line's end is solved in its explicit inverse** (above). It is the same equation and the same root to 1e-13.
4. **The dryer's purge is set by the host from the governor's unloader** (`set_purging`), as in the reference. A
   governor pilot line in air is a later refinement.
5. **Not built** (not needed by the criteria): moisture (§1.6), `PneumaticCylinder`, `PneumaticMotor`, the directional
   valve and the glad hand. The `DoubleCheckValve` is unit-tested but not in the rig: the rig follows the reference.

## Adoption recipe for the real core

1. **Core:** take the three additions above as they are: `Domain::Pneumatic`, `stamp::asymmetric_branch` and
   `kn_units::SonicConductance`. Nothing else in `kn-net-core` changed. The ports, substeps, latency and stores are
   used as they are.
2. **Flow tolerance: choose 1e-12 kg/s over the design's 1e-10.** Every criterion then passes, 5b included, for +11 %
   Newton work (+2 % while applying). Or keep 1e-10 and drop 5b: the measured drift is entirely the stopping rule's,
   at 2.8e-13.
3. **New crate `kn-net-pneumatic`:** port the spike crate as it is. Then:
   - remove the `mutant-*` features (or keep them as test-only gates);
   - add `foo/tests.rs` per module;
   - add property tests (Jacobians at random states, the fixed points) and fuzzing;
   - add golden traces from `pneu-bench` (the FMVSS timings above, to the step).
   - Keep the stamp keys and the idempotent commits: they are exact, and latency depends on them for cost.
4. **The hub brake row:** `HubBrake::row_bound` becomes the bound of the wheel hinge's friction row in the physics
   core. It is wired by `kn-couple-machines`, read at each commit.
5. **Cost, next levers by size:**
   - **(a) Hoses as ISO 6358 conductances** (ISO 6358-3 series composition) instead of Darcy–Weisbach. This would cut
     about 40 % of a braking crane's pass, but it is a physics choice: it must be revalidated against the timings
     above.
   - **(b) Retime the fleet on an idle machine** before deciding anything about the 62 µs budget.
   - **(c) A 60 Hz pneumatic step for distant trucks** (the design's LOD1).
   - **(d) Fewer `log10`s in the Re solve:** one fixed-point pass, and an explicit Swamee–Jain start.
6. **Gates to keep in CI:**
   - the three latency gates (bit for bit at every step, check on, 0 misses);
   - the thread-count hash;
   - the sealed mass audit traced to its residuals;
   - the 0.5 mL slam with 0 substeps.
