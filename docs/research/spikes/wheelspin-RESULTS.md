# Spike W — spinning wheels in reduced coordinates

**S1-slip fell from 11.813 to 1.139 ms per step on one thread (10.37× faster).** The final run needed one RK4 step per tick even with a wheel at 1,346.5 rad/s. The measured speed agreed with the integrated driven-wheel traction to **0.0000089%**. The timing win comes from the cyclic hinge rule. The accuracy win requires the contact changes too.

| S1-slip experiment, one thread | Mean ms | p99 ms | Free + Ω ms | RK4 calls per tick | Traction error |
|---|---:|---:|---:|---:|---:|
| [R with current support](bench/before.txt) | 11.813 | 21.770 | 11.029 | 50.04 | 11.6354% |
| [Cyclic hinge and gyro guard](bench/turn.txt) | 1.092 | 1.551 | 0.295 | 1 | 11.6432% |
| [Plus disk, fixed 4 + 1](bench/first.txt) | 1.053 | 1.162 | 0.288 | 1 | 0.0000060% |
| [Plus bounded relaxation, selected](bench/w-1t.txt) | **1.139** | 3.664 | 0.299 | 1 | **0.0000089%** |

Each row is one complete development run. Timing noise matters at the hundredth of a millisecond. The selected version cuts peak undriven wheel slip from 5.94 to 0.431 mm/s versus the fixed disk run, at a higher p99. [Eight biased plus three relaxation sweeps](bench/sweeps.txt) cost 1.625 ms and still left 1.01 mm/s. The final version refreshes held moments for repeated substeps and checks the integration return value. Original R and the first timing experiment used the original material anchors for diagnostics. All four solves use current support for their rows.

## Accuracy and limits

- **S1** took 1.114 ms. The train reached 0.503905288 m/s versus 0.503905266 from `4τT / (r (M + Σ I/r²))`, about 0.0000044% error. Rest load balanced to the displayed precision. Maximum penetration was 35.6 µm.
- **S1-slip** reached 0.878246871 m/s. The sum of the four driven wheels’ longitudinal impulses divided by 352,500 kg (total translating mass plus only the 284 undriven wheels’ rolling inertia) predicts 0.878246949 m/s. The front pair slid, the rear pair finished at 0.017 mm/s longitudinal slip, and undriven slip finished at 0.00167 mm/s. Maximum friction ratio was 1.000000, penetration 39 µm, hitch gap 5.7e-14 m.
- **Limit of the result.** The traction check tests momentum balance. W is 0.65% slower in physical speed than M2’s 0.884013 m/s. W does not solve every contact to M2’s tolerance. In particular, the worst deviation of the friction ratio from one at a driven point classified as sliding by the 0.1 mm/s threshold was 0.845. Small residual slip can trip that threshold inside the disk. No claim of exact sliding complementarity or a general pile fix follows from the speed check.
- **S1-drop** took 1.307 ms. Speed was 0.100781 m/s at 2 s, equal to the analytical result at printed precision. Peak penetration was 1.476 mm, settling to 34 µm. One step exceeded 1 mm/s of closing speed. Peak penetration and mean cost were higher than R with support enabled.
- **Free gyro** used a 10 kg, 0.15 m radius disc spinning at 400 rad/s, two 0.5 kg gimbals, 0.025 m lever and 0.1 rad initial elevation, without a prescribed precession or damping. From rest in yaw over 2 s it precessed at 0.054500410 rad/s against `m g ℓ / (I_s ω) = 0.054500000` (0.00075%). No sampled energy exceeded the initial value. Maximum fractional loss was 2.97e-9. It used 960 RK4 steps versus [15,840 with the full turn rule](bench/gyro-full.txt). The fast-spin prediction is a secular rate, not the instantaneous nutation velocity.
- **Stopped hinge** started at 400 rad/s with ±2 rad limits. Peak overshoot was 6.67e-11 rad against 0.05 allowed, with zero final speed. The hinge still subdivided (136 RK4 steps over 60 ticks).
- **Fast rolling** started at 180 m/s and 400 rad/s with a freely carried axle. Both edges carried load throughout 240 steps. The support midpoint matched the downward radial projection computed independently from the carrier axis to 6.89e-15 m. Maximum tangential slip was 0.1701 mm/s and accumulated phase error 2.84e-8 rad. The initial check assumed a perfectly level axle and a 1 µm/s slip threshold. The carrier tilted slightly, so the final check measures geometry in its actual plane and applies the same 1 mm/s rolling criterion as the train. The tighter slip threshold was not met.
- **S3** passed all six cases including the extra swinging 10,000:1 test. Pendulum error was 0.0212%, locked output torque 270 N·m, whipping-chain energy gain 0.001044%, both mass-ratio gaps zero and stack drift 7.3 mm.

## Determinism and cost

All **12 final full-state hashes matched bit for bit** across [one thread](bench/w-1t.txt) and [ten threads](bench/w-10t.txt), including S1, slip, drop, all six S3 cases, gyro, stop and fast rolling. The inherited hash covers poses, velocities, reduced coordinates and rates, joint, coupling and contact impulses. S1-slip was `42c64df396a5994b`. The load readings at launch were 5.37 and 3.95. Peak resident memory was under 12 MB for each run and under 310 MB for the measured builds.

The ten-thread slip run took 2.022 ms mean, 10.968 ms p99 and 48.529 ms worst. This is a single sample with a large timing tail. The train remains a single serial island in either pool. No parallel speedup is claimed, and the hash comparison does not exercise a multi-island workload.

## Diagnosis

The baseline was a fresh copy of [Spike R](../reduced/RESULTS.md#spike-ms-extra-scenes-added-for-the-spike-m2-comparison) with smooth cylinder support enabled and a counter in the RK4 loop. S1-slip is a single tree of 72 wagons and 288 wheels, four driven at 4,500 N·m each, 2,400 steps at 240 Hz. All runs use the same scene, f64, Ω batching, centroid rooting, one physics substep and 60 Hz soft contacts. Times cover the world step including contact detection and write-back. Scene diagnostics run outside the timer.

The [baseline trace](bench/before.txt) reproduces R's final hash and 11.6354% traction error. Free motion plus Ω took 11.029 of 11.813 ms (93%). The 0.05 rad turn rule ran **120,093 RK4 microsteps** over 2,400 steps, averaging 50.04, each with four whole-tree ABA evaluations. The fastest wheel reached 949 rad/s. The earlier estimate of 36 microsteps at 440 rad/s describes one speed, not the run average.

## Three changes

1. **Limit the motion the parent sees.** [Tree integration](src/tree.rs) excludes only an unlimited leaf hinge with its centre of mass on a principal rotation axis, equal transverse moments and no spring, PD or drive damping. The [island](src/solver.rs) also excludes loop and coupling participants. Only noncolliding links and smooth, coaxial ground cylinders qualify here. Constant motor torque is allowed. Geometry tests tolerate 1e-13 of frame roundoff. Rebuild child counts after rerooting. Classify after copying drives each step.

   The spin angle is cyclic. Rotating the inertia about this axis leaves it invariant, and the centre does not orbit the axle. Integrate the complete unwrapped angle and speed at all four stages, including drive, friction moment and gyroscopic reaction. Only the step-size calculation changes. This is exact for the phase of a constant-acceleration shaft, with normal RK4 error for coupled motion.

   For a moving carrier, estimate the fast nutation rate by
   `ν = I_s (|q̇| + time_left |q̈|) / (I_t + I_parent,min / child_count)`.
   The gyroscopic torque per transverse angular speed is the spin angular momentum. Every rotor contributes its own transverse inertia. Dividing the parent's smallest principal moment among all its children avoids counting the same resistance repeatedly. A stationary mount has no transverse mode. Restrict each RK4 step to 1.2/ν before the inherited final-step merge (at most 1.8/ν). Classical RK4 has `|R(ix)|² = 1 − x⁶/72 + x⁸/576`, stable up to √8. This guards the fast linear rotor mode, with margin. It is not a proof for arbitrary nonlinear forcing or speeds beyond the inherited 256-microstep cap. All other turn, root and stiffness limits remain.
2. **Use the current support and a friction disk.** [Cylinder geometry](src/contact.rs) projects down normal to the axle, offsets each rim centre by the radius and preserves the two edge IDs. Use the same support for separation, Jacobians, held moments at substep start, and final penetration and slip readouts. The ground force moment is fixed in world axes during free motion. Evaluate material velocity there as `v + ω × r`. R's two independent tangent clamps allowed √2 times the friction limit. For wheel-ground points only, update the two impulses together with `project_disk(λ − m v_t, μ λ_n)`, where m is the smaller tangent effective mass. A common scalar makes sliding friction oppose slip at a fixed point. Zero projected change inside the disk implies zero slip. This correction addresses the traction failure independently of step splitting.
3. **Bound the transient rolling error.** Retain four biased sweeps and one relaxation sweep. Allow up to 24 additional relaxation sweeps when the largest wheel tangent impulse update divided by the common mass is at least 5e-6 m/s. Decisions follow the fixed island row order. This is an update test, not a guarantee of a global residual. The worst transients can reach the cap. The benchmark measures the residuals separately. Other contact types retain R's solver.

## Port to the game core

Inspected the real core at `8281294` read-only. No production timings are inferred.

- In `kn-articulation/src/tree.rs` tighten `Link::spins_on_its_axis` to require a free hinge with no stops, spring or angle-dependent actuation. Combine with the current leaf mask and reject phase-sensitive attachments. In `rk4.rs::step_length` retain the wobble bound for qualified rotors, even when the carrier starts at rest. The existing hinge exception omits that bound.
- In `kn-physics/src/world/step.rs` change `read_bodies` to distinguish phase-sensitive reads per **side**. A certified smooth round side whose centre of curvature lies on the axle can be exempt. A round flag alone is insufficient. An off-axis centre, flat feature, tread lug, rope, loop or other phase-dependent row vetoes the exemption. Use this same classification in `turning` and split profiling. With a single base substep at 240 Hz the world rule uses 0.25 rad (60 rad/s) and RK4 uses 0.05 rad (12 rad/s nominal before tail merging). Changing RK4 alone leaves world splitting active on loaded wheels.
- Reuse the real core's existing `kn-constraint/src/view.rs` round centre reconstruction. Audit held forces, warm starts, tangent levers, and diagnostic velocities for the same convention. Never subtract the spin from contact velocity. Replace separate tangent clamps in `solve.rs` for these contacts and check convergence on transients. Keep normal impacts and carrier motion in the step decision. Validate both axle slip and gyro/stop regressions in production before enabling.

## Reproduction and sources

Build only this package with the installed Rust toolchain, one build job and low priority. Set Cargo and rustup homes to the installed toolchain directories. From this folder run

```sh
export CARGO_HOME="$HOME/.cargo" RUSTUP_HOME="$HOME/.rustup" CARGO_BUILD_JOBS=1 KINETIC_SILENT=1
./waitload.sh 6 nice -n 10 "$CARGO_HOME/bin/cargo" build --release
./bench.sh
```

[Acceptance script](bench.sh) runs one process at a time and compares 12 hashes. [Ablations](bench_extras.sh) are optional. [Load check](waitload.sh) reads the one-minute value from uptime before each process, strictly below 6 for builds and one thread or below 4 for ten threads. No audio. No third-party source added.

References include the [shared specification](../SPEC.md), [M2 comparison](../maximal2/RESULTS.md#the-three-options), [round-nine review, finding 5](../../review-round9.md), [University Physics §11.4 on gyroscope precession](https://openstax.org/books/university-physics-volume-1/pages/11-4-precession-of-a-gyroscope), and [non-smooth contact dynamics, §2](https://www.mdpi.com/2075-4442/7/7/59). The step bound and the stability polynomial above are derived here.
