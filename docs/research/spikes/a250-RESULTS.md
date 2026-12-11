# Spike A-250 on Apple M4

**Miss.** The best complete 1,200-step means were **0.358904 ms on one thread** and **0.357501 ms in a ten-thread pool**. Four steps take 1.436 and 1.430 ms. Even the faster run exceeds the 0.25 ms budget by 43%. This result is specific to a machine with many loaded wheels.

| Run | One thread, mean (worst) ms | Ten threads, mean (worst) ms |
|---|---:|---:|
| First | [0.362955 (0.767)](bench/a250-1.log) | [0.931186 (20.949)](bench/a250-10.log) |
| Repeat | [0.358904 (0.556)](bench/repeat-1.log) | [0.357501 (0.782)](bench/repeat-10.log) |

The first ten-thread process recorded 1,275 involuntary context switches and took 1.20 s elapsed for 0.88 s of user CPU time. Both repeats launched at a one-minute load of 3.56 and used 0.44 s user CPU in 0.45 s elapsed. There is no evidence of a parallel speedup. Peak benchmark RSS across the final runs was 5,128,192 bytes (4.89 MiB).

### Profile of the repeats in ms per step

| Phase | 1 thread | 10 threads |
|---|---:|---:|
| Detection, drives and islands | .02395 | .02388 |
| Held forces, RK4 free motion and Ω | .15014 | .14936 |
| Row preparation, masses and blocks | .05141 | .05120 |
| Warm start | .00389 | .00388 |
| Biased sweep | .03357 | .03340 |
| Positions and projection | .02063 | .02053 |
| Relaxing sweep | .03590 | .03591 |
| Momentum, velocity sync and store | .03396 | .03390 |
| Write-back | .00535 | .00531 |
| **Wall time** | **.35890** | **.35750** |

Included in those phases, detection of contacts took .02058 / .02049 ms, loop assembly .00917 / .00907, contact sweeps .05203 / .05196 and loop velocity solves .01324 / .01315. Small differences in totals come from timing overhead and rounding.

**Largest remaining opportunity.** Specialise the repeated articulated-body passes for the 128 axisymmetric wheel leaves. Analytically eliminate each axial spin from the inertia passed up to its axle while retaining its scalar spin state, contact torque, transverse inertia and gyroscopic reaction. Free motion plus momentum processing takes .184 ms on one thread. At equal cost per body the wheels account for .094 ms. Halving that share would save **about .047 ms** and leave .312 ms per step. This is an untested estimate and could be optimistic because the wheel hinges already use specialised kernels. This change alone looks unlikely to close the .109 ms gap. No further kernel was built.

## Accuracy

- All six closing pins stayed within **9.806 × 10⁻⁹ m**. Peak energy above each hold baseline was **0 J** with net changes of −17,430 J and −1,314 J. An initial empty contact cache produced a 6.335 J rise. The final scene initializes the normal impulse estimate on each of 256 rim points to one step of its share of unsprung weight. The suspension starts at zero deflection. The first step still detects and solves all contacts, and no startup samples are discarded.
- The crane and load have a combined mass of 143,016 kg. All 256 rim points were present for all 1,200 steps with positive total ground force. Maximum penetration was 0.0902 mm. Final normal load was 99.668% of weight. Travel was 2.642 m and final slew was 0.12535 rad. The largest final slider tracking error was 27.1 mm. With compliant drives the tip was still 0.6287 m from its target and moving at 0.863 m/s in world space.
- All 128 wheels qualified for the spin exemption. Exactly 1,200 RK4 microsteps ran. Both runs at both thread counts gave final hash `d2a57504a644c987` and trajectory digest `58f5c7a2c43160b1`.
- All S3 cases passed with identical final hashes in the [one-thread log](bench/s3-1.log) and [ten-thread log](bench/s3-10.log).

| S3 case | Response or maximum error | 1 / 10 threads, ms | Hash |
|---|---|---:|---|
| Pendulum | 2.010311 s, 0.0212% error | .0012 / .0023 | `0235898ae31c7378` |
| Gears | 270.0000 N·m, 0.000000% error | .0074 / .0131 | `a2d11c546e019c71` |
| Whipping chain | 0.001044% energy rise, 8.882 × 10⁻¹⁶ m gap | .0936 / .1046 | `b8a0d3de1bac443d` |
| 10,000:1 | 0 J gain, zero gap | .0565 / .0559 | `1a03e8542f637368` |
| Swinging 10,000:1, extra | 0% gain, 4.578 × 10⁻¹⁶ m gap | .0550 / .0548 | `f77ea2e83247e349` |
| Stack | 8.2 mm drift, below 10 mm | .0188 / .0183 | `e8e397b38f6ea980` |

## Machine

S2-250 is a pick-and-carry crane on a modular transporter. One floating tree connects all 250 dynamic bodies. The plane is the only fixed body. The machine starts rolling at 0.5 m/s with matching wheel spin and coasts through the lift.

- The carrier is a 22 × 0.10 × 3.6 m steel deck. Its 16 axle lines are spaced 1.35 m apart. Each line has two independently suspended bogies. Each bogie has a vertical strut, a steering knuckle, a rocking axle and four independently turning wheels. That gives 224 moving parts plus the deck. Struts use 1.2 MN/m springs with 70 kN·s/m damping. Steering servos hold straight ahead.
- The 128 smooth wheels are uniform cylinders of radius 0.42 m, width 0.24 m and mass 130 kg. Both rim edges can contact the ground at y = 0. Only wheels have collision geometry. Gravity is 9.81 m/s² and the Coulomb friction coefficient is 0.8.
- One counterweighted upper slews on a vertical bearing. Three solid 3 × 0.4 × 0.4 m steel boom sections start at elevations of 70°, 55° and 40°. Each knuckle uses twin cylinders. Each of the six loops has a pinned barrel, a sliding rod and a closing rod pin. Both pieces are 1 m long with radii 0.10 and 0.05 m. Each slider uses 10⁷ N/m and 10⁵ N·s/m.
- Seven 0.45 m links on ball joints suspend a steel hook block and a 5,000 kg cubic load. Steel parts use 7,850 kg/m³. All boxes and cylinders use their uniform inertias. This is a rigid-link approximation to taut reeving. It omits slack rope, sheaves, fluid networks, tire deformation, self-collision, welds, sleeping and rendering.

## Method

The 1,200 steps at 240 Hz start with a 2 s hold. Over the next 2 s all six pin separations are commanded from 1.20 to 1.26 m and the slew target advances from 0 to 0.12 rad. The last hold lasts 1 s. Tip error compares the real tip to rigid target geometry in the moving deck frame, including slew error. The pin offsets (±0.6, −0.6) m in each initial section frame give a relative angle increment of asin(1.05² − 1) per joint.

Each timed world step includes detection, island setup, integration, constraints and write-back. Target changes, diagnostics and hashes are outside the timer. The solver uses f64, one substep, adaptive RK4, specialised hinge and slider kernels, Ω batching, dense direct loop blocks with position projection, one biased and one relaxing sweep, and 60 Hz soft contacts at damping ratio 4. The wheelspin exemption retains gyroscopic reaction and uses current cylinder support and a Coulomb disk. No extra relaxation sweeps run. The starting wheel speed of 1.19 rad/s is already below the ordinary turn threshold.

The ten-thread pool processes the same single serial island. Branch splitting is off. Hashes cover poses, velocities, reduced coordinates and rates, and joint, coupling and contact impulses. The trajectory digest combines every step's full-state hash. Hold gain measures the largest increase in kinetic, gravitational and drive spring energy above the start of each hold.

## Reproduction

From this crate run `./bench.sh build` then `./measure.sh` and `./repeat.sh`. The scripts check one-minute load before each launch, strictly below 6 for builds and single-thread runs and below 4 for ten threads. They run one process at a time in silent mode. The release build uses one job, nice 10, thin LTO and one codegen unit. The measurements use the same binary and assert the accuracy gates and matching hashes.
