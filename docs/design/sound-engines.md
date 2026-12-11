# Sound: engines from the simulation

How a piston engine's sound is made from `kn-engine`'s own state (`kn-sound-engine`; plan sections 21.2a and 22.1).
See [`sound.md`](sound.md) for the master architecture, rates, budgets, crates and open questions, and
[`machines-engines.md`](machines-engines.md) for the engine model whose state drives everything here.

**Clean-room rule:** every model below is from published combustion, duct-acoustics and DSP literature (Heywood,
Munjal, Smith, Priede, Draper, Levine & Schwinger, Serra & Smith). Nothing comes from any other game.

---

## 1. Why the first game's engines sounded fake, and what replaces it

A real engine's sound is a train of pressure pulses, one per cylinder firing, shaped by the pipes they travel through,
added to combustion noise radiated by the block, mechanical ticks and whines, and the turbocharger. What the ear hears
as "a diesel under load" is the pulse amplitude rising, the governor pulling the pitch down and back, the exhaust's
resonances colouring each pulse, the turbo whistle arriving seconds later, and cycle-to-cycle irregularity. The first
game approximated the result (harmonic stacks and loops) instead of the cause, so load, pipes, temperature and faults
did not change it the way they change a real engine.

**The replacement is a source-filter model driven by the simulation:**

| Layer | Source (from `kn-engine`) | Filter (from the placed parts) | Radiates from |
| --- | --- | --- | --- |
| Exhaust | Per-cylinder blowdown pulse at its true crank angle, amplitude from cylinder pressure at exhaust valve opening | Digital waveguide of runners, collector, turbine, aftertreatment, silencers and tailpipe | Tailpipe outlet (and any leak point) |
| Intake | Per-cylinder suction pulse at intake valve events; throttle jet | Waveguide of runners, plenum, air box, filter and snorkel | Intake mouth |
| Combustion | Cylinder pressure rise rate per cycle; knock | Priede block structural attenuation and block modes | Engine block surfaces |
| Mechanical | Valve seating, injector, piston slap, timing gears, accessories, fan | Block and accessory modal banks; fan laws | Block, front of engine, fan |
| Turbocharger | Shaft speed, flow, pressure ratio, surge state | Compressor and turbine housing filters | Turbo, intake |

Synthesis carries everything that depends on state. Recordings, if any are shipped, add only per-cycle micro-texture
(§5). There is never a loop pitched to engine speed.

---

## 2. Inputs and the crank clock

### 2.1 Inputs per engine (from `machines.md` §2.4, `machines-engines.md` §3.4 and §4)

| Field | Rate | Used for |
| --- | --- | --- |
| `θ_crank`, `ω_crank` | 240 Hz | Crank clock and phase lock (§2.2) |
| `IMEP_k[16]`, `w_k[16]` | 240 Hz | Per-cylinder pulse amplitude; misfire and deactivation (`w_k = 0`) |
| `p_max`, injection angle, peak `dp/dθ` per cycle | per cycle | Blowdown pressure (§3.1), combustion noise (§3.4) |
| `λ`, manifold pressure `p_m`, throttle fraction | 240 Hz | Intake pulse amplitude, throttle hiss, overrun character |
| `ExhaustState` (`ṁ_exh, T_exit, v_exit, Δp_pulse`) and manifold temperature | 240 Hz | Gas temperature (sound speed) and mean flow in each pipe segment |
| `ω_tc`, `surge_amp`, surge frequency, wastegate and blow-off flows | 240 Hz | Turbocharger (§3.6) |
| Knock intensity per cylinder (Douaud–Eyzat integral) | per cycle | Knock ring (§3.4) |
| Fan speed and viscous-clutch slip, belt slip, governor state, starter engaged | 240 Hz | Accessories (§3.5) |
| Wear states (tappet clearance, ring wear, bearing spall) | 1 Hz | Mechanical noise levels |

Fields not yet in `machines.md` §2.4 (`w_k`, injection angle, `dp/dθ` peak, surge frequency, wastegate and blow-off
flows, fan and belt slip) are requested of `kn-engine` when sound is implemented ([`sound.md`](sound.md) §5).

**Cyclic variability.** Real engines vary cycle to cycle (coefficient of variation of IMEP of about 1–3 % at load,
rising at idle, lean mixtures, high EGR and when cold; Heywood §9.4). This is physics, so it belongs in `kn-engine`
(seeded, deterministic), where it also moves the mounts. Until `kn-engine` carries it, `kn-sound-engine` applies
Heywood's published COV as a function of `λ`, load and coolant temperature with its own counter-based random stream,
documented as a stated model, never as free "humanising" noise.

### 2.2 The audio crank clock, phase-locked to the simulation

The audio thread needs a crank angle at every sample; the simulation gives one at 240 Hz. The director interpolates
`ω` between steps (cubic Hermite on `θ` with `ω` as slopes, so angle and speed are continuous), and the render thread
integrates its own angle `θ_a` per sample. A soft phase-locked loop pulls `θ_a` toward the simulation's `θ_crank`
(shifted by the fixed output latency) with a time constant of 50 ms and a correction capped at 2 % of `ω`, so:
- every firing, valve event and misfire lands on the cylinder the simulation fired, within 0.5° at idle and 3° at
  6,000 rpm, so the sound matches the cutaway view and mount rocking;
- speed changes (a governor dip, a stall, a rev) are heard without zipper or step;
- at `ω < 5 rad/s` the clock holds and pulses stop; at a stall, the last compression strokes are heard as the crank
  rocks back (the simulation's `θ_crank` oscillation is followed directly).

Firing angles come from the engine's layout and firing order (`machines-engines.md` §2.1): cylinder `k` fires at
`θ_k = θ_crank − φ_k`, with `φ_k` from the crank throw phasing, including uneven-firing layouts (a 90° V-twin, a
crossplane V8), which give their characteristic rhythm without special cases.

---

## 3. Sources

### 3.1 Exhaust blowdown pulse

At exhaust valve opening (EVO, typically 40–60° before bottom dead centre), cylinder gas at pressure `p_EVO` rushes
into the runner. The pulse's amplitude and length set the engine's bark.

- **Cylinder pressure at EVO:** polytropic expansion from the peak, using the exact slider-crank volume (Heywood
  eq. 2.4):
  ```text
  V(θ)   = V_c + (π B²/4) · (L_rod + r − r cos θ − sqrt(L_rod² − r² sin² θ))
  p_EVO  = p_max · (V(θ_pmax) / V(θ_EVO))^n,     n ≈ 1.30 (Heywood §14.4)
  ```
  For a cylinder that did not fire (`w_k = 0`), `p_EVO` follows motored compression and expansion (≈ the manifold
  pressure), so a misfire is a missing beat, exactly as heard on a real engine.
- **Valve flow:** the volume velocity injected at the runner's valve end follows compressible flow through the valve
  curtain area `A_v(θ) = π d_v L_v(θ)` (Heywood App. C, choked when `p_cyl/p_exh > 1.89` for `γ = 1.35`), with the lift
  `L_v(θ)` a smooth cam profile from the engine's valve timing. Pressure equalisation is integrated in angle with the
  cylinder volume, giving the pulse shape `u_k(θ)` once per firing at the cycle's state.
- **Band-limiting:** the shape is sampled in time from the angle domain. When its rise time falls below 3 samples
  (very high speed, small engines), it is low-passed with a fixed band-limited kernel (Välimäki & Huovilainen 2007), so
  no aliasing reaches the waveguide.

### 3.2 Intake pulses and the throttle

At intake valve opening the cylinder draws charge; the intake runner sees a suction pulse whose amplitude follows the
manifold pressure `p_m` and the volumetric flow per cylinder. Turbocharged engines have the compressor in this path,
which strongly attenuates intake pulses at the mouth. A part-open throttle at high manifold vacuum makes a choked jet,
heard as throttle hiss on the overrun, scaled by Lighthill's jet power law (§3.6 below and `sound-machines.md` §3.3).

### 3.3 The waveguides, built from the placed parts

The intake and exhaust are one-dimensional acoustic networks compiled at load from the parts the player placed
(`exhaust_manifold`, pipes, `turbocharger`, `aftertreatment`, `silencer`, `exhaust_pipe`, air box, filter, snorkel;
`machines-engines.md` §1). Each segment's length and diameter come from the part's parameters and the routed spline.

| Element | Discrete model | Source |
| --- | --- | --- |
| Pipe segment | Bidirectional fractional delay line (third-order Lagrange or Thiran all-pass), delay `L/(c ± u)` with the mean flow `u`; viscothermal loss as a low-order `√f` loss filter per segment | Smith 2010 (PASP); Välimäki 1995; Keefe 1984 |
| Area change, collector, branch | Kelly–Lochbaum scattering junction from the area ratio, lossless and passive | Smith 2010; Kelly & Lochbaum 1962 |
| Expansion chamber, reactive silencer | Area steps plus chamber segments as above; perforates as frequency-dependent shunt impedance | Munjal 2014, ch. 3–8 |
| Helmholtz resonator (plenum, air box, side branch) | Lumped mass–spring element at a junction: `f_H = (c/2π) · sqrt(A_n / (V · L_eff))` with `L_eff = L_n + 1.7 a` | Kinsler et al. 2000, §10.8; Munjal 2014 |
| Absorptive silencer, DPF, catalyst | Frequency-dependent loss and flow resistance (Darcy term from `machines-engines.md` §4) as a minimum-phase filter fitted to the published transmission-loss shape of the element type | Munjal 2014; Selamet et al. 2005 |
| Turbine | Junction whose transmission falls with expansion ratio (pulse energy extracted) plus the housing volume as a Helmholtz element | Watson & Janota 1982, ch. 4 |
| Open end | Reflection filter fitted to the Levine–Schwinger unflanged-pipe solution (end correction `0.6133 a`, `|R|` falling with `ka`); radiated pressure from the transmitted volume velocity, `p(r, t) = ρ Q̇(t − r/c) / (4πr)` | Levine & Schwinger 1948; Smith 2010 |

- **Sound speed follows the gas.** Each segment uses `c = sqrt(γ R T)` at its gas temperature, interpolated from the
  manifold temperature to `T_exit`. A cold engine's resonances sit lower and climb as the pipes warm; a hot exhaust
  (≈ 800 K, `c ≈ 560 m/s`) puts them well above an intake's. Delay changes are slewed so they never click.
- **Large pulses steepen.** In a long straight pipe, high-amplitude pulses steepen toward weak shocks (Blackstock
  1962), which gives a straight pipe its crack. Each forward wave's local speed is `c + ((γ+1)/2) u'` for its acoustic
  particle velocity `u'`, applied as an amplitude-dependent fractional delay on segments where the pulse amplitude
  exceeds 2 kPa; through a silencer it is negligible and switched off.
- **Identical runners share a waveguide.** Cylinders whose runners have the same length and diameter at the same
  junction feed one runner with summed pulses (exact for a linear system), so a V16's cost is far below 16 runners.
- **Stability.** Junctions are passive (reflections `≤ 1`), losses are non-negative and parameters are slewed, so the
  network cannot ring up or blow up under any build (Smith 2010, "passivity").
- **What the player builds is what they hear.** Remove the silencer and the tailpipe gets loud and raspy; add a long
  intake snorkel and its quarter-wave resonance shows up; crack the manifold (damage) and a leak becomes a second
  radiating outlet before the turbo, a sharp tick at each firing.

### 3.4 Combustion noise through the block, and knock

- **Diesel combustion noise:** the rapid pressure rise of premixed burning excites the block. The radiated sound is the
  cylinder pressure spectrum minus the block's structural attenuation (Austen & Priede 1958; Priede 1980). Each firing
  gets a short excitation whose spectrum follows the simulated peak rate of pressure rise `dp/dθ` (from the Wiebe
  combustion of `machines-engines.md` §3), passed through a structural attenuation curve scaled by block size (Priede's
  published curves) and a bank of 20–40 block modes from the block's dimensions. The result is right without tuning:
  a cold diesel at idle clatters (long ignition delay, large premixed spike); the same engine warm and loaded is
  smoother; a common-rail pilot injection softens it.
- **Spark knock:** when `kn-engine`'s Douaud–Eyzat integral fires knock in a cylinder, the end-gas pressure oscillates
  at the chamber's first circumferential acoustic mode, `f ≈ 1.84 c / (π B)` (Draper 1938), typically 5–8 kHz,
  decaying over a few milliseconds; heard as pinging under load with low-octane fuel.

### 3.5 Mechanical noise and accessories

All are events or orders from simulated state, through modal banks of the block or accessory:
- **Valve train:** seating impacts at each intake and exhaust valve closing, amplitude rising with closing velocity
  (`∝ ω` for a fixed cam) and with the tappet clearance wear state (a worn valve train ticks loudly; hydraulic
  lifters are quiet until starved of oil).
- **Injectors and pumps:** a solenoid tick per common-rail injection event; a mechanical in-line or rotary pump's
  plunger strokes at its own order.
- **Piston slap:** at each top dead centre the side thrust reverses; amplitude grows with piston clearance (wear, a
  cold engine) and cylinder pressure.
- **Timing gears and chains:** mesh order = crank-gear teeth × crank speed; chordal action for chains
  (`sound-machines.md` §5).
- **Accessories:** alternator whine at pole pairs × its speed, rising with its current; power-steering pump vane order
  rising with steering pressure; air-conditioning compressor clutch click; belt squeal when the simulated belt slips.
- **Fans:** blade-passing tone `N_b · Ω / 2π` plus broadband noise scaling with tip speed to the fifth to sixth power
  (fan laws; Wright 1976). A viscous fan clutch engaging on a hot day gives the familiar truck roar, straight from the
  simulated clutch slip.
- **Starter and cranking:** the solenoid's clunk (event), pinion engagement, starter gear whine, and the cranking
  rhythm of compression strokes from the simulated crank speed ripple, so a weak battery's slow, uneven cranking is
  heard as it is.
- **Cooling:** after shutdown, the exhaust and manifold tick as they contract, at a rate following the simulated
  cooling rate `|dT/dt|` of those parts.

### 3.6 Turbocharger

| Component | Model | Inputs |
| --- | --- | --- |
| Shaft order (imbalance) | Tone at `ω_tc / 2π`, level `∝ ω_tc²`, rising with bearing wear | `ω_tc`, wear |
| Blade passing | Tone at `N_blades · ω_tc / 2π`, dropped when above 20 kHz (small automotive turbos), audible on large slow genset turbos | `ω_tc`, blade count from the part |
| Compressor broadband ("whoosh") | Band-pass noise scaled with corrected mass flow and pressure ratio | Compressor map state |
| Surge | Low-frequency flutter at the simulated surge frequency and amplitude | `surge_amp`, surge frequency |
| Blow-off or diverter valve | Choked jet hiss, Lighthill power `∝ ρ U⁸ D² / c⁵` with Strouhal peak `f ≈ 0.2 U/D` | Valve flow and pressure ratio |
| Wastegate | Flap rattle at low flow; flow noise when open | Wastegate position and flow |

The genset load step's slow rising whistle is the simulated `ω_tc` catching up after the governor opens the rack.

---

## 4. Worked cases (what the listener hears, and the cause)

| Event | Heard | Cause in the simulation |
| --- | --- | --- |
| **250 kVA diesel genset, 0 → 60 % block load** | A deeper, harder note at once; the pitch sags about 5–8 % and recovers within 3–5 s; a thump through the ground; the turbo whistle rises over 1–3 s; the bark softens slightly as boost arrives | IMEP jumps, raising `p_EVO`; governor droop and recovery (ISO 8528-5 class) move `ω`; mount kick; `ω_tc` lags; smoke limiter holds `λ` until boost builds (the same cause as the black puff, `PLAN.md` §21.2a) |
| **Excavator dig cycle** | Engine lugs as the bucket bites, hydraulic pump note rises with pressure, relief squeals at the end of a curl, engine recovers on the swing | Pump torque loads the engine through the drive; pump pressure and relief flow from `kn-net-fluid` (`sound-machines.md` §2) |
| **Petrol car, free rev and overrun** | Sharp rise with intake roar at wide throttle; on lift-off, the note thins and the intake hisses; pops if the engine's post-combustion is modelled | Throttle opens: `p_m` near ambient, large intake pulses; closed throttle: high vacuum, choked throttle jet, low IMEP |
| **Cold start at −15 °C** | Slow, uneven cranking; a rough, clattering catch; harsh idle that smooths over minutes; resonances drifting up as the pipes warm | Battery and oil viscosity slow the crank; long ignition delay raises `dp/dθ`; high COV when cold; exhaust gas temperature rises |
| **One injector failed** | A limp, lumpy beat at idle, missing one pulse per cycle | `w_k = 0` for that cylinder |

---

## 5. Recorded material without faking state

The default is pure synthesis. If a listening gate finds a family thin (most often in the fine grit of a big diesel),
recordings are added as per-cycle texture only:

1. **Source:** our own recordings, or a licensed library with distribution rights. CC0 reference recordings are never
   shipped (R17).
2. **Capture:** steady states at several loads, with a crank reference (a tachometer, or estimated by order tracking).
3. **Angle-domain resampling** (computed order tracking; Fyfe & Munck 1997) so every cycle has the same number of
   samples.
4. **Spectral modelling split** into the deterministic part (the cycle's harmonics) and the stochastic residual
   (Serra & Smith 1990). The deterministic part is thrown away: synthesis supplies it from state.
5. **Residual grains:** the residual is cut into one-cycle grains, level-normalised and stored per engine family and
   load bucket (`≤ 64` grains per bucket, FLAC, mono, 48 kHz).
6. **Playback:** at each simulated cycle boundary, a grain is chosen deterministically from the bucket nearest the
   current IMEP, played in the angle domain (so its length follows the simulated cycle), scaled by IMEP, and added at
   the block radiator.
7. **The rule, checked in the lab:** muting the grains changes no pitch, no rhythm and no band level by more than
   1 dB outside the 2–8 kHz texture band. If it does, the grains are faking state and are rejected.

---

## 6. Tiers (sound LOD)

| Tier | Model | When | Cost per engine (128-sample block, M4 P-core, NEON f32; to be measured) |
| --- | --- | --- | --- |
| **E-A Full** | Everything above: pulses, both waveguides, combustion and mechanical banks, turbo | The player's engine and the most audible others (up to 12) | ≈ 18 µs |
| **E-B Orders** | Additive partials at cycle harmonics (up to 64), amplitudes = source spectrum × the waveguide's transfer function evaluated analytically at 8 Hz, plus shaped noise and turbo tones | Next most audible (up to 48) | ≈ 4 µs |
| **E-C Bed** | 8 partials and band noise from `ω` and load only | Distant (up to 96) | ≈ 1 µs |
| **E-D Aggregate** | Folded into a town, traffic or site bed (`sound-world.md` §7) | LOD3 and beyond the voice limit | ≈ 0 |

Tier is chosen by audibility (`sound-space-mix.md` §6.3), constrained by the simulation's LOD: a simulation LOD1
engine (pure MVEM, no crank kernel; `lod-systems.md`) is still rendered at E-A if it is audible enough, with its
firing from the audio clock and uniform `w_k`. Tier changes crossfade over 200 ms with both models running and their
loudness matched within 0.5 dB, so no step is heard.

---

## 7. Data layout

```rust
/// Compiled once from the placed parts when a vehicle loads or is edited; never per frame.
pub struct EngineAcoustics {
    pub engine: EngineId,
    pub cylinders: u8,
    pub firing_offsets: [Radians; 16],        // φ_k from layout and firing order
    pub stroke_cycle: StrokeCycle,            // two- or four-stroke
    pub bore: Meters, pub stroke: Meters, pub rod: Meters, pub compression_ratio: f64,
    pub valve_timing: ValveTiming,            // EVO, EVC, IVO, IVC and lift curves
    pub exhaust: GuideGraph,                  // segments, junctions, resonators, end
    pub intake: GuideGraph,
    pub block_modes: ModalBankId,             // from block dimensions and material
    pub structural_attenuation: SaCurveId,    // Priede class by block size
    pub turbo: Option<TurboAcoustics>,        // blade counts, housing volumes
    pub accessories: SmallVec<[AccessoryAcoustics; 8]>,
    pub emitters: EngineEmitters,             // tailpipe, intake mouth, block, fan, turbo: positions in the vehicle frame
    pub grains: Option<GrainSetId>,           // only when a recorded texture set exists
}

pub struct GuideGraph {
    pub segments: Vec<GuideSegment>,          // length, area, temperature station, loss class
    pub junctions: Vec<GuideJunction>,        // area-ratio scattering, Helmholtz, absorptive
    pub sources: SmallVec<[SourcePort; 16]>,  // runner valve ends, shared by identical runners
    pub outlets: SmallVec<[OutletPort; 2]>,   // tailpipes and leak points, each a spatial emitter
}

/// Per-engine render state, preallocated; the render thread never allocates.
pub struct EngineVoice {
    pub crank: CrankClock,                    // θ_a, ω ramps, PLL state
    pub delays: GuideDelays,                  // ring buffers sized at compile for the hottest gas
    pub pulses: PulseScheduler,               // next firing and valve events
    pub modal: ModalState,
    pub turbo: TurboState,
    pub tier: EngineTier,
}
```

Delay buffers are sized when compiled for the shortest wave time (hottest gas, longest pipe): ten metres of pipe cost
under 10 KB per engine. Compiling a large engine's graph takes under 0.2 ms and runs on the director thread, never on
the render thread.

---

## 8. Validation

Tests (few, hand-calculated, `sound-runtime.md` §5.1):

| ID | Case | Expected | Tolerance |
| --- | --- | --- | --- |
| **SND-01** | Four-stroke inline 6 at 1,500 rpm, offline render, exhaust outlet | Firing fundamental `6 × 1,500 / 120 = 75 Hz` and harmonics; a cylinder with `w_k = 0` adds half-order lines at 12.5 Hz spacing | Peak within 0.1 Hz; half-orders above −30 dB re fundamental |
| **SND-02** | Straight pipe, 1.00 m, radius 25 mm, gas at 600 K (`γ = 1.4`, `R = 287 J/(kg K)`, so `c = 491 m/s`), closed at the valve end | First resonance `c / (4 (L + 0.6133 a)) = 120.9 Hz` | ±1 % |
| **SND-03** | Helmholtz resonator, `V = 5 L`, neck `A = 20 cm²`, `L_n = 0.1 m`, at 293 K | `f_H = (c/2π) sqrt(A / (V L_eff))` with `a = 25.2 mm`, `L_eff = 0.143 m`, `c = 343.1 m/s`: 91.4 Hz | ±1 % |

**Reference comparisons** (`sound-runtime.md` §5.3): idle, steady load, free rev and overrun for a petrol V8, a light
turbodiesel and a large genset diesel, measured by order spectra against engine speed, third-octave spectra and
modulation spectra (firing rhythm) against CC0 recordings of the same kind of engine, with published A-weighted levels
at 7 m from genset datasheets and ISO 3744 sound power figures where no recording exists.

**Edge cases handled:**
- **Stall and very low speed:** the clock holds below `5 rad/s`; the final rock-back is followed from `θ_crank`.
- **Reverse rotation** (an engine kicked back): pulses follow the signed angle, so it is heard, and no clock wraps.
- **Over-speed:** partials and pulse content above 20 kHz are dropped; no aliasing at 9,000+ rpm.
- **Hydrolock or seizure:** the simulation's sudden stop arrives as a large block impact event (`sound-machines.md` §7).
- **No exhaust at all, removed silencer, cracked manifold, failed turbo seal or bearing:** each is a change of the
  compiled graph or a wear field, never a special sound.
- **Rebuilding the graph mid-run** (an exhaust part breaks off): the new graph is compiled off-thread and crossfaded in
  over 50 ms; a breaking pipe is also an impact event.
- **Engine at LOD1 or LOD2:** see §6; firing from the audio clock, never silence while audible.

---

## 9. References

- Austen, A. E. W., & Priede, T. (1958). Origins of diesel engine noise. *Proc. IMechE Symposium on Engine Noise and
  Noise Suppression*, 19–32.
- Blackstock, D. T. (1962). Propagation of plane sound waves of finite amplitude in nondissipative fluids. *JASA*,
  34(1), 9–30.
- Draper, C. S. (1938). Pressure waves accompanying detonation in the internal combustion engine. *Journal of the
  Aeronautical Sciences*, 5(6), 219–226.
- Fyfe, K. R., & Munck, E. D. S. (1997). Analysis of computed order tracking. *Mechanical Systems and Signal
  Processing*, 11(2), 187–205.
- Heywood, J. B. (2018). *Internal Combustion Engine Fundamentals* (2nd ed.). McGraw-Hill. (§2.2 geometry, §6 and
  App. C valve flow, §9.4 cyclic variability, §14.4 polytropic expansion.)
- Keefe, D. H. (1984). Acoustical wave propagation in cylindrical ducts: transmission line parameter approximations
  for isothermal and nonisothermal boundary conditions. *JASA*, 75(1), 58–62.
- Kelly, J. L., & Lochbaum, C. C. (1962). Speech synthesis. *Proc. 4th International Congress on Acoustics*, G42.
- Kinsler, L. E., Frey, A. R., Coppens, A. B., & Sanders, J. V. (2000). *Fundamentals of Acoustics* (4th ed.). Wiley.
- Levine, H., & Schwinger, J. (1948). On the radiation of sound from an unflanged circular pipe. *Physical Review*,
  73(4), 383–406.
- Lighthill, M. J. (1952). On sound generated aerodynamically. I. General theory. *Proc. Royal Society A*, 211,
  564–587.
- Munjal, M. L. (2014). *Acoustics of Ducts and Mufflers* (2nd ed.). Wiley.
- Priede, T. (1980). In search of origins of engine noise: an historical review. SAE Technical Paper 800534.
- Selamet, A., Xu, M. B., Lee, I.-J., & Huff, N. T. (2005). Analytical approach for sound attenuation in perforated
  dissipative silencers with inlet/outlet extensions. *JASA*, 117(4), 2078–2089.
- Serra, X., & Smith, J. O. (1990). Spectral modeling synthesis: a sound analysis/synthesis system based on a
  deterministic plus stochastic decomposition. *Computer Music Journal*, 14(4), 12–24.
- Smith, J. O. (2010). *Physical Audio Signal Processing*. W3K Publishing (online edition, CCRMA).
- Välimäki, V. (1995). *Discrete-Time Modeling of Acoustic Tubes Using Fractional Delay Filters*. Doctoral thesis,
  Helsinki University of Technology.
- Välimäki, V., & Huovilainen, A. (2007). Antialiasing oscillators in subtractive synthesis. *IEEE Signal Processing
  Magazine*, 24(2), 116–125.
- Watson, N., & Janota, M. S. (1982). *Turbocharging the Internal Combustion Engine*. Macmillan.
- Wright, S. E. (1976). The acoustic spectrum of axial flow machines. *Journal of Sound and Vibration*, 45(2),
  165–223.
