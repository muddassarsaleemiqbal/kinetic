//! Three-phase AC: short circuits against IEC 60909-0 by hand, and a breaker's trips by its curves.

use kn_math::Complex;
use kn_units::{
    Amps, Henries, Joules, JoulesPerKelvin, Kelvin, Ohms, Radians, RadiansPerSecond, Seconds, VoltAmperes, Volts,
};
use kn_units::{Watts, WattsPerKelvin};

use crate::{Breaker, Fault, FaultKind, Generator, Line, Load, Transformer, Trip};
use kn_net_core::{Domain, Handle, Network, Node, PortMotion};
use kn_net_heat::{Convection, HeatCapacity, HeatSource};

/// `true` if `got` is within `tolerance` (a fraction) of `want`.
fn close(got: f64, want: f64, tolerance: f64) -> bool {
    (got - want).abs() <= tolerance * want.abs()
}

const DT: Seconds = Seconds::new(1.0 / 60.0);
/// 50 Hz.
const OMEGA: f64 = 100.0 * core::f64::consts::PI;
/// 1,500 rpm, a four-pole set at 50 Hz.
const SPEED: f64 = 50.0 * core::f64::consts::PI;

struct Rig {
    net: Network<Complex>,
    breaker: Handle<Breaker>,
    line: Handle<Line>,
    fault: Handle<Fault>,
    end: [Node; 4],
}

/// The source's per-unit EMF and IEC 60909-0's impedance correction factors for the generator and the
/// transformer.
#[derive(Clone, Copy)]
struct Source {
    emf: f64,
    k_g: f64,
    k_t: f64,
}

/// A 1.05 per-unit EMF behind the machines' own impedances.
const PLAIN: Source = Source { emf: 1.05, k_g: 1.0, k_t: 1.0 };

/// A 250 kVA, 690 V four-pole generator (x″d = 0.12, R = 0.15 X″d) feeds a 250 kVA Dyn11 690/400 V transformer
/// (u_k = 4 %, u_R = 1.2 %) whose star point is solidly earthed; a 250 A moulded-case breaker (its instantaneous
/// release at 5 In, 1,250 A: a generator-fed network's faults are too small for 10 In) and 20 m of four
/// single-core 95 mm² copper cables (0.193 + j0.080 Ω/km a conductor) run to a fault point. The generator's
/// reactance is scaled by `source.k_g`, the transformer's impedance by `source.k_t`.
fn rig(source: Source) -> Rig {
    let mut net = Network::<Complex>::default();
    let nodes =
        |n: usize, net: &mut Network<Complex>| -> Vec<Node> { (0..n).map(|_| net.node(Domain::Electric)).collect() };
    let hv = nodes(4, &mut net);
    let lv = nodes(3, &mut net);
    let after = nodes(3, &mut net);
    let end = nodes(4, &mut net);
    let emf = Volts::new(source.emf * 690.0 / libm::sqrt(3.0));
    let generator = Generator::new(
        [hv[0], hv[1], hv[2], hv[3]],
        VoltAmperes::new(250e3),
        Volts::new(690.0),
        4,
        RadiansPerSecond::new(SPEED),
        0.12 * source.k_g,
        emf,
    );
    let g = net.add(generator);
    net.set_motion(g, PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(SPEED) });
    net.set_frequency(RadiansPerSecond::new(OMEGA));
    let t = [hv[0], hv[1], hv[2], lv[0], lv[1], lv[2], Node::REFERENCE];
    net.add(Transformer::dyn11(
        t,
        VoltAmperes::new(250e3),
        Volts::new(690.0),
        Volts::new(400.0),
        0.04 * source.k_t,
        0.012 * source.k_t,
        OMEGA,
    ));
    let breaker = net.add(Breaker::moulded_case(
        [lv[0], lv[1], lv[2], after[0], after[1], after[2]],
        Amps::new(250.0),
        Amps::new(1250.0),
    ));
    let (r, l) = (Ohms::new(0.193e-3 * 20.0), Henries::new(0.080e-3 * 20.0 / OMEGA));
    let from = [after[0], after[1], after[2], Node::REFERENCE];
    let line = net.add(Line::new(&from, &end, r, l));
    let fault = net.add(Fault::new([end[0], end[1], end[2], end[3]]));
    Rig { net, breaker, line, fault, end: [end[0], end[1], end[2], end[3]] }
}

/// IEC 60909-0:2016 by hand, on the 400 V side, for a 400 V ±10 % network: the equivalent source
/// `c_max Un / √3` with `c_max` = 1.10 (Table 1), the generator corrected by
/// `K_G = (Un/U_rG) c_max / (1 + x″d sin φ_rG)` = 1.10 / (1 + 0.12 × 0.6) = 1.02612 (equation 18, rated at
/// cos φ 0.8) and the transformer by `K_T = 0.95 c_max / (1 + 0.6 x_T)` = 1.045 / (1 + 0.6 × 0.038158) = 1.02161
/// (equation 12a). `Z_G = (0.01152 + j0.07680) Ω` (referred by t² = 2.9756), `Z_T = (0.00768 + j0.02442) Ω`,
/// `Z_L = (0.00386 + j0.00160) Ω` and the breaker's 50 µΩ give `Z₁ = K_G Z_G + K_T Z_T + Z_L + Z_B`
/// = 0.023577 + j0.105355, |Z₁| = 0.107960 Ω, and `I″k3 = c Un / (√3 |Z₁|)` = 2,353.0 A (equation 29). For
/// phase A to the PEN conductor the delta winding blocks the generator's zero sequence:
/// `Z₀ = K_T Z_T + 4 Z_L + Z_B` = 0.023336 + j0.031349 (the cable's zero sequence is its phase plus three times
/// its neutral), and `I″k1 = 3 c Un / (√3 |2 Z₁ + Z₀|)` = 3,022.9 A (equation 52). Both pass 120 % of the
/// instantaneous release's 1,250 A (IEC 60947-2 section 8.3.3.1.2), which opens the breaker in the step of the
/// fault. Tolerance 0.5 % (the 1 µΩ fault).
#[test]
fn bolted_faults_match_iec_60909_and_trip_the_breaker_at_once() {
    let iec = Source { emf: 1.10, k_g: 1.10 / (1.0 + 0.12 * 0.6), k_t: 1.045 / (1.0 + 0.6 * 0.038_157_568) };
    for (kind, want) in [(FaultKind::ThreePhase, 2353.03), (FaultKind::LineToEarth, 3022.87)] {
        let mut rig = rig(iec);
        rig.net.step(DT).unwrap();
        assert!(rig.net.get(rig.breaker).unwrap().closed());
        let no_load = rig.net.potential(rig.end[0]).abs();
        assert!(close(no_load, 1.10 * 400.0 / libm::sqrt(3.0), 1e-3), "{no_load} V at no load");
        rig.net.get_mut(rig.fault).unwrap().kind = kind;
        rig.net.step(DT).unwrap();
        let i = rig.net.get(rig.fault).unwrap().currents()[0].value();
        assert!(close(i, want, 0.005), "{kind:?}: {i} A, expected {want} A");
        let b = rig.net.get(rig.breaker).unwrap();
        assert!(!b.closed());
        assert_eq!(b.trip().map(|t| t.0), Some(Trip::Magnetic));
        rig.net.step(DT).unwrap();
        assert!(rig.net.get(rig.fault).unwrap().currents()[0].value() < 1e-3, "cleared");
    }
}

/// An overload: a balanced 0.45 Ω-a-phase resistive load at the cable's end draws about 2 In through the 250 A
/// breaker. Its long-time release (`k` = 1.17, `τ` = 200 s) must open it at `τ ln(m² / (m² − k²))` for the multiple
/// `m` that flows: 83.8 s at 2 In. And the law keeps IEC 60947-2's conventional currents (section 8.3.3.6,
/// Table 6, above 63 A): no trip at 1.05 In, a trip within 2 h at 1.30 In (332 s). Tolerance: the step it falls in.
#[test]
fn an_overload_trips_the_breaker_by_its_thermal_curve() {
    let mut rig = rig(PLAIN);
    let law = rig.net.get(rig.breaker).unwrap().law();
    assert!(law.time(1.05).is_none(), "trips at 1.05 In");
    assert!(law.time(1.30).unwrap().value() < 7200.0, "holds 1.30 In past 2 h");
    let u = 1.05 * 400.0 / libm::sqrt(3.0);
    let p = Watts::new(u * u / 0.45);
    let load = rig.net.add(Load::star(rig.end, [p; 3], 1.0, Volts::new(u), OMEGA));
    rig.net.step(DT).unwrap();
    let multiple = rig.net.get(load).unwrap().currents()[0].value() / 250.0;
    assert!((1.8..2.2).contains(&multiple), "{multiple} In");
    let (m2, k2) = (multiple * multiple, 1.17 * 1.17);
    let want = 200.0 * libm::log(m2 / (m2 - k2));
    let mut steps = 1;
    while rig.net.get(rig.breaker).unwrap().closed() && steps < 20_000 {
        rig.net.step(DT).unwrap();
        steps += 1;
    }
    let (trip, after) = rig.net.get(rig.breaker).unwrap().trip().unwrap();
    assert_eq!(trip, Trip::Thermal);
    assert!(
        after.value() >= want - 1e-6 && after.value() < want + DT.value() + 1e-6,
        "{} s, curve {want} s",
        after.value()
    );
}

/// A loaded three-phase cable heats each conductor by its own I²R into its heat node, which loses `UA ΔT` to the
/// air, and its resistance rises with that heat (copper's α = 0.00393 /K, IEC 60028). A balanced 0.95 Ω-a-phase
/// load draws about 240 A through each of the rig's 20 m of 95 mm² (R₂₀ = 3.86 mΩ). Each core is a single-core
/// PVC/PVC cable spaced in free air (IEC 60287-1-1 and 60287-2-1): an 11.0 mm conductor, 1.6 mm insulation and a
/// 1.5 mm sheath (D_e = 17.2 mm), PVC's 5 K·m/W, so `T₁ = (5/2π) ln(1 + 3.2/11.0)` = 0.2032 K·m/W and
/// `T₃ = (5/2π) ln(1 + 3.0/14.2)` = 0.1525 K·m/W; in free air `T₄ = 1 / (π D_e h Δθ_s^¼)` with
/// `h = Z / D_e^g + E` = 0.21 / 0.0172^0.6 + 3.94 = 6.344 (Table 2, a single cable), which at 240 A (the surface
/// 17.3 K above the air) is 1.431 K·m/W. So `UA = 20 m / (T₁ + T₃ + T₄)` = 11.19 W/K, and each phase settles where
/// `UA ΔT = I² R₂₀ (1 + α ΔT)`, `ΔT = I² R₂₀ / (UA − α I² R₂₀)`: about 21.5 K, for the current that flows; the
/// neutral, carrying nothing, stays at the air's. The heat capacity is cut to 40 J/K so the time constant settles
/// in a minute; the steady state does not depend on it. Tolerance 0.5 %.
#[test]
fn a_loaded_cable_settles_where_its_i_squared_r_meets_its_loss_to_the_air() {
    let (air, ua, r20) = (Kelvin::STANDARD_AMBIENT, 11.19, 0.193e-3 * 20.0);
    let mut rig = rig(PLAIN);
    let u = 1.05 * 400.0 / libm::sqrt(3.0);
    rig.net.add(Load::star(rig.end, [Watts::new(u * u / 0.95); 3], 1.0, Volts::new(u), OMEGA));
    let mut heat = Network::<f64>::default();
    let mut nodes = [Node::REFERENCE; 4];
    let mut sources = Vec::new();
    for n in &mut nodes {
        *n = heat.node(Domain::Thermal);
        heat.add(HeatCapacity::new(*n, JoulesPerKelvin::new(40.0), air));
        heat.add(Convection::new(*n, WattsPerKelvin::new(ua), air));
        sources.push(heat.add(HeatSource::new(*n)));
    }
    for _ in 0..3_600 {
        rig.net.step(DT).unwrap();
        let losses = rig.net.get(rig.line).unwrap().losses();
        for (s, w) in sources.iter().zip(losses) {
            heat.get_mut(*s).unwrap().power = w;
        }
        heat.step(DT).unwrap();
        let t = nodes.map(|n| Kelvin::new(heat.potential(n)).unwrap());
        rig.net.get_mut(rig.line).unwrap().set_temperatures(t);
    }
    let i = rig.net.get(rig.line).unwrap().currents()[0].value();
    assert!((220.0..260.0).contains(&i), "{i} A");
    let loss = i * i * r20;
    let want = loss / (ua - 0.003_93 * loss);
    let rise = heat.potential(nodes[0]) - air.value();
    assert!(close(rise, want, 0.005), "{rise} K, expected {want} K at {i} A");
    assert!((heat.potential(nodes[3]) - air.value()).abs() < 0.01, "the neutral warmed");
}

/// The same bolted fault of 2.35 kA through a breaker that can break 1.5: it trips, burns on between its contacts at 30 V a pole, and
/// that takes a thirtieth off the current; a second later it is burnt out with `3 × 30 V × I × 1 s`, its handle closes nothing, and once
/// what feeds it opens the arc dies. One that can break 6 kA is closed again when the fault is gone.
#[test]
fn a_breaker_past_what_it_can_break_burns_out() {
    let run = |breaks: f64| {
        let mut rig = rig(PLAIN);
        rig.net.get_mut(rig.breaker).unwrap().breaks = Amps::new(breaks);
        rig.net.step(DT).unwrap();
        rig.net.get_mut(rig.fault).unwrap().kind = FaultKind::ThreePhase;
        rig.net.step(DT).unwrap();
        let bolted = rig.net.get(rig.breaker).unwrap().currents()[0].value();
        for _ in 0..60 {
            rig.net.step(DT).unwrap();
        }
        let b = rig.net.get(rig.breaker).unwrap();
        (bolted, b.currents()[0].value(), b.burnt(), rig)
    };
    let (_, after, burnt, mut sound) = run(6e3);
    assert!(after < 1e-3 && !burnt.0 && burnt.1 == Joules::ZERO);
    sound.net.get_mut(sound.breaker).unwrap().close();
    assert!(sound.net.get(sound.breaker).unwrap().closed());
    let (bolted, after, (burning, heat), mut rig) = run(1.5e3);
    println!("{bolted:.0} A bolted, {after:.0} A through its arc, {heat}");
    assert!(burning && (0.80..0.98).contains(&(after / bolted)));
    assert!(close(heat.value(), 90.0 * after, 0.05), "{heat}");
    rig.net.get_mut(rig.breaker).unwrap().close();
    assert!(!rig.net.get(rig.breaker).unwrap().closed());
    rig.net.get_mut(rig.fault).unwrap().kind = FaultKind::None;
    for _ in 0..3 {
        rig.net.step(DT).unwrap();
    }
    assert!(!rig.net.get(rig.breaker).unwrap().burnt().0, "the arc dies with its current");
}
