//! The gas domain's elements against validation cases PNE-01 and PNE-02 (`validation.md` §2.4) and an isothermal
//! blowdown's closed form.

use kn_net_core::{Ctx, Domain, Element, Network, Node, Settings};
use kn_units::{
    CubicMeters, CubicMetersPerSecond, CubicMetersPerSecondPascal, Kelvin, Pascals, RadiansPerSecond, Seconds,
};

use super::close;
use crate::{AIR, ATMOSPHERE, Receiver, Supply, Valve, Walls};

const AMBIENT: Kelvin = Kelvin::STANDARD_AMBIENT;

/// The time a 100 L receiver takes from the atmosphere to 8 bar g behind walls `walls`, filled at 250 L/min of free
/// air drawn at 1.013 25 bar and 293.15 K, stepped at 0.1 s; and its gas's temperature then.
fn fill(walls: Walls) -> (f64, f64) {
    let mut net = Network::<f64>::new(Settings::default());
    let node = net.node(Domain::Pneumatic);
    let tank = net.add(Receiver::new(node, CubicMeters::new(0.1), AIR, walls, AMBIENT));
    let delivery = CubicMetersPerSecond::new(0.25 / 60.0);
    net.add(Supply::free_air(node, delivery, AIR, (ATMOSPHERE, AMBIENT)));
    let (dt, target) = (0.1, 8.0e5);
    let (mut t, mut before) = (0.0, 0.0);
    loop {
        net.step(Seconds::new(dt)).unwrap();
        t += dt;
        let r = net.get(tank).unwrap();
        let p = r.pressure().value();
        if p >= target {
            // Where the step crossed it: the pressure rises linearly within a step.
            let crossed = t - dt * (p - target) / (p - before);
            return (crossed, r.temperature().unwrap().value());
        }
        before = p;
    }
}

/// PNE-01: isothermal, `t = V Δp / (p_a Q) = 0.1 × 8 / (1.013 25 × 250/60 000)` = 189.5 s; adiabatic, `γ` times
/// faster, 135.4 s (Beater, *Pneumatic Drives*, §2.3), the gas then at `γ T_in / (1 + (γ T_in / T₀ − 1) p₀ / p)`
/// = 392.7 K (Moran and Shapiro, §4.11). Tolerance 1 %, the case's.
#[test]
fn a_receiver_fills_in_its_isothermal_and_adiabatic_times() {
    let iso = 0.1 * 8.0e5 / (101_325.0 * 0.25 / 60.0);
    let (t, temperature) = fill(Walls::Isothermal);
    assert!(close(t, iso, 0.01), "isothermal {t} s against {iso}");
    assert!(close(temperature, 293.15, 1e-12));
    let (t, temperature) = fill(Walls::Insulated);
    assert!(close(t, iso / 1.4, 0.01), "adiabatic {t} s against {}", iso / 1.4);
    let hot = 1.4 * 293.15 / (1.0 + (1.4 - 1.0) * 101_325.0 / 901_325.0);
    assert!(close(temperature, hot, 0.01), "adiabatic gas at {temperature} K against {hot}");
}

/// PNE-02: a valve of `C` 2.0 dm³/(s·bar), `b` 0.35, at 7.0 bar absolute upstream: choked into 1.013 bar, 16.590 g/s;
/// subsonic into 5.5 bar, 12.311 g/s; choked with the supply at 333.15 K, 15.562 g/s (ISO 6358-1:2013 §5.2).
/// Tolerances the case's: 0.5 % choked and hot, 1 % subsonic.
#[test]
fn a_valve_passes_its_iso_6358_flows() {
    let ctx = Ctx { dt: Seconds::new(0.01), omega: RadiansPerSecond::ZERO };
    let atm = ATMOSPHERE.value();
    let flow = |valve: &Valve, down: f64| {
        let (mut flows, mut jac) = ([0.0; 2], [0.0; 4]);
        valve.eval(&ctx, &[7.0e5 - atm, down - atm], &mut flows, &mut jac);
        assert!(close(-flows[1], flows[0], 1e-15));
        flows[0]
    };
    let mut valve = Valve::new(Node::REFERENCE, Node::REFERENCE, CubicMetersPerSecondPascal::new(2.0e-8), 0.35);
    let choked = flow(&valve, 1.013e5);
    assert!(close(choked, 16.590e-3, 0.005), "choked {choked} kg/s");
    let subsonic = flow(&valve, 5.5e5);
    assert!(close(subsonic, 12.311e-3, 0.01), "subsonic {subsonic} kg/s");
    valve.set_temperature(Kelvin::new(333.15).unwrap());
    let hot = flow(&valve, 1.013e5);
    assert!(close(hot, 15.562e-3, 0.005), "hot {hot} kg/s");
}

/// A 10 L receiver at 7 bar absolute, held at 293.15 K, blowing down to the atmosphere through that valve: choked to
/// 2.9 bar, it falls as `p₀ exp(−ρ₀ C R T t / V)` and reaches 3 bar absolute after `V ln(7/3) / (ρ₀ C R T)` = 4.244 s;
/// the mass it loses is the valve's flow, summed. Tolerance 1 % (backward Euler at 10 ms, 0.2 % of the time constant).
#[test]
fn a_receiver_blows_down_through_a_choked_valve_as_its_closed_form() {
    let atm = ATMOSPHERE.value();
    let mut net = Network::<f64>::new(Settings::default());
    let node = net.node(Domain::Pneumatic);
    let start =
        Receiver::new(node, CubicMeters::new(0.01), AIR, Walls::Isothermal, AMBIENT).charged(Pascals::new(7.0e5 - atm));
    let held = start.mass().value();
    let tank = net.add(start);
    let valve = net.add(Valve::new(node, Node::REFERENCE, CubicMetersPerSecondPascal::new(2.0e-8), 0.35));
    let (dt, target) = (0.01, 3.0e5 - atm);
    let (mut t, mut before, mut vented) = (0.0, 7.0e5 - atm, 0.0);
    loop {
        net.step(Seconds::new(dt)).unwrap();
        t += dt;
        vented += net.get(valve).unwrap().flow().value() * dt;
        let p = net.get(tank).unwrap().pressure().value();
        if p <= target {
            t -= dt * (target - p) / (before - p);
            break;
        }
        before = p;
    }
    let hand = 0.01 * libm::log(7.0 / 3.0) / (1.185 * 2.0e-8 * 287.05 * 293.15);
    assert!(close(t, hand, 0.01), "{t} s against {hand}");
    let lost = held - net.get(tank).unwrap().mass().value();
    assert!(close(vented, lost, 1e-9), "vented {vented} kg, lost {lost}");
}

/// PNE-03: 450 L/min of free air (8.888 g/s) through 20 m of smooth 10 mm hose from 8.0 bar absolute at 293.15 K
/// (Re 62,519, Haaland's `f` 0.020 21) leaves at 7.723 bar absolute, a drop of 0.278 bar (White, *Fluid Mechanics*,
/// §9.7; Crane TP-410, §1.3). Tolerance 5 % on the drop, the case's. The flow is steady, so the step is long against
/// the column's time (`L/A` over the line's resistance, about a millisecond) and its inertia carries nothing.
#[test]
fn a_hose_drops_its_compressible_pressure() {
    let ctx = Ctx { dt: Seconds::new(1.0e6), omega: RadiansPerSecond::ZERO };
    let atm = ATMOSPHERE.value();
    let hose = crate::Pipe::new(
        Node::REFERENCE,
        Node::REFERENCE,
        (kn_units::Meters::new(0.01), kn_units::Meters::new(20.0)),
        AIR,
        AMBIENT,
    );
    let flow = |down: f64| {
        let (mut flows, mut jac) = ([0.0; 2], [0.0; 4]);
        hose.eval(&ctx, &[8.0e5 - atm, down - atm], &mut flows, &mut jac);
        flows[0]
    };
    // The outlet pressure that carries 8.888 g/s: the flow falls as it rises.
    let (mut lo, mut hi) = (6.0e5, 8.0e5);
    for _ in 0..100 {
        let mid = 0.5 * (lo + hi);
        if flow(mid) > 8.888e-3 { lo = mid } else { hi = mid }
    }
    let drop = 8.0e5 - 0.5 * (lo + hi);
    assert!(close(drop, 0.278e5, 0.05), "drop {drop} Pa against 27,800");
}

/// A line's slopes are its flow's: each against a central difference, at a turbulent flow each way and at a laminar
/// one (a 32 mm line is laminar only under about 1 Pa of drop), within 1e-5 (Newton's method converges on them).
#[test]
fn a_hoses_slopes_are_its_flows() {
    let ctx = Ctx { dt: Seconds::new(0.01), omega: RadiansPerSecond::ZERO };
    let hose = crate::Pipe::new(
        Node::REFERENCE,
        Node::REFERENCE,
        (kn_units::Meters::new(0.032), kn_units::Meters::new(14.0)),
        AIR,
        AMBIENT,
    );
    let eval = |v: [f64; 2]| {
        let (mut flows, mut jac) = ([0.0; 2], [0.0; 4]);
        hose.eval(&ctx, &v, &mut flows, &mut jac);
        (flows[0], jac)
    };
    for (v, h) in [([5.0e5, 4.6e5], 1.0), ([5.0e5, 5.0e5 - 0.5], 1e-3), ([3.0e5, 3.5e5], 1.0)] {
        let (_, jac) = eval(v);
        for k in 0..2 {
            let (mut up, mut down) = (v, v);
            up[k] += h;
            down[k] -= h;
            let numeric = (eval(up).0 - eval(down).0) / (2.0 * h);
            assert!(close(jac[k], numeric, 1e-5), "at {v:?}, slope {k}: {} against {numeric}", jac[k]);
        }
    }
}

/// A brake pipe's length, 20 lines of 32 mm × 14 m with their volumes at their ends, held at the air's temperature and
/// charged to 5 bar, vented at its head: the drop reaches its tail after the line's length over the speed of sound at
/// constant temperature, `√(R T)` = 290.1 m/s (a lumped line of inertance `1/A` and capacity `A/(R T)` per metre
/// carries a wave at `1/√(L′C′)`: Beater, *Pneumatic Drives*, §2.4), 0.965 s. The front is taken where the tail has
/// fallen 0.1 bar, two fifths of the first wave's drop; tolerance 5 %, friction slowing the front's foot. Stepped at
/// 1 ms and at 4 ms (a twelfth of a line's 48 ms).
#[test]
fn a_vented_line_carries_its_drop_at_the_speed_of_sound() {
    let hand = 20.0 * 14.0 / libm::sqrt(287.05 * 293.15);
    for dt in [1.0e-3, 4.0e-3] {
        let t = vented_front(dt);
        assert!(close(t, hand, 0.05), "at {dt} s, the front {t} s against {hand}");
    }
}

/// When the tail of a vented line stepped at `dt` has fallen 0.1 bar.
fn vented_front(dt: f64) -> f64 {
    let (segments, piece, bore) = (20, 14.0, 0.032);
    let area = core::f64::consts::PI * bore * bore / 4.0;
    let mut net = Network::<f64>::new(Settings::default());
    let nodes: Vec<Node> = (0..=segments).map(|_| net.node(Domain::Pneumatic)).collect();
    let mut tail = None;
    for (i, node) in nodes.iter().enumerate() {
        let share = if i == 0 || i == segments { 0.5 } else { 1.0 };
        let volume = CubicMeters::new(share * area * piece);
        let id = net.add(Receiver::new(*node, volume, AIR, Walls::Isothermal, AMBIENT).charged(Pascals::new(5.0e5)));
        tail = Some(id);
    }
    for pair in nodes.windows(2) {
        let size = (kn_units::Meters::new(bore), kn_units::Meters::new(piece));
        net.add(crate::Pipe::new(pair[0], pair[1], size, AIR, AMBIENT));
    }
    net.add(Valve::new(nodes[0], Node::REFERENCE, CubicMetersPerSecondPascal::new(1.0e-7), 0.35));
    let (tail, target) = (tail.unwrap(), 4.9e5);
    let (mut t, mut before) = (0.0, 5.0e5);
    while t < 3.0 {
        net.step(Seconds::new(dt)).unwrap();
        t += dt;
        let p = net.get(tail).unwrap().pressure().value();
        if p <= target {
            return t - dt * (target - p) / (before - p);
        }
        before = p;
    }
    f64::INFINITY
}
