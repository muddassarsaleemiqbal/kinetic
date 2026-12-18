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
