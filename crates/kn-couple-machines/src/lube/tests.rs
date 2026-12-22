//! An engine's oil circuit against its own pump law, and what a filter, a cut and cold oil do to it (issue #151).

use kn_engine::friction::OilPump;
use kn_net_core::{Network, Settings};
use kn_net_fluid::HYDRAULIC_OIL;
use kn_units::{CubicMeters, CubicMetersPerRadian, Pascals, Seconds, SquareMeters};

use super::{LubeSpec, Lubrication};

/// 4 bar at 2,000 rpm with warm oil, relieving at 5 bar.
fn pump() -> OilPump {
    OilPump::sized(4e5, 2000.0 * core::f64::consts::PI / 30.0, 5e5)
}

/// A pump of 15 cc a crank revolution (0.5 L/s at 2,000 rpm) through a filter dropping 0.3 bar clean at that flow, to
/// a gallery of 0.5 L, from a sump of 6 L over 0.05 m².
fn spec() -> LubeSpec {
    LubeSpec {
        displacement: CubicMetersPerRadian::from_cc_per_rev(15.0),
        filter_drop: Pascals::new(0.3e5),
        rated_speed: 2000.0 * core::f64::consts::PI / 30.0,
        gallery: CubicMeters::new(0.5e-3),
        sump: (SquareMeters::new(0.05), CubicMeters::new(0.008), CubicMeters::new(0.006)),
    }
}

/// The gallery's pressure after 2 s at `omega` with the oil `viscosity` times its warm value, the filter `clogged`
/// and a hole of `cut` m² at the gallery; and the oil left in the sump.
fn run(omega: f64, viscosity: f64, clogged: f64, cut: f64) -> (f64, f64) {
    let mut net = Network::<f64>::new(Settings::default());
    let lube = Lubrication::lay(&mut net, &pump(), &spec(), HYDRAULIC_OIL);
    lube.clog(&mut net, clogged);
    lube.cut(&mut net, SquareMeters::new(cut));
    let dt = 1.0 / 240.0;
    let mut angle = 0.0;
    for _ in 0..480 {
        lube.drive(&mut net, (omega, angle), viscosity);
        net.step(Seconds::new(dt)).unwrap();
        angle += omega * dt;
    }
    (lube.pressure(&net), lube.sump(&net).value())
}

/// Warm and clean, the circuit gives the engine's own law, `gain ω`, at 1,500 rpm (3.0 bar) to 0.5 %, and holds at its
/// relief (5 bar, less the filter's drop) at 4,000 rpm where the law would ask 8 bar. Cold oil five times as thick
/// raises 1,500 rpm's to the relief too. A filter 90 % clogged drops 2.2 bar, which the pump still makes up below its
/// relief, so the gallery holds within 5 %; 98 % clogged, the relief spills what the filter will not pass and the
/// gallery loses over half; a 20 mm² cut at the gallery takes over half of it too, and drains the sump.
#[test]
fn an_oil_circuit_gives_the_pump_law_and_falls_with_a_filter_or_a_cut() {
    let rpm = |n: f64| n * core::f64::consts::PI / 30.0;
    let law = pump().gain * rpm(1500.0);
    let (warm, full) = run(rpm(1500.0), 1.0, 0.0, 0.0);
    assert!((warm - law).abs() <= 5e-3 * law, "warm {warm} Pa against {law}");
    assert!((full - 0.006).abs() < 1e-6, "the sump lost oil: {full}");
    let (fast, _) = run(rpm(4000.0), 1.0, 0.0, 0.0);
    assert!((4.0e5..=5.5e5).contains(&fast), "relieved {fast} Pa");
    let (cold, _) = run(rpm(1500.0), 5.0, 0.0, 0.0);
    assert!(cold > warm && (4.0e5..=5.5e5).contains(&cold), "cold {cold} Pa");
    let (clogged, _) = run(rpm(1500.0), 1.0, 0.9, 0.0);
    assert!((clogged - warm).abs() < 0.05 * warm, "90 % clogged {clogged} Pa");
    let (blocked, _) = run(rpm(1500.0), 1.0, 0.98, 0.0);
    assert!(blocked < 0.5 * warm, "98 % clogged {blocked} Pa");
    let (cut, left) = run(rpm(1500.0), 1.0, 0.0, 20e-6);
    assert!(cut < 0.5 * warm && left < 0.006 - 0.1e-3, "cut {cut} Pa, sump {left} m³");
}

/// An engine that burns its oil keeps its pressure until its pick-up comes out of what is left, and then has none.
#[test]
fn a_sump_burnt_empty_gives_no_pressure() {
    let mut net = Network::<f64>::new(Settings::default());
    let lube = Lubrication::lay(&mut net, &pump(), &spec(), HYDRAULIC_OIL);
    let omega = 1500.0 * core::f64::consts::PI / 30.0;
    let mut second = |lost: f64| {
        lube.lose(&mut net, CubicMeters::new(lost));
        for _ in 0..240 {
            lube.drive(&mut net, (omega, 0.0), 1.0);
            net.step(Seconds::new(1.0 / 240.0)).unwrap();
        }
        lube.pressure(&net)
    };
    let (full, low, empty) = (second(0.0), second(5.0e-3), second(1.0e-3));
    assert!((low / full - 1.0).abs() < 5e-3 && empty < 0.05 * full, "{full} {low} {empty}");
}
