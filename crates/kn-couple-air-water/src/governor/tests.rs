//! The governor by hand.

use super::*;

const SET: RadiansPerSecond = RadiansPerSecond::new(250.0);
const STEP: Seconds = Seconds::new(1.0 / 240.0);

/// Two blades of 0.015 kg·m² at 250 rad/s and 0.35 rad: `2 · 0.015 · 250² sin 0.35 cos 0.35` = 604 N·m toward fine.
fn flattens() -> Links {
    Links { collective: NewtonMeters::new(604.0), ..Links::default() }
}

/// With 604 + 50 N·m on 4.7e-4 m³/rad the cylinder holds 1.391 MPa. At speed the valve is shut and the blades stay; 5.25 rad/s over it opens by half, and
/// `0.5 · 1.3e-7 √(1.9 − 1.391 MPa)` = 46.4 mL/s turns them 0.0987 rad/s coarse; as far under it they come back at `0.5 · 1.3e-7 √1.391 MPa / V` = 0.163.
#[test]
fn oil_moves_the_blades_as_the_valve_lets_it() {
    let moves = |off: f64| {
        let mut hub = Governor::new(Hub::LIGHT, SET, Radians::new(0.35));
        let rate = RadiansPerSecond::new(250.0 + off);
        for _ in 0..240 {
            let _ = hub.step(rate, &flattens(), Governor::PUMPED, STEP);
        }
        (hub.pitch().value() - 0.35, hub.oil())
    };
    let (still, (pressure, drawn)) = moves(0.0);
    assert!(still == 0.0 && drawn.value() == 0.0 && (pressure.value() - 1.391e6).abs() < 1e3, "{still} {pressure:?}");
    let (coarser, (_, drawn)) = moves(5.25);
    assert!((coarser - 0.0987).abs() < 5e-4 && (drawn.value() - 46.4e-6).abs() < 2e-7, "{coarser} {drawn:?}");
    let (finer, _) = moves(-5.25);
    assert!((finer + 0.163).abs() < 1e-3, "{finer}");
}

/// Its oil gone, an engine a little fast has the valve open to nothing: an ordinary hub's blades run to the fine stop, and a feathering hub's, with 1,400 N·m of
/// spring and counterweights, to the feather.
#[test]
fn without_oil_it_runs_fine_or_feathers() {
    let ends = |hub: Hub| {
        let mut hub = Governor::new(hub, SET, Radians::new(0.35));
        for _ in 0..2_400 {
            let _ = hub.step(RadiansPerSecond::new(260.0), &flattens(), Pascals::new(0.0), STEP);
        }
        hub.pitch().value()
    };
    assert_eq!(ends(Hub::LIGHT), 0.05);
    let feathers = Hub {
        spring: NewtonMeters::new(1_400.0),
        feathers: true,
        stops: [Radians::new(0.05), Radians::new(1.48)],
        ..Hub::LIGHT
    };
    assert_eq!(ends(feathers), 1.48);
}
