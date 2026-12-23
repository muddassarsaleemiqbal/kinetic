//! The weather scenes' own parts: what their parked vehicles come to by hand, and their offshore craft saved part way.

use kn_units::{Meters, Seconds};

use super::{Scenario, Storm};
use crate::save::go_on;

const DAY: f64 = 86_400.0;

/// A map 8 km across, its weather a summer's day's.
fn small(scenario: Scenario) -> Storm {
    Storm::new(scenario.world(16, 0x5EED), scenario.start())
}

/// Five days parked: a chipped steel panel in a shed loses ISO 9224's `r_corr t^0.523` of C2's 15 µm a year, 1.59 µm;
/// one in the open no less; and a roof is hotter at noon than at night.
#[test]
fn a_shed_rusts_its_panel_as_iso_9224_has_it() {
    let at = |x: f64| (Meters::new(x), Meters::new(4_000.0));
    let mut storm = small(Scenario::Clear).with_parked(&[at(2_000.0), at(6_000.0)]);
    storm.skip_by(Seconds::new(5.0 * DAY));
    let stood = storm.parked().unwrap().stood();
    let hand = 15e-6 * libm::pow(5.0 / 365.25, 0.523);
    let (open, shed) = (stood.rust.0.value(), stood.rust.1.value());
    assert!((shed / hand - 1.0).abs() < 2e-3, "{shed:e} m in the shed against {hand:e} by hand");
    assert!(open >= shed, "{open:e} m in the open, {shed:e} in the shed");
    let (cold, hot) = stood.roof.unwrap();
    assert!(hot.value() > cold.value() + 20.0, "a roof from {cold:?} to {hot:?}");
    // Five days of temperate air bring brake fluid some 0.047 % of water; these days' own damp and heat about that.
    println!("brake fluid {:.4} % water, boils at {:.1} °C", 100.0 * stood.brakes.0, stood.brakes.1.to_celsius());
    assert!((1e-4..2e-3).contains(&stood.brakes.0) && stood.brakes.1.to_celsius() < 230.0);
    assert!(stood.fade > 0.0 && stood.cars == (1, 2));
}

/// The boats and helicopters, saved after the sea has followed the wind and read back, go on bit for bit.
#[test]
fn the_craft_offshore_go_on_from_a_save() {
    let at = (Meters::new(3_000.0), Meters::new(4_000.0));
    let storm = || small(Scenario::Thunderstorm).with_offshore(at, 1);
    let sea = storm().offshore().unwrap().sea().height().value();
    assert!(sea > 0.1, "a sea {sea} m high under a thunderstorm day's wind");
    let trip = go_on(storm(), storm(), 610, 20).unwrap();
    let [on, restored] = trip.after;
    assert!(on == restored && on != trip.saved, "{trip:?}");
}
