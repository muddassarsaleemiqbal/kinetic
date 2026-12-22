use super::*;
use crate::weather::WeatherKind;

/// A flash straight over a pickup in W1 goes to it, not to the ground 1.9 m under its roof, and holes one of its tyres, which
/// goes down by its own air from there on.
#[test]
fn a_flash_over_a_pickup_holes_one_of_its_tyres() {
    let mut storm = WeatherKind::Front.build(1);
    let event = storm.strike_live(7).unwrap();
    assert!(matches!(event.target, Some((TargetKind::Machine, id)) if Storm::is_vehicle(id)), "{event:?}");
    assert_eq!(storm.holed(), 1);
}
