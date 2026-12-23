//! The ring's wear: a crane worked near its chart wears it out, a light one hardly touches it, and what the play
//! means at the boom's head is the geometry a fitter is taught.

use kn_units::{Meters, NewtonMeters, Radians};

use super::{SlewRing, SlewSpec};

#[test]
fn the_play_at_the_rim_is_what_the_boom_head_wanders_by_over_its_reach() {
    let ring = SlewRing::new(SlewSpec::CRANE);
    // A new ring stands at 0.3 mm, which is 5 mm at 20 m on a 1.2 m raceway.
    assert!((ring.reading().play - 0.3).abs() < 1e-9);
    let wanders = ring.wanders(Meters::new(20.0)).value();
    assert!((wanders - 0.3e-3 * 20.0 / 1.2).abs() < 1e-12 && (wanders - 0.005).abs() < 1e-4, "{wanders:.4} m");
}

#[test]
fn a_crane_worked_near_its_chart_wears_its_ring_out_and_a_light_one_does_not() {
    let turns = |share: f64| {
        let mut ring = SlewRing::new(SlewSpec::CRANE);
        let moment = NewtonMeters::new(share * SlewSpec::CRANE.rated.value());
        let mut turns = 0.0;
        while turns < 1.0e6 && !ring.condemned() {
            ring.turn(moment, Radians::new(core::f64::consts::TAU));
            turns += 1.0;
        }
        turns
    };
    let (hard, light) = (turns(0.8), turns(0.25));
    assert!((2_000.0..40_000.0).contains(&hard), "worked hard it lasted {hard:.0} turns");
    assert!(light > 8.0 * hard, "worked light it lasted only {light:.0} turns of {hard:.0}");
}

#[test]
fn a_worn_ring_stands_still_through_its_lash_and_then_loses_its_bolts() {
    let mut ring = SlewRing::new(SlewSpec::CRANE);
    ring.worn(16_000.0, NewtonMeters::new(0.8 * SlewSpec::CRANE.rated.value()));
    let r = ring.reading();
    assert!(r.condemned, "after 16,000 turns it reads {:.2} mm of play", r.play);
    assert!(r.slack > 0.05, "its lash is only {:.3} degrees", r.slack);
    // Its lash is what the house stands still through: at 20 m that is the head's own swing.
    let swing = ring.slack().value() * 20.0;
    assert!(swing > 0.015, "the head only moves {swing:.3} m through the lash");
    // Worked on past that, the bolts begin to go.
    ring.worn(20_000.0, NewtonMeters::new(0.8 * SlewSpec::CRANE.rated.value()));
    assert!(ring.reading().broken > 0, "no bolt has broken yet");
}
