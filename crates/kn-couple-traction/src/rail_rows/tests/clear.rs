//! What a wheelset keeps where a wheel of it is clear of its rail, and once it is off them.

use kn_math::DVec3;
use kn_rail::creep::Railhead;

use super::super::wheelset::State;
use super::wagon::wagon;

/// Rolling at 8 m/s with its left wheel meeting nothing for a step, a wheelset still rolls at 8 m/s, for its other wheel's
/// creep is read by that.
#[test]
fn a_wheelset_with_its_left_wheel_clear_still_rolls() {
    let mut w = wagon(0.0, 8.0, Railhead::Dry);
    for _ in 0..20 {
        w.step();
    }
    let set = w.sets.first_mut().unwrap();
    for patch in &mut set.wheels[0].patches {
        patch.state = State::default();
    }
    set.finish(&w.world);
    let speed = set.speed().value();
    assert!((speed - 8.0).abs() < 0.05, "{speed}");
}

/// Off its rails at 30 m/s its wheels turn a sixth of a radian a step round each sleeper's edge, and what they have cut out
/// of a sleeper stays out of it until the next.
#[test]
fn a_sleeper_cut_at_speed_stays_cut() {
    let mut w = wagon(0.0, 30.0, Railhead::Dry);
    for set in &mut w.sets {
        set.derailed = true;
    }
    let mut cuts = 0;
    let mut last = [(0.0, 0.0, DVec3::ZERO); 2];
    for _ in 0..240 {
        w.step();
        for (wheel, (which, cut, normal)) in w.sets[0].wheels.iter().zip(&mut last) {
            let now = wheel.patches[0].state;
            if now.sleeper == *which && *cut > 0.0 && now.cut > 0.0 {
                assert!(now.cut >= *cut, "{} from {cut}", now.cut);
                cuts += u32::from(now.frame[0].dot(*normal) < 0.99);
            }
            (*which, *cut, *normal) = (now.sleeper, now.cut, now.frame[0]);
        }
    }
    println!("{cuts} steps round an edge already cut");
    assert!(cuts > 9, "{cuts}");
}
