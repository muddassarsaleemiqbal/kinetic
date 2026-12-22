//! The rotor failing: mast bumping in a push-over, a blade lost, and blades broken on a post.

use super::super::{LightHelicopter, NOMINAL, SPEED};

/// Steps it for `seconds`, or until `done`; how long it took.
fn until(craft: &mut LightHelicopter, seconds: u32, done: impl Fn(&LightHelicopter) -> bool) -> f64 {
    let mut steps = 0;
    while steps < seconds * 240 && !done(craft) {
        craft.step().unwrap();
        steps += 1;
    }
    f64::from(steps) / 240.0
}

/// Mast bumping (§4.4): ten seconds of cruise keep the blades clear of their teeter stops, and so does the first second
/// of a push-over, though it unloads the rotor to nothing. The full cyclic that fights the roll then swings the unloaded
/// disc onto the stops, and what they take from the blades, over 20 kN·m for a step, breaks the 10 kN·m mast: the rotor
/// leaves and the fuselage falls.
#[test]
fn a_push_over_bumps_the_mast_off() {
    let mut craft = LightHelicopter::new(150.0, SPEED).unwrap();
    let bumped = |c: &LightHelicopter| c.main.state.bump() > 0.0;
    assert!((until(&mut craft, 10, bumped) - 10.0).abs() < 1e-9, "bumps in the cruise");
    craft.pilot.push_over();
    assert!((until(&mut craft, 1, bumped) - 1.0).abs() < 1e-9, "bumps in the shove");
    let thrust = craft.main.last().force.z;
    assert!(thrust.abs() < 0.12 * 620.0 * 9.81, "the rotor still carries {thrust} N");
    let after = until(&mut craft, 4, LightHelicopter::beheaded);
    let bump = craft.main.state.bump();
    assert!(craft.beheaded() && bump > 20e3, "after {after} s, {bump} N m");
    let climb = craft.reading().unwrap().climb;
    let _ = until(&mut craft, 1, |_| false);
    let fell = climb - craft.reading().unwrap().climb;
    assert!((8.0..10.0).contains(&fell), "falls by {fell} m/s in a second");
}

/// A blade lost in the hover (§7.2). All of it gone, the other pulls the hub by `1.5 I Ω² / R` = 42 kN, on a mast that
/// breaks at 10 kN·m over 0.3 m: the mast goes within a turn. A twentieth of it gone, the pull is what `1 − 0.95²` of
/// that is, 4 kN: the mast holds, and the hub shakes once a turn by its 4 kN on 620 kg, `F / (m Ω)`, while it flies on.
#[test]
fn a_lost_blade_shakes_the_mast_off_and_a_lost_tip_shakes_it() {
    let hovering = |at: f64| {
        let mut craft = LightHelicopter::new(30.0, 0.0).unwrap();
        let _ = until(&mut craft, 3, |_| false);
        craft.lose(0, at).unwrap();
        craft
    };
    let mut craft = hovering(0.0);
    let took = until(&mut craft, 1, LightHelicopter::beheaded);
    assert!(took < core::f64::consts::TAU / NOMINAL, "the mast held for {took} s");
    let mut craft = hovering(0.95);
    let (mut least, mut most) = (f64::INFINITY, f64::NEG_INFINITY);
    // One turn's swing of the speed along the hull, at its centre of mass.
    for _ in 0..27 {
        craft.step().unwrap();
        let v = craft.world.velocity(craft.main.carrier).unwrap().0.x;
        (least, most) = (least.min(v), most.max(v));
    }
    let swing = 1.5 * 35.0 * NOMINAL / 3.85 * (1.0 - 0.9025) / 620.0;
    assert!((0.7..1.6).contains(&((most - least) / (2.0 * swing))), "{least} to {most} against {swing}");
    let _ = until(&mut craft, 5, LightHelicopter::beheaded);
    let now = craft.reading().unwrap();
    assert!(!craft.beheaded() && (now.height - 30.0).abs() < 3.0, "{now:?}");
}

/// Flown at 3 m/s into a post, its blades break on it, each blow spending what bends a blade through; the shorter they
/// get the harder they shake, and the rotor tears off within a second. It falls the 6 m and lies still on the ground.
#[test]
fn blades_break_on_a_post_and_the_rotor_goes() {
    let mut craft = LightHelicopter::new(6.0, 0.0).unwrap();
    let post = craft.post((8.0, 1.0)).unwrap();
    let _ = until(&mut craft, 3, |_| false);
    craft.pilot.hold(6.0, 3.0);
    let _ = until(&mut craft, 6, |c| !c.struck().is_empty());
    let first = craft.struck()[0];
    let flung = first.thrown.unwrap();
    assert!(first.body == Some(post) && (first.energy.value() - 1_500.0).abs() < 1e-6);
    assert!((200.0..214.0).contains(&flung.velocity.0.length()), "a tip flies at {}", flung.velocity.0.length());
    let took = until(&mut craft, 2, LightHelicopter::beheaded);
    assert!(craft.beheaded() && took < 1.0, "the rotor held for {took} s");
    let _ = until(&mut craft, 5, |_| false);
    let now = craft.reading().unwrap();
    assert!(now.height < 0.3 && now.climb.abs() < 0.05 && now.speed.abs() < 0.05, "{now:?}");
}
