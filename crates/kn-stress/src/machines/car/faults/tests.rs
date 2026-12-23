//! Bad valves in the two boxes that have them.

use super::super::{CarRig, Gearing, Lever};

/// A car in drive, its accelerator at `foot`, driven until it does `speed` km/h.
fn driven(gearing: Gearing, foot: f64, speed: f64) -> CarRig {
    let mut c = CarRig::new(gearing).unwrap();
    c.run(1.0);
    c.shift(Lever::Drive);
    c.accelerate(foot);
    while c.reading().road < speed && c.reading().time < 60.0 {
        c.run(0.1);
    }
    c
}

/// The solenoid of clutch A jams shut in third: the engine flares with nothing to push, then the box finds fifth, which needs no A, and stays there; from rest it can only pull
/// away in fifth, slowly. Brake C jammed open leaves it second and sixth.
#[test]
fn a_jammed_solenoid_leaves_it_the_gears_without_that_pack() {
    let mut c = driven(Gearing::Automatic, 0.4, 45.0);
    let before = c.reading();
    c.spoil_valve();
    let (mut most, mut least) = (0.0_f64, f64::MAX);
    for _ in 0..20 {
        c.run(0.05);
        (most, least) = (most.max(c.reading().rpm.0), least.min(c.reading().push));
    }
    c.run(4.0);
    let r = c.reading();
    println!("{before:.1?}\n flared to {most:.0}, {least:.0} N\n{r:.1?}");
    assert!(most > before.rpm.0 + 700.0 && least < 0.2 * before.push);
    assert!(r.valves.limps && r.gear == Some(5) && r.push > 100.0);

    let pulls = |spoil: usize| {
        let mut c = CarRig::new(Gearing::Automatic).unwrap();
        c.run(1.0);
        (0..spoil).for_each(|_| {
            c.spoil_valve();
        });
        c.shift(Lever::Drive);
        c.accelerate(1.0);
        c.run(5.0);
        println!("{spoil}: {:.1?}", c.reading());
        (c.reading().road, c.reading().gear)
    };
    let (sound, dead, open) = (pulls(0), pulls(1), pulls(3));
    assert!(dead.1 == Some(5) && dead.0 < 0.6 * sound.0 && dead.0 > 5.0, "{sound:?} {dead:?}");
    assert!(open.1 == Some(2) && open.0 < sound.0 && open.0 > dead.0, "{open:?}");
}

/// Clutch A's cylinder leaks: its switch still tells of pressure, so nothing warns; floored in first it slips and burns.
#[test]
fn a_leaking_cylinder_burns_its_clutch() {
    let burnt = |spoil: usize| {
        let mut c = CarRig::new(Gearing::Automatic).unwrap();
        c.run(1.0);
        (0..spoil).for_each(|_| {
            c.spoil_valve();
        });
        c.shift(Lever::Drive);
        c.accelerate(1.0);
        let mut heat = 0.0;
        for _ in 0..240 * 3 {
            c.step();
            heat += c.reading().valves.burns[0] / 240.0;
        }
        println!("{spoil}: {heat:.0} J, {:.1?}", c.reading());
        (heat, c.reading())
    };
    let ((sound, quick), (leaks, slow)) = (burnt(0), burnt(2));
    assert!(leaks > 20.0 * sound.max(200.0) && !slow.valves.limps && slow.road < quick.road);
}

/// The belt's cylinders leak: floored, the belt slides on its pulleys and scores them, by Archard's law; and new seals alone do not bring back what it held.
#[test]
fn a_belt_that_slips_scores_its_pulleys() {
    let floored = |spoil: bool| {
        let mut c = CarRig::new(Gearing::Belt).unwrap();
        c.run(1.0);
        if spoil {
            c.spoil_valve();
        }
        c.shift(Lever::Drive);
        c.accelerate(1.0);
        c.run(8.0);
        println!("{spoil}: {:.2?}", c.reading());
        c.reading()
    };
    let (sound, leaks) = (floored(false), floored(true));
    assert!(sound.valves.belt[1] < 0.2e-6 && leaks.valves.belt[1] > 2e-6 && leaks.road < 0.9 * sound.road);
}
