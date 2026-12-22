//! C4's tractor, small: one tractor on T4's field, its wheels on their tyres on the loam, lets its six-body plough down
//! and ploughs its first furrow. Through the steady stretch of it the tractor holds its speed, its tyres slip forward
//! a little, and their pull balances what holds it back, the bodies' draft and the drag of their landsides' heels on
//! the furrow floor: at a steady speed the forces along the furrow sum to nothing (Newton's second law; the tractive
//! balance of Wong, *Theory of Ground Vehicles*, 4th ed., 2008, ch. 3, and Srivastava et al., *Engineering Principles
//! of Agricultural Machines*, 2nd ed., 2006, ch. 3). Every tick of soil stays accounted for, and the site hashes alike
//! on one thread and on many. The laps and their turns are the bench's (`examples/c4.rs`).

use super::Scene;
use super::scene::determinism;
use crate::terrain::tillage::SPEED;

#[test]
fn c4_a_tractor_pulls_its_plough_steadily_against_its_draft() {
    let Some(mut scene) = Scene::with(1, &[0]) else { panic!("the tractor was not built") };
    let (mut n, mut speed, mut pull, mut held) = (0.0, 0.0, 0.0, 0.0);
    let mut slips = Vec::new();
    for f in 0..760 {
        let _ = scene.frame();
        if f >= 700 {
            let r = scene.readings()[0].clone();
            speed += r.speed;
            pull += r.thrust.iter().sum::<f64>();
            held += r.draft + r.drag + r.resist.iter().map(|c| c.abs()).sum::<f64>();
            slips.extend(r.slip);
            n += 1.0;
        }
    }
    let (speed, pull, held) = (speed / n, pull / n, held / n);
    eprintln!(
        "speed {speed} m/s, pull {pull} N against {held} N, slips from {:?} to {:?}",
        slips.iter().copied().reduce(f64::min),
        slips.iter().copied().reduce(f64::max)
    );
    assert!(held > 5000.0, "nothing held it back: {held} N");
    assert!((speed - SPEED).abs() < 0.02 * SPEED, "{speed} m/s");
    assert!(slips.iter().all(|s| *s > 0.0 && *s < 0.15), "{slips:?}");
    assert!((pull - held).abs() < 0.05 * held, "pull {pull} N against {held} N");
    assert!(scene.site.balanced());
    let (wide, one) = determinism(1, 8);
    assert!(wide.is_some() && wide == one, "{wide:?} against {one:?}");
}

/// A tractor saved as it is let down goes on bit for bit from its save, read back into one never stepped: its tyres on
/// the ground, its steering, its hitch and its plough, its engine and its driveline.
#[test]
fn c4_a_tractor_goes_on_bit_for_bit_from_a_save() {
    let site = || Scene::powered(1, &[0]).unwrap().site;
    let r = crate::save::go_on(site(), site(), 6, 6).unwrap();
    assert_eq!(r.after[0], r.after[1], "{r:?}");
}

/// A tractor ploughs at its speed on its own engine. The power falls at each step as it must: from the turbine through the
/// box's open packs to the axles, and from the axles through its tyres' slip and their ruts to the plough, where a
/// four-wheel-drive tractor in soft tilled soil leaves 50 to 75 % (F. M. Zoz and R. D. Grisso, *Traction and Tractor
/// Performance*, ASAE Distinguished Lecture 27, 2003).
#[test]
fn c4_a_tractor_ploughs_on_its_own_engine() {
    let mut scene = Scene::powered(1, &[0]).unwrap();
    let (mut n, mut speed, mut sums) = (0.0, 0.0, [0.0; 3]);
    for f in 0..870 {
        let _ = scene.frame();
        let r = scene.readings().remove(0);
        if f >= 780 {
            assert!(r.working && r.slip.iter().all(|s| *s > 0.0 && *s < 0.15), "{r:?}");
            let [into, out] = r.power.unwrap().powers();
            n += 1.0;
            speed += r.speed;
            for (s, p) in sums.iter_mut().zip([into, out, r.draft * r.speed]) {
                *s += p;
            }
        }
    }
    let [into, axles, plough] = sums.map(|s| s / n);
    eprintln!("speed {} m/s, {into} W into the box, {axles} W at the axles, {plough} W on the plough", speed / n);
    assert!((speed / n - SPEED).abs() < 0.02 * SPEED, "{} m/s", speed / n);
    assert!((0.85..1.0).contains(&(axles / into)), "{axles} of {into} W");
    assert!((0.5..0.75).contains(&(plough / axles)), "{plough} of {axles} W");
}
