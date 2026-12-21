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
/// the ground, its steering, its hitch and its plough.
#[test]
fn c4_a_tractor_goes_on_bit_for_bit_from_a_save() {
    let site = || Scene::with(1, &[0]).unwrap().site;
    let r = crate::save::go_on(site(), site(), 6, 6).unwrap();
    assert_eq!(r.after[0], r.after[1], "{r:?}");
}
