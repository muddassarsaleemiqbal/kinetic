//! The wagon on jointed track (`rail.md` §6.1): the clatter of its wheels, each rail by its own joints, and the blow.

use kn_rail::creep::Railhead;
use kn_rail_network::{EdgeId, Joints};
use kn_units::Meters;

use super::wagon::{BODY, SET, Wagon, wagon};

const STEP: f64 = 1.0 / 240.0;

fn jointed(speed: f64, dip: f64, stagger: f64) -> Wagon {
    let mut w = wagon(0.0, speed, Railhead::Dry);
    let m = Meters::new;
    let joints = Joints { first: m(30.0), every: m(18.0), stagger: m(stagger), dip: m(dip), run: m(0.9) };
    assert!(w.network.joint(EdgeId(0), joints));
    w
}

/// Rolling at 20 m/s over 18 m rails that sag 5 mm at their joints, the wagon strikes each joint once a wheel, at `2 D V /
/// R` (Jenkins et al. 1974). Its axles are pinned to its deck with no springs, so what turns round in a joint is a
/// wheel's quarter of the whole wagon, in one step. Its mean load stays its weight's, and it loses no speed.
#[test]
fn a_wagon_clatters_over_jointed_rails() {
    let (speed, dip) = (20.0, 0.005);
    let mut w = jointed(speed, dip, 0.0);
    let hand = 2.0 * dip * speed / 0.9;
    let still = (BODY + 2.0 * SET) * 9.806_65 / 4.0;
    let mut struck = [0_u32; 4];
    let (mut hardest, mut most, mut least) = (0.0_f64, 0.0_f64, f64::MAX);
    let mut mean = 0.0;
    for i in 0..1_200 {
        w.step();
        for (k, blow) in w.sets.iter().flat_map(|s| s.blows()).enumerate() {
            if blow.value() > 0.0 {
                struck[k] += 1;
                hardest = hardest.max(blow.value());
            }
        }
        let load = w.sets[0].loads()[0].value();
        (most, least) = (most.max(load), least.min(load));
        if i >= 480 {
            mean += load / 720.0;
        }
    }
    let ran = w.along();
    eprintln!(
        "ran {ran:.1} m, struck {struck:?}, {hardest:.3} for {hand:.3} m/s, {least:.0} to {most:.0} N, mean {mean:.0} of {still:.0}"
    );
    assert!(struck.iter().all(|n| (5..=6).contains(n)), "{struck:?}");
    assert!((hardest / hand - 1.0).abs() < 0.02);
    let blow = still / 9.806_65 * hand / STEP;
    assert!(((most - still) / blow - 1.0).abs() < 0.25, "{most} for {still} and {blow}");
    assert!((mean / still - 1.0).abs() < 0.03, "{mean} of {still}");
    assert!((w.speed() - speed).abs() < 0.1, "{}", w.speed());
}

/// Joints staggered by half a rail knock one side and then the other, and the wagon rolls to and fro on them; on welded
/// rails it does neither.
#[test]
fn staggered_joints_knock_side_and_side_about() {
    let rolls = |dip: f64| {
        let mut w = jointed(12.0, dip, 9.0);
        let (mut order, mut lean) = (Vec::new(), 0.0_f64);
        for _ in 0..1_200 {
            w.step();
            let [left, right] = w.sets[0].blows().map(|b| b.value() > 0.0);
            assert!(!(left && right));
            if left || right {
                order.push(left);
            }
            let up = w.world.pose(w.body).unwrap().rotation * kn_math::DVec3::Y;
            lean = lean.max(up.dot(w.lateral).abs());
        }
        (order, lean)
    };
    let (order, lean) = rolls(0.008);
    assert!(order.len() >= 5 && order.windows(2).all(|p| p[0] != p[1]), "{order:?}");
    let welded = rolls(0.0).1;
    eprintln!("leans {lean:.5} rad on joints, {welded:.6} without");
    assert!(lean > 0.001 && lean > 10.0 * welded);
}
