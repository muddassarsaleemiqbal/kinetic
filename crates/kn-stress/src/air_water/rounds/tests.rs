//! Craft far from the player against the same craft loaded at every step.

use kn_math::{DVec3, det};
use kn_physics::{BodyId, Pose};

use super::super::airfield::aw5;
use super::super::crew::Scene;
use super::super::fleet::aw1;
use super::{NEAR, PER_FRAME, Rounds, steps_to};
use crate::lod::Tiers;

/// Every body's pose and velocity.
fn read(scene: &Scene) -> Vec<(Pose, DVec3, DVec3)> {
    let world = scene.world();
    let one = |body: BodyId| world.pose(body).zip(world.velocity(body)).map(|(p, (v, w))| (p, v, w));
    world.bodies().filter_map(one).collect()
}

/// How far far craft come from their whole twins, and how lively either are.
#[derive(Debug, Default)]
struct Apart {
    /// The furthest any body of a craft is from its twin's at the end, m: the middle one's and the worst one's.
    place: [f64; 2],
    /// The most its up is turned from its twin's at the end, rad, likewise.
    turn: [f64; 2],
    /// How fast the middle one rises, m/s, and how fast it turns, rad/s, by the root of the mean square: theirs and their twins'.
    rise: [f64; 2],
    sway: [f64; 2],
    /// How many lie over by more than a right angle's two thirds: theirs and their twins'.
    over: [usize; 2],
    /// How far the furthest came, m.
    way: f64,
}

/// `make`'s craft over [`NEAR`] from the player with their loads worked out once a frame, for `seconds` beside the same scene run whole.
fn apart(make: fn(u32) -> Scene, seconds: u32) -> Apart {
    let (mut far, mut whole) = (make(1), make(1));
    far.set_tiers(Tiers::Reduced);
    whole.set_tiers(Tiers::Whole);
    let start = read(&whole);
    let mut out = Apart::default();
    let mut lone: Vec<usize> = Vec::new();
    let mut lively = vec![[[0.0; 2]; 2]; start.len()];
    for _ in 0..seconds * 60 {
        for scene in [&mut far, &mut whole] {
            for _ in 0..PER_FRAME {
                let _ = scene.step();
            }
        }
        let twins = [read(&far), read(&whole)];
        let eye = twins[1][0].0.position;
        // The hulls: what spins, a rotor or a wheel, goes with its own.
        let still = |k: usize| twins.iter().all(|t| t[k].0.position.distance(eye) > NEAR.1 && t[k].2.length() < 5.0);
        lone = (0..start.len()).filter(|&k| still(k)).collect();
        for &k in &lone {
            for (i, twin) in twins.iter().enumerate() {
                lively[k][0][i] += twin[k].1.y * twin[k].1.y;
                lively[k][1][i] += twin[k].2.length_squared();
            }
        }
    }
    assert!(!lone.is_empty(), "none is far");
    let (a, b) = (read(&far), read(&whole));
    let up = |p: &Pose| p.rotation * DVec3::Y;
    let sorted = |of: &dyn Fn(usize) -> f64| {
        let mut all: Vec<f64> = lone.iter().map(|&k| of(k)).collect();
        all.sort_by(f64::total_cmp);
        [all[all.len() / 2], all[all.len() - 1]]
    };
    out.place = sorted(&|k| a[k].0.position.distance(b[k].0.position));
    out.turn = sorted(&|k| up(&a[k].0).angle_between(up(&b[k].0)));
    out.over = [&a, &b].map(|all| lone.iter().filter(|&&k| up(&all[k].0).y < 0.5).count());
    out.way = sorted(&|k| b[k].0.position.distance(start[k].0.position))[1];
    let frames = f64::from(seconds * 60);
    let middle = |what: usize| [0, 1].map(|i| det::sqrt(sorted(&|k| lively[k][what][i])[0] / frames));
    (out.rise, out.sway) = (middle(0), middle(1));
    out
}

/// Each far craft has its round once a frame, a quarter of them at each step, and the first time at once for the steps to it.
#[test]
fn a_far_craft_has_one_round_a_frame() {
    for k in 0..9 {
        let rounds: Vec<u64> = (0..40).filter(|&n| steps_to(k, n) == PER_FRAME).collect();
        assert!(
            rounds.windows(2).all(|w| w[1] - w[0] == u64::from(PER_FRAME)) && rounds.len() == 10,
            "{k}: {rounds:?}"
        );
        let first = rounds[0];
        assert!((0..first).all(|n| n + u64::from(steps_to(k, n)) == first), "{k}");
    }
    let mut rounds = Rounds::new(2);
    let at = |x: f64| Some(DVec3::X * x);
    let near = |rounds: &Rounds| rounds.0.iter().map(|r| r.near).collect::<Vec<_>>();
    rounds.look(at(0.0), [at(NEAR.0 + 10.0), at(NEAR.1 + 10.0)].into_iter());
    assert_eq!(near(&rounds), [true, false], "one near stays near until it is well away");
    rounds.look(at(0.0), [at(NEAR.1 + 1.0), at(NEAR.0 + 10.0)].into_iter());
    assert_eq!(near(&rounds), [false, false], "and one far stays far until it is well in");
    rounds.look(None, [at(0.0), at(1e6)].into_iter());
    assert_eq!(near(&rounds), [true, true], "with no player to be far from all is run whole");
}

/// Boats in a storm and aircraft over 180 m from the player go where the same ones go that are loaded at every step, as lively. (Which of two seas a
/// boat on its beam falls from is anybody's guess.)
#[test]
fn far_craft_go_where_their_whole_twins_go() {
    let mut off = Vec::new();
    let boats: fn(u32) -> Scene = aw1;
    for (name, make, most) in [("boats", boats, [0.4, 0.015]), ("aircraft", aw5, [0.05, 0.002])] {
        let out = apart(make, 10);
        println!("{name}: {out:.3?}");
        let like = |[a, b]: [f64; 2]| (a - b).abs() < 0.25 * b + 0.002;
        if !(out.place[0] <= most[0]
            && out.turn[0] <= most[1]
            && like(out.rise)
            && like(out.sway)
            && out.over[0].abs_diff(out.over[1]) <= 1)
        {
            off.push(name);
        }
    }
    assert!(off.is_empty(), "{off:?}");
}
