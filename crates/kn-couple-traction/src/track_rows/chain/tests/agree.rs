//! TR-07 (`tracks.md` §8): the link chain and the analytic belt under one machine on one ground, and a track that goes
//! from one to the other and back as it drives; and the standing chain against the published laws of its parts, TR-02's
//! pressure under the rollers and TR-04's sag.

use kn_math::DVec3;
use kn_terrain_soil::SoilKind;
use kn_track::pressure::{Cell, Rollers};
use kn_units::{Meters, Newtons};

use super::rig::{Rig, Tier};
use super::{LINK, SPACING, chain};
use crate::track_rows::tests::crawler::MASS;

/// Five metres of the soil table's sandy loam, in 40 µm units.
const LOAM: [(SoilKind, i64); 1] = [(SoilKind::Loam, 125_000)];
const WEIGHT: f64 = 0.5 * MASS * 9.806_65;

/// The means over `steps` steps of the bed's pull on the machine along the track and its moment on it, and of the
/// ground's load on the track.
fn mean(rig: &mut Rig, steps: u32) -> [f64; 3] {
    let mut sum = [0.0; 3];
    for _ in 0..steps {
        rig.step();
        for (s, x) in sum.iter_mut().zip([rig.bed()[0], rig.bed()[2], rig.ground()[1]]) {
            *s += x / f64::from(steps);
        }
    }
    sum
}

/// The top run's bend between its carriers (1/m, by the parabola through its ends and its middle), its tension there and
/// the ground run's, N.
fn shape(rig: &Rig) -> [f64; 3] {
    let Tier::Links(track) = &rig.track else { return [0.0; 3] };
    let pin = |l: &kn_physics::BodyId| rig.world.pose(*l).unwrap().transform_point(DVec3::new(-0.095, -0.05, 0.0));
    let pins: Vec<DVec3> = track.links().iter().map(pin).collect();
    let pulls: Vec<f64> = track.tensions(&rig.world).iter().map(|t| t.value()).collect();
    let mean = |own: &dyn Fn(&DVec3) -> bool| {
        let pulls: Vec<f64> = pins.iter().zip(&pulls).filter(|(p, _)| own(p)).map(|(_, t)| *t).collect();
        pulls.iter().sum::<f64>() / pulls.iter().map(|_| 1.0).sum::<f64>()
    };
    // The carriers stand 1.2 m apart at x −0.6 and 0.6.
    let top = |p: &DVec3| p.y > 0.5 && p.x.abs() < 0.55;
    let span: Vec<DVec3> = pins.iter().copied().filter(|p| top(p)).collect();
    let (first, last) = (span[0], *span.last().unwrap());
    let middle = *span.iter().min_by(|a, b| a.x.abs().total_cmp(&b.x.abs())).unwrap();
    let chord = first.y + (last.y - first.y) * (middle.x - first.x) / (last.x - first.x);
    let bend = 2.0 * (chord - middle.y) / ((middle.x - first.x) * (last.x - middle.x));
    [bend, mean(&top), mean(&|p| p.y < 0.12 && p.x.abs() < 1.4)]
}

/// Set down on loam, the chain carries the machine; its rollers press the soil as Garber and Wong's belt between
/// rollers does under the chain's own tension (`kn_track::pressure`, TR-02), within a quarter; and its top run hangs
/// between its two carriers by the parabola its weight and its tension ask for, `δ = w l² / 8 T` (Meriam & Kraige,
/// *Statics*, 7th ed., 2012, §5/8; TR-04), within a tenth.
#[test]
fn a_standing_chain_bears_and_hangs_as_the_published_belt() {
    let mut rig = Rig::new(&LOAM, chain(), true);
    rig.set_down();
    mean(&mut rig, 120);
    // The top run swings on; its mean shape and pulls are the standing ones.
    let steps = 240;
    let mut means = [0.0; 4];
    for _ in 0..steps {
        rig.step();
        let [bend, top, run] = shape(&rig);
        for (m, x) in means.iter_mut().zip([rig.ground()[1], bend, top, run]) {
            *m += x / f64::from(steps);
        }
    }
    let [load, bend, tension, pull] = means;
    assert!((load - WEIGHT).abs() < 0.01 * WEIGHT, "carries {load} N of {WEIGHT} N");
    let hung = LINK / 0.19 * 9.806_65 / tension;
    let rollers =
        Rollers { count: 7, pitch: Meters::new(0.19), width: Meters::new(0.6), run: Meters::new(7.0 * SPACING) };
    let law = SoilKind::Loam.params().sinkage;
    let cell = Cell::solve(&rollers, &law, Newtons::new(pull), Newtons::new(WEIGHT)).unwrap();
    let sunk = 1.0 - rig.world.pose(rig.frame).unwrap().position.y;
    let want = cell.wheel_sinkage().value();
    eprintln!(
        "carries {load:.0} N; top run {tension:.0} N bends {bend:.4} against {hung:.4} 1/m; sank {:.1} mm against {:.1} mm at {pull:.0} N",
        sunk * 1e3,
        want * 1e3
    );
    assert!((bend - hung).abs() < 0.1 * hung, "hangs {bend} against {hung}");
    assert!((sunk - want).abs() < 0.25 * want, "sank {sunk} against {want}");
}

/// Drawn over loam at 10 % slip, the chain and the belt pull alike, within 10 %; then the running chain gives way to
/// the belt, and the belt to a chain laid afresh, and a tenth of a second on the pull is what it was,
/// within a fifth, and the sprocket turns as it did, within its ripple's 5 %.
#[test]
fn tr07_the_two_tiers_pull_alike_and_take_over_from_each_other() {
    let (belt, along) = (1.0, 0.9);
    let run = |links: bool| {
        let mut rig = Rig::new(&LOAM, chain(), links);
        rig.set_down();
        for k in 1..=120 {
            let share = f64::from(k) / 120.0;
            rig.carry(share * along, 0.0, share * belt);
            rig.step();
        }
        for _ in 0..480 {
            rig.step();
        }
        let pull = -mean(&mut rig, 240)[0];
        (rig, pull)
    };
    let ((_, simple), (mut rig, full)) = (run(false), run(true));
    let depth = |rig: &Rig| 1.0 - rig.world.pose(rig.frame).unwrap().position.y;
    eprintln!("belt pulls {simple:.0} N, links {full:.0} N, {:.1} mm deep", depth(&rig) * 1e3);
    assert!((simple - full).abs() < 0.1 * full, "belt {simple} N against links {full} N");
    let turn = |rig: &Rig| rig.world.velocity(rig.mount.sprocket).unwrap().1.z;
    for tier in ["belt", "links"] {
        let (spin, was) = (turn(&rig), depth(&rig));
        rig.switch();
        let first = -mean(&mut rig, 24)[0];
        let then = -mean(&mut rig, 120)[0];
        eprintln!(
            "to {tier}: {first:.0} N then {then:.0} N; sprocket {spin:.3} then {:.3} rad/s; {:.1} then {:.1} mm deep",
            turn(&rig),
            was * 1e3,
            depth(&rig) * 1e3
        );
        assert!((then - full).abs() < 0.2 * full, "{tier}: {then} N after {first} N, from {full} N");
        assert!((turn(&rig) - spin).abs() < 0.05 * spin.abs(), "{tier}: the sprocket turns {} of {spin}", turn(&rig));
    }
}

/// Turned on the spot on loam at 1 rad/s, both tiers resist alike, within 10 % (TR-07's pivot moment).
#[test]
fn tr07_the_two_tiers_resist_a_pivot_alike() {
    let moment = |links: bool| {
        let mut rig = Rig::new(&LOAM, chain(), links);
        rig.set_down();
        rig.carry(0.0, 1.0, 0.0);
        for _ in 0..24 {
            rig.step();
        }
        mean(&mut rig, 24)[1]
    };
    let (simple, full) = (moment(false), moment(true));
    eprintln!("belt {simple:.0} N m, links {full:.0} N m");
    assert!((simple - full).abs() < 0.1 * full, "belt {simple} N m against links {full} N m");
}

/// Held on the spot, its belt run round at 0.5 m/s, the machine digs itself in (`terrain.md` §3.3), and in two seconds
/// twice as deep as it stood on either tier, both alike within a fifth: no faster than 0.115 of its belt's speed
/// and never past 3.78 times the depth its load presses it to (Baek et al. 2020).
#[test]
fn a_spinning_track_digs_itself_in() {
    let deep = [false, true].map(|links| {
        let mut rig = Rig::new(&LOAM, chain(), links);
        rig.set_down();
        rig.carry(0.0, 0.0, 0.5);
        for _ in 0..480 {
            rig.step();
        }
        1.0 - rig.world.pose(rig.frame).unwrap().position.y
    });
    let [belt, links] = deep;
    eprintln!("belt {:.1} mm deep, links {:.1} mm", belt * 1e3, links * 1e3);
    assert!((belt / links - 1.0).abs() < 0.2);
    assert!(deep.iter().all(|&z| z > 0.04 && z < 0.026 * 3.78), "{deep:?}");
}
