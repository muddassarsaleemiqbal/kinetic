use core::f64::consts::PI;

use kn_physics::{BodyDesc, Material, Pose, Settings};
use kn_units::Seconds;

use super::boom::{INNER, Truss};
use super::*;
use crate::rig::cuboid;

fn runs(s: &mut Sprayer, seconds: f64, mut each: impl FnMut(&Sprayer)) {
    let ends = s.time + seconds;
    while s.time < ends {
        s.step();
        each(s);
    }
}

/// The mean time between the moments `x` rises through zero, sampled a step apart.
fn period(x: &[f64]) -> f64 {
    let rises = |(k, w): (usize, &[f64])| {
        (w[0] < 0.0 && w[1] >= 0.0).then(|| f64::from(u32::try_from(k).unwrap()) + w[0] / (w[0] - w[1]))
    };
    let at: Vec<f64> = x.windows(2).enumerate().filter_map(rises).collect();
    DT * (at.last().unwrap() - at[0]) / f64::from(u32::try_from(at.len() - 1).unwrap())
}

/// A uniform truss of 12 m and 240 kg clamped at its root, `E I` = 1.0 × 10⁶ N·m² fore and aft and four times that up and down: pulled forward at its end and let
/// go it swings at the first bending of a cantilever, `3.516 √(E I / m L⁴)`, 1.151 s a time (Blevins, Formulas for Natural Frequency and Mode Shape, 1979, table 8-1);
/// it bends its root by `m g L² / 2`; and sags `m g L⁴ / 8 E I`, 0.127 m. Cut in
/// five pieces it does all of that within a twentieth.
#[test]
fn a_boom_bends_as_a_cantilever() {
    let mut world = World::new(Settings { step: Seconds::new(DT), ..Settings::default() });
    let clamp = BodyDesc::fixed(cuboid(0.5, 0.5, 0.02), Material::STEEL, Pose::at(DVec3::Y * 5.0));
    let clamp = world.add_body(&clamp).unwrap();
    let even = Truss { long: 2.4, mass: 20.0, bends: [1.0e6, 4.0e6], ..INNER };
    let side = Side::new(&mut world, (clamp, 0.01, 1.0), &[even; 5], (false, 1)).unwrap();
    let end = |world: &World| side.point(world, 12.01, 0.0).unwrap();
    for _ in 0..60 {
        let at = end(&world);
        world.apply_force(side.pieces().last().unwrap(), DVec3::X * 1_000.0, at);
        world.step();
    }
    let mut swings = Vec::new();
    for _ in 0..240 * 8 {
        world.step();
        swings.push(end(&world).x);
    }
    for _ in 0..240 * 60 {
        world.step();
    }
    let (took, sag, root) = (period(&swings), 5.0 - end(&world).y, side.root(&world));
    println!("{took:.4} s a swing, {sag:.4} m of sag, {root:.1} N·m at its root");
    assert!((took / 1.1508 - 1.0).abs() < 0.05);
    assert!((sag / 0.1271 - 1.0).abs() < 0.05);
    assert!((root / 14_122.0 - 1.0).abs() < 1e-3);
}

/// On a bank of 0.10 m under one of its wheels the sprayer leans by the bank's 0.056 rad and its load's on the lower tyre, and the boom by its centring springs' share of that:
/// `k / (k + m g h)` = 0.3 / 1.3. Pinned, it leans all the way; let go, it comes there by swinging as a pendulum on
/// those springs, `2 π √(I / (k + m g h))`, and a twentieth slower for its damper.
#[test]
fn a_boom_hangs_level_on_a_bank() {
    let mut s = Sprayer::new(3_000.0).unwrap();
    let (mut inertia, mut mass) = (0.0, 0.0);
    let pieces = s.parts.sides.iter().flat_map(Side::pieces).chain([s.parts.centre]);
    let pivot = s.world.pose(s.parts.centre).unwrap().position.y + PIVOT;
    for b in pieces.collect::<Vec<_>>() {
        let (m, at) = (s.world.mass(b).unwrap(), s.world.pose(b).unwrap().position);
        mass += m.mass.value();
        inertia += m.inertia[0].value() + m.mass.value() * (at.z * at.z + (at.y - pivot).powi(2));
    }
    let hand = 2.0 * PI * (inertia / (1.3 * mass * G * PIVOT)).sqrt();
    s.lay(Lies::Bank);
    s.pin();
    s.stop();
    runs(&mut s, 16.0, |_| {});
    s.stop();
    runs(&mut s, 10.0, |_| {});
    // It rocks on its tyres for long.
    let (mut pinned, mut n) = ((0.0, 0.0), 0.0);
    runs(&mut s, 5.0, |s| {
        let (on, boom) = s.reading().leans;
        (pinned, n) = ((pinned.0 + on, pinned.1 + boom), n + 1.0);
    });
    let pinned = (pinned.0 / n, pinned.1 / n);
    s.pin();
    let mut leans = Vec::new();
    runs(&mut s, 40.0, |s| leans.push(s.reading().leans.1));
    let (on, boom) = s.reading().leans;
    let took = period(&leans.iter().map(|l| l - on * 0.3 / 1.3).collect::<Vec<_>>());
    println!(
        "pinned {pinned:.4?}; let go, the sprayer {on:.4} rad, the boom {boom:.4}; {took:.2} s a swing, {hand:.2}"
    );
    assert!((-0.075..-0.056).contains(&on) && (boom / on - 0.3 / 1.3).abs() < 0.01);
    assert!((took / (hand / (1.0_f64 - 0.09).sqrt()) - 1.0).abs() < 0.05);
    assert!((pinned.1 / pinned.0 - 1.0).abs() < 0.02);
}

/// Over ruts a pinned boom's ends go up and down as the sprayer rolls and a hanging one's far less; both whip it, so that patches at its ends have more or less than
/// their dose. The nozzles draw 48 × 1.2 L/min. A post folds the tip back, and it swings out again.
#[test]
fn ruts_whip_a_boom_and_a_post_folds_its_tip() {
    let go = |pinned: bool| {
        let mut s = Sprayer::new(3_000.0).unwrap();
        if pinned {
            s.pin();
        }
        s.stop();
        runs(&mut s, 6.0, |_| {});
        s.spray();
        runs(&mut s, 12.0, |_| {});
        let (level, before) = (s.reading(), s.reading().tank.0);
        s.lay(Lies::Ruts);
        let (mut low, mut high) = (f64::INFINITY, 0.0_f64);
        runs(&mut s, 24.0, |s| {
            low = low.min(s.reading().ends[1]);
            high = high.max(s.reading().ends[1]);
        });
        (s, level, before, high - low)
    };
    let ((mut s, level, before, hung), (p, .., pinned)) = (go(false), go(true));
    println!(
        "ends go {hung:.3} m, pinned {pinned:.3}; dose {level:.3?} {:.3?}, pinned {:.3?}",
        s.reading().dose,
        p.reading().dose
    );
    let drawn = before - s.reading().tank.0;
    assert!((drawn - 48.0 * 1.2 * 24.0 / 60.0).abs() < 0.1, "{drawn}");
    assert!((level.dose.0 - 1.0).abs() < 0.05 && (level.dose.1 - 1.0).abs() < 0.05);
    let r = s.reading().dose;
    assert!(r.0 < 0.85 && r.1 > 1.2);
    assert!(pinned > 2.0 * hung);
    s.lay(Lies::Level);
    assert!(s.post());
    let mut most = 0.0_f64;
    runs(&mut s, 10.0, |s| most = most.max(s.reading().swung[1].abs()));
    let after = s.reading();
    println!("folded {most:.2} rad, then {after:.3?}");
    assert!(most > 0.8 && after.swung[1].abs() < 0.03 && after.swung[0].abs() < 0.03);
}
