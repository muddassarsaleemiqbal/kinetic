//! C4's tractor, small: one tractor on T4's field, its wheels on their tyres on the loam, lets its six-body plough down
//! and ploughs its first furrow. Through the steady stretch of it the tractor holds its speed, its tyres slip forward
//! a little, and their pull balances what holds it back, the bodies' draft and the drag of their landsides' heels on
//! the furrow floor: at a steady speed the forces along the furrow sum to nothing (Newton's second law; the tractive
//! balance of Wong, *Theory of Ground Vehicles*, 4th ed., 2008, ch. 3, and Srivastava et al., *Engineering Principles
//! of Agricultural Machines*, 2nd ed., 2006, ch. 3). Every tick of soil stays accounted for, and the site hashes alike
//! on one thread and on many. The laps and their turns are the bench's (`examples/c4.rs`).

use std::sync::atomic::Ordering::Relaxed;

use kn_units::Meters;

use super::scene::determinism;
use super::{Asks, CLAY, Fitted, Guard, Holds, Implement, Scene};
use crate::terrain::tillage::{FURROW, SPEED};

#[test]
fn c4_a_tractor_pulls_its_plough_steadily_against_its_draft() {
    let Some(mut scene) = Scene::with(1, &[0]) else { panic!("the tractor was not built") };
    let (mut n, mut speed, mut pull, mut held, mut depth) = (0.0, 0.0, 0.0, 0.0, 0.0);
    let mut slips = Vec::new();
    for f in 0..960 {
        let _ = scene.frame();
        if f >= 900 {
            let r = scene.readings()[0].clone();
            speed += r.speed;
            depth += r.depth;
            pull += r.thrust.iter().sum::<f64>();
            held += r.draft + r.drag + r.resist.iter().map(|c| c.abs()).sum::<f64>();
            slips.extend(r.slip);
            n += 1.0;
        }
    }
    let (speed, pull, held, depth) = (speed / n, pull / n, held / n, depth / n);
    eprintln!(
        "{depth:.3} m deep, speed {speed} m/s, pull {pull} N against {held} N, slips from {:?} to {:?}",
        slips.iter().copied().reduce(f64::min),
        slips.iter().copied().reduce(f64::max)
    );
    assert!((depth - FURROW).abs() < 0.005, "{depth} m deep");
    assert!(held > 5000.0, "nothing held it back: {held} N");
    assert!((speed - SPEED).abs() < 0.02 * SPEED, "{speed} m/s");
    assert!(slips.iter().all(|s| *s > 0.0 && *s < 0.15), "{slips:?}");
    assert!((pull - held).abs() < 0.05 * held, "pull {pull} N against {held} N");
    assert!(scene.site.balanced());
    let [one, wide] = determinism(1, 8);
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

/// A tractor ploughs at its speed on its own engine. The power falls at each step as it must: from the turbine through the box's open packs to the axles, and from the
/// axles through its tyres' slip and their drag to the plough. By ASABE D497.5's own equations for tyres on soil, that leaves `(1 − s) P / (P + ρ W)` for a pull `P`,
/// with `ρ = 1 / B_n + 0.04 + 0.5 s / √B_n` of each tyre's load, `B_n` 80 on soil as hard as this field's traffic has pressed it (`docs/decisions.md` §986).
#[test]
fn c4_a_tractor_ploughs_on_its_own_engine() {
    let mut scene = Scene::powered(1, &[0]).unwrap();
    let (mut n, mut speed, mut sums) = (0.0, 0.0, [0.0; 5]);
    for f in 0..960 {
        let _ = scene.frame();
        let r = scene.readings().remove(0);
        if f >= 900 {
            assert!(r.working && r.slip.iter().all(|s| *s > 0.0 && *s < 0.15), "{r:?}");
            let [into, out] = r.power.unwrap().powers();
            n += 1.0;
            speed += r.speed;
            let slip = r.slip.iter().zip(&r.loads).map(|(s, w)| s * w).sum::<f64>() / r.loads.iter().sum::<f64>();
            let holds: f64 =
                r.slip.iter().zip(&r.loads).map(|(s, w)| (1.0 / 80.0 + 0.04 + 0.5 * s / 80.0_f64.sqrt()) * w).sum();
            let leaves = (1.0 - slip) * r.draft / (r.draft + holds);
            for (s, p) in sums.iter_mut().zip([into, out, r.draft * r.speed, leaves, slip]) {
                *s += p;
            }
        }
    }
    let [into, axles, plough, standard, slip] = sums.map(|s| s / n);
    eprintln!(
        "speed {} m/s, {into} W into the box, {axles} W at the axles, {plough} W on the plough: {} for {standard}, slip {slip}",
        speed / n,
        plough / axles
    );
    // The driver has the engine at its governor's stop, 5 % over its rated speed; what the converter and the tyres slip under this pull is off their speed.
    assert!((-0.04..0.01).contains(&(speed / n / SPEED - 1.0)), "{} m/s", speed / n);
    assert!((0.85..1.0).contains(&(axles / into)), "{axles} of {into} W");
    assert!((plough / axles / standard - 1.0).abs() < 0.05, "{plough} of {axles} W, where the standard has {standard}");
}

/// A band of clay across the loam pulls three times as hard on the plough as the loam. With the lift holding the plough's place the tractor has to pull all of it, its
/// wheels slipping. Following the pull, the lift brings the plough up some centimetres as the clay loads it, and the tractor goes on through with half
/// the pull and nearly its speed, and gets further: what the draft control of British patent 253,566 is for.
#[test]
fn draft_control_eases_the_plough_through_clay() {
    // The mean depth, m, and pull, N, in the loam before the band and well into it, and where the plough is at the end and its tractor's speed.
    let through = |holds: Holds| {
        let mut scene = Scene::banded(1, &[2], None).unwrap();
        let (mut means, mut end) = ([[0.0; 3]; 2], (0.0, 0.0));
        for f in 0..1_600 {
            let _ = scene.frame();
            let r = scene.readings().remove(0);
            // Once the plough has settled at its depth: the pull it is set to is what has been usual.
            if f == 1000 {
                scene.follow(holds);
            }
            // The bodies stand 3 to 7 m behind the rear axle.
            let bodies = r.plough.x;
            for (m, (from, to)) in
                means.iter_mut().zip([(CLAY[0] - 8.0, CLAY[0] - 3.0), (CLAY[0] + 6.0, CLAY[1] - 3.0)])
            {
                if (from..to).contains(&bodies) && r.working && f > 1060 {
                    *m = [m[0] + r.depth, m[1] + r.draft, m[2] + 1.0];
                }
            }
            end = (bodies, r.speed);
        }
        (means.map(|[d, p, n]| [d / n, p / n]), end)
    };
    let (place, pull) = std::thread::scope(|s| {
        let place = s.spawn(|| through(Holds::Place));
        let pull = through(Holds::Pull);
        (place.join().unwrap(), pull)
    });
    println!("position control: {place:.3?}; draft control: {pull:.3?}");
    let ([[loam, light], [deep, hard]], (behind, _)) = place;
    assert!((loam - FURROW).abs() < 0.01 && deep > loam && hard > 2.5 * light, "{deep} m deep, {hard} N");
    let ([[before, _], [clay, heavy]], (at, speed)) = pull;
    assert!((before - loam).abs() < 0.005 && (0.02..0.08).contains(&(before - clay)), "{clay} m deep");
    assert!(heavy > 1.2 * light && heavy < 0.6 * hard, "{heavy} N");
    assert!(at > CLAY[0] + 10.0 && speed > 0.8 * SPEED && at > behind, "at {at} m against {behind}, {speed} m/s");
}

/// A plough meets stones of a till with its bodies on legs. On rams the legs give and come back to their work, and the plough goes on at its depth. On shear
/// bolts, stiffer, a stone's knock takes the bolt, its body trails, and the others plough on. Every tick of soil and rock is accounted for, and a save of it goes on
/// bit for bit. Which legs a stone knocks, and how hard, hangs on the last bits of the tractor's path, so nothing is asked of any one leg (that a ram lets its leg over a
/// stone that stands fast, and sets it again, is `kn-couple-terrain`'s `leg.rs`), and the depth and the speed are the means of the last fourteen seconds' work: that of three
/// seconds is 18 to 24 cm deep, by the stones there.
#[test]
fn a_plough_goes_on_through_stones_its_legs_let_it_over() {
    // Set by the first of the ploughs on bolts to lose one.
    let gone = std::sync::atomic::AtomicBool::new(false);
    let through = |guard: Guard, strip: u32| {
        let mut scene = Scene::stony(&[strip], None, guard).unwrap();
        let mut went = Vec::new();
        for _ in 0..1_200 {
            let _ = scene.frame();
            let r = scene.readings().remove(0);
            went.push((r.depth, r.speed));
        }
        assert!(scene.site.balanced());
        let mut r = scene.readings().remove(0);
        (r.depth, r.speed) =
            went.iter().rev().take(840).fold((0.0, 0.0), |(d, v), w| (d + w.0 / 840.0, v + w.1 / 840.0));
        // A stone that takes a bolt is met every thirty seconds or so: where none of them has met one yet, they go on till one does.
        let lost = |scene: &Scene| scene.readings().iter().flat_map(|r| &r.legs).any(|l| l.snapped && l.swung > 0.3);
        for _ in 0..if guard == Guard::BOLT { 3_600 } else { 0 } {
            if lost(&scene) {
                gone.store(true, Relaxed);
            }
            if gone.load(Relaxed) {
                break;
            }
            let _ = scene.frame();
        }
        r.legs = scene.readings().remove(0).legs;
        r
    };
    let (ram, bolts) = std::thread::scope(|s| {
        let ram = s.spawn(|| through(Guard::RAM, 2));
        let bolts = [1, 3, 5].map(|strip| s.spawn(move || through(Guard::BOLT, strip)));
        (ram.join().unwrap(), bolts.map(|b| b.join().unwrap()))
    });
    for r in core::iter::once(&ram).chain(&bolts) {
        println!("{:.3} m deep at {:.2} m/s, legs {:?}", r.depth, r.speed, r.legs);
        assert!((r.speed - SPEED).abs() < 0.03 * SPEED, "{} m/s", r.speed);
    }
    let up = ram.legs.iter().filter(|l| l.swung.abs() > 0.02).count();
    assert!(up <= 1 && ram.legs.iter().all(|l| !l.snapped), "{:?}", ram.legs);
    assert!((ram.depth - FURROW).abs() < 0.015, "{} m deep", ram.depth);
    let trail: Vec<bool> = bolts.iter().flat_map(|b| &b.legs).map(|l| l.snapped && l.swung > 0.3).collect();
    assert!(trail.contains(&true) && trail.contains(&false), "{bolts:?}");
    let site = || Scene::stony(&[0], None, Guard::RAM).unwrap().site;
    let r = crate::save::go_on(site(), site(), 6, 6).unwrap();
    assert_eq!(r.after[0], r.after[1], "{r:?}");
}

/// Shares worn 20 mm back have lost their suction and push the plough up: they stand 6 mm over their heels, and their blunt edges bear on the ground. A plough of
/// 250 kg a furrow stays in loam all the same, by its weight. But its tractor pulls harder, and the heels carry most of what its lift held up. A light plough comes out (`kn-couple-terrain`'s
/// `a_worn_share_loses_its_suction_and_the_plough_rides_out`).
#[test]
fn a_heavy_plough_stays_in_on_worn_shares_and_pulls_harder() {
    let ploughs = |worn: f64| {
        let mut scene = Scene::fitted(&[0], &Fitted { guard: Some(Guard::RAM), ..Fitted::default() }).unwrap();
        scene.ask(Asks::Wear(Meters::new(worn)));
        let (mut draft, mut lift, mut depth) = (0.0, 0.0, 0.0);
        for f in 0..960 {
            let _ = scene.frame();
            if f >= 900 {
                let r = scene.readings().remove(0);
                (draft, lift, depth) = (draft + r.draft / 60.0, lift + r.lift / 60.0, depth + r.depth / 60.0);
            }
        }
        [draft, lift, depth]
    };
    let (new, old) = std::thread::scope(|s| {
        let old = s.spawn(|| ploughs(0.02));
        (ploughs(0.0), old.join().unwrap())
    });
    println!("draft, lift and depth: new {new:.3?}, worn {old:.3?}");
    assert!((new[2] - FURROW).abs() < 0.005 && (old[2] - FURROW).abs() < 0.01);
    assert!((1.02..1.15).contains(&(old[0] / new[0])) && old[1] < 0.5 * new[1]);
}

/// A tandem disc harrow lies on its discs, its lift let down, and goes some 14 cm into the pressed loam by its 60 kg a disc. It pulls back within the half that ASABE D497.5 gives its row
/// for a tandem disc harrow working unbroken ground (`D = 0.88 (309 + 16 S) W T` in medium soil, `S` km/h, `W` m, `T` cm). Its discs roll at `v cos β / R`, its gangs' pushes to the side come to
/// nothing, and the way it goes stays straight. Every tick of soil is accounted for, and a save of it goes on bit for bit.
#[test]
fn a_disc_harrow_rolls_in_by_its_weight_and_pulls_as_the_standard_has_it() {
    let harrow = Fitted { implement: Implement::Harrow, ..Fitted::default() };
    let mut scene = Scene::fitted(&[2], &harrow).unwrap();
    let from = scene.readings()[0].at.z;
    (0..600).for_each(|_| {
        let _ = scene.frame();
    });
    let r = scene.readings().remove(0);
    let wide = 2.0 * 6.0 * 0.23;
    let standard = 0.88 * (309.0 + 16.0 * 3.6 * r.speed) * wide * 100.0 * r.depth;
    println!(
        "{:.3} m deep at {:.2} m/s, draft {:.0} N against {standard:.0}, gangs {:?}",
        r.depth, r.speed, r.draft, r.gangs
    );
    assert!((0.10..0.18).contains(&r.depth) && (r.speed - SPEED).abs() < 0.02 * SPEED);
    assert!((r.draft / standard - 1.0).abs() < 0.25, "{} N against {standard}", r.draft);
    let rolls = SPEED * libm::cos(18f64.to_radians()) / 0.28;
    assert!(r.gangs.len() == 4 && r.gangs.iter().all(|g| (g.turns / rolls - 1.0).abs() < 0.01), "{:?}", r.gangs);
    assert!((r.at.z - from).abs() < 0.05, "it went {} m aside", r.at.z - from);
    // Its front left gang's bearing seizes: the discs stop, and are dragged through.
    scene.ask(Asks::Seize);
    (0..120).for_each(|_| {
        let _ = scene.frame();
    });
    let stuck = scene.readings().remove(0);
    println!("with its bearing seized {:.0} N, gangs {:?}", stuck.draft, stuck.gangs);
    assert!(stuck.gangs[0].turns.abs() < 1e-3 && stuck.gangs[0].draft > 1.1 * r.gangs[0].draft);
    assert!((stuck.gangs[1].turns / rolls - 1.0).abs() < 0.01 && scene.site.balanced());
    let site = || Scene::fitted(&[0], &harrow).unwrap().site;
    let kept = crate::save::go_on(site(), site(), 6, 6).unwrap();
    assert_eq!(kept.after[0], kept.after[1], "{kept:?}");
}
