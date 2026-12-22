//! Worn running gear (`tracks.md` §3.1, §3.3): the drag of dry joints and seized rollers on a machine that coasts, and a
//! chain that runs itself long.

use core::f64::consts::{FRAC_PI_3, PI, TAU};

use kn_physics::Drive;
use kn_track::detrack::Guide;
use kn_track::running::{Joint, Recoil, Seal, Undercarriage, WORN_OUT, bekker_internal};
use kn_units::{
    CubicMeters, Meters, MetersPerSecond, NewtonMeterSecondsPerRadian, NewtonMeters, Newtons, NewtonsPerMeter, Radians,
    SquareMeters,
};

use super::crawler::{MASS, RADIUS, RUN, SPROCKET, crawler};
use crate::{Guides, Plane, Wearing};

/// The test crawler's side: fifty links of 0.19 m on 0.35 m wheels, its rollers 0.18 m on 70 mm shafts.
fn guides() -> Guides {
    let m = Meters::new;
    let gear = Undercarriage {
        cords: None,
        chain: m(50.0 * 0.19),
        sprocket: m(RADIUS),
        idler: m(RADIUS),
        centres: m(RUN),
        weight: NewtonsPerMeter::new(2_450.0),
        spans: vec![m(RUN / 3.0); 3],
        cylinder: SquareMeters::new(PI * 0.05 * 0.05),
        recoil: Recoil { preload: Newtons::new(120e3), stiffness: NewtonsPerMeter::new(4.0e6), stroke: m(0.12) },
    };
    let guide = Guide { angle: Radians::new(FRAC_PI_3), height: m(0.04), friction: 0.3 };
    let joint = Joint { pitch: m(0.19), pin: m(0.036), bush: m(0.12) };
    let wearing = Wearing { joint, seal: Seal::Greased, roller: [m(0.07), m(0.18)], rollers: 7 };
    Guides::new(gear, guide, m(0.045)).unwrap().wearing(wearing)
}

/// Coasting from 1.5 m/s, the crawler slows by its running gear's drag over its mass and its sprockets' turning: Bekker's
/// law on a sound one, and on one whose joints are dry and three of whose rollers a side have seized, theirs besides.
#[test]
fn worn_running_gear_drags_a_coasting_crawler() {
    let slows = |worn: bool| {
        let road = Plane::slope(Radians::new(0.0));
        let mut c = crawler(Radians::new(0.0));
        let mut sides = [guides(), guides()];
        c.drive([-1.5 / RADIUS; 2]);
        for _ in 0..720 {
            c.step(&road);
        }
        for hub in c.hubs.clone() {
            let none = NewtonMeterSecondsPerRadian::new(0.0);
            c.world.set_joint_drive(hub, Drive::Torque { torque: NewtonMeters::new(0.0), damping: none });
        }
        if worn {
            for g in &mut sides {
                g.wear_to(0.0, Seal::Dry);
                assert!((0..3).all(|k| g.seize(k)) && !g.seize(7));
            }
        }
        let (mut from, mut drag) = (0.0, 0.0);
        for k in 0..240 {
            for (t, g) in c.tracks.iter_mut().zip(&mut sides) {
                let extra = g.drag(t);
                t.set_drag(extra);
                drag += extra.value() / 240.0;
            }
            c.step(&road);
            for (t, g) in c.tracks.iter().zip(&mut sides) {
                assert!(g.step(&c.world, t).is_none());
            }
            if k == 0 {
                from = c.world.velocity(c.frame).unwrap().0.x;
            }
        }
        ((from - c.world.velocity(c.frame).unwrap().0.x) * 240.0 / 239.0, from, drag)
    };
    let weight = Newtons::new(MASS * 9.806_65);
    // Each sprocket a disc turning with the belt.
    let turning = MASS + 2.0 * 0.5 * SPROCKET;
    let (sound, v, none) = slows(false);
    assert_eq!(none, 0.0);
    let bekker = |v: f64| bekker_internal(weight, MetersPerSecond::new(v)).value();
    let hand = bekker(v - 0.5 * sound) / turning;
    let (worn, w, drag) = slows(true);
    // 0.35 of three sevenths of the weight at the shafts' leverage, and what the dry joints add.
    let rollers = 0.35 * weight.value() * 3.0 / 7.0 * 0.07 / 0.18;
    eprintln!("slows {sound:.4} by hand {hand:.4}; worn {worn:.4}, drag {drag:.0} N, rollers' {rollers:.0}");
    assert!((sound - hand).abs() < 0.03 * hand, "{sound} against {hand}");
    assert!(drag > rollers && drag < 1.2 * rollers, "{drag} N of {rollers}");
    let hand = (bekker(w - 0.5 * worn) + drag) / turning;
    assert!((worn - hand).abs() < 0.03 * hand, "{worn} against {hand}");
}

/// A chain worn 3 % hangs its top run a third as slack again and more, and grease pumped in takes it up; a used chain goes
/// on wearing as it runs.
#[test]
fn a_worn_chain_hangs_slack_until_it_is_greased_up() {
    let mut g = guides();
    let set = g.sag().value();
    g.wear_to(WORN_OUT, Seal::Greased);
    let slack = g.sag().value();
    assert!(slack > 1.3 * set, "{slack} of {set}");
    // Half the chain's growth at the cylinder's bore.
    let growth = 0.03 * 50.0 * 0.19;
    g.bleed(CubicMeters::new(-0.5 * growth * PI * 0.05 * 0.05));
    assert!((g.sag().value() / set - 1.0).abs() < 0.02, "{} of {set}", g.sag().value());
    let mut c = crawler(Radians::new(0.0));
    c.drive([-1.5 / RADIUS; 2]);
    let before = g.stretch();
    for _ in 0..480 {
        c.step(&Plane::slope(Radians::new(0.0)));
        let _ = g.step(&c.world, &c.tracks[0]);
    }
    // 3 m or so of chain: `2 k T / (d l) · ½ d · 4 p / r · x / L / p`, `T` some kilonewtons.
    let ran = c.at().x;
    let grown = g.stretch() - before;
    let slid = 0.018 * 4.0 * 0.19 / RADIUS * ran / 9.5;
    let tension = grown * 0.19 / slid * (0.036 * 0.12) / (2.0 * 4e-14);
    eprintln!("ran {ran:.2} m, grew {grown:e}, at {tension:.0} N, sprocket's turns {:.2}", ran / (TAU * RADIUS));
    // Half the thrust that got the crawler going came on top of the chain's own tension.
    let own = g.settled().tension.value();
    assert!(tension > own && tension < own + 0.5 * MASS * 1.5, "{tension} on {own}");
}
