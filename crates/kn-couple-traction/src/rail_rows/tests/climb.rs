//! RL-04 on the wagon (`rail.md` §8): its wheelsets held at an angle of attack, rolling, and pushed sideways until a
//! flange climbs its rail. Nadal's limit (Nadal 1908; Wickens 2003, §2.3) is `(tan δ − μ) / (1 + μ tan δ)` for a flange
//! at `δ` sliding down its rail's gauge face with friction `μ`; the flange's slip runs partly along the rail too, and
//! only the share of the friction disc across the face, `μ |s_across| / |s|`, holds it (Elkins & Wu 1999), so the hand
//! value takes that share from the flange's own slip.

use std::f64::consts::PI;

use kn_align::{Piece, Plan, Pose as Place};
use kn_math::DVec3;
use kn_rail::creep::Railhead;
use kn_rail::derail::climb::nadal;
use kn_rail::section::Section;
use kn_rail::table::{ContactTable, Pair};
use kn_units::{Meters, MetersPerSecond, Radians, RadiansPerMeter};
use libm::{asin, atan, sqrt};

use super::wagon::Wagon;

use super::wagon::on;

const STEP: f64 = 5e-5;

fn m(v: f64) -> Meters {
    Meters::new(v)
}

fn section(start: (f64, f64, f64), pieces: &[Piece]) -> Section {
    let pose = Place { x: m(start.0), z: m(start.1), heading: Radians::new(start.2) };
    Section::new(&Plan::new(pose, pieces).unwrap(), m(STEP)).unwrap()
}

/// `kn_rail`'s flanged wheel: a 1:40 tread from 60 mm out, a 15 mm root and a 70° flange 20 mm long.
fn flanged() -> Section {
    let tread = atan(1.0 / 40.0);
    let flange = 70f64.to_radians();
    section(
        (0.06, 0.46 - 0.06 / 40.0, PI - tread),
        &[
            Piece::Line { length: m(0.0898 * sqrt(1.0 + 1.0 / 1600.0)) },
            Piece::Arc { length: m(0.015 * (flange - tread)), curvature: RadiansPerMeter::new(-1.0 / 0.015) },
            Piece::Line { length: m(0.02) },
        ],
    )
}

/// `kn_rail`'s rail head: a 300 mm crown and 13 mm corners down to 1:20 faces.
fn crowned() -> Section {
    let (face, top) = (atan(20.0), asin(0.025 / 0.3));
    let pieces = [
        Piece::Line { length: m(0.012) },
        Piece::Arc { length: m(0.013 * (face - top)), curvature: RadiansPerMeter::new(-1.0 / 0.013) },
        Piece::Arc { length: m(0.3 * 2.0 * top), curvature: RadiansPerMeter::new(-1.0 / 0.3) },
        Piece::Arc { length: m(0.013 * (face - top)), curvature: RadiansPerMeter::new(-1.0 / 0.013) },
        Piece::Line { length: m(0.012) },
    ];
    let at = Plan::new(Place { x: m(0.0), z: m(0.0), heading: Radians::new(face) }, &pieces)
        .unwrap()
        .sample(m(0.012 + 0.013 * (face - top) + 0.3 * top))
        .pose;
    section((-at.x.value(), -at.z.value(), face), &pieces)
}

pub fn table() -> ContactTable {
    let pair = Pair {
        wheel: flanged(),
        rail: crowned(),
        taping: m(0.75),
        rail_at: m(0.75),
        incline: Radians::new(atan(1.0 / 40.0)),
    };
    ContactTable::new(&pair).unwrap()
}

/// What one push found on the wagon's leading wheelset, whose left wheel flanges.
struct Climb {
    /// The left wheel's whole `Y/Q` the first step it stood on its flange alone, its tread lifted clear.
    onset: f64,
    /// Nadal's limit at that step, with the friction share of the flange's slip.
    hand: f64,
    /// The worst relative difference between the flange's own `Y/Q` and Nadal's while it slid on its gauge face with
    /// the tread still bearing: a flange sliding down its face stands at Nadal's limit whatever its load.
    sliding: f64,
    /// Whether the wheel climbed: its centre 2 mm past where the flange first touched, after the onset.
    climbed: bool,
}

/// Nadal's limit for the leading wheelset's left flange as it stands, the flange's friction over its normal force, the
/// friction it slides at and that friction's share across the gauge face: `None` where the flange is clear.
fn nadal_now(w: &Wagon, up: DVec3) -> Option<(f64, f64, f64, f64)> {
    let set = w.sets.first()?;
    let flange = set.flange_pushes()[0];
    let load = set.flange_loads()[0].value();
    if load < 1.0 {
        return None;
    }
    let normal = set.flange_normals()[0];
    let angle = libm::acos(normal.dot(up).clamp(-1.0, 1.0));
    let [along, across] = set.flange_slips()[0].map(MetersPerSecond::value);
    let slip = sqrt(along * along + across * across);
    let mu = Railhead::FlangeDry.adhesion().at(MetersPerSecond::new(slip));
    let share = if slip > 0.0 { mu * across.abs() / slip } else { 0.0 };
    let friction = sqrt((flange.length_squared() - load * load).max(0.0));
    Some((nadal(Radians::new(angle), share), friction / load, mu, share))
}

/// The wagon rolling at 5 m/s, its wheelsets yawed `yaw` towards the left rail, pushed left at its axles' height by a
/// force growing at 100 kN/s, from just short of where its flanges touch. It rolls a second first, unpushed, while its
/// yaw steers it onto its flanges and the touch's rebound dies away.
fn push(yaw: f64) -> Climb {
    let table = table();
    let leap = table.entries().iter().find(|e| e.left.angle.value() > 1.0).map_or(0.0, |e| e.shift.value());
    let mut w = on(table, (leap - 0.001, yaw), 0.0, 5.0, Railhead::Dry);
    let up = w.lateral.cross(w.tangent);
    let mut found = Climb { onset: 0.0, hand: 0.0, sliding: 0.0, climbed: false };
    let mut on_flange = false;
    for _ in 0..240 {
        w.step();
    }
    let mut t = 0.0;
    while t < 4.0 && !found.climbed {
        // Pushed at the axles' height, as a test rig pushes a wheelset, so the push rolls nothing over.
        let Some(pose) = w.world.pose(w.body) else { break };
        let at = pose.position - up * (super::wagon::DECK - super::wagon::R0);
        w.world.apply_force(w.body, w.lateral * (100e3 * t), at);
        w.step();
        t += 1.0 / 240.0;
        let Some(set) = w.sets.first() else { break };
        let shift = w.world.pose(set.axle().body).map_or(0.0, |p| p.position.dot(w.lateral));
        let wheel = set.pushes()[0];
        let flange = set.flange_pushes()[0];
        let tread = (wheel - flange).dot(up);
        let Some((hand, friction, mu, share)) = nadal_now(&w, up) else { continue };
        let ratio = |f: DVec3| -f.dot(w.lateral) / f.dot(up);
        // Sliding: its friction the whole of what the face allows, and most of it across the face.
        if tread > 1.0 && friction > 0.95 * mu && share > 0.5 * mu {
            found.sliding = found.sliding.max((ratio(flange) / hand - 1.0).abs());
        }
        if !on_flange && tread < 1.0 {
            on_flange = true;
            found.onset = ratio(wheel);
            found.hand = hand;
        }
        found.climbed = on_flange && shift > leap + 0.002;
    }
    found
}

#[test]
fn flange_climbs_at_nadal() {
    for yaw in [0.02, 0.04] {
        let c = push(yaw);
        eprintln!("yaw {yaw}: onset Y/Q {:.3} against Nadal {:.3}, sliding off by {:.3}", c.onset, c.hand, c.sliding);
        assert!(c.climbed, "yaw {yaw}: the flange never climbed");
        assert!((c.onset / c.hand - 1.0).abs() < 0.05, "yaw {yaw}: onset {} against {}", c.onset, c.hand);
        assert!(c.sliding < 0.05, "yaw {yaw}: sliding flange off Nadal by {}", c.sliding);
    }
}
