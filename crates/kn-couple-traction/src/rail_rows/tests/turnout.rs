//! RL-06's turnout, one wagon: the test wagon on `kn_rail`'s flanged 1:40 wheels runs at 40 km/h off straight track
//! through a 1:9 turnout set for its 190 m reverse route, the yard turnout of `rail.md` §6.2, with no easement into the
//! curve. Curving steadily, the rails' lateral forces on its four wheels together hold it on the curve, `m v² / R` with
//! no cant (Newton; Iwnicki, *Handbook of Railway Vehicle Dynamics*, 2006, ch. 9); and no wheel climbs its flange: each
//! wheel's `Y/Q` as a 2 m sliding mean, as EN 14363 (2016, §7.6) assesses it, stays below Nadal's limit for the 70°
//! flange (Nadal 1908), and no wheelset rides past its flange. The leading wheelset strikes the outer rail where the
//! curve begins: this wagon's axles are held to its body with no suspension between, so the strike is short and hard
//! (a `Y/Q` near 2 for a few milliseconds), too short to lift the wheel, which is why the standard averages it.

use kn_align::{Piece, Plan, Pose as Place};
use kn_math::DVec3;
use kn_rail::creep::Railhead;
use kn_rail::derail::climb::nadal;
use kn_rail_network::{Edge, EdgeEnd, EdgeId, End, Network, Side, SwitchState};
use kn_units::{Kilograms, Meters, Radians, RadiansPerMeter};

use super::climb::table;
use super::wagon::{BODY, SET, START, Wagon, placed};
use crate::Lubricator;

/// The turnout's reverse radius (`rail.md` §6.2, a 1:9 yard turnout).
const RADIUS: f64 = 190.0;
/// 40 km/h.
const SPEED: f64 = 40.0 / 3.6;
/// The straight run up to the turnout's toe.
const APPROACH: f64 = 40.0;
/// The reverse route's length.
const CURVE: f64 = 100.0;

fn edge(network: &mut Network, start: (f64, f64, f64), piece: Piece) -> EdgeId {
    let pose = Place { x: Meters::new(start.0), z: Meters::new(start.1), heading: Radians::new(start.2) };
    let plan = Plan::new(pose, &[piece]).unwrap();
    network.add(Edge::level(plan, Meters::new(0.0), 0.0, Meters::new(1.435)).unwrap())
}

/// The approach, the turnout's two routes from its toe, and the switch thrown for the reverse.
fn yard() -> (Network, EdgeId, EdgeId) {
    let mut network = Network::new();
    let approach = edge(&mut network, (0.0, 0.0, 0.0), Piece::Line { length: Meters::new(APPROACH) });
    let normal = edge(&mut network, (APPROACH, 0.0, 0.0), Piece::Line { length: Meters::new(CURVE) });
    let arc = Piece::Arc { length: Meters::new(CURVE), curvature: RadiansPerMeter::new(1.0 / RADIUS) };
    let reverse = edge(&mut network, (APPROACH, 0.0, 0.0), arc);
    let at = |edge, end| EdgeEnd { edge, end };
    let switch = network.turnout(at(approach, End::Finish), at(normal, End::Start), at(reverse, End::Start));
    network.throw(switch, SwitchState::Reverse);
    (network, approach, reverse)
}

/// The wheelset's shift to its track's lateral, at its cursor.
fn shift(w: &Wagon, set: usize) -> Option<f64> {
    let s = w.sets.get(set)?;
    let f = w.network.edge(s.cursor().edge)?.frame(s.cursor().station);
    let centre = DVec3::from(f.position.map(Meters::value));
    Some((w.world.pose(s.axle().body)?.position - centre).dot(DVec3::from(f.lateral)))
}

#[test]
#[expect(clippy::as_conversions, reason = "a window's length as a count")]
fn wagon_curves_a_yard_turnout_at_forty() {
    let flanged = table();
    let leap = flanged.entries().iter().find(|e| e.left.angle.value() > 1.0).map_or(0.0, |e| e.shift.value());
    let (network, approach, reverse) = yard();
    let mut w = placed(flanged, (network, approach), (0.0, 0.0), SPEED, Railhead::Dry);
    let mass = BODY + 2.0 * SET;
    let flange = Railhead::FlangeDry.adhesion().friction;
    let limit = nadal(Radians::new(70f64.to_radians()), flange);
    let (mut held, mut count, mut worst, mut reach) = (0.0, 0.0, 0.0_f64, 0.0_f64);
    // Each wheel's last 2 m of `Y/Q`, a step's travel apart.
    let window = (2.0 / (SPEED / 240.0)).ceil();
    let mut recent: [Vec<f64>; 4] = Default::default();
    let mut sliding = 0.0_f64;
    let mut along = START;
    while along < APPROACH + CURVE - 10.0 {
        w.step();
        let Some(rear) = w.sets.get(1) else { break };
        let on_curve = rear.cursor().edge == reverse;
        along = if on_curve { APPROACH + rear.cursor().station.value() } else { rear.cursor().station.value() };
        for (i, s) in w.sets.iter().enumerate() {
            let f = w.network.edge(s.cursor().edge).unwrap().frame(s.cursor().station);
            let (lateral, up) = (DVec3::from(f.lateral), DVec3::from(f.up));
            for (k, (side, push)) in [1.0, -1.0].into_iter().zip(s.pushes()).enumerate() {
                let q = push.dot(up).max(1e3);
                let ratio = -side * push.dot(lateral) / q;
                worst = worst.max(ratio);
                let Some(last) = recent.get_mut(2 * i + k) else { continue };
                last.push(ratio);
                if last.len() as f64 > window {
                    last.remove(0);
                }
                if last.len() as f64 >= window {
                    sliding = sliding.max(last.iter().sum::<f64>() / window);
                }
            }
            reach = reach.max(shift(&w, i).unwrap_or(0.0).abs());
        }
        // Curving steadily: both wheelsets 20 m into the curve, the entry's sway died away.
        if on_curve && rear.cursor().station.value() > 20.0 {
            let mid = (rear.cursor().station.value() + 3.0).min(CURVE);
            let f = w.network.edge(reverse).unwrap().frame(Meters::new(mid));
            let g = w.network.edge(reverse).unwrap().frame(Meters::new(mid + 1.0));
            let inward = (DVec3::from(g.tangent) - DVec3::from(f.tangent)).normalize();
            let rails: DVec3 = w.sets.iter().flat_map(|s| s.pushes()).sum();
            let v = w.world.velocity(w.body).unwrap().0.length();
            held += rails.dot(inward) / (mass * v * v / RADIUS);
            count += 1.0;
        }
    }
    let held = held / count;
    eprintln!(
        "rails hold {held:.4} of m v²/R; Y/Q at worst {worst:.3}, over 2 m {sliding:.3} against Nadal {limit:.3}; \
         widest shift {reach:.4} m against the flange's {leap:.4} m"
    );
    assert!(w.sets.iter().all(|s| s.cursor().edge == reverse), "a wheelset left the reverse route");
    assert!((held - 1.0).abs() < 0.03, "the rails hold {held} of m v²/R");
    assert!(sliding < limit, "a wheel's Y/Q over 2 m reached {sliding} against Nadal's {limit}");
    assert!(reach < leap + 0.002, "a wheelset rode {reach} m out, past its flange at {leap} m");
}

/// A bar that greases the outer rail 12 m into the curve pumps once for each of a wagon's two axles; the flanges that rub there carry the grease
/// on down the curve, thinner the further; and over a curve greased all the way the wagon keeps more of its speed than on a dry one.
#[test]
fn a_lubricator_greases_the_curve_behind_it() {
    let run = |each: f64, all: bool| {
        let (mut network, approach, reverse) = yard();
        assert!(network.keep_heads(reverse));
        for cell in 0..if all { 50 } else { 0 } {
            let at = Meters::new(2.0 * f64::from(cell) + 1.0);
            network.heads_mut(reverse).unwrap().lubricate(Side::Outer, at, 1.0);
        }
        let mut bar = Lubricator {
            edge: reverse,
            station: Meters::new(12.0),
            side: Side::Outer,
            grease: Kilograms::new(0.1),
            each: Kilograms::new(each),
        };
        let mut w = placed(table(), (network, approach), (0.0, 0.0), SPEED, Railhead::Dry);
        let mut pumped = 0;
        while w.sets[1].cursor().edge != reverse || w.sets[1].cursor().station.value() < CURVE - 10.0 {
            w.step();
            let mut network = std::mem::take(&mut w.network);
            for s in &mut w.sets {
                s.wear_track(&mut network);
                pumped += u32::from(bar.step(&mut network, s));
            }
            w.network = network;
        }
        let film = [12.0, 16.0, 30.0, 60.0, 85.0]
            .map(|s| w.network.heads(reverse).unwrap().grease(Side::Outer, Meters::new(s)));
        assert_eq!(w.network.heads(reverse).unwrap().grease(Side::Inner, Meters::new(16.0)), 0.0);
        (pumped, w.world.velocity(w.body).unwrap().0.length(), film, bar.grease.value())
    };
    let (_, dry, none, _) = run(0.0, false);
    let (pumped, _, film, left) = run(1.1e-3, false);
    let (_, greased, ..) = run(0.0, true);
    println!("{dry:.3} m/s dry, {greased:.3} all greased; film from the bar {film:.4?}");
    assert!(none == [0.0; 5] && pumped == 2 && (left - 0.0978).abs() < 1e-9, "{none:?}, {pumped}, {left}");
    assert!(film[0] > film[1] && film[1] > film[2] && film[2] > film[3] && film[1] > 0.03, "{film:?}");
    // The flanges' grinding is some of the curve's drag, and grease takes two thirds of it.
    assert!(greased > dry + 0.02, "{greased} for {dry}");
}
