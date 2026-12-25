//! Two 20 t vehicles coupled by AAR knuckles with `rail.md` §5.2's draft gear, free in space: a buff impact closes the
//! gear by its loading line's work and gives back its returned share; a harder one bottoms it and shears the knuckle.

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, MassProperties, Material, Pose, Settings, Shape, World};
use kn_rail::coupler::{Draft, Knuckle, TYPE_E};
use kn_units::{KilogramMetersSquared, Kilograms, Meters, Newtons, NewtonsPerMeter, Seconds};
use libm::sqrt;

use super::vehicles::{MASS, closing, separation};
use crate::{Coupler, Hitch};

const SLACK: f64 = 0.025;
/// The shank: a steel bar 150 by 120 mm over 0.6 m, `E A / L` with `E` 210 GPa.
const SHANK: f64 = 210.0e9 * 0.15 * 0.12 / 0.6;

fn gear() -> Draft {
    Draft { preload: Newtons::new(100e3), solid: Newtons::new(2.0e6), stroke: Meters::new(0.082), returned: 0.30 }
}

/// The two vehicles, the first moving at `v`, their knuckle pivots a metre apart with the slack centred.
fn pair(v: f64, step: f64) -> (World, [BodyId; 2], Coupler) {
    let (mut w, [a, b]) = super::vehicles::pair(v, step);
    let ends = [Hitch { body: a, point: DVec3::X * 5.5 }, Hitch { body: b, point: DVec3::X * -5.5 }];
    let knuckle = Knuckle { slack: Meters::new(SLACK), gear: gear(), shear: TYPE_E };
    let c = Coupler::new(&mut w, ends, knuckle, NewtonsPerMeter::new(SHANK)).unwrap();
    (w, [a, b], c)
}

fn step_once(w: &mut World, c: &mut Coupler) {
    assert!(c.prepare(w));
    w.step();
    c.finish(w);
}

/// The hand's impact: the pair's relative energy `½ μ v²` (`μ` half a vehicle's mass) closes the gear to `g` with
/// `P g + k g² / 2 + F² / (2K) = E`, `F = P + k g` the peak, the last term the shank's; the gear gives back 0.30 of its
/// own work and the shank all of its.
fn hand(v: f64) -> (f64, f64) {
    let d = gear();
    let (p, k) = (d.preload.value(), (d.solid.value() - d.preload.value()) / d.stroke.value());
    let energy = 0.25 * MASS * v * v;
    let (mut lo, mut hi) = (0.0, d.stroke.value());
    for _ in 0..200 {
        let g = (lo + hi) / 2.0;
        let f = p + k * g;
        if p * g + k * g * g / 2.0 + f * f / (2.0 * SHANK) > energy { hi = g } else { lo = g }
    }
    let g = (lo + hi) / 2.0;
    let f = p + k * g;
    let shank = f * f / (2.0 * SHANK);
    let back = 0.30 * (energy - shank) + shank;
    (g, sqrt(back / (0.25 * MASS)))
}

/// One impact at `v` (positive in buff, negative in draft) stepped at `step`: the gear's deepest closure and the speed the pair parts at.
fn impact(v: f64, step: f64) -> (f64, f64) {
    let (mut w, bodies, mut c) = pair(v, step);
    let mut deepest: f64 = 0.0;
    let mut touched = false;
    let mut parting = None;
    // Until the pair is back in its slack, parting: it would reach the draft side after another 50 mm.
    while parting.is_none() {
        step_once(&mut w, &mut c);
        deepest = deepest.max(c.closure().value());
        // The slack is free each way: within it, the knuckles carry nothing.
        let free = separation(&w, bodies).abs() < SLACK;
        if free {
            assert!(c.pull().value().abs() < 1e-9, "force in the slack");
            if touched {
                parting = Some(-closing(&w, bodies) * v.signum());
            }
        }
        touched |= !free;
    }
    assert!(!c.broken());
    (deepest, parting.unwrap_or(0.0))
}

/// At 1 m/s: free through the slack, then the gear closes to the hand's depth within 0.1 % at any step, the game's
/// 240 Hz too, taking exactly the blow's work (`World::average_external_row`, issue #129); the pair parts at the hand's
/// speed within 1.5 %, and within 0.5 % at the finest step: what differs is the step in which the shank lets the force
/// down from one line to the other.
#[test]
fn buff_impact_closes_the_gear_and_returns_its_share() {
    let (g, v) = hand(1.0);
    for (step, part) in [(1.0 / 240.0, 0.015), (1.0 / 960.0, 0.015), (1.0 / 4800.0, 0.005)] {
        let (deepest, parting) = impact(1.0, step);
        eprintln!(
            "at {:.0} Hz: closure {deepest:.6} m against {g:.6}; parting {parting:.5} m/s against {v:.5}",
            1.0 / step
        );
        assert!((deepest - g).abs() < 1e-3 * g, "closed {deepest} m against {g}");
        assert!((parting - v).abs() < part * v, "parted at {parting} m/s against {v}");
    }
    // The gear is the same either way: snatched apart at 1 m/s, the pair closes it as deep and parts as fast.
    let [buff, draft] = [1.0, -1.0].map(|v| impact(v, 1.0 / 240.0));
    assert!((buff.0 - draft.0).abs() < 1e-9 && (buff.1 - draft.1).abs() < 1e-9, "{buff:?} against {draft:?}");
}

/// The gear takes `(P + F_s) d / 2` = 86.1 kJ to its solid stop; at 3 m/s (45 kJ) the knuckle holds, at 5 m/s
/// (125 kJ) the gear bottoms and the shank's force passes Type E's 2.2 MN.
#[test]
fn a_hard_impact_bottoms_the_gear_and_shears_the_knuckle() {
    for (v, shears) in [(3.0, false), (5.0, true)] {
        let (mut w, _, mut c) = pair(v, 1.0 / 240.0);
        for _ in 0..120 {
            step_once(&mut w, &mut c);
        }
        assert_eq!(c.broken(), shears, "at {v} m/s");
        // Sheared, it holds nothing, and its gear stands free.
        assert!(!shears || (c.pull().value().abs() <= 0.0 && c.closure().value() <= 0.0));
    }
}

/// A 20 t vehicle hanging on a knuckle from a fixed one under a steady 4 kN pull (0.2 m/s² along the line), far under
/// the gear's 100 kN preload: it runs out its slack and rests on the slack's end, the knuckle carrying `m a` and the
/// gear unstroked (Newton; AAR M-901E: a preloaded gear does not stroke below its preload). Before the fix it bounced
/// off the slack's end every second or so for ever, the gear reading a rounding of closure and pushing back with its
/// returned share of the preload, 30 kN, each touch.
#[test]
fn a_vehicle_hanging_on_its_knuckle_rests_on_the_slacks_end() {
    let a = 0.2;
    let mut w = World::new(Settings {
        gravity: DVec3::new(-a, 0.0, 0.0),
        step: Seconds::new(1.0 / 240.0),
        ..Settings::default()
    });
    let shape = Shape::cuboid(DVec3::new(10.0, 2.0, 2.8));
    let anchor = Pose { position: DVec3::new(12.0, 0.0, 0.0), ..Pose::default() };
    let fixed = w.add_body(&BodyDesc::fixed(shape, Material::STEEL, anchor)).unwrap();
    let i = MASS * 10.0;
    let props = MassProperties {
        mass: Kilograms::new(MASS),
        inertia: [i, i, i].map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let hung = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::default()).with_mass(props)).unwrap();
    w.set_group(fixed, 1);
    w.set_group(hung, 1);
    let ends = [Hitch { body: hung, point: DVec3::X * 5.5 }, Hitch { body: fixed, point: DVec3::X * -5.5 }];
    let knuckle = Knuckle { slack: Meters::new(SLACK), gear: gear(), shear: TYPE_E };
    let mut c = Coupler::new(&mut w, ends, knuckle, NewtonsPerMeter::new(SHANK)).unwrap();
    // It runs out the slack in half a second and meets its end at 0.1 m/s, hard enough to close the gear (on the steel
    // alone the blow would be `v √(k m)`, 1.1 MN), and rebounds on the returned line a few times, lower each time; once
    // the blow is under the preload the steel stops it dead. Five seconds is ample.
    for _ in 0..1200 {
        step_once(&mut w, &mut c);
    }
    let hand = MASS * a;
    let rest = w.pose(hung).unwrap().position.x;
    for n in 0..1200 {
        step_once(&mut w, &mut c);
        let (pull, moved) = (c.pull().value(), w.pose(hung).unwrap().position.x - rest);
        assert!((pull - hand).abs() < 1e-3 * hand, "step {n}: the knuckle carries {pull} N against {hand} N");
        assert!(moved.abs() < 1e-6, "step {n}: the vehicle moved {moved} m off the slack's end");
    }
    assert!(c.closure().value() == 0.0, "the gear stroked {} m", c.closure().value());
}
