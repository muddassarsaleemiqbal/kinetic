//! Two 20 t vehicles coupled by AAR knuckles with `rail.md` §5.2's draft gear, free in space: a buff impact closes the
//! gear by its loading line's work and gives back its returned share; a harder one bottoms it and shears the knuckle.

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, MassProperties, Material, Pose, Settings, Shape, World};
use kn_rail::coupler::{Draft, Knuckle, TYPE_E};
use kn_units::{KilogramMetersSquared, Kilograms, Meters, Newtons, NewtonsPerMeter, Seconds};
use libm::sqrt;

use crate::{Coupler, Hitch};

const MASS: f64 = 20_000.0;
const SLACK: f64 = 0.025;
/// The shank: a steel bar 150 by 120 mm over 0.6 m, `E A / L` with `E` 210 GPa.
const SHANK: f64 = 210.0e9 * 0.15 * 0.12 / 0.6;

fn gear() -> Draft {
    Draft { preload: Newtons::new(100e3), solid: Newtons::new(2.0e6), stroke: Meters::new(0.082), returned: 0.30 }
}

fn vehicle(w: &mut World, x: f64, v: f64) -> BodyId {
    let shape = Shape::cuboid(DVec3::new(10.0, 2.0, 2.8));
    let i = MASS * 10.0;
    let props = MassProperties {
        mass: Kilograms::new(MASS),
        inertia: [i, i, i].map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let mut desc =
        BodyDesc::dynamic(shape, Material::STEEL, Pose { position: DVec3::new(x, 0.0, 0.0), ..Pose::default() })
            .with_mass(props);
    desc.velocity = DVec3::X * v;
    let id = w.add_body(&desc).unwrap();
    w.set_group(id, 1);
    id
}

/// Vehicle A moving at `v` toward B at rest, their knuckle pivots a metre apart with the slack centred.
fn pair(v: f64, step: f64) -> (World, [BodyId; 2], Coupler) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, step: Seconds::new(step), ..Settings::default() });
    let a = vehicle(&mut w, 0.0, v);
    let b = vehicle(&mut w, 12.0, 0.0);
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

/// The hitches' separation past their rest.
fn separation(w: &World, [a, b]: [BodyId; 2]) -> f64 {
    w.pose(b).unwrap().position.x - w.pose(a).unwrap().position.x - 12.0
}

fn closing(w: &World, [a, b]: [BodyId; 2]) -> f64 {
    w.velocity(a).unwrap().0.x - w.velocity(b).unwrap().0.x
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

/// At 1 m/s: free through the slack, then the gear closes to the hand's depth and the pair parts at its speed, as the
/// step shortens; at the game's 240 Hz the implicit step loses a little of the gear's stiffer lines.
#[test]
fn buff_impact_closes_the_gear_and_returns_its_share() {
    let (g, v) = hand(1.0);
    let mut errors = [f64::INFINITY; 2];
    for step in [1.0 / 240.0, 1.0 / 960.0, 1.0 / 4800.0] {
        let (deepest, parting) = impact(1.0, step);
        eprintln!(
            "at {:.0} Hz: closure {deepest:.6} m against {g:.6}; parting {parting:.5} m/s against {v:.5}",
            1.0 / step
        );
        let now = [(deepest - g).abs() / g, (parting - v).abs() / v];
        assert!(now[0] < errors[0] && now[1] < errors[1], "no nearer at {step}: {now:?} after {errors:?}");
        errors = now;
    }
    assert!(errors[0] < 0.01 && errors[1] < 0.015, "{errors:?}");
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
    }
}
