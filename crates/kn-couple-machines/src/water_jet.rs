//! A jet of water from a nozzle on a body, and what it does at both its ends.
//!
//! What leaves a nozzle carries `ρ Q v` of momentum a second, and pushes back on it with that: a fire monitor heels the
//! boat it stands on, and a hose let go of thrashes, its end a body of its own with this jet on it. Where the jet lands it
//! gives up what it still carries. On the way it falls, and slows as the air tears it to drops, sooner the thinner it is.

use kn_math::{DVec3, det};
use kn_physics::{BodyId, World};
use kn_units::{CubicMetersPerSecond, KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, SquareMeters};

/// How far a jet goes, in its own diameters, while the air takes a natural-log's share of its speed. **Estimate**: it puts
/// a 38 mm jet at 30 m/s down some 50 m off, as such monitors are listed.
const HOLDS: f64 = 1_600.0;
/// The time one stretch of its flight is looked along, s, and the longest it is followed.
const STRETCH: f64 = 0.05;
const LONGEST: f64 = 10.0;

/// A nozzle on a body.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WaterJet {
    /// The body it is on.
    pub body: BodyId,
    /// Its mouth, and the way it points, a unit vector, in the body's axes.
    pub mouth: (DVec3, DVec3),
    /// The jet's own section where it leaves: the bore's, times how much the stream narrows past a sharp edge.
    pub section: SquareMeters,
}

/// What a jet did over a step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Thrown {
    /// Its speed from the nozzle, and its push on it.
    pub speed: MetersPerSecond,
    /// See above.
    pub push: Newtons,
    /// Where it landed (world), on what body, how fast, and with what push; none where it landed on nothing.
    pub lands: Option<(DVec3, BodyId, MetersPerSecond, Newtons)>,
}

impl WaterJet {
    /// A nozzle of `bore` whose bore the stream fills.
    #[must_use]
    pub fn new(body: BodyId, mouth: (DVec3, DVec3), bore: Meters) -> Self {
        Self { body, mouth, section: bore * bore * (core::f64::consts::PI / 4.0) }
    }

    /// Throws `flow` of a liquid as dense as `density` over the coming step of the world: pushes the nozzle's body and
    /// what the jet lands on.
    pub fn throw(&self, world: &mut World, flow: CubicMetersPerSecond, density: KilogramsPerCubicMeter) -> Thrown {
        let speed = flow.value().max(0.0) / self.section.value().max(1e-9);
        let (Some(pose), Some((v, spin))) = (world.pose(self.body), world.velocity(self.body)) else {
            return Thrown::default();
        };
        let carried = density.value() * flow.value().max(0.0);
        if carried <= 0.0 {
            return Thrown::default();
        }
        let (at, way) = (pose.transform_point(self.mouth.0), pose.rotation * self.mouth.1);
        let push = carried * speed;
        world.apply_force(self.body, way * -push, at);
        let own = v + spin.cross(at - pose.position);
        let lands = self.follow(world, at, own + way * speed, &mut |_| {}).map(|(place, body, arrives)| {
            let struck = world
                .velocity(body)
                .zip(world.pose(body))
                .map_or(DVec3::ZERO, |((v, spin), p)| v + spin.cross(place - p.position));
            // It gives up all of its way on.
            let gives = (arrives - struck) * carried;
            world.apply_force(body, gives, place);
            (place, body, MetersPerSecond::new(arrives.length()), Newtons::new(gives.length()))
        });
        Thrown { speed: MetersPerSecond::new(speed), push: Newtons::new(push), lands }
    }

    /// The places that a jet of `flow` goes through, from its mouth to where it lands, one every twentieth of a second, to draw.
    #[must_use]
    pub fn path(&self, world: &World, flow: CubicMetersPerSecond) -> Vec<DVec3> {
        let speed = flow.value().max(0.0) / self.section.value().max(1e-9);
        let (Some(pose), Some((v, spin))) = (world.pose(self.body), world.velocity(self.body)) else {
            return Vec::new();
        };
        let (at, way) = (pose.transform_point(self.mouth.0), pose.rotation * self.mouth.1);
        let mut out = vec![at];
        let _ = self.follow(world, at, v + spin.cross(at - pose.position) + way * speed, &mut |p| out.push(p));
        out
    }

    /// Follows the jet from `at`, leaving at `v`, to the first body it meets: where, which, and how fast it is there.
    fn follow(
        &self,
        world: &World,
        mut at: DVec3,
        mut v: DVec3,
        by: &mut dyn FnMut(DVec3),
    ) -> Option<(DVec3, BodyId, DVec3)> {
        let across = det::sqrt(4.0 * self.section.value() / core::f64::consts::PI);
        let gravity = world.settings().gravity;
        let mut time = 0.0;
        while time < LONGEST {
            let slows = det::exp(-v.length() * STRETCH / (HOLDS * across));
            let after = (v + gravity * STRETCH) * slows;
            let to = at + (v + after) * (0.5 * STRETCH);
            // Nothing its own body does not touch, nor that body itself.
            if let Some((body, share)) =
                world.first_between(self.body, (at, to), Meters::new(across / 2.0), &[self.body])
            {
                by(at.lerp(to, share));
                return Some((at.lerp(to, share), body, v.lerp(after, share)));
            }
            (at, v) = (to, after);
            by(at);
            time += STRETCH;
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_physics::{BodyDesc, Material, Pose, Settings, Shape};

    const WATER: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1000.0);

    /// A fire monitor of 38 mm gives 2,000 L/min at 29.4 m/s and pushes back with 980 N: its 500 kg cart, on nothing,
    /// goes backward at `F t / m`, and a plate 5 m ahead takes on what the jet still has, `ρ Q (v − u)`.
    #[test]
    fn a_monitor_pushes_its_cart_back_and_what_it_hits_on() {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let mut add = |size: DVec3, x: f64| {
            let steel = Material::STEEL;
            w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), steel, Pose::at(DVec3::X * x))).unwrap()
        };
        let (cart, plate) = (add(DVec3::splat(0.4), 0.0), add(DVec3::new(0.05, 1.0, 1.0), 5.2));
        let mass = |w: &World, b: BodyId| w.moving_mass(b).unwrap().value();
        let jet = WaterJet::new(cart, (DVec3::X * 0.2, DVec3::X), Meters::new(0.038));
        let flow = CubicMetersPerSecond::new(2.0 / 60.0);
        let first = jet.throw(&mut w, flow, WATER);
        assert!((first.speed.value() - 29.39).abs() < 0.01 && (first.push.value() - 979.8).abs() < 0.5, "{first:?}");
        let (_, struck, arrives, gives) = first.lands.unwrap();
        assert!(struck == plate && arrives.value() > 26.0 && gives.value() < first.push.value());
        w.step();
        let steps = 60_u32;
        for _ in 1..steps {
            jet.throw(&mut w, flow, WATER);
            w.step();
        }
        let time = f64::from(steps) * w.settings().step.value();
        let (back, on) = (w.velocity(cart).unwrap().0.x, w.velocity(plate).unwrap().0.x);
        assert!((back / (-979.8 * time / mass(&w, cart)) - 1.0).abs() < 1e-3, "{back}");
        let hand = gives.value() * time / mass(&w, plate);
        assert!((on / hand - 1.0).abs() < 0.05, "{on} against {hand}");
    }

    /// Raised to 32°, it comes down on the ground some 50 m off, of the 79 it would go with no air.
    #[test]
    fn it_falls_short_as_the_air_tears_it() {
        let mut w = World::new(Settings::default());
        let slab = Shape::cuboid(DVec3::new(400.0, 1.0, 400.0));
        w.add_body(&BodyDesc::fixed(slab, Material::CONCRETE, Pose::at(DVec3::Y * -0.5))).unwrap();
        let stand = Shape::cuboid(DVec3::splat(0.4));
        let stand = w.add_body(&BodyDesc::fixed(stand, Material::STEEL, Pose::at(DVec3::Y))).unwrap();
        let (up, on) = det::sin_cos(32.0_f64.to_radians());
        let jet = WaterJet::new(stand, (DVec3::ZERO, DVec3::new(on, up, 0.0)), Meters::new(0.038));
        let thrown = jet.throw(&mut w, CubicMetersPerSecond::new(2.0 / 60.0), WATER);
        let far = thrown.lands.unwrap().0.x;
        assert!((40.0..60.0).contains(&far), "{far} m");
    }
}
