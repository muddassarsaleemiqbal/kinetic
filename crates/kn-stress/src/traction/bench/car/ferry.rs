//! The ferry: a pontoon afloat off the end of a quay, a steel ramp hinged to the quay lying on its deck, for a vehicle to
//! drive over and stop on. Its tyres push on the ramp and the deck as on the road, so the pontoon dips at the end it comes
//! on by, is pushed off its moorings as it brakes, and stands lower by its weight.
//!
//! The water is a box barge's hydrostatics while its deck stays dry: `ρ g A` for each metre down and `ρ g I` for each
//! radian over, `I` its waterplane's second moment (its weight's own lever, a few per cent of that, left out).

use kn_couple_traction::{Decks, Road, RoadPoint};
use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, Bushing, JointDesc, JointKind, MassProperties, Material, Pose, Shape, World};
use kn_units::{
    Kilograms, NewtonMeterSecondsPerRadian, NewtonMetersPerRadian, NewtonSecondsPerMeter, NewtonsPerMeter, Radians,
};

use super::rusty::Bumpy;

const G: f64 = 9.806_65;
/// Water's density, kg/m³.
const WATER: f64 = 1000.0;
/// Where the quay ends ahead of where the vehicle starts, m.
pub(super) const EDGE: f64 = 12.0;
/// The pontoon's length, depth and beam, m, its mass, kg, and how high its deck stands over the quay, m.
const PONTOON: DVec3 = DVec3::new(20.0, 1.4, 6.0);
const MASS: f64 = 36_000.0;
const RISE: f64 = 0.35;
/// The ramp's length, thickness and width, m, and how much of it lies over the deck.
const RAMP: DVec3 = DVec3::new(5.0, 0.05, 3.2);
const LAP: f64 = 0.4;
/// The moorings' give, N/m along and across, and the share of critical the water and they damp a motion by.
const MOORED: f64 = 60_000.0;
const DAMPED: f64 = 0.2;

/// The pontoon and its ramp.
pub(super) struct Ferry {
    pub decks: Decks,
    pontoon: BodyId,
    /// Where the pontoon lies with nothing on it.
    rest: Pose,
}

/// The quay's asphalt, or a road's bumps on it, ending at `edge` along `x`; without one, a road without end.
#[derive(Clone, Copy)]
pub(super) struct Quay {
    pub road: Bumpy,
    pub edge: Option<f64>,
}

impl Road for Quay {
    fn under(&self, at: DVec3) -> Option<RoadPoint> {
        if self.edge.is_some_and(|x| at.x > x) { None } else { self.road.under(at) }
    }
}

impl Ferry {
    /// Moored off the quay in `world`. `None` if it cannot be built.
    pub(super) fn new(world: &mut World) -> Option<Self> {
        let lean = libm::asin(RISE / RAMP.x);
        let near = EDGE + RAMP.x * libm::cos(lean) - LAP;
        let rest = Pose::at(DVec3::new(near + 0.5 * PONTOON.x, RISE - 0.5 * PONTOON.y, 0.0));
        let shape = Shape::cuboid(PONTOON);
        let [l, h, w] = PONTOON.to_array();
        let inertia = [h * h + w * w, l * l + w * w, l * l + h * h].map(|s| MASS * s / 12.0);
        let props = MassProperties {
            mass: Kilograms::new(MASS),
            inertia: inertia.map(kn_units::KilogramMetersSquared::new),
            volume: shape.volume(),
        };
        let pontoon = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, rest).with_mass(props)).ok()?;
        let bed = BodyDesc::fixed(
            Shape::cuboid(DVec3::splat(0.5)),
            Material::STEEL,
            Pose::at(rest.position - DVec3::Y * 9.0),
        );
        let bed = world.add_body(&bed).ok()?;
        let up = WATER * G * l * w;
        let about = [WATER * G * l * w * w * w / 12.0, MOORED * l * l / 4.0, WATER * G * w * l * l * l / 12.0];
        let slow = |k: f64, m: f64| 2.0 * DAMPED * libm::sqrt(k * m);
        let along = [MOORED, up, MOORED];
        let water = Bushing {
            linear: along.map(NewtonsPerMeter::new),
            linear_damping: along.map(|k| NewtonSecondsPerMeter::new(slow(k, MASS))),
            angular: about.map(NewtonMetersPerRadian::new),
            angular_damping: core::array::from_fn(|i| {
                let (k, m) = (about.get(i).copied().unwrap_or(0.0), inertia.get(i).copied().unwrap_or(0.0));
                NewtonMeterSecondsPerRadian::new(slow(k, m))
            }),
            ..Bushing::default()
        };
        // Afloat it stands where the water has taken its weight: the springs start that much over it.
        let float = DVec3::Y * (9.0 + MASS * G / up);
        world.add_joint(bed, pontoon, &JointDesc::new(JointKind::Bushing(water), float, DVec3::ZERO, DVec3::X)).ok()?;
        // The ramp's top meets the quay's at its hinge.
        let hinge = DVec3::new(EDGE, -0.5 * RAMP.y, 0.0);
        let turn = kn_math::DQuat::from_rotation_z(lean);
        let plate = Pose::new(hinge + turn * DVec3::X * (0.5 * RAMP.x), turn);
        let plate = world.add_body(&BodyDesc::dynamic(Shape::cuboid(RAMP), Material::STEEL, plate)).ok()?;
        let post = BodyDesc::fixed(
            Shape::cuboid(DVec3::new(0.1, 0.1, RAMP.z)),
            Material::STEEL,
            Pose::at(hinge - DVec3::Y * 0.2),
        );
        let post = world.add_body(&post).ok()?;
        let pin = JointKind::Hinge { limits: None };
        let pin = JointDesc::new(pin, DVec3::Y * 0.2, DVec3::X * (-0.5 * RAMP.x), DVec3::Z);
        world.add_joint(post, plate, &pin).ok()?;
        let mut decks = Decks::default();
        decks.add(pontoon);
        decks.add(plate);
        Some(Self { decks, pontoon, rest })
    }

    /// Where a vehicle is to stop, its middle along `x`: over the pontoon's.
    pub(super) const fn stop(&self) -> f64 {
        self.rest.position.x
    }

    /// How far the pontoon has gone down at its middle, m, how far it is pitched, its far end down positive, rad, and how
    /// far it is off its moorings along `x`, m.
    pub(super) fn sits(&self, world: &World) -> [f64; 3] {
        let Some(pose) = world.pose(self.pontoon) else { return [0.0; 3] };
        let ahead = pose.rotation * DVec3::X;
        let gone = pose.position - self.rest.position;
        [-gone.y, -Radians::new(libm::asin(ahead.y.clamp(-1.0, 1.0))).value(), gone.x]
    }

    /// How far a vehicle of `mass` kg stopped on it sets it down, m.
    #[cfg(test)]
    pub(super) fn sinks(mass: f64) -> f64 {
        mass / (WATER * PONTOON.x * PONTOON.z)
    }
}
