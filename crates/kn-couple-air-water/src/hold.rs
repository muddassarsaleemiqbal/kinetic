//! The water in a hull (`air-water-hydro.md` §6.2, item 3): its rooms flooded through their openings each step, and what
//! is in them carried by the body.
//!
//! The water is a payload of the hull's (`World::set_body_payload`): its mass at its own centre, with the momentum it
//! takes up as it comes in from a sea at rest. Its centre is where the level surface puts it at the hull's pose, which
//! holds the whole free-surface moment, and past that where the first sloshing mode has swung it, along the hull and
//! across it ([`kn_flood::Slosh`]). Each room's water is taken as a mass at its centre, without turning inertia of its own:
//! under a free surface it stays level while the hull rolls about it.
//!
//! The mode is driven by the hull's own motion at the room's free surface, its acceleration the change of its velocity
//! over the last step. The mode's push back on the hull is its weight's moment where it stands; the few per cent its own
//! acceleration adds is left out.

use kn_flood::{Flooding, Motion, Slosh, slosh};
use kn_math::{DMat3, DVec3, det};
use kn_physics::{BodyId, Burden, Payload};
use kn_units::{
    Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecondSquared, Radians, RadiansPerSecondSquared, Seconds,
};

/// A hull's rooms and the water in them.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Hold {
    /// The rooms and openings.
    pub flooding: Flooding,
    /// Each room's water swinging along the hull and across it.
    swings: Vec<[Swing; 2]>,
    /// The hull's velocity and turning a step ago.
    before: Option<(DVec3, DVec3)>,
}

/// One room's water swinging one way.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Swing {
    mode: Slosh,
    /// How wide the room is that way, m.
    width: f64,
}

/// The body's axes the water swings along: fore and aft, and across.
const AXES: [DVec3; 2] = [DVec3::X, DVec3::Z];

impl Hold {
    /// The rooms of `flooding`, their water still.
    #[must_use]
    pub fn new(flooding: Flooding) -> Self {
        let swings = flooding
            .compartments()
            .iter()
            .map(|room| {
                AXES.map(|axis| {
                    let ends = room.shell().vertices().iter().map(|v| v.dot(axis));
                    let (low, high) = ends.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| (a.min(x), b.max(x)));
                    let width = det::max(high - low, 0.0);
                    Swing { mode: Slosh::new(Meters::new(width), Meters::new(0.0), slosh::DAMPING), width }
                })
            })
            .collect();
        Self { flooding, swings, before: None }
    }

    /// Floods the rooms of `body` over `dt` from a sea at `sea`, swings their water over the world's coming step, and has the
    /// body carry it. `dt` is the world's step unless the caller runs the water faster. Returns `false`, doing nothing, for a body
    /// that does not move.
    pub fn load(
        &mut self,
        world: &mut impl Burden,
        body: BodyId,
        (density, sea): (KilogramsPerCubicMeter, Meters),
        dt: Seconds,
    ) -> bool {
        let (Some(pose), Some((v, w))) = (world.pose(body), world.velocity(body)) else { return false };
        let step = world.settings().step;
        let gravity = MetersPerSecondSquared::new(world.settings().gravity.length());
        let placed = (pose.position, pose.rotation);
        let _ = self.flooding.step(placed, sea, dt, gravity);
        let (dv, dw) = self
            .before
            .map_or((DVec3::ZERO, DVec3::ZERO), |(v0, w0)| ((v - v0) / step.value(), (w - w0) / step.value()));
        self.before = Some((v, w));
        let (mut mass, mut first) = (0.0, DVec3::ZERO);
        let mut waters = Vec::with_capacity(self.swings.len());
        for (room, swings) in self.flooding.compartments().iter().zip(&mut self.swings) {
            let volume = room.water().value();
            if volume <= 0.0 {
                continue;
            }
            let sounding = room.sound(placed);
            let depth = Meters::new(volume / det::max(sounding.area.value(), 1e-6));
            let arm = sounding.surface_centre - pose.position;
            let moving = dv + dw.cross(arm) + w.cross(w.cross(arm));
            let mut centre = sounding.centre;
            for (axis, swing) in AXES.into_iter().zip(swings) {
                let along = pose.rotation * axis;
                let level = DVec3::new(along.x, 0.0, along.z).normalize_or_zero();
                // Turning this way raises the wall the axis points at.
                let raises = level.cross(DVec3::Y);
                let roll = Radians::new(det::asin(det::clamp(along.y, -1.0, 1.0)));
                let motion = Motion {
                    roll,
                    roll_acceleration: RadiansPerSecondSquared::new(dw.dot(raises)),
                    lateral: MetersPerSecondSquared::new(moving.dot(level)),
                };
                swing.mode.resize(Meters::new(swing.width), depth);
                swing.mode.step(motion, gravity, step);
                // No further than its wall.
                let most = 0.5 * swing.width;
                centre += level * det::clamp(swing.mode.shift(roll).value(), -most, most);
            }
            let water = density.value() * volume;
            let at = pose.inverse().transform_point(centre);
            mass += water;
            first += at * water;
            waters.push((water, at));
        }
        let had = world.body_payload(body).map_or(0.0, |p| p.mass.value());
        let payload = if mass > 0.0 {
            let centre = first / mass;
            let inertia = waters.iter().fold(DMat3::ZERO, |sum, &(water, at)| {
                let r = at - centre;
                sum + (DMat3::from_diagonal(DVec3::splat(r.length_squared())) - outer(r)) * water
            });
            Payload { mass: Kilograms::new(mass), centre, inertia }
        } else {
            Payload::NONE
        };
        if mass <= 0.0 && had <= 0.0 {
            return true;
        }
        // The sea's water comes in at rest; what leaves goes at the hull's own speed.
        let entry = if mass > had { DVec3::ZERO } else { v + w.cross(pose.rotation * payload.centre) };
        world.set_body_payload(body, payload, entry)
    }

    /// The height each room's water has swung to at its walls, along the hull and across it, m.
    #[must_use]
    pub fn swung(&self) -> Vec<[f64; 2]> {
        self.swings.iter().map(|s| s.map(|s| s.mode.amplitude().value())).collect()
    }
}

/// `r rᵀ`.
fn outer(r: DVec3) -> DMat3 {
    DMat3::from_cols(r * r.x, r * r.y, r * r.z)
}

#[cfg(test)]
mod tests;
