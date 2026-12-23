//! A rotor's blades meeting what stands in their way, and breaking (`air-water-aero.md` §4.1, §7.2).
//!
//! Each blade is a straight rod from its root to its end. Over a step it sweeps from where the shaft and the carrier
//! have it to where they take it, in pieces of at most a quarter radian, and the first body in that way is struck
//! where it is met. The blow lies along the blade's velocity over the body's there, `V`, and the two trade it as a rod
//! hinged at the shaft and a free body: the blade shows the mass `I / r²`, the body `1 / (1/m + (r × n) · I⁻¹ (r × n))`,
//! and `μ` is the two in series. Brought to rest on each other they lose `½ μ V²`. If that is no more than it takes to
//! bend the blade through, the blade holds and the blow is `μ V`. If it is more, the blade parts there once it has
//! taken that much, `W`, and the blow is what took it: `μ (V − √(V² − 2 W / μ))`. The body takes the blow one way and
//! the rotor the other, its turning part on the shaft and its flapping part on the blade's hinge, so momentum is kept.
//!
//! The part beyond the break flies on as it moved ([`Piece`]), and the leaf loses its mass and its inertia.

#[cfg(test)]
mod tests;

use core::f64::consts::TAU;

use kn_aero_rotor::Hub;
use kn_math::{DMat3, DQuat, DVec3, det};
use kn_physics::{BodyDesc, BodyId, JointMotion, MassProperties, Material, Pose, Shape, World};
use kn_units::{Joules, KilogramMetersSquared, Kilograms};

use super::RotorMount;
use crate::body::apply;

/// The most a blade's sweep covers at once, rad: an arc's tip is within 1 % of the radius of its chord.
const PIECE: f64 = 0.25;

/// A length of blade broken off, flying as it moved on the rotor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Piece {
    /// Its box: along the blade, through it and across its chord.
    pub shape: Shape,
    /// Its mass and moments.
    pub mass: MassProperties,
    /// Where it is, world axes.
    pub pose: Pose,
    /// Its velocity, m/s, and its spin, rad/s, world axes.
    pub velocity: (DVec3, DVec3),
}

impl Piece {
    /// It as a body of `material`, for `World::add_body`.
    #[must_use]
    pub fn body(&self, material: Material) -> BodyDesc {
        let mut desc = BodyDesc::dynamic(self.shape, material, self.pose).with_mass(self.mass);
        (desc.velocity, desc.angular_velocity) = self.velocity;
        desc
    }
}

/// A blade's blow against something.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Strike {
    /// The blade.
    pub blade: u32,
    /// What it struck: `None` for the ground.
    pub body: Option<BodyId>,
    /// Where, world axes.
    pub at: DVec3,
    /// The blow it gave, N·s, world axes.
    pub impulse: DVec3,
    /// The energy the blow spent.
    pub energy: Joules,
    /// What broke off the blade.
    pub thrown: Option<Piece>,
}

/// Where a blade is met: how far round it has turned, the point and the body (`None` the ground).
type Met = (f64, DVec3, Option<BodyId>);

/// The hub and its carrier's motion over a step.
struct Riding {
    /// The hub's axes in the world, now.
    hub: Pose,
    /// Its velocity and its carrier's rate, world axes.
    moving: DVec3,
    rate: DVec3,
    /// The first blade's azimuth and the shaft's speed.
    azimuth: f64,
    spin: f64,
}

impl RotorMount {
    /// Sweeps its blades over the world's coming step (call it after [`RotorMount::load`]) and trades the blow with the
    /// first thing each meets, breaking a blade there that takes more than `through` to stop: the work of bending its
    /// section through edgewise until it parts. `ground` is the height, m, of the ground under a point (world, y up),
    /// if there is any; `except` are bodies its blades pass, such as its own mast. Empty without its carrier or shaft.
    pub fn strike(
        &mut self,
        world: &mut World,
        through: Joules,
        ground: Option<&dyn Fn(DVec3) -> f64>,
        except: &[BodyId],
    ) -> Vec<Strike> {
        let mut strikes = Vec::new();
        let Some(riding) = self.riding(world) else { return strikes };
        let dt = world.settings().step.value();
        for blade in 0..self.rotor.blade.count {
            let Some((share, at, body)) = self.met(world, &riding, blade, dt, (ground, except)) else { continue };
            strikes.extend(self.blow(world, &riding, blade, (share * dt, at, body), (through.value(), dt)));
        }
        strikes
    }

    /// Breaks blade `blade` off at `at` of the radius: a crack run through, or a root pin gone. Returns the part that
    /// flies off, or `None`, changing nothing, if there is no such blade that long or no rotor in the world.
    pub fn cut(&mut self, world: &mut World, blade: u32, at: f64) -> Option<Piece> {
        let riding = self.riding(world)?;
        self.part(world, &riding, blade, at, 0.0)
    }

    /// The hub's motion now.
    fn riding(&self, world: &World) -> Option<Riding> {
        let (carrier, (v, rate)) = (world.pose(self.carrier)?, world.velocity(self.carrier)?);
        let JointMotion::Turning { angle, rate: spin } = world.joint_motion(self.shaft)? else { return None };
        let hub = carrier.compose(&self.hub);
        let moving = v + rate.cross(hub.position - carrier.position);
        let azimuth = (angle.value() + self.phase.value()).rem_euclid(TAU);
        Some(Riding { hub, moving, rate, azimuth, spin: spin.value() })
    }

    /// Blade `blade`'s direction, its normal and its flap hinge's axis `time` s from now, world axes.
    fn axes(&self, riding: &Riding, blade: u32, time: f64) -> [DVec3; 3] {
        let spacing = TAU / f64::from(self.rotor.blade.count.max(1));
        let (sin, cos) =
            det::sin_cos(riding.azimuth + spacing * f64::from(blade) + self.ahead(blade) + riding.spin * time);
        let (rise, flat) = det::sin_cos(self.state.flap(&self.rotor, blade));
        let radial = DVec3::new(cos, sin, 0.0);
        [radial * flat + DVec3::Z * rise, DVec3::Z * flat - radial * rise, DVec3::new(sin, -cos, 0.0)]
            .map(|axis| riding.hub.rotation * axis)
    }

    /// The rate blade `blade` flaps at, rad/s.
    fn flapping(&self, blade: u32) -> f64 {
        let rate = |i: usize| self.state.flaps.get(i).map_or(0.0, |f| f.rate);
        match self.rotor.hub {
            Hub::Rigid => 0.0,
            Hub::Articulated => rate(usize::try_from(blade).unwrap_or(usize::MAX)),
            Hub::Teetering => rate(0) * if blade.is_multiple_of(2) { 1.0 } else { -1.0 },
        }
    }

    /// The first thing blade `blade` meets over the coming `dt`, and the share of the step until it does.
    fn met(
        &self,
        world: &World,
        riding: &Riding,
        blade: u32,
        dt: f64,
        (ground, except): (Option<&dyn Fn(DVec3) -> f64>, &[BodyId]),
    ) -> Option<Met> {
        let (root, radius) = (self.rotor.blade.root, self.rotor.blade.radius.value());
        let left = self.state.left(blade);
        if left <= root {
            return None;
        }
        let rod = |share: f64| {
            let along = self.axes(riding, blade, share * dt)[0] * radius;
            let hub = riding.hub.position + riding.moving * (share * dt);
            [hub + along * root, hub + along * left]
        };
        let pieces = det::max(1.0, (riding.spin.abs() * dt / PIECE).ceil());
        let mut done = 0.0;
        while done < pieces - 0.5 {
            let (from, to) = (rod(done / pieces), rod((done + 1.0) / pieces));
            let body = world.first_swept(self.leaf, from, to, except);
            let sunk = ground.and_then(|height| sunk(height, to)).filter(|_| body.is_none());
            let met = body.map(|(id, share, at)| (share, at, Some(id))).or_else(|| sunk.map(|at| (1.0, at, None)));
            if let Some((share, at, id)) = met {
                return Some(((done + share) / pieces, at, id));
            }
            done += 1.0;
        }
        None
    }

    /// Trades blade `blade`'s blow with what it met `time` s into the step.
    fn blow(
        &mut self,
        world: &mut World,
        riding: &Riding,
        blade: u32,
        (time, at, body): Met,
        (through, dt): (f64, f64),
    ) -> Option<Strike> {
        let [along, _, hinge] = self.axes(riding, blade, time);
        let hub = riding.hub.position + riding.moving * time;
        let arm = along * (at - hub).dot(along);
        let shaft = riding.hub.rotation * DVec3::Z;
        let turning = riding.rate + shaft * riding.spin + hinge * self.flapping(blade);
        let still = match body {
            Some(id) => {
                let ((v, w), pose) = (world.velocity(id)?, world.pose(id)?);
                v + w.cross(at - pose.position)
            }
            None => DVec3::ZERO,
        };
        let closing = riding.moving + turning.cross(arm) - still;
        let speed = closing.length();
        if speed <= 0.0 {
            return None;
        }
        let way = closing / speed;
        let left = self.state.left(blade);
        let own = self.rotor.inertia.value() * left * left * left / det::max(arm.length_squared(), 1.0e-9);
        let other = body.and_then(|id| world.struck_mass(id, at, way)).map_or(0.0, |m| 1.0 / m.value());
        let mass = 1.0 / (1.0 / own + other);
        let spare = speed * speed - 2.0 * through / mass;
        let after = if spare > 0.0 { det::sqrt(spare) } else { 0.0 };
        let impulse = way * (mass * (speed - after));
        if let Some(id) = body {
            world.apply_force(id, impulse / dt, at);
        }
        // The shaft takes what turns it and the hinge what flaps the blade; a hub with no hinge takes that too.
        let twist = arm.cross(-impulse);
        let mut moment = shaft * twist.dot(shaft);
        if !self.state.knock(&self.rotor, blade, twist.dot(hinge)) {
            moment += hinge * twist.dot(hinge);
        }
        apply(world, self.leaf, riding.hub.position, -impulse / dt, moment / dt);
        // It parts half a chord short of what it met, so the stub turns clear of it.
        let end = (arm.length() - 0.5 * self.rotor.blade.chord.value()) / self.rotor.blade.radius.value();
        let thrown = if spare > 0.0 { self.part(world, riding, blade, end, time) } else { None };
        let energy = Joules::new(0.5 * mass * (speed * speed - after * after));
        Some(Strike { blade, body, at, impulse, energy, thrown })
    }

    /// Breaks blade `blade` off at `at` of the radius as it stands `time` s into the step.
    fn part(&mut self, world: &mut World, riding: &Riding, blade: u32, at: f64, time: f64) -> Option<Piece> {
        let [along, normal, hinge] = self.axes(riding, blade, time);
        let turning = riding.rate + riding.hub.rotation * DVec3::Z * riding.spin + hinge * self.flapping(blade);
        let mut leaf = world.mass(self.leaf)?;
        let before = self.state.inertia(&self.rotor);
        let was = self.state.cut(&self.rotor, blade, at)?;
        let (at, blade) = (self.state.left(blade), &self.rotor.blade);
        let mass = self.rotor.blade_mass() * (was - at);
        // The leaf's axis along the shaft loses the blade's inertia, those across it half as much.
        let lost = before - self.state.inertia(&self.rotor);
        let axis = world.pose(self.leaf)?.rotation.inverse() * (riding.hub.rotation * DVec3::Z);
        for (moment, along) in leaf.inertia.iter_mut().zip(axis.to_array()) {
            let less = *moment - lost * if along.abs() > 0.7 { 1.0 } else { 0.5 };
            *moment = KilogramMetersSquared::new(det::max(less.value(), 1.0e-3 * moment.value()));
        }
        leaf.mass = Kilograms::new(det::max((leaf.mass - mass).value(), 1.0e-3 * leaf.mass.value()));
        let _ = world.set_mass(self.leaf, leaf);
        let radius = blade.radius.value();
        let size = DVec3::new((was - at) * radius, blade.section.thickness * blade.chord.value(), blade.chord.value());
        let shape = Shape::cuboid(size);
        let side = |a: f64, b: f64| KilogramMetersSquared::new(mass.value() * (a * a + b * b) / 12.0);
        let inertia = [side(size.y, size.z), side(size.x, size.z), side(size.x, size.y)];
        let arm = along * (0.5 * (was + at) * radius);
        let turn = DQuat::from_mat3(&DMat3::from_cols(along, normal, along.cross(normal))).normalize();
        Some(Piece {
            shape,
            mass: MassProperties { mass, inertia, volume: shape.volume() },
            pose: Pose::new(riding.hub.position + riding.moving * time + arm, turn),
            velocity: (riding.moving + turning.cross(arm), turning),
        })
    }
}

/// Where a rod from `root` to `end` goes into ground of `height`, if its end is under it.
fn sunk(height: &dyn Fn(DVec3) -> f64, [root, end]: [DVec3; 2]) -> Option<DVec3> {
    let under = |p: DVec3| p.y < height(p);
    if !under(end) {
        return None;
    }
    let (mut above, mut width) = (0.0, 1.0);
    while width > 1.0e-3 {
        width *= 0.5;
        if !under(root.lerp(end, above + width)) {
            above += width;
        }
    }
    Some(root.lerp(end, above))
}
