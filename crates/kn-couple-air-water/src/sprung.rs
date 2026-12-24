//! A wing that bends and twists (`docs/catalogue/aero.md`, `wing`): each strip of the lifting line rides the panel that carries it, and the panels
//! hang one on the next by the spar's stiffness (`kn_physics` joints).
//!
//! A panel that twists nose up lifts more, and lift ahead of the axis it twists about twists it further: past some speed it runs away (divergence).
//! Below that, bending and twisting feed each other through the air once their rates meet: flutter, which shakes a wing off in a few swings. What
//! decides it is the lag of the lift behind the motion, so three things are here that a stiff wing (`AeroBody`) goes without:
//!
//! - **The wake's lag** ([`kn_aero_surface::Lag`]), of the air square to the chord at the three-quarter chord point.
//! - **The air a panel has to move**, `m = π ρ b²` a metre at the half chord `b`, as added inertia, and the rest of what it does to a section
//!   (Theodorsen, NACA Report 496, 1935, his non-circulatory part), about the middle of the chord:
//!   `F = −m ẇ`, `M = −m (b²/8 θ̈ + ½ b U θ̇)`, with `w` the middle's own speed square to the chord through the air and `U` along it.
//!   The physics gives an added inertia Kirchhoff's whole equations, for a body in still fluid and without a wake: with them `−m w ω × n` and the
//!   Munk moment, `−U m w`, which a section whose flow leaves its trailing edge smoothly does not have. They are taken back out, and the wind that
//!   the physics does not know of is put in.
//! - **The middle of the step.** A force held through a step of `h` acts `h/2` late, which feeds a swing: at `ω h = 0.3` it would lower the flutter
//!   speed by as much as the wake's lag raises it. The panels' motion is taken on by half a step (their velocities at the rate they last changed), and
//!   the stiff part of the force is the physics's damping about that ([`crate::Split`]).
//!
//! A flap that is a body on its own hinge ([`SprungWing::hinge`]), an aileron or a rudder, is part of it: its angle and its turning lift the section, late
//! as the rest does, and the air turns it about its hinge (Theodorsen's third equation, but for the pulls of the flap's and the section's accelerations on
//! each other through the air, small beside a flap's own weight). With its weight behind its hinge it flutters long before the wing does.
//!
//! A swing too fast for that, more than about a radian a step, gains a little from the air instead of losing to it, 0.7 of itself a second at most: far
//! less than a riveted or a welded wing loses in its own metal, a hundredth or two of critical (Fung, *An Introduction to the Theory of Aeroelasticity*,
//! 1955, §6.11's `g`), which whoever hangs the panels gives their joints.

use kn_aero_surface::{Axes, Lag, Rates, Wing};
use kn_math::{DMat3, DQuat, DVec3, det};
use kn_physics::{AddedInertia, BodyDamping, BodyId, Burden, Pose, World};

use kn_units::{NewtonMeters, Radians};

use crate::{Medium, Split};

/// How much the air's density changes before the air a panel moves is set again.
const DENSER: f64 = 1e-3;

/// A panel of the wing: the strips' place in its axes and its motion at the last step.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Panel {
    body: BodyId,
    /// The wing's origin and axes, as rigged, in the panel's.
    origin: DVec3,
    turn: DQuat,
    /// The panel's velocity and spin a step ago, world axes.
    last: Option<(DVec3, DVec3)>,
}

/// A panel's motion at the middle of the coming step, its own axes.
#[derive(Clone, Copy, Debug)]
struct Motion {
    turn: DQuat,
    velocity: DVec3,
    spin: DVec3,
    wind: DVec3,
}

/// What a strip of the wing rides.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Ride {
    /// Its panel, and its wake.
    panel: usize,
    lag: Lag,
    /// The body that is its flap, among the panels, and that body's turn from the panel's with the flap set at nothing.
    #[serde(default)]
    flap: Option<(usize, DQuat)>,
}

/// A wing whose strips ride several bodies.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SprungWing {
    /// The wing as it is rigged.
    pub wing: Wing,
    panels: Vec<Panel>,
    rides: Vec<Ride>,
    /// The density the panels' added inertia was last set for.
    density: f64,
}

/// What a panel is given over a step, its own axes about its centre.
#[derive(Clone, Copy, Debug, Default)]
struct Given {
    force: DVec3,
    moment: DVec3,
    slope: Split,
    added: Option<AddedInertia>,
}

impl SprungWing {
    /// `wing`, whose axes stand at `place` in the world now that nothing bends it, its strips riding `on` the bodies named, one each. `None` where a
    /// body is not in the world or there is not one for each strip.
    #[must_use]
    pub fn new(world: &World, wing: Wing, place: Pose, on: &[BodyId]) -> Option<Self> {
        if on.len() != wing.strips().len() {
            return None;
        }
        let mut panels: Vec<Panel> = Vec::new();
        let mut rides = Vec::with_capacity(on.len());
        for &body in on {
            let at = match panels.iter().position(|p| p.body == body) {
                Some(at) => at,
                None => {
                    let pose = world.pose(body)?;
                    let back = pose.rotation.inverse();
                    let origin = back * (place.position - pose.position);
                    panels.push(Panel { body, origin, turn: back * place.rotation, last: None });
                    panels.len() - 1
                }
            };
            rides.push(Ride { panel: at, lag: Lag::default(), flap: None });
        }
        Some(Self { wing, panels, rides, density: 0.0 })
    }

    /// Makes `body`, on a hinge of its own along strip `i`'s flap's, that flap: as it stands now, the flap is set at nothing. Returns `false`, changing
    /// nothing, for a strip without a flap or bodies that are not in the world.
    pub fn hinge(&mut self, world: &World, i: usize, body: BodyId) -> bool {
        let hinged = self.wing.strips().get(i).is_some_and(|s| s.flap.is_some());
        let Some((ride, pose)) = self.rides.get_mut(i).filter(|_| hinged).zip(world.pose(body)) else { return false };
        let Some(on) = self.panels.get(ride.panel).and_then(|p| world.pose(p.body)) else { return false };
        let at = self.panels.iter().position(|p| p.body == body).unwrap_or(self.panels.len());
        if at == self.panels.len() {
            self.panels.push(Panel { body, origin: DVec3::ZERO, turn: DQuat::IDENTITY, last: None });
        }
        ride.flap = Some((at, on.rotation.inverse() * pose.rotation));
        true
    }

    /// Parts the wing at strip `at`, where its spar has broken: it keeps the strips before it, and the rest are given back as a wing of their own.
    #[must_use]
    pub fn split_off(&mut self, at: usize) -> Self {
        let at = at.min(self.rides.len());
        let (wing, rides) = (self.wing.split_off(at), self.rides.split_off(at));
        // Each keeps every panel's place, and flies those its strips ride.
        Self { wing, panels: self.panels.clone(), rides, density: self.density }
    }

    /// Puts the air's forces on the panels for the coming step, in `medium` with `field` added to its wind (world axes, m/s, at a point), and hands their
    /// stiff part to the physics as damping. A panel that is gone is flown as if it stood still, and gets nothing.
    pub fn load(&mut self, world: &mut impl Burden, medium: &Medium, field: &dyn Fn(DVec3) -> DVec3) {
        let h = world.settings().step.value();
        let motions: Vec<Option<Motion>> =
            self.panels.iter_mut().map(|p| p.ahead(world.world(), medium.wind)).collect();
        let density = medium.density.value();
        let set = (density - self.density).abs() > DENSER * self.density;
        let mut airs = Vec::with_capacity(self.rides.len());
        let mut turns = vec![0.0; self.rides.len()];
        for (i, ride) in self.rides.iter_mut().enumerate() {
            let motion = motions.get(ride.panel).copied().flatten();
            let (Some(axes), Some(p), Some(mut motion)) = (self.wing.axes(i), self.panels.get(ride.panel), motion)
            else {
                airs.push(DVec3::ZERO);
                continue;
            };
            if let Some(pose) = world.pose(p.body) {
                motion.wind += motion.turn.inverse() * field(pose.transform_point(p.origin + p.turn * axes.point));
            }
            let chord = self.wing.strips().get(i).map_or(0.0, |s| s.chord.value());
            let back = p.turn.inverse();
            let at = |q: DVec3| back * motion.air(p.origin + p.turn * q);
            let (air, behind) = (at(axes.point), at(axes.point + axes.chord * (0.5 * chord)).dot(axes.normal));
            let along = air.dot(axes.chord);
            // A flap's angle is worth `τ β` of the section's, which the section gives it at once, and its turning some more.
            let (mut late, mut at_once) = (0.0, 0.0);
            if let Some((f, rest)) = ride.flap
                && let Some(flap) = motions.get(f).copied().flatten()
            {
                let (angle, rate) = motion.flapped(&flap, rest, p.turn * axes.span);
                self.wing.set_flap(i, Radians::new(angle));
                if let Some(slot) = turns.get_mut(i) {
                    *slot = rate;
                }
                if let Some(flap) = self.wing.strips().get(i).and_then(|s| s.flap) {
                    at_once = flap.tau() * flap.effectiveness * angle * along;
                    late = at_once + flap.rates().wash * 0.5 * chord * rate;
                }
            }
            let travelled = 2.0 * h * along.abs() / det::max(chord, 1e-6);
            let across = ride.lag.follow(behind + late, travelled) - at_once;
            airs.push(air + axes.normal * (across - air.dot(axes.normal)));
        }
        self.wing.meets(medium.viscosity);
        self.wing.solve(&airs, medium.density, medium.sound);
        let mut given = vec![Given::default(); self.panels.len()];
        for (i, ride) in self.rides.iter().enumerate() {
            let strip = self.wing.axes(i).zip(self.wing.strips().get(i));
            let motion = motions.get(ride.panel).copied().flatten();
            let on = self.panels.get(ride.panel).zip(motion).zip(given.get_mut(ride.panel));
            if let (Some((axes, strip)), Some(((p, motion), g))) = (strip, on) {
                let force = self.wing.strip_forces().get(i).copied().unwrap_or(DVec3::ZERO);
                let loads = (p.turn * force, p.turn * self.wing.strip_moment(i));
                let section = (strip.chord.value(), strip.section.lift_slope);
                let places = p.places(axes);
                g.strip(&places, section, loads, &motion, density);
                let still = self.wing.hinge_moment(i).map_or(0.0, NewtonMeters::value);
                let turning = turns.get(i).copied().unwrap_or(0.0);
                if let Some((f, flap)) = ride.flap.zip(strip.flap)
                    && let Some(turned) = motions.get(f.0).copied().flatten()
                {
                    let hinged =
                        g.flap(&places, (strip.chord.value(), flap.rates()), (still, turning), &motion, density);
                    // The flap's own axes.
                    let span = turned.turn.inverse() * (motion.turn * places.span);
                    if let Some(own) = given.get_mut(f.0) {
                        own.hinged(span, hinged);
                    }
                }
            }
        }
        for ((p, motion), g) in self.panels.iter().zip(&motions).zip(&given) {
            if let Some(m) = motion
                && g.added.is_some()
            {
                p.push(world, m, g, set);
            }
        }
        if set {
            self.density = density;
        }
    }
}

impl Panel {
    /// The panel's motion half a step on, and keeps its velocities for the next.
    fn ahead(&mut self, world: &World, wind: DVec3) -> Option<Motion> {
        let (pose, (v, w)) = (world.pose(self.body)?, world.velocity(self.body)?);
        let (was_v, was_w) = self.last.replace((v, w)).unwrap_or((v, w));
        let (velocity, spin) = (v + (v - was_v) * 0.5, w + (w - was_w) * 0.5);
        let half = 0.5 * world.settings().step.value();
        let turn = (DQuat::from_scaled_axis(spin * half) * pose.rotation).normalize();
        let back = turn.inverse();
        Some(Motion { turn, velocity: back * velocity, spin: back * spin, wind: back * wind })
    }

    /// A strip's axes in the panel's.
    fn places(&self, a: Axes) -> Axes {
        let turn = |v: DVec3| self.turn * v;
        Axes {
            point: self.origin + turn(a.point),
            span: turn(a.span),
            chord: turn(a.chord),
            normal: turn(a.normal),
            length: a.length,
        }
    }

    /// Puts what it is given on the body.
    fn push(&self, world: &mut impl Burden, motion: &Motion, g: &Given, set: bool) {
        if set && let Some(added) = g.added {
            world.set_added_inertia(self.body, added);
        }
        let reach = det::max(self.origin.length(), 1.0);
        let p = g.slope.positive_part(reach);
        let damping = BodyDamping { linear: p.block(0, 0), coupling: p.block(0, 3), angular: p.block(3, 3) };
        let (mut force, mut moment) = (g.force, g.moment);
        if world.set_body_damping(self.body, damping) {
            let (f, m) = p.apply(motion.velocity, motion.spin);
            (force, moment) = (force + f, moment + m);
        }
        if let Some(pose) = world.pose(self.body) {
            crate::body::apply(world, self.body, pose.position, motion.turn * force, motion.turn * moment);
        }
    }
}

impl Motion {
    /// How far `flap` is turned about `span` (the panel's axes) from its `rest`, trailing edge down, rad, and how fast, rad/s.
    fn flapped(&self, flap: &Self, rest: DQuat, span: DVec3) -> (f64, f64) {
        let back = self.turn.inverse();
        let mut off = (back * flap.turn * rest.inverse()).normalize();
        if off.w < 0.0 {
            off = -off;
        }
        (off.to_scaled_axis().dot(span), (back * (flap.turn * flap.spin) - self.spin).dot(span))
    }

    /// The air's velocity past the point `at`, both in the panel's axes.
    fn air(&self, at: DVec3) -> DVec3 {
        self.wind - self.velocity - self.spin.cross(at)
    }
}

impl Given {
    /// Adds a strip's share: `loads`, its force and moment at the quarter chord, and the air it moves.
    fn strip(&mut self, a: &Axes, (chord, slope): (f64, f64), loads: (DVec3, DVec3), motion: &Motion, density: f64) {
        let b = 0.5 * chord;
        let middle = a.point + a.chord * (0.5 * b);
        let along = motion.air(middle).dot(a.chord).abs();
        // The air it moves, and what the physics makes of that beyond Theodorsen's.
        let m = core::f64::consts::PI * density * b * b * a.length;
        let velocity = motion.velocity + motion.spin.cross(middle);
        let (turning, own) = (motion.spin.cross(a.normal), velocity.dot(a.normal));
        let pitch = 0.5 * m * b * along;
        self.put(loads.0, a.point);
        self.put(a.normal * (m * turning.dot(motion.wind)) + turning * (m * own), middle);
        self.moment += loads.1 + velocity.cross(a.normal) * (m * own) - a.span * (pitch * motion.spin.dot(a.span));
        // Its stiff part: the lift that is there at once, and the pitching's damping.
        let k = 0.5 * density * along * chord * slope * a.length * kn_aero_surface::lag::AT_ONCE;
        self.slope.add(k, (a.normal, a.point.cross(a.normal)), (a.normal, (a.point + a.chord * b).cross(a.normal)));
        self.slope.add(pitch, (DVec3::ZERO, a.span), (DVec3::ZERO, a.span));
        let arm = middle.cross(a.normal);
        let outer = |x: DVec3, y: DVec3, k: f64| DMat3::from_cols(x * (y.x * k), x * (y.y * k), x * (y.z * k));
        let was = self.added.unwrap_or(AddedInertia::NONE);
        self.added = Some(AddedInertia {
            mass: was.mass + outer(a.normal, a.normal, m),
            coupling: was.coupling + outer(a.normal, arm, m),
            inertia: was.inertia + outer(arm, arm, m) + outer(a.span, a.span, m * b * b / 8.0),
        });
    }

    /// Adds what the strip's flap does to it as it turns at `turning`, `still` the air's moment about its hinge at its angles alone, and gives that moment
    /// whole, its damping and the air that turns with the flap.
    fn flap(
        &mut self,
        a: &Axes,
        (chord, rates): (f64, Rates),
        (still, turning): (f64, f64),
        motion: &Motion,
        density: f64,
    ) -> (f64, f64, f64) {
        let b = 0.5 * chord;
        let middle = a.point + a.chord * (0.5 * b);
        let along = motion.air(middle).dot(a.chord).abs();
        let moved = density * b * b * along * a.length;
        self.put(a.normal * (moved * rates.lift * turning), middle);
        let turned = moved * b * rates.turned;
        let hinge = still + moved * b * rates.pitched * motion.spin.dot(a.span) + turned * turning;
        self.moment += a.span * (moved * b * rates.moment * turning - hinge);
        (hinge, det::max(-turned, 0.0), density * b * b * b * b * rates.inertia * a.length)
    }

    /// Adds the air's moment about a flap's hinge along `span` to the flap: that, its damping and the inertia of the air it turns.
    fn hinged(&mut self, span: DVec3, (moment, damping, inertia): (f64, f64, f64)) {
        self.moment += span * moment;
        self.slope.add(damping, (DVec3::ZERO, span), (DVec3::ZERO, span));
        let was = self.added.unwrap_or(AddedInertia::NONE);
        let own = DMat3::from_cols(span * span.x, span * span.y, span * span.z) * inertia;
        self.added = Some(AddedInertia { inertia: was.inertia + own, ..was });
    }

    fn put(&mut self, force: DVec3, at: DVec3) {
        self.force += force;
        self.moment += at.cross(force);
    }
}

#[cfg(test)]
mod tests;
