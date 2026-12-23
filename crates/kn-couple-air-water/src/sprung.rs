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
//! A swing too fast for that, more than about a radian a step, gains a little from the air instead of losing to it, 0.7 of itself a second at most: far
//! less than a riveted or a welded wing loses in its own metal, a hundredth or two of critical (Fung, *An Introduction to the Theory of Aeroelasticity*,
//! 1955, §6.11's `g`), which whoever hangs the panels gives their joints.

use kn_aero_surface::{Axes, Lag, Wing};
use kn_math::{DMat3, DQuat, DVec3, det};
use kn_physics::{AddedInertia, BodyDamping, BodyId, Pose, World};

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

/// A wing whose strips ride several bodies.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SprungWing {
    /// The wing as it is rigged.
    pub wing: Wing,
    panels: Vec<Panel>,
    /// The panel each strip rides, and its wake.
    rides: Vec<(usize, Lag)>,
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
            rides.push((at, Lag::default()));
        }
        Some(Self { wing, panels, rides, density: 0.0 })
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
    pub fn load(&mut self, world: &mut World, medium: &Medium, field: &dyn Fn(DVec3) -> DVec3) {
        let h = world.settings().step.value();
        let motions: Vec<Option<Motion>> = self.panels.iter_mut().map(|p| p.ahead(world, medium.wind)).collect();
        let density = medium.density.value();
        let set = (density - self.density).abs() > DENSER * self.density;
        let mut airs = Vec::with_capacity(self.rides.len());
        for (i, (panel, lag)) in self.rides.iter_mut().enumerate() {
            let strip = self.wing.axes(i).zip(self.panels.get(*panel)).zip(motions.get(*panel).copied().flatten());
            let Some(((axes, p), mut motion)) = strip else {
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
            let travelled = 2.0 * h * air.dot(axes.chord).abs() / det::max(chord, 1e-6);
            airs.push(air + axes.normal * (lag.follow(behind, travelled) - air.dot(axes.normal)));
        }
        self.wing.solve(&airs, medium.density, medium.sound);
        let mut given = vec![Given::default(); self.panels.len()];
        for (i, &(panel, _)) in self.rides.iter().enumerate() {
            let strip = self.wing.axes(i).zip(self.wing.strips().get(i));
            let on = self.panels.get(panel).zip(motions.get(panel).copied().flatten()).zip(given.get_mut(panel));
            if let (Some((axes, strip)), Some(((p, motion), g))) = (strip, on) {
                let force = self.wing.strip_forces().get(i).copied().unwrap_or(DVec3::ZERO);
                let loads = (p.turn * force, p.turn * self.wing.strip_moment(i));
                let section = (strip.chord.value(), strip.section.lift_slope);
                g.strip(&p.places(axes), section, loads, &motion, density);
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
    fn push(&self, world: &mut World, motion: &Motion, g: &Given, set: bool) {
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

    fn put(&mut self, force: DVec3, at: DVec3) {
        self.force += force;
        self.moment += at.cross(force);
    }
}

#[cfg(test)]
mod tests;
