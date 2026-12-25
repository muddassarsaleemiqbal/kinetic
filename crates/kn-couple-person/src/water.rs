//! Water on the body in the world (§3; PER-07): each segment's buoyancy, the current's drag on it, and a life jacket.
//!
//! Each segment is `kn-person-balance`'s [`Piece`]: a cylinder along its own axis, of the segment's mass over the
//! body's density, cut by a level water plane. Every step each piece gets:
//! - **buoyancy** `ρ V s g` upward, `s` its submerged share, at the middle of its wet length;
//! - **drag** by the water's velocity past it, square to its axis and along it ([`Piece::drag`]), at the same point: a hand's
//!   or a foot's flat side takes more than its edge, and an end that the next segment covers takes none; its vertical part settles a body that floats at its level instead of bobbing forever.
//!
//! A life jacket's lift acts on the front of the upper chest: [`JACKET_HIGH`] of the torso's length above its centre
//! and the torso's radius ahead of its axis. Its lift ramps from none to full as that point goes [`JACKET_DEPTH`]
//! under the surface. Lift ahead of and above the centre of mass is what turns a wearer face up (EN ISO 12402-3's
//! turning test). The forces go to the world through [`World::apply_force`], for the next step only, so they are
//! applied again every step.

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::lipm::G;
use kn_person_balance::water::{BODY_DENSITY, Piece};
use kn_person_body::{Segment, SegmentBody};
use kn_physics::World;

use crate::rig::Person;

/// A body of water around the person: a level plane, its density and its current.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Water {
    /// The surface's height, world y, m.
    pub level: f64,
    /// Its density, kg/m³ ([`kn_person_balance::water::FRESH_WATER`] or [`kn_person_balance::water::SEA_WATER`]).
    pub density: f64,
    /// Its velocity, world, m/s; only the horizontal part sweeps.
    pub current: DVec3,
    /// A life jacket's lift on the torso, N (0 without one; [`kn_person_balance::water::LIFE_JACKET`]).
    pub jacket: f64,
}

/// What the water did to the person in one step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Wetted {
    /// The water's lift on the body, the jacket's included, N.
    pub buoyancy: f64,
    /// The current's horizontal drag, N.
    pub drag: DVec3,
}

impl Person {
    /// The share of their skin that is under the water they are in, by each segment's length and thickness; 0 out of
    /// it.
    #[must_use]
    pub fn soaked(&self, world: &World) -> f64 {
        let Some(level) = self.afloat(world) else { return 0.0 };
        let (mut all, mut wet) = (0.0, 0.0);
        for (s, &body) in self.layout.segments.iter().zip(&self.bodies) {
            let Some(pose) = world.pose(body) else { continue };
            // A round bar's skin goes as the root of its mass by its length.
            let skin = det::sqrt(s.mass.value() * s.length.value());
            all += skin;
            wet += skin * Piece::of(s, pose.position, pose.rotation, BODY_DENSITY).submerged(level);
        }
        if all > 0.0 { wet / all } else { 0.0 }
    }

    /// Applies `water`'s forces on every segment for the next step of `world`, and returns their sum.
    pub fn wet(&mut self, world: &mut World, water: &Water) -> Wetted {
        let mut out = Wetted::default();
        let rho = water.density;
        self.wading = Some((*water, world.steps()));
        self.lifted = [0.0; 15];
        let mut pieces = self.layout.segments.map(|s| {
            let pose = self.body(s.segment).and_then(|b| world.pose(b));
            pose.map(|p| {
                let piece = Piece::of(&s, p.position, p.rotation, BODY_DENSITY);
                Piece { volume: piece.volume - self.flooded(s.segment), ..piece }
            })
        });
        Piece::join(&mut pieces);
        for ((s, &body), piece) in self.layout.segments.iter().zip(&self.bodies).zip(pieces) {
            let (Some(pose), Some((v, w)), Some(piece)) = (world.pose(body), world.velocity(body), piece) else {
                continue;
            };
            let share = piece.submerged(water.level);
            if share <= 0.0 {
                continue;
            }
            let at = piece.centre_below(water.level);
            let lift = rho * piece.volume * share * G;
            // The water's velocity past the wet part of the piece, which moves with the body's spin too.
            let u = water.current - (v + w.cross(at - pose.position));
            let drag = piece.drag(water.level, u, rho);
            let across = DVec3::new(drag.x, 0.0, drag.z);
            let push = drag + DVec3::Y * lift;
            world.apply_force(body, push, at);
            if let Some(slot) = self.lifted.get_mut(s.segment.index()) {
                *slot = lift;
            }
            out.buoyancy += lift;
            out.drag += across;
            if s.segment == Segment::Torso && water.jacket > 0.0 {
                let chest = jacket_point(s, pose.position, pose.rotation, piece.radius);
                let wet = det::clamp((water.level - chest.y) / JACKET_DEPTH + 0.5, 0.0, 1.0);
                world.apply_force(body, DVec3::Y * water.jacket * wet, chest);
                out.buoyancy += water.jacket * wet;
            }
        }
        out
    }

    /// What the water lifts each segment with, N, while [`Person::wet`] is called each step; nothing on dry land.
    pub(crate) fn lifted(&self, world: &World) -> [f64; 15] {
        if self.wading.is_some_and(|(_, step)| world.steps() <= step + 1) { self.lifted } else { [0.0; 15] }
    }

    /// The gravity the feet feel, m/s²: what the water leaves of the body's weight over its mass (§960). The laws that
    /// balance over the feet hold with it, for the pendulum falls that much slower and presses that much less.
    pub(crate) fn gravity(&self, world: &World) -> f64 {
        let mass = self.layout.build.mass().value() + self.carried_mass();
        let lift: f64 = self.lifted(world).iter().sum();
        if mass > 0.0 { det::max(G - lift / mass, LEAST_GRAVITY * G) } else { G }
    }

    /// Whether the water takes so much of their weight that they stand and step as in water.
    pub(crate) fn is_buoyed(&self, world: &World) -> bool {
        self.gravity(world) < BUOYED * G
    }
}

/// The gravity left from which they stand and step as in water, over the whole (tried, §962).
const BUOYED: f64 = 0.95;
/// The gravity left under which water carries the body, over the whole (estimate, §962).
pub(crate) const AFLOAT: f64 = 0.5;
/// The least gravity counted on by one the water all but carries, over the whole (estimate, §960).
const LEAST_GRAVITY: f64 = 0.1;

/// How far above the torso's centre the jacket's lift acts, over the torso's length: the upper chest (estimate,
/// `docs/decisions.md` §364).
pub const JACKET_HIGH: f64 = 0.25;
/// The jacket's depth of foam, m: its lift goes from none to full as its centre sinks through this (estimate, §364).
pub const JACKET_DEPTH: f64 = 0.10;

/// Where the jacket's lift acts, world: on the front of the upper chest of the torso `s` at `position`, turned by
/// `rotation`, of radius `radius`. The torso's axis is its local x; its front is the layout's forward (+x) taken into
/// the torso's frame as laid out.
fn jacket_point(s: &SegmentBody, position: DVec3, rotation: DQuat, radius: f64) -> DVec3 {
    let up = rotation * DVec3::X;
    let ahead = rotation * (s.rotation.inverse() * DVec3::X);
    let ahead = (ahead - up * ahead.dot(up)).normalize_or(DVec3::ZERO);
    position + up * (JACKET_HIGH * s.length.value()) + ahead * radius
}
