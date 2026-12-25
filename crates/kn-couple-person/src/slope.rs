//! The slope a body lies on and gets up from (`docs/decisions.md` §1308).
//!
//! Getting up was found on level ground: the hands, the foot that steps up and the one that comes beside it were all put
//! at one height, and the body's own height was read over the place it came to lie. On a slope of 1 in 5 that is 10 cm out
//! over a step of half a metre: the foot came down in the air or was pushed into the ground, and the rise fell, over and
//! over. A person lying on a slope feels it with the whole body, so the plane is read from where the body bears.

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::lipm::G;
use kn_person_motion::gait::SwingPath;
use kn_physics::World;

use crate::lunge::{Kind, Lunge};
use crate::rig::Person;
use crate::step::flat;

/// The steepest a face is, as the upright part of its normal, that counts as ground to lie on: 45° (estimate). The side of
/// a kerb or a block the body lies against is steeper.
const STEEPEST: f64 = core::f64::consts::FRAC_1_SQRT_2;

/// The least slope, as a grade, that a body gets up from as from a slope: under it, and in water that carries some of the
/// body, as from the level (by trials, §1308).
const LEAST: f64 = 0.03;
const DRY: f64 = 0.98;
/// The grip under which they get up as on ice (tried, §967: at 0.35 the level's way does as well).
const SLICK: f64 = 0.28;
/// The farthest the foot that steps up is moved from where it was first to land, along and across, m (estimate).
const FARTHEST: f64 = 0.25;
/// The share of its way over which its place still follows the body (estimate, §539's).
const FOLLOWS: f64 = 0.8;

/// The plane of the ground a body lies on.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Slope {
    /// A place on it, world, m.
    at: DVec3,
    /// Its normal, up.
    normal: DVec3,
}

impl Slope {
    /// The same plane where the ground has moved it.
    pub(crate) fn moved(self, by: impl Fn(DVec3) -> DVec3) -> Self {
        Self { at: by(self.at), ..self }
    }

    /// Its height under `at`, world, m.
    pub(crate) fn height(&self, at: DVec3) -> f64 {
        self.at.y - self.normal.with_y(0.0).dot(at - self.at) / self.normal.y
    }

    /// Its grade: how far it falls over a metre.
    fn grade(&self) -> f64 {
        self.normal.with_y(0.0).length() / self.normal.y
    }

    /// `way`, horizontal, laid along it.
    fn along(&self, way: DVec3) -> DVec3 {
        (way - self.normal * way.dot(self.normal)).normalize_or(way)
    }
}

impl Person {
    /// The ground the body lies on: the mean of the places it bears on and of their normals, each by its push; none in the
    /// air.
    pub(crate) fn bears_on(&self, world: &World) -> Option<Slope> {
        let mut touches = Vec::new();
        let (mut at, mut normal, mut pushes) = (DVec3::ZERO, DVec3::ZERO, 0.0);
        for &b in &self.bodies {
            touches.clear();
            world.touches(b, &mut touches);
            for t in touches.iter().filter(|t| !self.bodies.contains(&t.other) && t.normal.y > STEEPEST) {
                let push = det::max(t.force.dot(t.normal), 0.0) * t.normal.y;
                at += t.at * push;
                normal += t.normal * push;
                pushes += push;
            }
        }
        (pushes > 0.0).then(|| Slope { at: at / pushes, normal: normal.normalize_or(DVec3::Y) })
    }

    /// The height of the ground a body getting up has under `at`, world, m.
    pub(crate) fn lies_at(&self, at: DVec3) -> f64 {
        self.senses.lies.map_or_else(|| self.lies_on(), |s| s.height(at))
    }

    /// The ground's normal under a body getting up, and `ahead`, horizontal, laid along that ground.
    pub(crate) fn lies_along(&self, ahead: DVec3) -> (DVec3, DVec3) {
        self.senses.lies.map_or((DVec3::Y, ahead), |s| (s.normal, s.along(ahead)))
    }

    /// `to`, a place beside or ahead of `from`, at the height the ground there has over `from`'s, in a rise from lying;
    /// every other lunge is found on its own ground and keeps `to`.
    pub(crate) fn on_slope(&self, kind: Kind, from: DVec3, to: DVec3) -> DVec3 {
        match self.senses.lies.filter(|_| kind.goes_by_the_ground()) {
            Some(s) => to.with_y(from.y + s.height(to) - s.height(from)),
            None => to,
        }
    }

    /// The height of the ground under `at` in a lunge of `kind` whose front ankle stands at `foot`, world, m.
    pub(crate) fn lunge_ground(&self, (kind, foot): (Kind, DVec3), at: DVec3) -> f64 {
        let sole = foot - DVec3::Y * self.sole_plan().ankle.value();
        self.on_slope(kind, sole, at.with_y(sole.y)).y
    }

    /// The turn of a foot from level to flat on the ground of a lunge of `kind`.
    pub(crate) fn sole_tilt(&self, kind: Kind) -> DQuat {
        let normal = self.senses.lies.filter(|_| kind.goes_by_the_ground()).map_or(DVec3::Y, |s| s.normal);
        if normal == DVec3::Y { DQuat::IDENTITY } else { DQuat::from_rotation_arc(DVec3::Y, normal) }
    }

    /// The kind of rise the ground asks for.
    pub(crate) fn rises_as(&self, world: &World) -> Kind {
        let dry = self.gravity(world) > DRY * G;
        match () {
            () if !dry => Kind::Up,
            () if self.grip() < SLICK => Kind::UpSlick,
            () if self.senses.lies.is_some_and(|s| s.grade() > LEAST) => Kind::UpSlope,
            () => Kind::Up,
        }
    }

    /// `lunge` with the foot that steps up, `t` s on its way, brought to where the body is going rather than where it was as
    /// the foot left the ground: pushed up square to a slope the body goes down it meanwhile, and would hang behind the foot or tip over its side.
    pub(crate) fn placed_to_catch(&self, world: &World, lunge: Lunge, heading: DVec3, t: f64) -> Lunge {
        let k = self.tuned(lunge.kind);
        let Some(path) = lunge.path.filter(|_| lunge.kind.goes_by_the_ground() && t < FOLLOWS * k.swing) else {
            return lunge;
        };
        let first = lunge.place.unwrap_or(lunge.foot);
        let (c, v) = self.centre_of_mass(world);
        let (_, w) = self.whole_capture(world, lunge.foot.y - self.sole_plan().ankle.value());
        let [aside, along, past, leads] = k.follows;
        let off = flat(c) + flat(v - self.support.velocity) * (1.0 / w + (k.swing - t) * leads) - flat(first);
        let across = DVec3::Y.cross(heading);
        let shift = across * det::clamp(off.dot(across) * aside, -FARTHEST, FARTHEST)
            + heading * det::clamp((off.dot(heading) - past) * along, -FARTHEST, FARTHEST);
        let foot = self.on_slope(lunge.kind, first, first + shift);
        Lunge { foot, path: Some(SwingPath { to: foot, ..path }), place: Some(first), ..lunge }
    }
}
