//! Where a lunge's rear foot lands, and whether both feet still hold the body.

use kn_math::{DVec3, det};
use kn_person_balance::lipm::Stance;
use kn_person_motion::gait::SwingPath;
use kn_person_motion::gait::plan::Ground;
use kn_physics::World;

use super::Lunge;
use crate::leg::Leg;
use crate::rig::Person;
use crate::step::{Gait, flat};

/// How far past a step's nose the rear foot's heel is brought, m, over its lag behind its way (estimate,
/// `docs/decisions.md` §539).
const PAST_NOSE: f64 = 0.03;
/// How far over the higher end of its way the rear foot rises, m (estimate, §539).
const HIGHEST: f64 = 0.12;
/// How much farther than the capture point's way past the front toes the rear foot lands (estimate, §539).
const FARTHER: f64 = 1.5;
/// The farthest the rear foot lands past its place beside the front one, along and across, m (estimates, §539).
const FARTHEST: [f64; 2] = [0.45, 0.2];
/// How far outside both feet the capture point stands before the lunge gives way to a step, m (estimate, §539).
const OUTSIDE: f64 = 0.04;

impl Person {
    /// Plans the rear foot's way beside the front one over `ground`, once.
    pub(crate) fn plan_beside(&mut self, world: &World, lunge: &Lunge, heading: DVec3, ground: &impl Ground) {
        if lunge.path.is_none()
            && let Some(from) = self.ankle(world, Leg::of(1 - lunge.front).ankle)
        {
            let to = self.beside(lunge, heading);
            let path = SwingPath::over(from, to, heading, &self.sole_plan(), ground);
            // No higher than it must: over a nose it is held as it passes ([`SwingPath::over_nose`]).
            let apex = det::min(path.apex, det::max(from.y, to.y) + HIGHEST);
            let path = SwingPath { apex, ..path };
            self.gait = Gait::Lunging(Lunge { path: Some(path), ..*lunge });
        }
    }

    /// Where the rear ankle lands beside the front one.
    pub(super) fn beside(&self, lunge: &Lunge, heading: DVec3) -> DVec3 {
        if let Some(place) = lunge.place {
            return place;
        }
        let across = self.rear_side(lunge, heading) * self.layout.stance_width().value();
        self.on_slope(lunge.kind, lunge.foot, lunge.foot + across + heading * self.tuned(lunge.kind).beside)
    }

    /// The way across `heading` from the front foot to the rear one's place, a unit vector.
    fn rear_side(&self, lunge: &Lunge, heading: DVec3) -> DVec3 {
        DVec3::Y.cross(heading) * if lunge.front == 0 { -1.0 } else { 1.0 }
    }

    /// Where the rear foot, `left` seconds before it lands, is to land on `path`: beside the front one, its heel past
    /// a step's nose; past that, as far ahead or aside as the capture point will have run out over the front foot's
    /// edge by then, `edge + (ξ − edge) e^{ωt}` (the front foot pressing at its edge meanwhile).
    pub(super) fn landing_place(
        &self,
        world: &World,
        lunge: &Lunge,
        heading: DVec3,
        (path, left): (&SwingPath, f64),
    ) -> DVec3 {
        let stance = Stance::of(&self.layout);
        let sole = self.sole_plan();
        let mut to = self.beside(lunge, heading);
        if let Some((nose, ..)) = path.nose {
            to += heading * det::max((nose - flat(to)).dot(heading) + sole.heel.value() + PAST_NOSE, 0.0);
        }
        let (xi, w) = self.whole_capture(world, lunge.foot.y - sole.ankle.value());
        let off = xi - flat(lunge.foot);
        let grown = det::exp(w * det::max(left, 0.0));
        let runs_out = |way: DVec3, edge: f64| {
            edge + det::max(off.dot(way) - edge, 0.0) * if way == heading { 1.0 } else { grown }
        };
        let side = self.rear_side(lunge, heading);
        let toes = stance.foot.ahead.value();
        let ahead = (runs_out(heading, toes) - toes) * FARTHER;
        let edge = crate::stand::SIDE_REACH * stance.sole_width.value();
        let aside = runs_out(side, edge) - flat(to - lunge.foot).dot(side);
        let [far, wide] = FARTHEST;
        let to = to + heading * det::clamp(ahead, 0.0, far) + side * det::clamp(aside, 0.0, wide);
        self.on_slope(lunge.kind, lunge.foot, to)
    }

    /// Whether the capture point stands over the front foot across `heading`, its ankle at `fa`, or near enough inside it
    /// for the rear foot to land before the body has fallen that way.
    pub(super) fn over_across(&self, world: &World, lunge: &Lunge, heading: DVec3, fa: DVec3) -> bool {
        let (xi, _) = self.whole_capture(world, lunge.foot.y - self.sole_plan().ankle.value());
        (xi - flat(fa)).dot(self.rear_side(lunge, heading)) < self.tuned(lunge.kind).inside
    }

    /// Whether the rear foot, its ankle at `ankle`, stands over a step up's level by at least its ball: past the nose by
    /// its ankle, and no lower than the level it steps to.
    pub(super) fn ball_past_nose(&self, path: &SwingPath, ankle: DVec3) -> bool {
        path.nose.is_none_or(|(nose, level, _)| {
            let way = flat(path.to - path.from).normalize_or(DVec3::X);
            flat(ankle - nose).dot(way) > 0.0 && ankle.y > level
        })
    }

    /// How far the capture point stands ahead of the quiet-stance point between the ankles, at `ankles`, along `heading`,
    /// and from the middle between them across it, m.
    pub(super) fn off_centre(&self, world: &World, lunge: &Lunge, heading: DVec3, ankles: (DVec3, DVec3)) -> [f64; 2] {
        let (xi, _) = self.whole_capture(world, lunge.foot.y - self.sole_plan().ankle.value());
        let off = xi - flat(ankles.0 + ankles.1) * 0.5;
        let lead = Stance::of(&self.layout).lead.value();
        [off.dot(heading) - lead, off.dot(DVec3::Y.cross(heading)).abs()]
    }

    /// Whether the capture point stands past the edges of both feet, ankles at `ankles`, so only a step can hold it.
    pub(super) fn past_both_feet(
        &self,
        world: &World,
        lunge: &Lunge,
        heading: DVec3,
        (fa, ra): (DVec3, DVec3),
    ) -> bool {
        let stance = Stance::of(&self.layout);
        let (xi, _) = self.whole_capture(world, lunge.foot.y - self.sole_plan().ankle.value());
        let across = DVec3::Y.cross(heading);
        let side = crate::stand::SIDE_REACH * stance.sole_width.value();
        let out = |way: DVec3, less: f64, more: f64| {
            let (a, b, x) = (flat(fa).dot(way), flat(ra).dot(way), xi.dot(way));
            x > det::max(a, b) + more + OUTSIDE || x < det::min(a, b) - less - OUTSIDE
        };
        out(heading, stance.foot.behind.value(), stance.foot.ahead.value()) || out(across, side, side)
    }
}
