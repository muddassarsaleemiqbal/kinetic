//! What the ground is asked for, and where it is asked.

use kn_math::{DQuat, DVec3, det, rotation_vector};
use kn_person_balance::lipm::{Contact, Push, Stance, share};
use kn_person_body::{Build, Segment};
use kn_physics::World;

use super::{Kind, Lunge, Phase};
use crate::leg::Leg;
use crate::rig::Person;

/// The friction the soles are asked for, under the boots' own 0.7 on dry concrete, so they do not slide (estimate,
/// `docs/decisions.md` §539), and the palms', less.
const SOLE_FRICTION: f64 = 0.5;
const PALM_FRICTION: f64 = 0.35;
/// The share of the grip there is that is asked for: `person-body-balance.md` §2.2's 0.75.
const ASKED: f64 = 0.75;
/// The same of a rise from hands and feet (searched, §967).
const ASKED_RISING: f64 = 0.979;
/// The inertia the pelvis's spring turns, kg·m², world: about the trunk's about the hips (estimate, §539), and about the
/// upright, turning on the spot, the trunk's and the thighs' (estimate, §582).
const TURNED: f64 = 8.0;
const TURNED_ROUND: f64 = 2.0;
/// The greatest acceleration asked of the body, m/s² (estimate, §539).
const HARDEST: f64 = 8.0;
/// How near over its place the front ankle counts as standing there, m (estimate, §539).
const DOWN: f64 = 0.03;

/// Where a push acts on the person.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum From {
    /// A sole: 0 the left, 1 the right.
    Sole(usize),
    /// A hand.
    Hand(usize),
}

/// The ground's push on the person, shared.
#[derive(Clone, Debug, Default)]
pub(super) struct Shared(Vec<(From, DVec3, DVec3)>);

impl Shared {
    /// The push on `from`: its whole force, the place its upright part acts at (none while it bears nothing), and its
    /// moment about `about`.
    pub(super) fn on(&self, from: From, about: DVec3) -> (DVec3, Option<DVec3>, DVec3) {
        let (mut force, mut at, mut moment) = (DVec3::ZERO, DVec3::ZERO, DVec3::ZERO);
        for (_, p, f) in self.0.iter().filter(|(w, ..)| *w == from) {
            force += *f;
            at += *p * f.y;
            moment += (*p - about).cross(*f);
        }
        (force, (force.y > 1.0).then(|| at / force.y), moment)
    }
}

impl Person {
    /// The push that brings the body along `lunge`'s reference (accelerating at `reference`) and turns the pelvis to
    /// `pelvis`, shared between the soles and hands that bear; `toes` whether the rear foot stands on its toes.
    pub(super) fn lunge_push(
        &self,
        world: &World,
        lunge: &Lunge,
        heading: DVec3,
        (reference, pelvis, toes): (DVec3, DQuat, bool),
    ) -> Shared {
        let k = self.tuned(lunge.kind);
        let stance = Stance::of(&self.layout);
        let (c, v) = self.centre_of_mass(world);
        let (Some(pose), Some((_, turning))) = (
            self.body(Segment::Pelvis).and_then(|b| world.pose(b)),
            self.body(Segment::Pelvis).and_then(|b| world.velocity(b)),
        ) else {
            return Shared::default();
        };
        let [w, ratio] = k.pelvis;
        let off = rotation_vector(pelvis * pose.rotation.inverse());
        // The numbers are the reference build's: an inertia goes with the mass and the height squared (§1309).
        let (own, usual) = (self.layout.build, Build::REFERENCE);
        let (m, h) = (own.mass() / usual.mass(), own.stature() / usual.stature());
        let moment = (off * w * w - turning * 2.0 * w * ratio) * TURNED * m * h * h;
        let moment =
            if lunge.kind.is_standing_step() { moment.with_y(moment.y * TURNED_ROUND / TURNED) } else { moment };
        let [w, ratio] = k.body;
        let toward = reference + (lunge.at - c) * w * w + (lunge.going + self.support.velocity - v) * 2.0 * w * ratio;
        let mass = stance.mass.value() + self.carried_mass();
        // And against what pushes the body steadily, a wind, or the ground's own acceleration (§1290).
        let force = (toward.clamp_length_max(HARDEST) + self.support.feed + DVec3::Y * self.gravity(world)) * mass;
        let [soles, palms] = [SOLE_FRICTION, PALM_FRICTION].map(|most| self.asked(lunge.kind, most));
        let mut places: Vec<(From, Contact)> = Vec::with_capacity(10);
        if !matches!(lunge.phase, Phase::Reach(_)) {
            let near = self.ankle(world, Leg::of(lunge.front).ankle).is_some_and(|a| a.y < lunge.foot.y + DOWN);
            self.sole_corners(world, lunge.front, (false, near), soles, &mut places);
        }
        for (i, (hand, wrist)) in [Segment::HandLeft, Segment::HandRight].into_iter().zip(lunge.wrists).enumerate() {
            if let (Some(_), Some(p)) = (wrist, self.body(hand).and_then(|b| world.pose(b))) {
                let at = p.position.with_y(self.lunge_ground((lunge.kind, lunge.foot), p.position));
                places.push((From::Hand(i), Contact { at, normal: DVec3::Y, friction: palms }));
            }
        }
        if !matches!(lunge.phase, Phase::Alone(_)) {
            self.sole_corners(world, 1 - lunge.front, (toes, lunge.phase == Phase::Beside), soles, &mut places);
        }
        // The front foot's least load is given first, and the rest of the push shared.
        let least =
            |from: From| if from == From::Sole(lunge.front) { DVec3::Y * (0.25 * k.press * m) } else { DVec3::ZERO };
        let (mut force, mut moment) = (force, moment);
        for (from, p) in &places {
            force -= least(*from);
            moment -= (p.at - c).cross(least(*from));
        }
        let contacts: Vec<Contact> = places.iter().map(|(_, p)| *p).collect();
        let want = Push { force, moment, lever: k.lever, heed: (DVec3::Y.cross(heading), k.heed) };
        let forces = share(&contacts, c, &want);
        Shared(places.iter().zip(forces).map(|((from, p), f)| (*from, p.at, f + least(*from))).collect())
    }

    /// The friction asked for in a lunge of `kind`, `most` on dry ground: no more than the floor holds where the lunge was found on
    /// a slippery one. A rise found on a dry floor got up less often held to that (tried, §966).
    fn asked(&self, kind: Kind, most: f64) -> f64 {
        match kind {
            Kind::Careful | Kind::Shift => det::min(most, ASKED * self.grip()),
            Kind::UpSlick => det::min(most, ASKED_RISING * self.grip()),
            _ => most,
        }
    }

    /// The corners of foot `side`'s functional sole (its toe's alone standing on its `toes`), if it stands on something or
    /// is taken to (`stands`).
    fn sole_corners(
        &self,
        world: &World,
        side: usize,
        (toes, stands): (bool, bool),
        friction: f64,
        out: &mut Vec<(From, Contact)>,
    ) {
        let leg = Leg::of(side);
        let stance = Stance::of(&self.layout);
        let (Some(ankle), Some(pose)) = (self.ankle(world, leg.ankle), self.body(leg.foot).and_then(|b| world.pose(b)))
        else {
            return;
        };
        if !stands && self.ground_under(world, leg.foot).is_none() {
            return;
        }
        let (ahead, up) = (pose.rotation * DVec3::X, pose.rotation * DVec3::Y);
        let under = ankle - up * self.sole_plan().ankle.value();
        let half = ahead.cross(up) * (crate::stand::SIDE_REACH * stance.sole_width.value());
        let (heel, toe) = (-stance.foot.behind.value(), stance.foot.ahead.value());
        for d in [heel, toe] {
            if toes && d < 0.0 {
                continue;
            }
            for side_way in [-half, half] {
                let at = under + ahead * d + side_way;
                out.push((From::Sole(side), Contact { at, normal: DVec3::Y, friction }));
            }
        }
    }

    /// How far foot `side`'s heel stands over its toe, as a pitch, rad.
    pub(super) fn heel_up(&self, world: &World, side: usize) -> f64 {
        let foot = self.body(Leg::of(side).foot).and_then(|b| world.pose(b)).map_or(DQuat::IDENTITY, |p| p.rotation);
        -det::asin(det::clamp((foot * DVec3::X).y, -1.0, 1.0))
    }
}
