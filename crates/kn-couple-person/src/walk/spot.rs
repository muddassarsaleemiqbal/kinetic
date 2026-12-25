//! Standing steps: turning on the spot, and stepping to a place near by (`docs/decisions.md` §582).
//!
//! One foot at a time: the body is carried over the foot that stays, the other lifts, turns by at most [`PIVOT`] and comes
//! down where it is wanted, at most [`REACH`] from beside the first, and the body comes back between them: a lunge on
//! level ground ([`crate::lunge`], [`crate::lunge::Kind::Shift`]). The foot on the inside of the turn, or on the side of the place,
//! goes first and the other follows it, so the legs never cross. The standing law takes over only once both feet are
//! there: its straight legs hold no wider or longer stance than the quiet one.

use kn_math::{DQuat, DVec3, det};
use kn_person_body::{Joint, Segment};
use kn_person_motion::gait::plan::{Envelope, Ground};
use kn_physics::World;
use kn_units::MetersPerSecond;

use super::turn::{FACED, between};
use crate::hold::Posture;
use crate::leg::Leg;
use crate::lunge::Phase;
use crate::rig::Person;
use crate::step::{Gait, flat};

/// The most a foot turns in one step on the spot, rad: 43° (searched, `docs/decisions.md` §582), within the hip's
/// rotation.
const PIVOT: f64 = 0.755;
/// The same standing in water, rad (tried, §962).
const PIVOT_WET: f64 = 0.23;
/// The same on ice, rad, and how fast the pelvis turns there, rad/s (tried, §966): a foot turned farther at a time takes the
/// other's grip.
const PIVOT_ON_ICE: f64 = 0.25;
const TURN_RATE_ON_ICE: f64 = 0.7;
/// How far there is to turn over which one in such water wades round to it in a curve, rad, how near it is enough, and how
/// fast they go (tried, §962): stepping round on the spot, the foot they bear on has not the weight to stop the body over it.
const BY_WADING: f64 = 0.35;
const ROUNDED: f64 = 0.1;
const ROUND: MetersPerSecond = MetersPerSecond::new(0.5);
/// The farthest a foot comes down from its place beside the other, m (searched, §582).
const REACH: f64 = 0.211;
/// The farthest ahead of the other foot, m (tried, `docs/decisions.md` §959): a longer step pushes the body off sideways as it
/// pushes it on, for the foot behind stands to a side.
const AHEAD: f64 = 0.105;
/// The same on ice, m, where they go on that way (searched, §966).
const AHEAD_ON_ICE: f64 = 0.185;
/// The farthest behind the other foot, m (searched, §582): the body does not lean back over its heels to follow.
const BACK: f64 = 0.06;
/// How fast the pelvis turns toward the middle of the feet, rad/s (searched, §582).
const TURN_RATE: f64 = 1.4;
/// How still, m/s, the body is before the first foot lifts (estimate, §582), and how long both feet stand between one
/// step and the next, s (searched, §582).
const STILL: f64 = 0.1;
const BETWEEN: f64 = 0.0244;
/// How long they stand still on both feet before the first step, s (tried, §1501).
const STANDS_FIRST: f64 = 0.05;
/// How far inside a foot the capture point has come before that foot lifts, m (estimate, §582).
const OFF: f64 = 0.03;
/// How near the middle between its feet across the facing the body is as the standing law takes over, m (estimate, §582).
const MIDDLE: f64 = 0.03;
/// How near the heading both feet and the pelvis point once the person faces it, rad (estimates, §582).
const FEET_FACING: f64 = 0.12;
const PELVIS_FACING: f64 = 0.3;
/// The same for a foot of a person who already stands facing that way, rad (estimate, §958): their feet can creep
/// round by some degrees while they stand, and they don't step for that.
const FEET_RESTING: f64 = 0.2;
/// The same in water that carries part of the weight, rad (tried, §962): there each step on the spot may end in a fall.
const FEET_WET: f64 = 0.35;
/// How near its place each foot stands once the person is there, m (estimate, §582).
const PLACED: f64 = 0.04;
/// How far to a side a place lies for the foot on that side to go first, m (estimate, §958).
const ASIDE: f64 = 0.02;
/// How far apart the feet may point, rad, before the one behind follows the other (estimate, §582).
const APART: f64 = 0.1;

/// How a turn in water goes ([`Person::wades_round`]).
#[derive(Clone, Copy, Debug, PartialEq)]
enum Round {
    /// The feet first come side by side about this place: set off from feet wide apart or one behind the other, they fall.
    Squares(DVec3),
    /// Then the person wades round.
    Wades,
}

/// What is left to do for each foot, left then right, and the pelvis.
#[derive(Clone, Copy, Debug)]
struct Left {
    /// The pelvis's turn, rad.
    pelvis: f64,
    /// Each foot's turn, counted the same way round, rad.
    feet: [f64; 2],
    /// Each foot's way to its place, on the ground plane.
    ways: [DVec3; 2],
}

impl Left {
    /// Whether nothing is left that a step would mend, each foot facing within `facing` rad.
    fn nothing(&self, facing: f64) -> bool {
        self.feet.iter().all(|f| f.abs() < facing)
            && self.pelvis.abs() < PELVIS_FACING
            && self.ways.iter().all(|w| w.length() < PLACED)
    }
}

/// How far off the way asked a crouched person faces before they come up to turn, rad: 20° (estimate, §1266).
const CROUCHED: f64 = 0.35;
/// The share of the last step's miss that the next one is aimed off by, and the most of it, m. A foot comes down some 40 mm on from
/// where it is aimed as the body goes over it, the same way each time: aimed at their places alone, 9 of 12 trod round and round
/// a place near by, and none does since (tried at 0, 0.3, 0.5, 0.6 and 0.7, §1501).
const MAKES_UP: f64 = 0.6;
const MADE_UP: f64 = 0.05;

impl Person {
    /// The posture that brings the person to stand with their ankles' middle at `place`, facing `heading` (both world),
    /// by standing steps over `ground`; a walk under way is stopped first. For a place within a step or two: farther off,
    /// walk there ([`Self::walking_posture`]). Moves the steps on by a step of the world.
    #[must_use]
    pub fn placing_posture(&mut self, world: &World, place: DVec3, heading: DVec3, ground: &impl Ground) -> Posture {
        if self.walk.is_some() {
            let course = self.course.unwrap_or_else(|| self.facing());
            return self.walking_posture(world, course, MetersPerSecond::new(0.0), ground);
        }
        let toward = flat(heading).normalize_or(DVec3::X);
        // Once there, or in the middle of a step that catches them, the way they face, wherever they were asked to turn (§1225).
        let facing = self.stand_facing(world, toward, Some(place), ground).unwrap_or_else(|| self.facing());
        self.standing_posture(world, facing)
    }

    /// Whether the person stands on both feet with each within 4 cm of its place about `place`, facing `heading`.
    #[must_use]
    pub fn stands_at(&self, world: &World, place: DVec3, heading: DVec3) -> bool {
        let toward = flat(heading).normalize_or(DVec3::X);
        self.gait == Gait::Standing
            && self.walk.is_none()
            && self.left(world, toward, Some(place)).nothing(self.enough(world, toward))
    }

    /// Whether the person need not turn on the spot to face `toward`; crouched, need not come up for it.
    pub(crate) fn faces(&self, world: &World, toward: DVec3) -> bool {
        if self.crouched_by().value() > 0.0 {
            return between(self.facing(), toward).abs() < CROUCHED;
        }
        self.left(world, toward, None).nothing(self.enough(world, toward))
    }

    /// Whether the person is stepping on the spot.
    #[must_use]
    pub fn is_turning(&self) -> bool {
        matches!(self.gait, Gait::Lunging(l) if l.kind.is_standing_step())
    }

    /// The way one asked to face `asked`, and to go at `speed`, turns to: someone who has got up in water faces as they rose
    /// until they are to go somewhere, or to face another way than they were asked to while they were down (§962).
    pub(super) fn as_they_rose(&mut self, world: &World, asked: DVec3, speed: MetersPerSecond) -> DVec3 {
        let wet = self.is_buoyed(world);
        self.rose = self.rose.filter(|r| wet && speed.value() <= 0.0 && between(*r, asked).abs() < BY_WADING);
        if self.rose.is_some() { self.facing() } else { asked }
    }

    /// How one asked to go toward `asked` at `speed` does it: the speed they walk at, and the way they face and the place they stand at
    /// where they step on the spot, over ice too ([`super::careful`]). In water they may wade round ([`Self::wades_round`]).
    pub(super) fn gets_round(
        &mut self,
        world: &World,
        asked: DVec3,
        speed: MetersPerSecond,
        ground: &impl Ground,
    ) -> (MetersPerSecond, DVec3, Option<DVec3>) {
        self.looks_ahead(world, asked, speed, ground);
        if let Some(place) = self.treads_on(world, asked, speed) {
            return (MetersPerSecond::new(0.0), asked, Some(place));
        }
        match self.wades_round(world, asked, speed) {
            Some(Round::Wades) => (ROUND, asked, None),
            Some(Round::Squares(place)) => (speed, self.facing(), Some(place)),
            None => (speed, asked, None),
        }
    }

    /// How one who stands in water, asked to go nowhere (`speed`), gets round to `asked`; none for a turn made on the spot.
    fn wades_round(&self, world: &World, asked: DVec3, speed: MetersPerSecond) -> Option<Round> {
        if speed.value() > 0.0 || !self.is_buoyed(world) {
            return None;
        }
        let turns = between(self.facing(), asked).abs();
        if let Some(walk) = self.walk {
            return (walk.going && turns > ROUNDED).then_some(Round::Wades);
        }
        if turns < BY_WADING || !(self.gait == Gait::Standing || self.is_turning()) {
            return None;
        }
        let mid = self.ankles(world)?;
        let squared = self.gait == Gait::Standing && self.left(world, self.facing(), Some(mid)).nothing(FEET_WET);
        Some(if squared { Round::Wades } else { Round::Squares(mid) })
    }

    /// Turns the standing person on the spot toward `asked`, and brings them to `place` if one is given, moved on by a
    /// step of the world: the heading the balance laws hold meanwhile, or none once the person is there (or walks).
    pub(crate) fn stand_facing(
        &mut self,
        world: &World,
        asked: DVec3,
        place: Option<DVec3>,
        ground: &impl Ground,
    ) -> Option<DVec3> {
        if self.walk.is_some() || !(self.gait == Gait::Standing || self.is_turning()) {
            return None;
        }
        let left = self.left(world, asked, place);
        let enough = self.enough(world, asked);
        match self.gait {
            Gait::Standing if left.nothing(enough) => {
                // What is left the pelvis turns over the feet.
                if left.pelvis.abs() > FACED {
                    return Some(self.face_middle(world, [0.0; 2], left.pelvis));
                }
                self.course = Some(asked);
                return None;
            }
            Gait::Standing => {
                let (_, v) = self.centre_of_mass(world);
                if (v - self.support.velocity).length() < STILL {
                    self.step_on_the_spot(world, asked, &left, ground);
                }
            }
            Gait::Lunging(l) if l.phase == Phase::Beside && (l.stood > BETWEEN || self.on_ice()) => {
                if !left.nothing(enough) {
                    self.step_on_the_spot(world, asked, &left, ground);
                } else if self.settled(world) {
                    self.gait = Gait::Standing;
                }
            }
            _ => {}
        }
        // The foot in the air counts where it will land.
        let mut feet = left.feet;
        if let (Gait::Lunging(l), Some(course)) = (self.gait, self.course)
            && l.phase != Phase::Beside
            && let Some(f) = feet.get_mut(1 - l.front)
        {
            *f = left.pelvis + between(course, self.facing());
        }
        Some(self.face_middle(world, feet, left.pelvis))
    }

    /// How near the heading `asked` each foot has to face, rad: nearer for one still turning to it than for one who has
    /// stood that way before.
    fn enough(&self, world: &World, asked: DVec3) -> f64 {
        let stood = self.gait == Gait::Standing && self.course.is_some_and(|c| between(c, asked).abs() < FACED);
        if self.is_buoyed(world) {
            FEET_WET
        } else if stood {
            FEET_RESTING
        } else {
            FEET_FACING
        }
    }

    /// Whether the body stands still over the middle between its feet, for the standing law to take over.
    fn settled(&self, world: &World) -> bool {
        let (c, v) = self.centre_of_mass(world);
        let across = DVec3::Y.cross(self.facing());
        (v - self.support.velocity).length() < STILL
            && self.ankles(world).is_some_and(|mid| (c - mid).dot(across).abs() < MIDDLE)
    }

    /// What is left to turn to `asked` and to go to `place`.
    fn left(&self, world: &World, asked: DVec3, place: Option<DVec3>) -> Left {
        let pelvis = between(self.facing(), asked);
        let feet = [Segment::FootLeft, Segment::FootRight].map(|f| {
            let toes = self.body(f).and_then(|b| world.pose(b)).map(|p| flat(p.rotation * DVec3::X));
            pelvis + toes.map_or(0.0, |t| between(t.normalize_or(asked), self.facing()))
        });
        let half = DVec3::Y.cross(asked) * (0.5 * self.layout.stance_width().value());
        let ways = [(Joint::AnkleLeft, half), (Joint::AnkleRight, -half)]
            .map(|(ankle, out)| place.zip(self.ankle(world, ankle)).map_or(DVec3::ZERO, |(p, a)| flat(p + out - a)));
        Left { pelvis, feet, ways }
    }

    /// Begins the next step on the spot: a foot that lags the other in the turn comes after it; both alike, the one on the
    /// inside of the turn goes first; the turn done, the one farther from its place, or on its side.
    fn step_on_the_spot(&mut self, world: &World, asked: DVec3, left: &Left, ground: &impl Ground) {
        let ([l, r], [wl, wr]) = (left.feet, left.ways);
        let mid = 0.5 * (l + r);
        let most = match () {
            () if self.is_buoyed(world) => PIVOT_WET,
            () if self.on_ice() => PIVOT_ON_ICE,
            () => PIVOT,
        };
        let onward = mid - det::clamp(mid, -most, most);
        let (side, to) = if (l - r).abs() > APART {
            if l.abs() > r.abs() { (0, r) } else { (1, l) }
        } else if mid.abs() > FEET_FACING {
            (usize::from(mid <= 0.0), onward)
        } else if (wl.length() - wr.length()).abs() > PLACED {
            (usize::from(wl.length() < wr.length()), onward)
        } else {
            let aside = 0.5 * (wl + wr).dot(DVec3::Y.cross(asked));
            // Straight ahead either foot would do: the one the body leans away from, for a lean over a foot that lifts grows
            // until it comes down (§958).
            (usize::from(if aside.abs() > ASIDE { aside < 0.0 } else { self.leans_left(world) }), onward)
        };
        let course = DQuat::from_rotation_y(-to) * asked;
        // The turn first, then the way: a step does one or the other.
        let turning = to.abs() > FACED || (l - r).abs() > APART || mid.abs() > FEET_FACING;
        let way = if turning {
            DVec3::ZERO
        } else if side == 0 {
            wl
        } else {
            wr
        };
        // The foot the body leans over stays down until the weight has come off it.
        if self.leans_over(world, side) {
            return;
        }
        // Not off a foot that has just come down (§1501).
        if self.gait == Gait::Standing && self.still_for < STANDS_FIRST && !self.is_buoyed(world) {
            return;
        }
        // Nowhere to put the foot down: the person stays.
        let Some(at) = self.place_on_the_spot(world, side, course, way, ground) else { return };
        if let Some(lunge) = self.shifting(world, 1 - side, at + self.missed_by(world)) {
            self.course = Some(course);
            self.gait = Gait::Lunging(lunge);
        }
    }

    /// What the next step is aimed past its place by, level: [`MAKES_UP`] of what the step just made came down short of its own.
    fn missed_by(&self, world: &World) -> DVec3 {
        let Gait::Lunging(made) = self.gait else { return DVec3::ZERO };
        let at = self.ankle(world, Leg::of(1 - made.front).ankle);
        made.place.zip(at).map_or(DVec3::ZERO, |(to, at)| flat(to - at) * MAKES_UP).clamp_length_max(MADE_UP)
    }

    /// Whether the capture point stands to the left of the middle between the feet.
    fn leans_left(&self, world: &World) -> bool {
        let (xi, _) = self.whole_capture(world, self.ground_height(world, 0));
        self.ankles(world).is_some_and(|mid| (xi - flat(mid)).dot(DVec3::Y.cross(self.facing())) > 0.0)
    }

    /// Whether the capture point stands over foot `side` or past it, away from the other foot.
    fn leans_over(&self, world: &World, side: usize) -> bool {
        let [Some(free), Some(st)] = [side, 1 - side].map(|s| self.ankle(world, Leg::of(s).ankle)) else {
            return false;
        };
        let (xi, _) = self.whole_capture(world, st.y - self.sole_plan().ankle.value());
        let out = flat(free - st).normalize_or_zero();
        (xi - flat(free)).dot(out) > -OFF
    }

    /// Where foot `side`'s ankle goes: beside the other foot along `course`, from there toward the place its whole `way`
    /// leads to by at most [`REACH`], [`AHEAD`] of it forward; none where the ground there is past a walked step's rise or fall.
    fn place_on_the_spot(
        &self,
        world: &World,
        side: usize,
        course: DVec3,
        way: DVec3,
        ground: &impl Ground,
    ) -> Option<DVec3> {
        let [free, st] = [side, 1 - side].map(|s| self.ankle(world, Leg::of(s).ankle));
        let (free, st) = (free?, st?);
        let across = DVec3::Y.cross(course) * if side == 0 { 1.0 } else { -1.0 };
        let beside = flat(st) + across * self.layout.stance_width().value();
        let past = if way.length() > 0.0 { flat(free) + way - beside } else { DVec3::ZERO };
        // Out from the other foot by its width at least, so the legs never cross.
        let past = past - across * det::min(past.dot(across), 0.0);
        let along = past.dot(course);
        let ahead = if self.on_ice() { AHEAD_ON_ICE } else { AHEAD };
        let past = past + course * (det::clamp(along, -BACK, ahead) - along);
        let at = beside + past.clamp_length_max(REACH);
        let level = ground.height(at.x, at.z);
        let rise = level - ground.height(st.x, st.z);
        (rise.abs() < Envelope::PERSON.walk.value()).then(|| at + DVec3::Y * (level + self.sole_plan().ankle.value()))
    }

    /// The pelvis turned by a step of the world toward the middle of the feet, `feet` what each has left to turn and
    /// `pelvis` what it has; the way it then faces.
    fn face_middle(&mut self, world: &World, feet: [f64; 2], pelvis: f64) -> DVec3 {
        let most = if self.on_ice() { TURN_RATE_ON_ICE } else { TURN_RATE } * world.settings().step.value();
        let [l, r] = feet;
        self.face(det::clamp(pelvis - 0.5 * (l + r), -most, most));
        self.facing()
    }
}
