//! Swimming (`person-body-balance.md` §3, deep water): where the feet no longer reach the bottom the person treads water with
//! the mouth over it, or swims a crawl with the head up along the way asked.
//!
//! Nothing carries the swimmer but the water: a stroke is a round of poses that the joints' drives hold in their strength,
//! and the drag on the limbs that sweep ([`Person::wet`]) is the only push. The poses were searched (`docs/decisions.md`
//! §960), and so was how they lean to the swimmer's tilt: the legs and hands reach against a pitch or a roll, and one hand
//! sweeps wider than the other to turn.
//!
//! A person swims from where the water stands over their lowest point by [`DEEP`] and nothing holds them up, and stops as
//! they stand on the bottom with the chest near the surface. [`Person::balance_posture`] and [`Person::walking_posture`] go
//! through here by themselves.

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::water::{BODY_DENSITY, Piece};
use kn_person_body::{Joint, Segment};
use kn_person_motion::gait::plan::Ground;
use kn_physics::World;

use crate::leg::Leg;
use crate::step::{Gait, flat};
use crate::walk::turn::between;
use crate::{Person, Posture};

/// How deep, for the reference's stature, the water stands over the lowest of the body for it to swim, m: past the chest (§3).
const DEEP: f64 = 1.35;
/// How deep it stands over the lowest of someone who has gone over in it for them to swim, m, and the cosine of the trunk's
/// tilt from which they have gone over (estimates, §960).
const FLOATS: f64 = 0.6;
const OVER: f64 = 0.5;
/// How far under the mouth has gone, m, and after how long of treading water, s, for one to swim up, and how long they
/// swim at least, s (tried, §960).
const SUNK: f64 = 0.05;
const SINKS: f64 = 6.0;
const STROKES: f64 = 8.0;
/// How far over the water the mouth is by then, m (tried, §960).
const OUT: f64 = 0.03;
/// How deep it stands over a swimmer's feet, upright and on the bottom, for them to stand there, m (estimate, §960).
const SHOAL: f64 = 1.30;
/// The reference's stature those are given for, m.
const STATURE: f64 = 1.755;
/// The speed asked over which the swimmer swims along instead of treading water, m/s (estimate, §960).
const SETS_OFF: f64 = 0.1;
/// The depth, for the reference's stature, where the crawl ends and the legs go down to the bottom, m: for one swimming
/// along (estimate, §960), and for one who goes nowhere (tried, §962).
const WADES: f64 = 1.0;
const FOUNDS: f64 = 1.12;
/// The same for one swimming along up a bank, m, and its least rise over its run (tried, §965).
const WADES_UP: f64 = 1.1;
const BANK: f64 = 0.107;
/// How far through a round of the crawl standing up begins, and how near to it (searched and tried, §960).
const LETS_GO: f64 = 0.875;
const NEAR: f64 = 0.03;
/// How long a swimmer who has stood up stands before walking, s (tried, §960).
const STEADY: f64 = 3.0;
/// How far the trunk lies over for its way along the ground to be a heading, as the sine of its tilt (estimate, §962).
const OWN: f64 = 0.5;
/// How deep the water is, over which one stands up as from the chest's depth, for those two, and as from the waist's, m
/// (tried, §962).
const CHEST: f64 = 0.9;
const CHEST_STILL: f64 = 1.03;
const WAIST: f64 = 0.77;
/// How upright a swimmer is, as the cosine of the trunk's tilt, to stand on the bottom (estimate, §960).
const UPRIGHT: f64 = 0.8;

/// The most a swimmer's heading may be off for the turn to grow with it, rad, and how wide a sweeping hand stands midway, m.
const TURNS: f64 = 0.6;
const MIDDLING: f64 = 0.2;
/// How far the elbows point to the back and down for one out to the side (estimate, §960).
const ELBOW: f64 = 0.3;

/// Swimming under way.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Swim {
    /// Since the stroke began, s.
    t: f64,
    /// What the swimmer does.
    way: Way,
    /// How they stand up, for the depth where it began.
    stand: Stand,
}

/// The water one stands up in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum Stand {
    Chest,
    Waist,
    Thighs,
    /// To the chest, on a bank that rises ahead.
    Bank,
}

/// The bottom under a swimmer: its height, world, and its rise over its run the way they go.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Bottom {
    pub(crate) height: f64,
    pub(crate) rise: f64,
}

impl Bottom {
    /// Under `at`, for one who goes `toward`.
    pub(crate) fn under(at: DVec3, toward: DVec3, ground: &impl Ground) -> Self {
        let (height, on) = (ground.height(at.x, at.z), at + toward);
        Self { height, rise: ground.height(on.x, on.z) - height }
    }
}

impl Stand {
    const fn stroke(self) -> &'static Stroke {
        match self {
            Self::Chest => &STAND,
            Self::Waist => &STAND_LOWER,
            Self::Thighs => &STAND_LOWEST,
            Self::Bank => &STAND_BANK,
        }
    }

    /// How long one who has stood up so stands before walking, s. On a bank they go on at once: waiting there, afloat but for a quarter of
    /// their weight, they tread back down it (tried, §965).
    const fn steadies(self) -> f64 {
        match self {
            Self::Bank => 0.0,
            _ => STEADY,
        }
    }
}

/// What a swimmer does.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum Way {
    /// Keeps the mouth over the water where they are.
    Treads,
    /// Swims along.
    Crawls,
    /// Draws the knees up under the body and puts the feet on the bottom.
    Stands,
    /// Stands on the bottom, not yet steady enough to walk.
    Steadies,
}

impl Way {
    const fn stroke(self, stand: Stand) -> &'static Stroke {
        match self {
            Self::Treads => &TREAD,
            Self::Crawls => &CRAWL,
            Self::Stands | Self::Steadies => stand.stroke(),
        }
    }
}

/// One side's arm and leg at a moment of a stroke, angles in rad.
#[derive(Clone, Copy, Debug, Default)]
struct Limbs {
    /// How long they take to it from the one before, s.
    takes: f64,
    /// Where the wrist is from the shoulder: out of the chest, toward the head and out to its side, m.
    hand: [f64; 3],
    /// The thigh tilted from the trunk's down, that way turned from the trunk's front to the leg's side, and the thigh turned
    /// about itself.
    thigh: [f64; 3],
    /// The knee's bend.
    knee: f64,
    /// The ankle's flexion, the toes up.
    toes: f64,
}

const fn limbs(takes: f64, hand: [f64; 3], thigh: [f64; 3], knee: f64, toes: f64) -> Limbs {
    Limbs { takes, hand, thigh, knee, toes }
}

/// A stroke: its round of poses, and how it answers the body's tilt.
#[derive(Clone, Copy, Debug)]
struct Stroke {
    /// The poses, each limb going from one to the next.
    round: &'static [Limbs],
    /// Whether they go from the last to the first again, and on; gone through once, the last is held.
    again: bool,
    /// Whether the right side is half a round behind the left.
    turns: bool,
    /// The trunk's bend over the pelvis and the head's over the trunk, forward.
    back: [f64; 2],
    /// The trunk's tilt forward from upright that is kept.
    pitch: f64,
    /// The thighs forward for each radian the trunk is past that, and for each rad/s it goes on.
    thighs: [f64; 2],
    /// The hands out of the chest for each radian the same, m.
    hands: f64,
    /// How much wider a hand sweeps for each radian the swimmer has left to turn to its side.
    turning: f64,
    /// For each radian the body has rolled up on a side, that hand raised, m, and that leg spread.
    rolled: [f64; 2],
    /// The hand of the side to turn to drawn back for each radian, m.
    draws: f64,
    /// The most any of these tilts counts for.
    most: f64,
}

/// Treading water, searched for the mouth held highest from any way up a swimmer may find themselves (§960, and again on the joints'
/// exact answer, §1385).
const TREAD: Stroke = Stroke {
    round: &[
        limbs(0.12, [0.231, -0.515, -0.029], [1.585, 1.108, -0.247], 2.207, 0.195),
        limbs(0.245, [0.369, -0.057, 0.416], [1.705, 1.294, -0.17], 0.187, 0.01),
        limbs(0.207, [-0.11, 0.4, 0.442], [0.527, 0.336, -0.435], 0.097, -0.9),
        limbs(0.162, [-0.023, 0.559, -0.228], [0.737, -0.083, -0.256], 0.911, 0.111),
    ],
    again: true,
    turns: false,
    back: [0.338, -0.652],
    pitch: 0.276,
    thighs: [1.395, 0.284],
    hands: 0.298,
    turning: -1.054,
    rolled: [0.539, -0.172],
    draws: -0.234,
    most: 1.5,
};

/// The crawl with the head up, searched for speed with the mouth over the water (§960, §1385).
const CRAWL: Stroke = Stroke {
    round: &[
        limbs(0.159, [-0.173, 0.319, 0.233], [1.894, -0.014, 0.293], 0.0, -0.877),
        limbs(0.321, [0.732, 0.339, -0.152], [-0.67, 0.192, 0.168], 0.0, -0.829),
        limbs(0.262, [-0.227, -0.315, -0.174], [0.03, 0.017, -0.352], 0.0, -0.894),
        limbs(0.159, [-0.271, -0.2, 0.167], [0.16, 0.359, 0.565], 1.82, -0.9),
    ],
    again: true,
    turns: true,
    back: [-0.021, -0.995],
    pitch: 1.09,
    thighs: [-0.338, 0.129],
    hands: -0.262,
    turning: 2.225,
    rolled: [0.851, -1.012],
    draws: -0.322,
    most: 1.5,
};

/// Standing up from the crawl in water to the chest, searched over 0.9 to 1.15 m (§960), and again to walk ashore after it (§1385).
const STAND: Stroke = Stroke {
    round: &[
        limbs(0.263, [0.483, -0.155, 0.134], [-0.611, 0.464, 0.354], 2.232, -0.089),
        limbs(0.804, [0.102, -0.271, 0.622], [2.088, 1.021, 0.567], 1.508, -0.384),
        limbs(1.004, [0.334, -0.071, -0.115], [-0.51, -0.049, -0.228], 0.512, 0.283),
    ],
    again: false,
    turns: false,
    back: [0.146, -0.268],
    pitch: -0.254,
    thighs: [1.66, -0.342],
    hands: -0.111,
    turning: -1.497,
    rolled: [0.461, 0.649],
    draws: 0.537,
    most: 1.5,
};

/// The same in water to the waist, searched over 0.76 to 1.0 m (§962).
const STAND_LOWER: Stroke = Stroke {
    round: &[
        limbs(0.924, [0.26, -0.29, 0.39], [-0.295, 1.163, -0.422], 2.34, -0.34),
        limbs(1.3, [-0.255, -0.414, 0.074], [2.1, 0.834, 0.463], 1.243, 0.038),
        limbs(1.269, [0.471, -0.185, 0.367], [-0.417, 0.186, -0.213], 1.107, -0.027),
    ],
    again: false,
    turns: false,
    back: [0.193, -0.468],
    pitch: -0.28,
    thighs: [1.115, -0.475],
    hands: -0.398,
    turning: -1.578,
    rolled: [0.454, 0.003],
    draws: 0.528,
    most: 1.5,
};

/// The same in water to the thighs, searched over 0.63 to 0.78 m (§962).
const STAND_LOWEST: Stroke = Stroke {
    round: &[
        limbs(0.649, [0.195, 0.143, 0.356], [-0.231, 0.989, -0.7], 2.4, -0.33),
        limbs(1.3, [-0.297, -0.229, 0.1], [2.085, 0.692, 0.697], 1.519, 0.189),
        limbs(1.285, [0.372, -0.082, 0.341], [-0.541, 0.081, -0.295], 1.325, 0.217),
    ],
    again: false,
    turns: false,
    back: [0.079, -0.6],
    pitch: -0.226,
    thighs: [1.701, -0.6],
    hands: -0.244,
    turning: -0.814,
    rolled: [0.638, 0.661],
    draws: 0.351,
    most: 1.5,
};

/// The same in water to the chest on a bank, searched over 1 in 10 to 1 in 4.5 for a body that ends over its feet, still and upright (§965).
const STAND_BANK: Stroke = Stroke {
    round: &[
        limbs(0.302, [0.17, 0.347, -0.141], [-0.7, 0.085, 0.595], 2.446, 0.215),
        limbs(0.752, [0.029, -0.408, 0.449], [2.205, 0.787, 0.048], 2.002, 0.223),
        limbs(1.2, [0.33, 0.214, -0.135], [-0.59, -0.2, 0.18], 0.0, 0.068),
    ],
    again: false,
    turns: false,
    back: [-0.072, -0.448],
    pitch: -0.472,
    thighs: [2.458, -0.961],
    hands: 0.055,
    turning: -1.869,
    rolled: [0.551, 0.532],
    draws: 0.543,
    most: 1.5,
};

impl Limbs {
    /// `share` of the way from these to `next`.
    fn toward(&self, next: &Self, share: f64) -> Self {
        let mix = |a: f64, b: f64| a + (b - a) * share;
        let three = |[a, b, c]: [f64; 3], [d, e, f]: [f64; 3]| [mix(a, d), mix(b, e), mix(c, f)];
        Self {
            takes: next.takes,
            hand: three(self.hand, next.hand),
            thigh: three(self.thigh, next.thigh),
            knee: mix(self.knee, next.knee),
            toes: mix(self.toes, next.toes),
        }
    }
}

impl Stroke {
    /// How long a round takes, s.
    fn period(&self) -> f64 {
        self.round.iter().map(|l| l.takes).sum()
    }

    /// The limbs `t` s into the strokes: each goes from pose to pose along half a cosine.
    fn at(&self, t: f64) -> Limbs {
        let (Some(first), Some(last)) = (self.round.first(), self.round.last()) else { return Limbs::default() };
        let (mut from, mut left) = if self.again { (*last, t.rem_euclid(self.period())) } else { (*first, t) };
        for next in self.round {
            if left < next.takes {
                let share = 0.5 - 0.5 * det::cos(left / next.takes * core::f64::consts::PI);
                return from.toward(next, share);
            }
            left -= next.takes;
            from = *next;
        }
        from
    }
}

impl Stroke {
    /// Whether the round after the first one or two has come to `share` of the way through, `t` s into the strokes.
    fn comes_to(&self, t: f64, share: f64) -> bool {
        let rounds = t / self.period() - share;
        rounds >= 1.0 && rounds.rem_euclid(1.0) < NEAR
    }
}

impl Person {
    /// Whether the person is swimming or treading water.
    #[must_use]
    pub fn is_swimming(&self) -> bool {
        self.swim.is_some() && !self.is_steadying()
    }

    /// Whether the person swims along, rather than treads water.
    pub(crate) fn is_crawling(&self) -> bool {
        self.swim.is_some_and(|s| s.way == Way::Crawls)
    }

    /// Whether the person has just put their feet on the bottom.
    pub(crate) fn is_steadying(&self) -> bool {
        self.swim.is_some_and(|s| s.way == Way::Steadies)
    }

    /// The posture of a swimmer bound along `heading` at `speed` m/s over `bottom` (where it is
    /// known), moved on by a step of the world; none for one whom the water does not carry, or who has come to stand.
    pub(crate) fn swimming(
        &mut self,
        world: &World,
        (heading, speed): (DVec3, f64),
        bottom: Option<Bottom>,
    ) -> Option<Posture> {
        let level = self.afloat(world);
        let Some(level) = level.filter(|_| !self.is_out()) else {
            self.swim = None;
            return None;
        };
        let dt = world.settings().step.value();
        let mut was = self.swim;
        if let Some(s) = was.filter(|s| s.way == Way::Steadies) {
            if !self.capsized(world, level) {
                self.swim = (s.t < s.stand.steadies()).then_some(Swim { t: s.t + dt, ..s });
                return None;
            }
            was = None;
        }
        let ended = was.is_some_and(|s| s.way == Way::Stands && s.t >= s.stand.stroke().period());
        let up = was.is_some_and(|s| s.way == Way::Treads);
        if ended && !self.capsized(world, level) || up && self.finds_the_bottom(world, level) {
            let stand = was.map_or(Stand::Chest, |s| s.stand);
            self.swim = Some(Swim { t: 0.0, way: Way::Steadies, stand });
            self.stands_up_in_water(world);
            return None;
        }
        let tall = self.layout.build.stature().value() / STATURE;
        let under = self.under(world, level);
        let sunk = level - self.mouth(world);
        let lost = under > FLOATS && (self.capsized(world, level) || (sunk > 0.0 && !self.touches_bottom(world)));
        if was.is_none() && under <= DEEP * tall && !lost {
            return None;
        }
        let bottom = bottom.unwrap_or_else(|| Bottom { height: self.lies_on(), rise: 0.0 });
        let deep = level - bottom.height;
        let goes = speed > SETS_OFF;
        let bank = goes && bottom.rise > BANK;
        let (wades, chest) = match (goes, bank) {
            (true, true) => (WADES_UP, CHEST),
            (true, false) => (WADES, CHEST),
            _ => (FOUNDS, CHEST_STILL),
        };
        let shoal = deep < wades * tall;
        let way = match was {
            // Once begun, standing up is gone through.
            Some(s) if s.way == Way::Stands && s.t < s.stand.stroke().period() => Way::Stands,
            Some(s) if s.way == Way::Crawls && shoal && CRAWL.comes_to(s.t, LETS_GO) => Way::Stands,
            // Not up yet, or the bottom risen under the crawl: another stroke or two, and again.
            Some(s) if shoal && s.way != Way::Treads => Way::Crawls,
            None if shoal => Way::Crawls,
            _ if goes && !shoal => Way::Crawls,
            // Under for long, a few strokes up bring the head out sooner than treading water does.
            Some(s) if s.way == Way::Treads && s.t > SINKS && sunk > SUNK => Way::Crawls,
            Some(s) if s.way == Way::Crawls && (s.t < STROKES || sunk > -OUT) => Way::Crawls,
            _ => Way::Treads,
        };
        let stand = match deep / tall {
            _ if bank => Stand::Bank,
            d if d > chest => Stand::Chest,
            d if d > WAIST => Stand::Waist,
            _ => Stand::Thighs,
        };
        if was.is_none() {
            // Whoever fell in is done falling (§963).
            self.fall = crate::fall::machine(world);
        }
        let swim = was.filter(|s| s.way == way).unwrap_or(Swim { t: 0.0, way, stand });
        self.swim = Some(Swim { t: swim.t + dt, ..swim });
        (self.walk, self.getup, self.roll, self.gait) = (None, None, None, Gait::Standing);
        // Down in the shallows they stand up the way they lie.
        let own = flat(self.trunk(world) * DVec3::Y);
        let toward = if shoal && way != Way::Treads && !goes && own.length() > OWN { own } else { flat(heading) }
            .normalize_or(DVec3::X);
        Some(self.stroke(world, way.stroke(swim.stand), swim.t, toward))
    }

    /// The crawl's posture `t` s into it, bound along `ahead`.
    pub(crate) fn crawl(&self, world: &World, t: f64, ahead: DVec3) -> Posture {
        self.stroke(world, &CRAWL, t, ahead)
    }

    /// The water's height, world, while [`Person::wet`] is called each step; none on dry land.
    pub(crate) fn afloat(&self, world: &World) -> Option<f64> {
        let (water, step) = self.wading?;
        (world.steps() <= step + 1).then_some(water.level)
    }

    /// How far under the water the lowest of the body is, m.
    fn under(&self, world: &World, level: f64) -> f64 {
        level - self.bodies.iter().filter_map(|b| world.pose(*b)).fold(f64::INFINITY, |y, p| det::min(y, p.position.y))
    }

    /// The mouth's height, world: the front of the head at its centre.
    pub(crate) fn mouth(&self, world: &World) -> f64 {
        let s = Segment::HeadNeck;
        let (Some(pose), Some(laid)) = (self.body(s).and_then(|b| world.pose(b)), self.layout.segment(s)) else {
            return f64::INFINITY;
        };
        let up = pose.rotation * DVec3::X;
        let ahead = pose.rotation * (laid.rotation.inverse() * DVec3::X);
        let ahead = (ahead - up * ahead.dot(up)).normalize_or(DVec3::ZERO);
        pose.position.y + ahead.y * Piece::of(laid, pose.position, pose.rotation, BODY_DENSITY).radius
    }

    /// Whether a foot touches the bottom.
    fn touches_bottom(&self, world: &World) -> bool {
        [0, 1].into_iter().any(|s| self.ground_under(world, Leg::of(s).foot).is_some())
    }

    /// Whether the person has gone over in the water: the trunk well tilted and its middle under.
    fn capsized(&self, world: &World, level: f64) -> bool {
        let under = self.body(Segment::Torso).and_then(|b| world.pose(b)).is_some_and(|p| p.position.y < level);
        under && (self.trunk(world) * DVec3::Y).y < OVER
    }

    /// Whether a foot stands on the bottom no deeper than [`SHOAL`] under an upright trunk.
    fn finds_the_bottom(&self, world: &World, level: f64) -> bool {
        let deep = SHOAL * self.layout.build.stature().value() / STATURE;
        let stands = [0, 1].into_iter().any(|s| {
            let leg = Leg::of(s);
            self.ground_under(world, leg.foot).is_some()
                && self.ankle(world, leg.ankle).is_some_and(|a| level - a.y < deep)
        });
        stands && (self.trunk(world) * DVec3::Y).y > UPRIGHT
    }

    /// The swimmer stands again, facing the way the trunk faces.
    fn stands_up_in_water(&mut self, world: &World) {
        let ahead = flat(self.trunk(world) * self.facing());
        if ahead.length() > 0.0 {
            self.face(between(self.facing(), ahead.normalize_or(DVec3::X)));
        }
        (self.fall, self.senses) = (crate::fall::machine(world), crate::fall::Senses::default());
        self.course = None;
    }

    /// How the trunk has turned since standing upright.
    pub(crate) fn trunk(&self, world: &World) -> DQuat {
        let s = Segment::Torso;
        let now = self.body(s).and_then(|b| world.pose(b)).map_or(DQuat::IDENTITY, |p| p.rotation);
        now * self.spawned.get(s.index()).copied().unwrap_or_default().inverse()
    }

    /// The posture `t` s into `stroke`, bound along `heading`.
    fn stroke(&self, world: &World, stroke: &Stroke, t: f64, heading: DVec3) -> Posture {
        let front = self.facing();
        let left = DVec3::Y.cross(front);
        let trunk = self.trunk(world);
        let (up, side) = (trunk * DVec3::Y, trunk * left);
        let spin = self.body(Segment::Torso).and_then(|b| world.velocity(b)).map_or(0.0, |(_, w)| w.dot(side));
        let most = |a: f64, most: f64| det::clamp(a, -most, most);
        let past = most(det::atan2(up.dot(heading), up.y) - stroke.pitch, stroke.most);
        let abeam = DVec3::Y.cross(heading);
        let turn = most(det::atan2(side.cross(abeam).y, side.dot(abeam)), TURNS);
        let roll = most(side.y, stroke.most);
        let [per, rate] = stroke.thighs;
        let forward = most(per * past + rate * spin, 0.8 * stroke.most);
        let reach = most(stroke.hands * past, 0.3 * stroke.most);
        let [raised, spread] = stroke.rolled;
        let mut posture = Posture::default();
        for (i, out) in [(0, 1.0), (1, -1.0)] {
            let behind = if stroke.turns && i == 1 { 0.5 * stroke.period() } else { 0.0 };
            let l = stroke.at(t + behind);
            let [ahead, high, wide] = l.hand;
            let wide = wide + out * stroke.turning * turn * (wide - MIDDLING);
            let ahead = ahead + reach + out * stroke.draws * turn;
            let hand = front * ahead + DVec3::Y * (high + out * raised * roll) + left * (out * wide);
            self.sweep_arm(world, i, trunk, (hand, left * out - (front + DVec3::Y) * ELBOW), &mut posture);
            let [tilt, round, about] = l.thigh;
            let round = if spread == 0.0 { round } else { det::clamp(round + out * spread * roll, -0.6, 1.5) };
            self.kick_leg(i, (tilt + forward, round, out * about), &l, &mut posture);
        }
        let bend = |a: f64| self.upright.inverse() * DQuat::from_axis_angle(left, a) * self.upright;
        let [trunk, head] = stroke.back;
        posture.set(Joint::Lumbar, bend(trunk));
        posture.set(Joint::Neck, bend(head));
        posture
    }

    /// Sets arm `side` (0 left, 1 right) in `posture`: the wrist at `hand` from the shoulder, the elbow toward `elbow`, both in
    /// the frame the person stood in, turned by `trunk`.
    fn sweep_arm(
        &self,
        world: &World,
        side: usize,
        trunk: DQuat,
        (hand, elbow): (DVec3, DVec3),
        posture: &mut Posture,
    ) {
        let arm = if side == 0 {
            (Joint::ShoulderLeft, Joint::ElbowLeft, Joint::WristLeft)
        } else {
            (Joint::ShoulderRight, Joint::ElbowRight, Joint::WristRight)
        };
        let Some(shoulder) = self.anchor(world, arm.0) else { return };
        if let Some((s, e)) = self.arm_to(world, arm, shoulder + trunk * hand, trunk * elbow) {
            posture.set(arm.0, s);
            posture.set(arm.1, e);
        }
    }

    /// Sets leg `side` in `posture`: the thigh tilted, that way turned out, and turned about itself, against the pelvis; the
    /// knee and the ankle as `limbs` has them.
    fn kick_leg(&self, side: usize, (tilt, round, about): (f64, f64, f64), limbs: &Limbs, posture: &mut Posture) {
        let leg = Leg::of(side);
        let front = self.facing();
        let left = DVec3::Y.cross(front) * if side == 0 { 1.0 } else { -1.0 };
        let out = front * det::cos(round) + left * det::sin(round);
        let thigh = DVec3::NEG_Y * det::cos(tilt) + out * det::sin(tilt);
        let of = |s: Segment| self.spawned.get(s.index()).copied().unwrap_or_default();
        let rest = self.rest.get(leg.hip.index()).copied().unwrap_or_default();
        let turned =
            DQuat::from_axis_angle(thigh, about) * DQuat::from_rotation_arc(DVec3::NEG_Y, thigh) * of(leg.hip.child());
        posture.set(leg.hip, of(leg.hip.parent()).inverse() * turned * rest.inverse());
        posture.set(leg.knee, self.knee_offset(leg, limbs.knee).unwrap_or_default());
        posture.set(leg.ankle, self.flexed(leg.ankle, limbs.toes).unwrap_or_default());
    }
}
