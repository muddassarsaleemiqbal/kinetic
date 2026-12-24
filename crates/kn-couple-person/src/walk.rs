//! Walking (`person-motion-interaction.md` §1; `person-body-balance.md` §2.1's `b_walk`): a commanded speed along a
//! heading, each step a swing to a footfall `kn-person-motion` plans over the ground, the stance foot's centre of
//! pressure steering the capture point to where the next step needs it.
//!
//! - **Launch.** From standing, the standing law's quiet-stance point is moved ahead, so the ankles bring the centre
//!   of pressure back to the heels and the capture point runs forward; the legs press the first swing foot (the
//!   anticipatory shift of a capture step). Once the capture point is far enough past the ankles, the foot lifts.
//! - **The steps.** Each swing is the capture step's (tuck, reach, lower: [`crate::step`]), aimed at its planned
//!   footfall rather than at the capture point. Meanwhile the stance foot's centre of pressure is the one that
//!   carries the capture point, `ξ̇ = ω (ξ − p)`, to its goal at the footfall's planned time: `p = (ξ* − ξ e^{ωt}) /
//!   (1 − e^{ωt})` (Englsberger, Ott & Albu-Schäffer, "Three-dimensional bipedal walking control based on divergent
//!   component of motion", *IEEE T-RO* 31(2), 2015), clamped to the sole. The goal lies past the footfall by the
//!   periodic gait's offset (`kn-person-balance`'s `walk_offset`) plus what the touchdown's collision takes
//!   (`docs/decisions.md` §361), and across the heading between the feet, at the periodic lateral solution
//!   `(e^{ωT} − 1) / (e^{ωT} + 1)` of the way out to the new foot.
//! - **Double support.** From touchdown until the rear foot lifts, the combined centre of pressure steers the capture
//!   point toward the next step, anywhere from the rear toe to the front toe: the trailing leg's push-off
//!   ([`double`]).
//! - **Slopes and stairs** ([`pitch`], [`lift`]). The capture point's law takes the slope's pull along the heading, and
//!   an uphill step is shortened; up steep ground and stairs the stance knee lifts the hip over the line to the next
//!   footfall instead, the pelvis leaning forward. From the middle of a swing the step's length follows the capture
//!   point.
//! - **High steps** (`docs/decisions.md` §468). A face higher than a stair's riser is swung up slower than the cadence,
//!   the foot held over its nose until the heel is past it and its touch counted only there; the footfall before it is
//!   held back from the nose and the body over that foot while the lead foot swings up.
//! - **Pace** (`docs/decisions.md` §503). On level ground the cadence is set for a little more than the speed asked
//!   while the walk's own speed falls short of it, so a fast walk reaches its speed.
//! - **Turning** ([`turn`], §582). The heading changes a step at a time; standing, the person turns, and steps to a
//!   place near by, on the spot ([`spot`]).
//! - **Stopping.** At speed zero (or where the plan refuses a step: a mantle, a drop or a face) no further step is
//!   planned: the step under way lands, and the rear foot closes up beside it as after a capture step.

use kn_math::{DVec3, det};
use kn_person_balance::fall::State;
use kn_person_balance::lipm::{Stance, walk_offset};
use kn_person_motion::gait::plan::{self, Envelope, Ground, Sole, Step};
use kn_person_motion::gait::{Cadence, SwingPath};
use kn_units::{Meters, MetersPerSecond, Seconds};

use crate::crouch;
use crate::hold::Posture;
use crate::leg::Leg;
use crate::lunge::Kind;
use crate::rig::Person;
use crate::step::{Gait, flat};
use crate::swim::Bottom;
use down::Way;

mod double;
mod down;
mod hangs;
mod high;
mod lift;
mod pitch;
mod spot;
mod swing;
mod treads;
pub(crate) mod turn;
mod wade;

pub(crate) use high::high_step;

/// How far past the ankles' midpoint the capture point runs before the first foot lifts, m (estimate,
/// `docs/decisions.md` §416).
const LAUNCH: f64 = 0.10;
/// How far past the ankles' midpoint it may run toward the foot about to lift before that foot lifts sooner, m, and how far
/// ahead it has to be for that, m (estimates, §1302: tried from −0.02 to 0.02, and from nothing to 0.06).
const ASTRAY: f64 = 0.005;
const SOONER: f64 = 0.04;
/// How far ahead of the quiet-stance point the standing law aims while launching, m (estimate, §416).
const LAUNCH_LEAN: f64 = 0.15;
/// The longest a launch waits for the capture point, s (estimate, §416).
const LONGEST_LAUNCH: f64 = 1.0;
/// The least double support's time, s: about a tenth of a step at a free walk (Perry & Burnfield 2010's 10 % of the
/// cycle at each foot change is about 0.11 s; estimate, §416); a slower walk's is longer (its cadence's).
const DOUBLE: f64 = 0.10;
/// The footfalls they walk upright, come up from a crouched walk, before they stop (tried, §1266).
const UPRIGHT: u32 = 3;
/// The footfalls for which they turn less at a step after one (tried, §1266: at 6 one more fell).
const LATELY: u32 = 10;
/// What the touchdown's collision takes of the capture point's lead, m (§361's measured 0.09–0.15 m).
const COLLISION: f64 = 0.10;
/// The nearest the swing foot lands to the stance foot across the heading, m (estimate, §416).
const NARROWEST: f64 = 0.08;
/// How much further out it lands in a step that turned, m (tried, §1266): held from late in its swing, it came down short of where
/// the turn carried the body.
const TURNING: f64 = 0.02;
/// The farthest, m (estimate, §416).
const WIDEST: f64 = 0.40;
/// How much wider a step is placed with soles wet or oily all over, m (estimate): what a sole slides in as it takes the
/// weight.
const SLICK: f64 = 0.05;
/// The shortest a walking step is placed, over its planned length (estimate, `docs/decisions.md` §428).
const SHORTEST: f64 = 0.6;
/// The longest, over its planned length (estimate, §428).
const LONGEST: f64 = 1.4;
/// The share of the swing from which its placement along the heading follows the capture point (estimate, §428).
const ALONG_FROM: f64 = 0.3;
/// The share from which it follows it at [`ALONG_GAIN`] (estimate, §428).
const ALONG_FULL: f64 = 0.5;
/// The share of the capture point's call on the step's length that is taken (estimate, §428).
const ALONG_GAIN: f64 = 0.7;
/// The steepest rise the shortening follows (estimate, §428).
const STEEPEST_SHORTENED: f64 = 0.25;
/// The least run over which the ground's rise ahead is read, m.
const LEAST_RUN: f64 = 0.1;
/// The footfalls after which the walk's own speed is read for its pace (estimate, §503).
const PACE_FROM: u32 = 2;
/// The time over which the walk's own speed is low-passed, s: about two steps (estimate, §503).
const PACE_TIME: f64 = 1.0;
/// The most the cadence goes ahead of the walk's own speed on soft ground, m/s (tried with 0.15, 0.2, 0.25 and 0.3 in snow, §1226).
const PACE_AHEAD: f64 = 0.2;
/// How much faster the cadence is set than asked, over the shortfall of the walk's own speed (estimate, §503).
const PACE_GAIN: f64 = 3.0;
/// The fastest the cadence is set, over the speed asked (estimate, §503).
const PACE_MOST: f64 = 1.4;
/// The fastest the cadence is set by the pace, m/s (estimate, §503): past it the boost tipped the walk over (asked
/// 1.5 m/s, the cadence at 1.1 of it, fell; with no boost the walk reaches 1.31 m/s there and stands).
const PACE_FASTEST: f64 = 1.45;
/// The ground's grade, rise over run over a step ahead, under which the cadence follows the pace: level ground only
/// (estimate, §503).
const PACE_LEVEL: f64 = 0.02;
/// How fast a walk goes up a slope at most: its speed times the slope's rise over run and [`LEVEL`], the level walk's own cost as a
/// rise, m/s (tried, §960): 1.2 m/s up 1 in 10, 0.6 up 1 in 4; about 1.8 W/kg.
const LIFTS: f64 = 0.18;
const LEVEL: f64 = 0.05;
/// How far to each side of the body the ground is read for the foot to set off with, m, and the rise over its run from which one side counts
/// as uphill (estimates, §1221).
const BESIDE: f64 = 0.3;
const TILTED: f64 = 0.005;
/// How far off the middle between the feet the weight is for one of them to be the lighter, m (tried with 0.02 and 0.03, §1226).
const OFF_MIDDLE: f64 = 0.02;
/// How far ahead the slope is read for it, m (estimate, §960).
const AHEAD: f64 = 0.6;
/// The height of the centre of mass under which a walker has fallen, over its standing height (estimate, §960).
const DOWN: f64 = 0.55;
/// The cosine of the trunk's tilt past which one has, 50° (estimate, §960).
const TIPPED: f64 = 0.64;
/// The least time left the law steers over, s, so it never divides by nothing as a swing runs late.
const LEAST_LEFT: f64 = 0.05;

/// A walk under way.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Walk {
    /// The commanded speed's step.
    pub(crate) cadence: Cadence,
    /// The next step's planned swing, once planned.
    pub(crate) next: Option<SwingPath>,
    /// The last step the plan would not walk.
    pub(crate) refused: Option<Step>,
    /// The footfalls landed.
    pub(crate) footfalls: u32,
    /// Whether the speed is still commanded: off, no step is planned and the walk ends once the feet close up.
    pub(crate) going: bool,
    /// The pace of the step more that a walk that is stopping takes, m/s, if it does.
    more: Option<f64>,
    /// The swing's footfall as the capture point last placed it, on the ground plane, world ([`swing`]).
    pub(crate) placed: Option<DVec3>,
    /// Whether the step planned last turned from the one before it ([`turn`]).
    pub(crate) turned: bool,
    /// The stance knee's lift under way ([`lift`]).
    pub(crate) lift: Option<lift::Lift>,
    /// Whether the last step came down onto a tread ([`treads`]).
    pub(crate) came_down: bool,
    /// The pelvis's forward lean, rad ([`lift`]).
    pub(crate) lean: f64,
    /// The walk's own speed along the heading, low-passed, and how long it has been read over level ground, s
    /// ([`Person::paced`]).
    pub(crate) pace: Option<(f64, f64)>,
    /// The ground's drag on the walk, the mean its last footprints cost, N ([`Person::drag_underfoot`]).
    pub(crate) drag: f64,
    /// Whether it took over from a run that slows to a stop ([`crate::run`]).
    pub(crate) after_run: bool,
    /// Whether a high step is near ahead ([`high`]).
    lunges: bool,
}

impl Walk {
    /// Reads the pace afresh from here on.
    pub(crate) fn forget_pace(&mut self) {
        self.pace = None;
    }

    /// A walk at its start, at `cadence`.
    fn begun(cadence: Cadence, going: bool) -> Self {
        Self {
            cadence,
            next: None,
            refused: None,
            footfalls: 0,
            going,
            more: None,
            placed: None,
            turned: false,
            lift: None,
            came_down: false,
            lean: 0.0,
            pace: None,
            drag: 0.0,
            after_run: false,
            lunges: false,
        }
    }
}

/// The slowest and fastest first step of a walk that takes over from a run, m/s (an estimate).
const TAKES_OVER: (f64, f64) = (0.6, 1.2);
/// The share of its last pace at which a walk that is stopping takes a step more (an estimate).
const SLOWER: f64 = 0.7;
/// The rise over a run past which a crouched walk counts as uphill.
const STEEPER: f64 = 0.02;

impl Person {
    /// The posture that walks the person along `heading` (horizontal unit vector, world) at `speed` over `ground`
    /// (its height under any point, world), or brings them to a stop at speed zero; moves the walk on by one step of
    /// the world. Pushes and losses of balance are taken as standing takes them.
    #[must_use]
    pub fn walking_posture(
        &mut self,
        world: &kn_physics::World,
        heading: DVec3,
        speed: MetersPerSecond,
        ground: &impl Ground,
    ) -> Posture {
        // Out, or down and getting up: that first.
        let rising = matches!(self.gait, Gait::Lunging(l) if l.kind == Kind::Up);
        let down = rising || matches!(self.fall.state(), State::Falling | State::Lying { .. } | State::GettingUp(_));
        if self.is_out() || down || (!self.is_swimming() && self.went_down(world, (heading, speed), ground)) {
            self.walk = None;
            self.rose = Some(flat(heading).normalize_or(DVec3::X));
            return self.balance_posture(world, heading);
        }
        self.read_blows(world);
        let toward = flat(heading).normalize_or(DVec3::X);
        // Out of their depth they swim that way instead ([`crate::swim`]).
        let (c, _) = self.centre_of_mass(world);
        if let Some(posture) = self.swimming(world, (toward, speed.value()), Some(Bottom::under(c, toward, ground))) {
            return posture;
        }
        // Standing, or in the middle of a step on the spot, the person turns on the spot ([`spot`]).
        if self.is_steadying() {
            self.rose = Some(toward);
            return self.standing_posture_on(world, self.facing(), ground);
        }
        self.crouch.climbs = speed.value() > 0.0 && Self::rises(toward, c, ground) > STEEPER;
        if let Some(posture) = self.bent_still(world, toward, speed) {
            return posture;
        }
        let toward = self.as_they_rose(world, toward, speed);
        let (speed, faces, place) = self.gets_round(world, toward, speed);
        if (speed.value() <= 0.0 || self.is_turning())
            && let Some(heading) = self.stand_facing(world, faces, place, ground)
        {
            return self.standing_posture_on(world, heading, ground);
        }
        let speed = self.turning_speed(toward, speed);
        let heading = self.step_heading(world, toward);
        let speed = self.coming_up(speed);
        let asked = speed.value() > 0.0;
        // Commanded to stop, but carried on past the foot that landed, with the next step's weight on its way already, or with the downhill
        // foot the one to close up, which leaves the body falling after it: a step more (§1221).
        let uphill = self.uphill_foot(world, heading, ground);
        if let (false, Gait::Swinging(sw), Some(w)) = (asked, self.gait, self.walk.as_mut())
            && w.going
            && sw.phase == crate::step::Phase::Shift
            && (w.next.is_some() || uphill.is_some_and(|foot| foot != sw.side))
        {
            w.more = w.more.or(Some(w.cadence.speed.value()));
        }
        let more = self.walk.and_then(|w| w.more).filter(|_| !asked).map(MetersPerSecond::new);
        let speed = more.unwrap_or(speed);
        let asked = asked || more.is_some();
        // A refused step holds the walk stopped until the command is let go.
        let going = asked && self.walk.is_none_or(|w| w.refused.is_none());
        let speed = self.before_a_step(world, heading, speed, ground);
        let wading = self.wading_now(world, ground);
        let speed = wading.map_or(speed, |w| w.pace(heading, speed));
        let speed = self.uphill(world, heading, speed, ground);
        let speed = self.upwind(heading, speed);
        if self.walk.is_none() && going && self.gait == Gait::Standing {
            let cadence = wade::cadence(speed, self.layout.build.stature(), wading);
            self.walk = Some(Walk::begun(cadence, going));
        }
        let Some(mut walk) = self.walk else {
            return self.standing_posture_on(world, heading, ground);
        };
        (walk.going, walk.lunges) = (going, self.lunges_ahead(world, heading, ground));
        if going {
            let paced = self.paced(world, &mut walk, (heading, speed), ground);
            let cadence = wade::cadence(paced, self.layout.build.stature(), wading);
            walk.cadence = if wading.is_none() { self.strides_up(world, cadence, heading, ground) } else { cadence };
            if self.crouch.low > 0.0 {
                walk.cadence = walk.cadence.crouched(self.crouch.share());
            }
            // Down a stair's treads the step has the stair's own time ([`treads`]).
            let under_way = match self.gait {
                Gait::Swinging(sw) if sw.phase != crate::step::Phase::Shift => sw.plan,
                _ => walk.next,
            };
            if let Some(c) = under_way.and_then(|path| treads::cadence(&path, walk.cadence.length)) {
                walk.cadence = c;
            }
        } else {
            walk.next = None;
        }
        self.walk = Some(walk);
        match self.gait {
            Gait::Standing if going && walk.footfalls == 0 && walk.next.is_none() => {
                // Launch: the uphill foot first, on the level the one with less to carry, half a step.
                let first = self.uphill_foot(world, heading, ground).unwrap_or_else(|| self.light_foot(world, heading));
                self.plan_step(world, first, heading, true, ground);
                let dt = world.settings().step.value();
                let left = (1_u32..100_000).find(|n| f64::from(*n) * dt >= LONGEST_LAUNCH).unwrap_or(1);
                self.gait = Gait::Reacting { side: first, left };
                self.lean = LAUNCH_LEAN;
            }
            Gait::Standing if walk.footfalls > 0 || !going => {
                // Stopped: the feet have closed up. A refusal is kept while the command stands.
                self.lean = 0.0;
                if !asked || walk.refused.is_none() {
                    self.walk = None;
                }
            }
            Gait::Reacting { side, .. } => self.launching(world, side, heading),
            Gait::Lunging(lunge) => self.plan_beside(world, &lunge, heading, ground),
            Gait::Swinging(sw) if sw.phase == crate::step::Phase::Shift && going && walk.next.is_none() => {
                self.plan_step(world, sw.side, heading, false, ground);
            }
            _ => {}
        }
        let mut posture = self.standing_posture_on(world, heading, ground);
        self.stooped(world, heading, &mut posture);
        posture
    }

    /// The uphill foot of a person facing `heading`; none on the level across it. A walk sets off with it and stops with it (§1221): the body
    /// falls away from the foot it stands on until the other lands, toward lower ground faster and longer than it can be caught.
    fn uphill_foot(&self, world: &kn_physics::World, heading: DVec3, ground: &impl Ground) -> Option<usize> {
        let c = self.centre_of_mass(world).0;
        let left = DVec3::Y.cross(heading) * BESIDE;
        let rises = ground.height(c.x + left.x, c.z + left.z) - ground.height(c.x - left.x, c.z - left.z);
        (rises.abs() > 2.0 * BESIDE * TILTED).then_some(if rises > 0.0 { 0 } else { 1 })
    }

    /// The foot that carries less of a person facing `heading`: the right one, unless their weight is off the middle toward it by [`OFF_MIDDLE`]. Set off
    /// with the foot they lean on, before they have come back to the middle from a step, they were thrown over it (§1226).
    fn light_foot(&self, world: &kn_physics::World, heading: DVec3) -> usize {
        let Some(mid) = self.ankles(world) else { return 1 };
        let (xi, _) = self.whole_capture(world, self.ground_height(world, 0));
        usize::from((xi - flat(mid)).dot(DVec3::Y.cross(heading)) >= -OFF_MIDDLE)
    }

    /// The ground's rise over its run ahead of a body at `c` that goes `toward`.
    fn rises(toward: DVec3, c: DVec3, ground: &impl Ground) -> f64 {
        let ahead = c + toward * AHEAD;
        (ground.height(ahead.x, ahead.z) - ground.height(c.x, c.z)) / AHEAD
    }

    /// The posture of one who is crouched and has not set off: they come up to where they can walk before they do, and up before they
    /// turn ([`crate::crouch`]).
    fn bent_still(&mut self, world: &kn_physics::World, toward: DVec3, speed: MetersPerSecond) -> Option<Posture> {
        if self.walk.is_some() || (speed.value() > 0.0 && self.crouched_to_walk()) {
            return None;
        }
        let most = match speed.value() {
            v if v > 0.0 => crouch::WALKED,
            _ if self.faces(world, toward) => f64::INFINITY,
            _ => 0.0,
        };
        self.crouching(world, self.facing(), most)
    }

    /// Whether the person falls (§960): one who stands, as the fall machine reads it; one who walks, once the trunk has tipped or
    /// the body come down past where any step takes it, for the machine takes a walk's own swing for a fall.
    fn went_down(
        &mut self,
        world: &kn_physics::World,
        (heading, speed): (DVec3, MetersPerSecond),
        ground: &impl Ground,
    ) -> bool {
        if self.walk.is_none() && speed.value() <= 0.0 && !self.is_turning() && !self.is_steadying() {
            let sense = self.sense(world, heading);
            return self.fall.step(&sense).state != State::Standing;
        }
        let (c, _) = self.centre_of_mass(world);
        let down = c.y - ground.height(c.x, c.z) < DOWN * self.layout.centre_of_mass().y;
        down || (self.trunk(world) * DVec3::Y).y < TIPPED
    }

    /// The speed walked up a slope, of `speed` asked for: no faster than the legs lift the body, [`LIFTS`].
    fn uphill(
        &self,
        world: &kn_physics::World,
        heading: DVec3,
        speed: MetersPerSecond,
        ground: &impl Ground,
    ) -> MetersPerSecond {
        let c = self.centre_of_mass(world).0;
        let (here, ahead) = (c.with_y(ground.height(c.x, c.z)), c + heading * AHEAD);
        let rise = (ground.height(ahead.x, ahead.z) - here.y) / AHEAD;
        let climb = lift::Climb::ahead(rise, (here, heading * AHEAD), ground);
        let speed = if self.crouch.low <= 0.0 || speed.value() <= 0.0 {
            speed
        } else if rise > STEEPER {
            MetersPerSecond::new(det::min(speed.value(), crouch::UPHILL))
        } else if rise > -STEEPER && !self.crouched_to_walk() {
            MetersPerSecond::new(det::max(speed.value(), crouch::CHANGING))
        } else {
            speed
        };
        if climb == lift::RAMP { MetersPerSecond::new(det::min(speed.value(), LIFTS / (rise + LEVEL))) } else { speed }
    }

    /// The speed the cadence is set for (`docs/decisions.md` §503): on level ground, once the walk is under way, the
    /// speed asked plus [`PACE_GAIN`] of what the walk's own speed (the centre of mass's along the heading, low-passed
    /// over [`PACE_TIME`]) falls short of it, at most [`PACE_MOST`] of it and [`PACE_FASTEST`]; elsewhere, and until the
    /// pace has been read over level ground for [`PACE_TIME`], the speed asked. The pace is read over level ground only,
    /// and moved on by a step of the world.
    fn paced(
        &self,
        world: &kn_physics::World,
        walk: &mut Walk,
        (heading, speed): (DVec3, MetersPerSecond),
        ground: &impl Ground,
    ) -> MetersPerSecond {
        let (c, v) = self.centre_of_mass(world);
        let along = (v - self.support.velocity).dot(heading);
        // Level a step behind and a step ahead of the centre of mass.
        let run = det::max(walk.cadence.length.value(), LEAST_RUN);
        let height = |d: f64| {
            let p = c + heading * d;
            ground.height(p.x, p.z)
        };
        let level = [-run, run].iter().all(|d| (height(*d) - height(0.0)).abs() < PACE_LEVEL * run);
        if walk.footfalls < PACE_FROM || !level {
            walk.pace = None;
            return speed;
        }
        let dt = world.settings().step.value();
        let k = 1.0 - det::exp(-dt / PACE_TIME);
        let (pace, read) = walk.pace.map_or((along, 0.0), |(p, t)| (p + (along - p) * k, t + dt));
        walk.pace = Some((pace, read));
        if read < PACE_TIME {
            return speed;
        }
        let asked = speed.value();
        // Held back by soft ground, the steps of a much faster walk than theirs land too far ahead and brake it further.
        if walk.drag > 0.0 && pace < asked - PACE_AHEAD {
            return MetersPerSecond::new(pace + PACE_AHEAD);
        }
        let most = det::max(asked, det::min(PACE_MOST * asked, PACE_FASTEST));
        MetersPerSecond::new(det::clamp(asked + PACE_GAIN * (asked - pace), asked, most))
    }

    /// The footfalls a walk has landed (none standing).
    #[must_use]
    pub fn footfalls(&self) -> u32 {
        self.walk.map_or(0, |w| w.footfalls)
    }

    /// The last step a walk's plan refused, and why: a mantle, a drop or a face too high.
    #[must_use]
    pub fn refused_step(&self) -> Option<Step> {
        self.walk.and_then(|w| w.refused)
    }

    /// Whether a walk is under way.
    #[must_use]
    pub fn is_walking(&self) -> bool {
        self.walk.is_some()
    }

    /// Plans foot `side`'s next footfall, a full step or the `first` one from standing, from the other foot: kept if the plan walks it,
    /// recorded as refused (and the walk stopping) if not.
    fn plan_step(&mut self, world: &kn_physics::World, side: usize, heading: DVec3, first: bool, ground: &impl Ground) {
        let Some(mut walk) = self.walk else { return };
        let (Some(st), Some(free)) =
            (self.ankle(world, Leg::of(1 - side).ankle), self.ankle(world, Leg::of(side).ankle))
        else {
            return;
        };
        // The left foot steps out to the left of the right, and the right to the right of the left.
        let across = DVec3::Y.cross(heading);
        let out = if side == 0 { 1.0 } else { -1.0 };
        let width = self.layout.stance_width().value();
        let sole = self.sole_plan();
        let from = DVec3::new(st.x, ground.height(st.x, st.z), st.z);
        // Up gentle ground the step is shortened, [`lift::Climb`]'s share of the rise over a step's run, so the body is not
        // carried as far past its stance foot, below which a straight leg holds it lower than on level ground; up steep
        // ground the stance knee lifts it instead ([`lift`]).
        let full = walk.cadence.length.value();
        let ahead = from + heading * full;
        let rise = (ground.height(ahead.x, ahead.z) - from.y) / det::max(full, LEAST_RUN);
        let climb = lift::Climb::ahead(rise, (from, heading * full), ground);
        let gentle = 1.0 - climb.steepness(rise, walk.cadence.speed.value());
        let share = if first { climb.first } else { 1.0 };
        let shorter = 1.0 - climb.shorter * gentle * det::clamp(rise, 0.0, STEEPEST_SHORTENED);
        let length = Meters::new(full * share * shorter);
        let step = plan::next(from, across * (out * width), heading, length, &sole, &Envelope::PERSON, ground);
        let step = self.approach(step, (from, st), (across * (out * width), heading), &walk, ground);
        // A step the walk could not take after this one stops the walk now: a walk takes most of a step to stop
        // (the step under way and the closing step), so it looks a step further ahead than it goes.
        let after = match step {
            Step::Walk(f) => {
                let full = Meters::new(walk.cadence.length.value());
                plan::next(f.at, across * (-out * width), heading, full, &sole, &Envelope::PERSON, ground)
            }
            other => other,
        };
        match (step, after) {
            (Step::Walk(f), Step::Walk(_)) => {
                let to = f.at + DVec3::Y * sole.ankle.value();
                let path = SwingPath::over(free, to, heading, &sole, ground);
                // Down a slope, not down a step, the feet go nearer each other ([`down`]).
                let sloped = f.rise.value() < 0.0 && path.tread.is_none();
                let nearer = if sloped { across * (out * down::narrower(rise)) } else { DVec3::ZERO };
                walk.next =
                    Some(if sloped { SwingPath::over(free, to - nearer, heading, &sole, ground) } else { path });
            }
            (_, refused) => {
                walk.refused = Some(refused);
                walk.going = false;
                walk.next = None;
            }
        }
        self.walk = Some(walk);
    }

    /// A walk that takes a run over at a footfall, foot `side` swinging on into its first step along `heading` at `speed`; a
    /// capture step where the ground refuses that one.
    pub(crate) fn walks_on(
        &mut self,
        world: &kn_physics::World,
        side: usize,
        heading: DVec3,
        speed: f64,
        ground: &impl Ground,
    ) {
        let pace = MetersPerSecond::new(det::clamp(speed, TAKES_OVER.0, TAKES_OVER.1));
        let mut walk = Walk::begun(wade::cadence(pace, self.layout.build.stature(), None), true);
        walk.after_run = true;
        // The course it had before the run is long past.
        self.course = Some(heading);
        self.walk = Some(walk);
        self.plan_step(world, side, heading, false, ground);
        match self.walk.and_then(|w| w.next) {
            Some(next) => self.lift_planned(world, side, heading, next),
            None => {
                self.walk = None;
                self.lift(world, side, heading, None);
            }
        }
    }

    /// The boot's sole for the plan.
    pub(crate) fn sole_plan(&self) -> Sole {
        let (length, _) = self.layout.sole();
        let heel = self.layout.heel_behind_ankle();
        let ankle = self.layout.joint(kn_person_body::Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y);
        Sole { heel, toe: length - heel, ankle: Meters::new(ankle) }
    }

    /// Launching: the first foot lifts once the capture point has run [`LAUNCH`] past the ankles, or the launch's
    /// time is up.
    fn launching(&mut self, world: &kn_physics::World, side: usize, heading: DVec3) {
        let (Some(walk), Some(mid)) = (self.walk, self.ankles(world)) else { return };
        let Some(next) = walk.next else {
            // Nothing to walk to: stand.
            self.gait = Gait::Standing;
            self.lean = 0.0;
            return;
        };
        let (xi, _) = self.whole_capture(world, self.ground_height(world, 1 - side));
        let ahead = (xi - flat(mid)).dot(heading);
        let Gait::Reacting { left, .. } = self.gait else { return };
        // One who waits longer, against a wind or with one foot ahead of the other, drifts sideways off the foot they stand on.
        let out = DVec3::Y.cross(heading) * if side == 0 { 1.0 } else { -1.0 };
        let sooner = ahead > SOONER && (xi - flat(mid)).dot(out) > ASTRAY;
        if ahead >= LAUNCH || sooner || left <= 2 {
            self.lean = 0.0;
            self.lift_planned(world, side, heading, next);
        }
    }

    /// Lifts foot `side` for a walking step to `plan`.
    fn lift_planned(&mut self, world: &kn_physics::World, side: usize, heading: DVec3, plan: SwingPath) {
        self.lift(world, side, heading, None);
        if let Gait::Swinging(sw) = &mut self.gait {
            sw.plan = Some(plan);
        }
        if let Some(w) = self.walk.as_mut() {
            w.next = None;
            w.placed = None;
            w.came_down = plan.tread.is_some();
        }
    }

    /// The double support after a walking step's touchdown (the rear foot `sw.side` resting): the rear foot lifts
    /// for the next step once [`DOUBLE`] has passed and the step is planned. Whether the walk took the step over.
    pub(crate) fn walk_on(&mut self, world: &kn_physics::World, sw: &crate::step::Swing, heading: DVec3) -> bool {
        let Some(walk) = self.walk.filter(|w| w.going) else { return false };
        let Some(next) = walk.next else { return false };
        let dt = world.settings().step.value();
        let (xi, _) = self.whole_capture(world, sw.ground);
        let ready = sw.t >= self.double(&walk) && self.over_front(world, sw.side, sw.t, xi, (&next, heading));
        let hangs = sw.t >= DOUBLE && self.hangs(world, sw.side, (&next, heading));
        if ready || hangs || self.passed_across(world, sw, (&next, heading)) {
            self.lift_planned(world, sw.side, heading, next);
        } else {
            self.gait = Gait::Swinging(crate::step::Swing { t: sw.t + dt, ..*sw });
        }
        true
    }

    /// Has a walk that is stopping take one step more, a slower one, where the one that landed cannot stop the body.
    pub(crate) fn walk_more(&mut self) {
        if let Some(w) = self.walk.as_mut().filter(|w| !w.going) {
            w.more = w.more.or(Some(w.cadence.speed.value() * SLOWER));
        }
    }

    /// How long both feet are down in a step of `walk`, s: [`DOUBLE`] at least, but crouched.
    fn double(&self, walk: &Walk) -> f64 {
        let asked = walk.cadence.double.value();
        det::max(asked, DOUBLE * (1.0 - self.crouch.share()))
    }

    /// What a footfall's collision takes of the capture point's lead, m: nothing of a crouched walk's, whose knees give.
    fn collision(&self) -> f64 {
        COLLISION * (1.0 - self.crouch.share())
    }

    /// The speed asked, or, crouched and asked to stop, their walk on until they have come up: with bent knees they closed their
    /// feet up too poorly to stay on them (tried, §1266).
    fn coming_up(&mut self, speed: MetersPerSecond) -> MetersPerSecond {
        let bent = self.crouch.bent_at.is_some_and(|n| self.footfalls() < n.saturating_add(UPRIGHT));
        let walks = bent && self.walk.is_some_and(|w| w.going);
        self.crouch.comes_up = speed.value() <= 0.0;
        if walks && self.crouch.comes_up {
            let now = self.walk.map_or(0.0, |w| w.cadence.speed.value());
            return MetersPerSecond::new(det::max(now, crouch::RISING));
        }
        if self.crouch.comes_up {
            self.crouch.bent_at = None;
        }
        if self.crouch.low <= 0.0 || speed.value() <= 0.0 {
            return speed;
        }
        MetersPerSecond::new(det::min(speed.value(), crouch::FASTEST))
    }

    /// Whether they have only just come up from a crouch as they walk.
    fn lately_bent(&self) -> bool {
        self.crouch.low <= 0.0 && self.crouch.bent_at.is_some_and(|n| self.footfalls() < n.saturating_add(LATELY))
    }

    /// Counts a walking step's touchdown.
    pub(crate) fn walk_landed(&mut self) {
        if let Some(w) = self.walk.as_mut() {
            w.footfalls = w.footfalls.saturating_add(1);
            w.more = None;
        }
    }

    /// Where a walking swing's free foot goes (its planned footfall) and where the stance foot's centre of pressure
    /// stands; in the double support, the rear foot resting and the centre of pressure steering for the step to
    /// come. None when no walk steers this swing.
    pub(crate) fn walk_aim(
        &self,
        world: &kn_physics::World,
        sw: &crate::step::Swing,
        st: DVec3,
        heading: DVec3,
        stance: &Stance,
    ) -> Option<(DVec3, DVec3)> {
        let walk = self.walk?;
        let cadence = walk.cadence.swing.value();
        let (path, left, rest) = match (sw.plan, sw.phase) {
            (Some(plan), p) if p != crate::step::Phase::Shift => {
                let slower = Way::of(&plan).slower(pitch::pitch(st, plan.to, heading));
                (plan, plan.time(cadence) * slower - sw.t, None)
            }
            (_, crate::step::Phase::Shift) if walk.going => {
                let next = walk.next?;
                let left = self.double(&walk) - sw.t + next.time(cadence);
                (next, left, Some(flat(sw.from)))
            }
            _ => return None,
        };
        let (target, swing) = (flat(path.to), path.time(cadence));
        let (xi, w) = self.whole_capture(world, sw.ground);
        let base = flat(st);
        let high =
            high_step(&path).map(|_| Self::held_over(base, target, heading, high::HOLD * stance.foot.ahead.value()));
        let high = high.or_else(|| path.tread.map(|_| Self::held_over(base, target, heading, treads::HELD)));
        // Across the heading by the momentum about the stance foot (`Person::spun`): the leg that swings out to the side
        // pushes the body the other way until it is set down, and taken for the way the body falls, 0.15 m/s of it for
        // 0.05 s, that set the foot 0.1 m too far out and the next one fell short (§1225). Not on treads, high steps and the way
        // up to those, whose widths, holds and lunge ([`crate::lunge`]) are fitted to the centre's speed alone.
        let side = DVec3::Y.cross(heading);
        let spun = if high.is_some() || walk.lunges { 0.0 } else { self.spun(world, sw.ground).dot(side) / w };
        let xi = xi + side * spun;
        let goal =
            goal(base, target, heading, w, (&walk.cadence, self.collision()), (high, Way::of(&path).climbs.inside));
        let sloped = pitch::pitch(st, path.to, heading);
        let way = Way::of(&path);
        let (back, ahead) = way.shifts(sloped);
        let goal = goal + heading * back;
        let e = det::exp(w * det::max(left, LEAST_LEFT));
        // Over a slope, the centre of pressure further back uphill, ahead downhill ([`pitch`]); up steep ground the
        // stance leg lifts instead ([`lift`]).
        let falls = pitch::Falls { omega: w, gravity: self.gravity(world), speed: walk.cadence.speed.value() };
        let to = if rest.is_some() { walk.next.map(|n| n.to) } else { sw.plan.map(|p| p.to) };
        let p = (goal - xi * e) / (1.0 - e)
            + heading * (ahead - to.map_or(0.0, |to| pitch::pull((st, to), heading, &falls, &way)));
        let across = DVec3::Y.cross(heading);
        let side = crate::stand::SIDE_REACH * stance.sole_width.value();
        let along = det::clamp((p - base).dot(heading), -stance.foot.behind.value(), stance.foot.ahead.value());
        let aside = det::clamp((p - base).dot(across), -side, side);
        let cop = base + heading * along + across * aside;
        if let Some(rest) = rest {
            return Some((rest, cop));
        }
        // Across the heading the foot is placed by the capture point (Hof, "The 'extrapolated center of mass'
        // concept suggests a simple control of balance in walking", *Hum. Mov. Sci.* 27, 2008): where it will be at
        // touchdown, carried on about the centre of pressure, plus the periodic gait's margin outward,
        // `w / (e^{ωT} + 1)`, never nearer the stance foot than [`NARROWEST`] nor farther than [`WIDEST`]; crouched, whose
        // body sways less, in line with it at the nearest (tried, §1266).
        let out = if (target - base).dot(across) >= 0.0 { 1.0 } else { -1.0 };
        let width = self.layout.stance_width().value();
        let time = walk.cadence.time.value() + (way.slower(sloped) - 1.0) * cadence;
        let e_step = det::exp(w * time);
        let lat = |v: DVec3| (v - base).dot(across);
        let predicted = aside + (lat(xi) - aside) * e;
        let (wider, [narrowest, widest]) = match high {
            _ if path.tread.is_some() => (treads::WIDER, treads::WIDTHS),
            Some(_) => (0.0, high::HIGH_WIDTHS),
            None => (
                SLICK * self.slick() + if walk.turned { TURNING } else { 0.0 },
                [NARROWEST * (1.0 - self.crouch.share()), WIDEST],
            ),
        };
        let placed = out * det::clamp(out * predicted + width / (e_step + 1.0) + wider, narrowest, widest);
        // Along it the same way, once the swing is far enough on for the pendulum's prediction to hold (early in a
        // swing the body's vault runs the capture point ahead slower than the linear pendulum does): the capture point at
        // touchdown less the goal's lead, blended in from [`ALONG_FROM`] to [`ALONG_FULL`] of the swing at
        // [`ALONG_GAIN`] of the difference from the plan (the whole of it, tried first, stepped long and short by turns),
        // between [`SHORTEST`] and [`LONGEST`] of the planned step.
        let fwd = |v: DVec3| (v - base).dot(heading);
        let planned = fwd(target);
        let reach = along + (fwd(xi) - along) * e - (fwd(goal) - planned);
        let reach = if planned > 0.0 { det::clamp(reach, SHORTEST * planned, LONGEST * planned) } else { planned };
        let s = sw.t / det::max(swing, LEAST_LEFT);
        let blend = det::clamp((s - ALONG_FROM) / (ALONG_FULL - ALONG_FROM), 0.0, 1.0);
        // A high step's footfall stays where it was planned: the body is held back, not carried past it.
        let longer = if high.is_some() { 0.0 } else { (reach - planned) * blend * ALONG_GAIN };
        Some((target + across * (placed - lat(target)) + heading * longer, cop))
    }
}

/// The capture point's goal at a footfall `target` stepped to from the stance ankle `base`: past the footfall by the
/// periodic gait's offset and the collision's take, and across between the feet at the periodic lateral solution. Up
/// a high step the goal along the heading is `high`, a point over the stance foot: the body is held over it while the
/// swing rises, so the hip stays far enough behind the swing foot for its shank to clear the nose (§468). Up a slope it lies at least `inside`
/// of the footfall: a slow walk's periodic solution brings it within a centimetre of there, and a foot that lands a few short is fallen over.
fn goal(
    base: DVec3,
    target: DVec3,
    heading: DVec3,
    omega: f64,
    (cadence, collision): (&Cadence, f64),
    (high, inside): (Option<DVec3>, f64),
) -> DVec3 {
    let time = cadence.time.value();
    let b = walk_offset(heading * cadence.speed.value(), omega, Seconds::new(time)).length();
    let e = det::exp(omega * time);
    let across = DVec3::Y.cross(heading);
    let out = (target - base).dot(across);
    let goal = target + heading * (b + collision)
        - across * det::max(out.abs() * (1.0 - (e - 1.0) / (e + 1.0)) * 0.5, inside).copysign(out);
    match high {
        Some(hold) => flat(hold),
        None => goal,
    }
}
