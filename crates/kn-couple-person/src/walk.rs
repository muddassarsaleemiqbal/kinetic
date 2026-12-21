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
//! - **Stopping.** At speed zero (or where the plan refuses a step: a mantle, a drop or a face) no further step is
//!   planned: the step under way lands, and the rear foot closes up beside it as after a capture step.

use kn_math::{DVec3, det};
use kn_person_balance::lipm::{Stance, walk_offset};
use kn_person_motion::gait::plan::{self, Envelope, Ground, Sole, Step};
use kn_person_motion::gait::{Cadence, SwingPath};
use kn_units::{Meters, MetersPerSecond, Seconds};

use crate::hold::Posture;
use crate::leg::Leg;
use crate::rig::Person;
use crate::step::{Gait, flat};

mod double;
mod lift;
mod pitch;
mod swing;

/// How far past the ankles' midpoint the capture point runs before the first foot lifts, m (estimate,
/// `docs/decisions.md` §416).
const LAUNCH: f64 = 0.10;
/// How far ahead of the quiet-stance point the standing law aims while launching, m (estimate, §416).
const LAUNCH_LEAN: f64 = 0.15;
/// The longest a launch waits for the capture point, s (estimate, §416).
const LONGEST_LAUNCH: f64 = 1.0;
/// The first step's share of a full step (estimate, §416).
const FIRST: f64 = 0.5;
/// The least double support's time, s: about a tenth of a step at a free walk (Perry & Burnfield 2010's 10 % of the
/// cycle at each foot change is about 0.11 s; estimate, §416); a slower walk's is longer (its cadence's).
const DOUBLE: f64 = 0.10;
/// What the touchdown's collision takes of the capture point's lead, m (§361's measured 0.09–0.15 m).
const COLLISION: f64 = 0.10;
/// The nearest the swing foot lands to the stance foot across the heading, m (estimate, §416).
const NARROWEST: f64 = 0.08;
/// The farthest, m (estimate, §416).
const WIDEST: f64 = 0.40;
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
/// How much shorter an uphill step is planned, over the ground's rise over its run (estimate, §428).
const UPHILL_SHORTER: f64 = 2.0;
/// The steepest rise the shortening follows (estimate, §428).
const STEEPEST_SHORTENED: f64 = 0.25;
/// The least run over which the ground's rise ahead is read, m.
const LEAST_RUN: f64 = 0.1;
/// How far behind a high step's nose the footfall before it is placed at the most, ankle to nose, m (estimate,
/// `docs/decisions.md` §468): with the body held over that foot, the swing foot's ankle stands about 0.2 m ahead of
/// the hip as its toe passes the nose, so its shank is no further from upright than the ankle's dorsiflexion.
const APPROACH: f64 = 0.6;
/// How far toward the stance toe, over the sole's reach ahead of the ankle, the capture point is held while a high
/// step's foot swings up (estimate, §468).
const HOLD: f64 = 0.6;
/// The most a footfall may rise or fall and still count as on its stance foot's level, m (estimate, §468).
const LEVEL: f64 = 0.05;
/// The shortest step taken to hold a footfall back from a high step, m (estimate, §468).
const LEAST_APPROACH: f64 = 0.1;
/// The footfalls after which the walk's own speed is read for its pace (estimate, §503).
const PACE_FROM: u32 = 2;
/// The time over which the walk's own speed is low-passed, s: about two steps (estimate, §503).
const PACE_TIME: f64 = 1.0;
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
    /// The swing's footfall as the capture point last placed it, on the ground plane, world ([`swing`]).
    pub(crate) placed: Option<DVec3>,
    /// The stance knee's lift under way ([`lift`]).
    pub(crate) lift: Option<lift::Lift>,
    /// The pelvis's forward lean, rad ([`lift`]).
    pub(crate) lean: f64,
    /// The walk's own speed along the heading, low-passed, and how long it has been read over level ground, s
    /// ([`Person::paced`]).
    pub(crate) pace: Option<(f64, f64)>,
}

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
        let heading = flat(heading).normalize_or(DVec3::X);
        let asked = speed.value() > 0.0;
        // A refused step holds the walk stopped until the command is let go.
        let going = asked && self.walk.is_none_or(|w| w.refused.is_none());
        if self.walk.is_none() && going && self.gait == Gait::Standing {
            let cadence = Cadence::at(speed, self.layout.build.stature());
            self.walk = Some(Walk {
                cadence,
                next: None,
                refused: None,
                footfalls: 0,
                going,
                placed: None,
                lift: None,
                lean: 0.0,
                pace: None,
            });
        }
        let Some(mut walk) = self.walk else {
            return self.standing_posture(world, heading);
        };
        walk.going = going;
        if going {
            let paced = self.paced(world, &mut walk, (heading, speed), ground);
            walk.cadence = Cadence::at(paced, self.layout.build.stature());
        } else {
            walk.next = None;
        }
        self.walk = Some(walk);
        match self.gait {
            Gait::Standing if going && walk.footfalls == 0 && walk.next.is_none() => {
                // Launch: the right foot first, half a step.
                self.plan_step(world, 1, heading, FIRST, ground);
                let dt = world.settings().step.value();
                let left = (1_u32..100_000).find(|n| f64::from(*n) * dt >= LONGEST_LAUNCH).unwrap_or(1);
                self.gait = Gait::Reacting { side: 1, left };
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
            Gait::Swinging(sw) if sw.phase == crate::step::Phase::Shift && going && walk.next.is_none() => {
                self.plan_step(world, sw.side, heading, 1.0, ground);
            }
            _ => {}
        }
        self.standing_posture(world, heading)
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

    /// Plans foot `side`'s next footfall, `share` of a full step, from the other foot: kept if the plan walks it,
    /// recorded as refused (and the walk stopping) if not.
    fn plan_step(&mut self, world: &kn_physics::World, side: usize, heading: DVec3, share: f64, ground: &impl Ground) {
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
        // Up gentle ground the step is shortened, [`UPHILL_SHORTER`] of the rise over a step's run, so the body is not
        // carried as far past its stance foot, below which a straight leg holds it lower than on level ground; up steep
        // ground the stance knee lifts it instead ([`lift`]).
        let full = walk.cadence.length.value();
        let ahead = from + heading * full;
        let rise = (ground.height(ahead.x, ahead.z) - from.y) / det::max(full, LEAST_RUN);
        let gentle = 1.0 - lift::steepness(rise);
        let length =
            Meters::new(full * share * (1.0 - UPHILL_SHORTER * gentle * det::clamp(rise, 0.0, STEEPEST_SHORTENED)));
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
                walk.next = Some(SwingPath::over(free, to, heading, &sole, ground));
            }
            (_, refused) => {
                walk.refused = Some(refused);
                walk.going = false;
                walk.next = None;
            }
        }
        self.walk = Some(walk);
    }

    /// `step` (from the stance foot's ground point `from`, its ankle `st`, the new foot `aside` of it, along
    /// `heading`), held back to [`APPROACH`] short of a high step's nose when the step after it is one (§468): the
    /// body is held over this foot while the next swings up, and the next foot's shank clears the nose only with the
    /// hip that far behind it.
    fn approach(
        &self,
        step: Step,
        (from, st): (DVec3, DVec3),
        (aside, heading): (DVec3, DVec3),
        walk: &Walk,
        ground: &impl Ground,
    ) -> Step {
        let Step::Walk(f) = step else { return step };
        if f.rise.value().abs() > LEVEL {
            return step;
        }
        let sole = self.sole_plan();
        let full = walk.cadence.length;
        let Step::Walk(g) = plan::next(f.at, -aside, heading, full, &sole, &Envelope::PERSON, ground) else {
            return step;
        };
        let lift = DVec3::Y * sole.ankle.value();
        let path = SwingPath::over(st, g.at + lift, heading, &sole, ground);
        let Some(nose) = high_step(&path) else { return step };
        let along = (f.at - from).dot(heading);
        let held = det::max((nose - flat(from)).dot(heading) - APPROACH, LEAST_APPROACH);
        if held >= along {
            return step;
        }
        plan::next(from, aside, heading, Meters::new(held), &sole, &Envelope::PERSON, ground)
    }

    /// The boot's sole for the plan.
    fn sole_plan(&self) -> Sole {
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
        if ahead >= LAUNCH || left <= 2 {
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
        }
    }

    /// The double support after a walking step's touchdown (the rear foot `sw.side` resting): the rear foot lifts
    /// for the next step once [`DOUBLE`] has passed and the step is planned. Whether the walk took the step over.
    pub(crate) fn walk_on(&mut self, world: &kn_physics::World, sw: &crate::step::Swing, heading: DVec3) -> bool {
        let Some(walk) = self.walk.filter(|w| w.going) else { return false };
        let Some(next) = walk.next else { return false };
        let dt = world.settings().step.value();
        if sw.t >= det::max(walk.cadence.double.value(), DOUBLE) {
            self.lift_planned(world, sw.side, heading, next);
        } else {
            self.gait = Gait::Swinging(crate::step::Swing { t: sw.t + dt, ..*sw });
        }
        true
    }

    /// Counts a walking step's touchdown.
    pub(crate) fn walk_landed(&mut self) {
        if let Some(w) = self.walk.as_mut() {
            w.footfalls = w.footfalls.saturating_add(1);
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
            (Some(plan), p) if p != crate::step::Phase::Shift => (plan, plan.time(cadence) - sw.t, None),
            (_, crate::step::Phase::Shift) if walk.going => {
                let next = walk.next?;
                let left = det::max(walk.cadence.double.value(), DOUBLE) - sw.t + next.time(cadence);
                (next, left, Some(flat(sw.from)))
            }
            _ => return None,
        };
        let (target, swing) = (flat(path.to), path.time(cadence));
        let (xi, w) = self.whole_capture(world, sw.ground);
        let base = flat(st);
        let high = high_step(&path).map(|_| base + heading * (HOLD * stance.foot.ahead.value()));
        let goal = goal(base, target, heading, w, &walk.cadence, high);
        let e = det::exp(w * det::max(left, LEAST_LEFT));
        // Over a slope, the centre of pressure further back uphill, ahead downhill ([`pitch`]); up steep ground the
        // stance leg lifts instead ([`lift`]).
        let to = if rest.is_some() { walk.next.map(|n| n.to) } else { sw.plan.map(|p| p.to) };
        let p = (goal - xi * e) / (1.0 - e) - heading * to.map_or(0.0, |to| pitch::pull(st, to, heading, w));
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
        // `w / (e^{ωT} + 1)`, never nearer the stance foot than [`NARROWEST`] nor farther than [`WIDEST`].
        let out = if (target - base).dot(across) >= 0.0 { 1.0 } else { -1.0 };
        let width = self.layout.stance_width().value();
        let e_step = det::exp(w * walk.cadence.time.value());
        let lat = |v: DVec3| (v - base).dot(across);
        let predicted = aside + (lat(xi) - aside) * e;
        let placed = out * det::clamp(out * (predicted + out * width / (e_step + 1.0)), NARROWEST, WIDEST);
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
/// swing rises, so the hip stays far enough behind the swing foot for its shank to clear the nose (§468).
fn goal(base: DVec3, target: DVec3, heading: DVec3, omega: f64, cadence: &Cadence, high: Option<DVec3>) -> DVec3 {
    let time = cadence.time.value();
    let b = walk_offset(heading * cadence.speed.value(), omega, Seconds::new(time)).length();
    let e = det::exp(omega * time);
    let across = DVec3::Y.cross(heading);
    let out = (target - base).dot(across);
    let goal = target + heading * (b + COLLISION) - across * (out * (1.0 - (e - 1.0) / (e + 1.0)) * 0.5);
    match high {
        Some(hold) => goal + heading * (flat(hold) - goal).dot(heading),
        None => goal,
    }
}

/// A high step's nose: a swing up a face higher than a stair's riser ([`SwingPath::high`]).
pub(crate) fn high_step(path: &SwingPath) -> Option<DVec3> {
    path.nose.filter(|_| path.high()).map(|(at, ..)| at)
}
