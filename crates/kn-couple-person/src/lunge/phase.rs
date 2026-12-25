//! What a lunge does next: the foot that reached stands, the rear one lifts, lands beside it, and the person stands.

use kn_math::{DVec3, det};
use kn_person_balance::lipm::Stance;
use kn_person_motion::gait::SwingPath;
use kn_physics::World;

use super::{Lunge, Phase};
use crate::leg::Leg;
use crate::rig::Person;
use crate::step::flat;

/// How far behind the front ankle the centre of mass may stand when the rear foot lifts, m (estimate, §539).
const BEHIND: f64 = 0.12;
/// The fastest the centre of mass may sink when the rear foot lifts, m/s (estimate, §539).
const SINKING: f64 = 0.15;
/// The longest the weight is given to pass before the rear foot lifts anyway, s (estimate, §539).
const LONGEST: f64 = 3.0;
/// The heel's height over the toe, as a pitch, over which a touch on the way is the toe's scuff, rad (estimate, §539).
const SCUFFS: f64 = 0.35;
/// The share of its way over which the rear foot's landing still follows the capture point (estimate, §539).
const PLACED: f64 = 0.8;
/// The share of a foot's way before which a touch is a scuff (estimate, §539).
const LANDS_FROM: f64 = 0.5;
/// How near its height, how still and how upright the body is when the standing law takes over: m, m/s, rad
/// (estimates, §539).
const STANDS: [f64; 3] = [0.05, 0.1, 0.05];
/// How near the middle between the feet the capture point is then, across the heading and behind it, m (estimate, §539):
/// from its heels the body cannot set off, and on one foot
/// the other, light, would be dragged by its leg as the standing law straightens it.
const CENTRED: f64 = 0.04;

/// How far the rear foot of a standing step slides back before the step is given up, m (tried at 0.02, 0.04 and 0.08, §1593).
const SLIDES: f64 = 0.04;

impl Person {
    /// `lunge` as the next step of the world finds it, the front and rear ankles at `(fa, ra)` and the centre of mass's
    /// height standing up at `top`; none once the standing law takes over.
    pub(super) fn next_phase(
        &self,
        world: &World,
        lunge: Lunge,
        heading: DVec3,
        ((fa, ra), top): ((DVec3, DVec3), f64),
    ) -> Option<Lunge> {
        let swing = self.tuned(lunge.kind).swing;
        let dt = world.settings().step.value();
        match lunge.phase {
            Phase::Reach(t) => {
                if t <= LANDS_FROM * swing || self.ground_under(world, Leg::of(lunge.front).foot).is_none() {
                    return Some(Lunge {
                        phase: Phase::Reach(t + dt),
                        ..self.placed_to_catch(world, lunge, heading, t)
                    });
                }
                let foot = fa.with_y(det::min(lunge.foot.y, fa.y));
                let (c, v) = self.centre_of_mass(world);
                Some(Lunge {
                    phase: Phase::Both,
                    foot,
                    from: c,
                    rear: ra,
                    at: c,
                    going: v - self.support.velocity,
                    path: None,
                    t: 0.0,
                    place: None,
                    ..lunge
                })
            }
            // A standing step whose weight goes the wrong way is left for the standing law, and its own steps.
            Phase::Both if lunge.kind.is_standing_step() && self.past_both_feet(world, &lunge, heading, (fa, ra)) => {
                None
            }
            // Nor is one gone on with whose rear foot slides away from under it (§1593).
            Phase::Both if lunge.kind.is_standing_step() && flat(ra - lunge.rear).length() > SLIDES => None,
            Phase::Both => {
                if !self.carried_over(world, &lunge, heading, fa) {
                    if lunge.t <= LONGEST {
                        return Some(lunge);
                    }
                    // A standing step that never got the body over its front foot is given up: they stand as they are, and step again.
                    // The rear foot lifted all the same, they fell back over it (§1593).
                    if lunge.kind.is_standing_step() {
                        return None;
                    }
                }
                let path = lunge.path.unwrap_or_else(|| {
                    let ground = |x: f64, z: f64| self.lunge_ground((lunge.kind, lunge.foot), DVec3::new(x, 0.0, z));
                    SwingPath::over(ra, self.beside(&lunge, heading), heading, &self.sole_plan(), &ground)
                });
                Some(Lunge { phase: Phase::Alone(0.0), path: Some(path), ..lunge })
            }
            Phase::Alone(t) => {
                let path = lunge.path.map(|path| {
                    let to = if t < PLACED * swing {
                        self.landing_place(world, &lunge, heading, (&path, swing - t))
                    } else {
                        path.to
                    };
                    SwingPath { to, ..path }
                });
                let down = self.ground_under(world, Leg::of(1 - lunge.front).foot).is_some()
                    && path.is_none_or(|p| self.ball_past_nose(&p, ra))
                    && (t > swing || self.heel_up(world, 1 - lunge.front) < SCUFFS);
                let phase = if t > LANDS_FROM * swing && down { Phase::Beside } else { Phase::Alone(t + dt) };
                Some(Lunge { phase, path, ..lunge })
            }
            Phase::Beside => {
                let [near, still, upright] = STANDS;
                let (c, v) = self.centre_of_mass(world);
                let up = c.y > top - near && (v.y - self.support.velocity.y).abs() < still && lunge.lean < upright;
                let [ahead, aside] = self.off_centre(world, &lunge, heading, (fa, ra));
                // A standing step ends as its walker says ([`crate::walk`]).
                let stands = !lunge.kind.is_standing_step() && up && ahead > -CENTRED && aside < CENTRED;
                (!stands && !self.past_both_feet(world, &lunge, heading, (fa, ra))).then_some(lunge)
            }
        }
    }

    /// Whether the front foot, its ankle at `fa`, can carry the body alone: the capture point over it, the centre of mass
    /// near and no longer sinking, and the hands off the ground.
    fn carried_over(&self, world: &World, lunge: &Lunge, heading: DVec3, fa: DVec3) -> bool {
        let k = self.tuned(lunge.kind);
        let stance = Stance::of(&self.layout);
        let level = lunge.foot.y - self.sole_plan().ankle.value();
        let (c, v) = self.centre_of_mass(world);
        let (xi, _) = self.whole_capture(world, level);
        (xi - flat(fa)).dot(heading) > k.lifts - stance.foot.behind.value()
            && (c - fa).dot(heading) > -BEHIND
            && (self.ground_under(world, Leg::of(1 - lunge.front).foot).is_none()
                || self.over_across(world, lunge, heading, fa))
            && lunge.wrists.iter().all(Option::is_none)
            && v.y - self.support.velocity.y > -SINKING
            && c.y - level > k.lifts_above * stance.height.value()
    }
}
