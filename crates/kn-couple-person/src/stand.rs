//! Standing still: every joint held at rest, the ankles' torques from the capture point, and the hips' pike when the
//! ankles cannot hold it (§2.1).
//!
//! Standing, the body is a stiff pendulum on its ankles, and the ankles move the centre of pressure under the soles
//! to bring the capture point to the quiet-stance point 4 cm ahead of them (`docs/decisions.md` §341). Across the
//! heading the same law shares the weight between the feet, bringing the capture point over the ankles' midpoint
//! (§375). The torques are set outright, between each shank and the ground under its foot ([`crate::hold`]), and
//! low-passed: a spring on the shank's angle, tried first, overshot the lean and tipped the body onto its toes. On a
//! slope the feet lie on the ground and the legs stand upright; the weight's line is vertical, so the same law holds
//! with the soles' reach measured across the ground.

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::lipm::Stance;
use kn_person_body::{Joint, Segment};
use kn_physics::World;

use crate::hold::Posture;
use crate::rig::Person;
use crate::statics::Support;
use crate::step::Gait;

/// The share of the weight the swing foot is pressed with while a step is called (estimate, §361).
const ANTICIPATION: f64 = 0.8;
/// How much further they may go before they step with a tool in both hands (tried, §1270).
const STEADIED: f64 = 2.0;
/// How far out past its ankle, over the sole's width, a foot's centre of pressure may go across the heading: the
/// swing's 0.4 (estimate, §361).
pub(crate) const SIDE_REACH: f64 = 0.4;
/// The sideways lean's largest sine, the legs' tilt then 20° (estimate, §376).
const LEAN_MOST: f64 = 0.34;
/// The share of the feet's reach across (ankle to the outer foot's edge) within which the sideways law's ask lets the
/// legs come back upright (estimate, §376).
const LEAN_FROM: f64 = 0.7;
/// How far ahead of the other a foot must stand for each to be stood on by its own place, m (tried: with 0.06 those whom a gust
/// has made step back fall as often as before, §1304).
const STAGGERED: f64 = 0.03;
/// How fast the legs' lean carries the centre of mass across, m/s (estimate, §376): the truck's 0.2 m in 1 s, slow
/// enough that the light foot barely slides under a sway.
const LEAN_RATE: f64 = 0.2;
/// The capture point's tracking gain (§2.1).
const GAIN: f64 = 2.0;
/// The ankle torques' low-pass corner, Hz: estimate (`docs/decisions.md` §345).
pub(crate) const SMOOTHING: f64 = 8.0;
/// How far the hips flex in the hip strategy, degrees: estimate, past §2.1's low end of 40° (`docs/decisions.md`
/// §346).
const PIKE: f64 = 60.0;
/// The support's acceleration under which it keeps still, m/s² (estimate, §1221).
const STILL: f64 = 0.05;
/// How long the hips hold the pike, s: estimate (§346).
const PIKE_TIME: f64 = 0.25;
/// The same two on a support that pulls away, degrees and s: farther, and far sooner back up over the feet, which it
/// carries out from under them for as long as it pulls (searched, §1507).
const PULLED: (f64, f64) = (75.0, 0.09);

impl Person {
    /// The posture that keeps the person on their feet, facing `heading` (a horizontal unit vector, world): standing
    /// still on both feet, the hips piking when the ankles cannot hold the capture point, and a capture step when
    /// the hips cannot either ([`crate::step`]). Moves the step on by one step of the world.
    #[must_use]
    pub fn standing_posture(&mut self, world: &World, heading: DVec3) -> Posture {
        let heading = DVec3::new(heading.x, 0.0, heading.z).normalize_or(DVec3::X);
        self.read_support(world);
        match self.gait {
            Gait::Standing => {
                let (mut posture, xi, heel, toe) = self.both_feet(world, heading);
                let margin = self.margin(world);
                if self.stepping && (xi > toe + margin || xi < heel - margin) {
                    self.call_step(world, heading);
                    return posture;
                }
                if self.stepping && self.topples_aside(world, heading) {
                    self.call_step(world, heading);
                    return posture;
                }
                let step = world.settings().step.value();
                let (heel, toe) = self.reach_of_both(world, heading).unwrap_or((heel, toe));
                let pike = self.pike(xi, heel, toe, step) + self.bends(step);
                let tilt = self.lean_across();
                for (hip, ankle) in [(Joint::HipLeft, Joint::AnkleLeft), (Joint::HipRight, Joint::AnkleRight)] {
                    if let (Some(o), Some(axes)) = (posture.offsets.get_mut(hip.index()), self.axes.get(hip.index())) {
                        *o = DQuat::from_axis_angle(axes[1], tilt) * DQuat::from_axis_angle(axes[0], pike);
                    }
                    if let (Some(o), Some(axes)) =
                        (posture.offsets.get_mut(ankle.index()), self.axes.get(ankle.index()))
                    {
                        *o = DQuat::from_axis_angle(axes[1], -tilt);
                    }
                }
                posture
            }
            Gait::Reacting { side, left } => {
                let (mut posture, ..) = self.both_feet(world, heading);
                // The anticipatory shift: the legs press the swing foot harder, so the ground's push moves the body
                // toward the stance foot before the swing foot lifts.
                // A walk setting off takes long enough about it to need the law across the heading instead: the
                // shift leaves what the body is off its middle to grow until the first footfall (§539).
                let weight = Stance::of(&self.layout).mass.value() * self.gravity(world);
                let feet = if self.walk.is_some() { &mut [] } else { posture.feet.as_mut_slice() };
                for (i, f) in feet.iter_mut().enumerate() {
                    if let Some(f) = f {
                        f.force = DVec3::Y * (weight * if i == side { ANTICIPATION } else { 1.0 - ANTICIPATION });
                    }
                }
                for j in [Joint::HipLeft, Joint::HipRight] {
                    if let (Some(o), Some(u)) = (posture.offsets.get_mut(j.index()), self.pelvis_upright(world, j)) {
                        *o = u;
                    }
                }
                if left <= 1 {
                    self.lift(world, side, heading, None);
                } else {
                    self.gait = Gait::Reacting { side, left: left - 1 };
                }
                posture
            }
            Gait::Swinging(_) => self.swing_posture(world, heading),
            Gait::Lunging(lunge) => self.lunging(world, lunge, heading),
        }
    }

    /// Standing on both feet, every joint at rest, the ankles' torques from the capture point; with the capture
    /// point's equilibrium on the support (`ξ − a_ff/ω²`, the capture point itself on a still one) along the heading
    /// from the ankles' midpoint, and the soles' reach behind and ahead.
    ///
    /// The centre of pressure asked for is §2.1's `p = ξ + k (ξ − ξ_ref)`, k = 2, with `ξ_ref` the quiet-stance point
    /// `lead` ahead of the ankles, along `heading`, clamped to the soles' reach; each foot carries half the weight
    /// through it, so its ankle's torque is `(m g / 2) ŷ × (p − a)` on the flexion axis. The capture point then
    /// returns to `ξ_ref` at `ω k` per second, and the body stands still over it.
    pub(crate) fn both_feet(&mut self, world: &World, heading: DVec3) -> (Posture, f64, f64, f64) {
        let stance = Stance::of(&self.layout);
        let (Some(ankles), (com, vel)) = (self.ankles(world), self.centre_above_ankles(world)) else {
            return (Posture::default(), 0.0, 0.0, 0.0);
        };
        let omega = kn_person_balance::lipm::omega(self.gravity(world), com.y - ankles.y);
        let rel = vel - self.support.velocity;
        let xi = (com.x - ankles.x + rel.x / omega) * heading.x + (com.z - ankles.z + rel.z / omega) * heading.z;
        let (shares, offsets) = self.across_feet(world, heading, (ankles, com, rel, omega));
        let ankle = [self.ankle(world, Joint::AnkleLeft), self.ankle(world, Joint::AnkleRight)];
        // Setting off, one foot ahead of the other, each foot's own centre of pressure is as far past where the weight stands
        // between them as the law asks for, so that they reach back as far as the foot behind does (§1302). So where a step has
        // left one ahead (§1304). Else they share one line across: by their own places the pelvis turned 17° over uneven ground.
        let stagger = match ankle {
            [Some(l), Some(r)] => (l - r).dot(heading).abs(),
            _ => 0.0,
        };
        let between = (self.lean > 0.0 || stagger > STAGGERED).then(|| {
            ankle.iter().zip(shares).filter_map(|(a, s)| a.map(|a| s * (a - ankles).dot(heading))).sum::<f64>()
        });
        let (heel, toe) = between.map_or_else(
            || self.reach_along(world, heading),
            |b| (b - stance.foot.behind.value(), b + stance.foot.ahead.value()),
        );
        // On a support that accelerates, the lean over the resting centre of pressure: `ξ* = x_rest + a_ff / ω²`,
        // and the law `p = ξ − a_ff/ω² − ξ̇*/ω + k (ξ − ξ*)` (§342).
        let dt = world.settings().step.value();
        // A push the hands brace against moves the equilibrium as a support's acceleration does ([`crate::brace`]).
        let shift = self.support.feed.dot(heading) / (omega * omega) + self.brace;
        let rate = if dt > 0.0 { (shift - self.support.shift) / dt } else { 0.0 };
        self.support.shift = shift;
        let target = stance.lead.value() + shift + self.lean;
        let p = det::clamp(xi - shift - rate / omega + GAIN * (xi - target), heel, toe);
        let weight = (stance.mass.value() + self.carried_mass()) * self.gravity(world);
        let across = DVec3::Y.cross(heading);
        // Each foot's centre of pressure: `p` along the heading from the ankles' midpoint, and across, under its own
        // ankle or past it toward the side the law leans to; the ground's push there turns the shank about the ankle
        // by `d × (N ŷ)`.
        let cop = |i: usize| {
            let a = ankle.get(i).copied().flatten()?;
            let along = between.map_or_else(|| (ankles - a).dot(heading), |b| -b);
            let d = heading * (p + along) + across * offsets.get(i).copied().unwrap_or(0.0);
            Some((a, d, weight * shares.get(i).copied().unwrap_or(0.5)))
        };
        let soles = [Segment::FootLeft, Segment::FootRight].map(|f| self.sole_support(world, f, &stance, 0.5));
        let asked = [cop(0).map(|(_, d, n)| d.cross(DVec3::Y * n)), cop(1).map(|(_, d, n)| d.cross(DVec3::Y * n))];
        // Low-passed at 8 Hz, so a step's change of torque never rings the foot on its contact.
        let k = 1.0 - det::exp(-core::f64::consts::TAU * SMOOTHING * dt);
        let mut out = [None; 2];
        for ((o, last), a) in out.iter_mut().zip(self.ankle_torques.iter_mut()).zip(asked) {
            if let Some(a) = a {
                let last = last.get_or_insert(a);
                *last += (a - *last) * k;
                *o = Some(*last);
            }
        }
        let feet =
            [cop(0).map(|(a, d, load)| Support::up(a + d, load)), cop(1).map(|(a, d, load)| Support::up(a + d, load))];
        (Posture { soles, ankle_torques: out, feet, ..Posture::default() }, xi - shift, heel, toe)
    }

    /// The law across the heading on both feet (§2.1, its sideways half): the centre of pressure that brings the
    /// capture point back over the ankles' midpoint (on an accelerating support, over its equilibrium `a_ff/ω²` to
    /// the side), clamped to the reach of the soles. Between the ankles it is made by sharing the weight between the
    /// feet, each foot's centre of pressure under its own ankle; past one ankle that foot carries it all, its centre
    /// of pressure out toward its edge (§375). Each foot's share of the weight and its centre of pressure's offset
    /// across, left then right.
    fn across_feet(
        &mut self,
        world: &World,
        heading: DVec3,
        (mid, com, rel, omega): (DVec3, DVec3, DVec3, f64),
    ) -> ([f64; 2], [f64; 2]) {
        let stance = Stance::of(&self.layout);
        let across = DVec3::Y.cross(heading);
        let dt = world.settings().step.value();
        let lateral = (com - mid).dot(across) + rel.dot(across) / omega;
        let shift = self.support.feed.dot(across) / (omega * omega) + self.brace_across;
        let rate = if dt > 0.0 { (shift - self.support.shift_across) / dt } else { 0.0 };
        self.support.shift_across = shift;
        let place =
            [Joint::AnkleLeft, Joint::AnkleRight].map(|j| self.ankle(world, j).map_or(0.0, |a| (a - mid).dot(across)));
        let [left, right] = place;
        let side = SIDE_REACH * stance.sole_width.value();
        let (low, high) = (det::min(left, right), det::max(left, right));
        let asked = lateral - shift - rate / omega + GAIN * (lateral - shift);
        let p = det::clamp(asked, low - side, high + side);
        // The legs lean the centre of mass toward the equilibrium while the law asks for more than the feet reach, at
        // [`LEAN_RATE`]; they hold the lean, never past the equilibrium, while it asks near their edge, past
        // [`LEAN_FROM`] of their reach, and come back upright once it asks within (§376).
        let reach = det::max(high + side, side - low);
        let lean = self.support.lean;
        let goal = if asked < low - side || asked > high + side {
            shift
        } else if asked.abs() < LEAN_FROM * reach {
            0.0
        } else {
            det::clamp(lean, det::min(shift, 0.0), det::max(shift, 0.0))
        };
        let most = LEAN_RATE * dt;
        self.support.lean = lean + det::clamp(goal - lean, -most, most);
        let span = left - right;
        let w_left = if span.abs() > 1e-6 { det::clamp((p - right) / span, 0.0, 1.0) } else { 0.5 };
        let past = p - det::clamp(p, low, high);
        let offsets = [if w_left >= 1.0 { past } else { 0.0 }, if w_left <= 0.0 { past } else { 0.0 }];
        ([w_left, 1.0 - w_left], offsets)
    }

    /// The sideways lean on an accelerating support (§376): the legs tilt together about the heading, a
    /// parallelogram under a level pelvis, the hips abducting one way and the ankles rolling back so the feet stay
    /// flat, to carry the centre of mass across by the lean the sideways law keeps ([`Self::across_feet`]). Facing along the
    /// acceleration the ankles' pitch leans the whole body; across it, the closed chain through both feet holds the
    /// body upright, and the weight's share alone reaches only to the outer foot's edge, short of the 0.2 m that
    /// 2 m/s² asks at a 0.97 m centre of mass. The angle about the joints' forward axis, rad.
    pub(crate) fn lean_across(&self) -> f64 {
        let lever = self.lean_lever();
        if lever <= 0.0 {
            return 0.0;
        }
        // The pelvis, `L` above the ankles, moves `−L sin φ` across (`ŷ × heading`) for a turn φ about the heading.
        -det::asin(det::clamp(self.support.lean / lever, -LEAN_MOST, LEAN_MOST))
    }

    /// How far the centre of mass moves across for the legs' tilt's sine: each segment above the hips moves the
    /// hips' height over the ankles, each leg segment its own centre's height, the feet not at all; weighted by mass.
    fn lean_lever(&self) -> f64 {
        let l = &self.layout;
        let (Some(hip), Some(ankle)) = (l.joint(Joint::HipLeft), l.joint(Joint::AnkleLeft)) else { return 0.0 };
        let top = hip.anchor.y - ankle.anchor.y;
        let (mut sum, mut mass) = (0.0, 0.0);
        for s in &l.segments {
            let m = s.mass.value();
            mass += m;
            if !s.segment.is_foot() {
                sum += m * det::clamp(s.centre.y - ankle.anchor.y, 0.0, top);
            }
        }
        if mass > 0.0 { sum / mass } else { 0.0 }
    }

    /// The hip strategy (§2.1, Pratt et al. 2006's flywheel): once the capture point leaves the soles' reach, the
    /// hips flex toward it (the trunk pikes over a forward push, arches back from a backward one) by [`PIKE`] for
    /// [`PIKE_TIME`], then return to rest over as long again before they may pike again. The drives' strength
    /// clamps the hips' torque, so the pike is §2.1's bang-bang flywheel. On a support that pulls away it is [`PULLED`]'s.
    /// The flexion angle this step, rad.
    fn pike(&mut self, xi: f64, heel: f64, toe: f64, step: f64) -> f64 {
        let (far, time) = if self.is_pulled() { PULLED } else { (PIKE, PIKE_TIME) };
        let (sign, left) = self.pike;
        if left > 0.0 {
            self.pike = (sign, left - step);
            return if left > time { sign * far.to_radians() } else { 0.0 };
        }
        let out = if xi > toe {
            1.0
        } else if xi < heel {
            -1.0
        } else {
            0.0
        };
        if out == 0.0 {
            return 0.0;
        }
        self.pike = (out, 2.0 * time - step);
        out * far.to_radians()
    }

    /// How far past the soles' reach the capture point goes before they step: the hips' margin, and with a tool in the hands [`STEADIED`] times that, for
    /// what stands in the ground, or drags on it, steadies whoever holds it.
    pub(crate) fn margin(&self, world: &World) -> f64 {
        let margin = Stance::of(&self.layout).hip_margin();
        if self.at_work(world) { STEADIED * margin } else { margin }
    }

    /// Whether, on a support that keeps still and with no hand to anything, the capture point has gone past the outer foot's reach to the
    /// side, from where only a step to that side stops it (§1221).
    fn topples_aside(&self, world: &World, heading: DVec3) -> bool {
        let (Some(mid), Some(l), Some(r)) =
            (self.ankles(world), self.ankle(world, Joint::AnkleLeft), self.ankle(world, Joint::AnkleRight))
        else {
            return false;
        };
        // The support's own: with a wind's lean in it nobody in any wind took a step to the side (§1593).
        if self.support.own.length() > STILL || self.brace_across.abs() > 0.0 {
            return false;
        }
        let across = DVec3::Y.cross(heading);
        let (com, vel) = self.centre_above_ankles(world);
        let omega = kn_person_balance::lipm::omega(self.gravity(world), com.y - mid.y);
        let leans = self.support.feed / (omega * omega);
        let out = (com - mid + (vel - self.support.velocity) / omega - leans).dot(across);
        let side = SIDE_REACH * Stance::of(&self.layout).sole_width.value();
        let (l, r) = ((l - mid).dot(across), (r - mid).dot(across));
        out > det::max(l, r) + side || out < det::min(l, r) - side
    }

    /// How far behind and ahead of the ankles' midpoint, along `heading`, the soles' functional reach goes: the
    /// nearer of the two feet each way.
    pub(crate) fn reach_along(&self, world: &World, heading: DVec3) -> (f64, f64) {
        let [l, r] = self.reaches(world, heading);
        let (heel, toe) = match (l, r) {
            (Some(l), Some(r)) => (det::max(l.0, r.0), det::min(l.1, r.1)),
            (one, other) => one.or(other).unwrap_or_default(),
        };
        if heel <= toe { (heel, toe) } else { (0.0, 0.0) }
    }

    /// The same for the farther of the two feet each way: past it the ankles hold the body no more, whichever foot carries it.
    fn reach_of_both(&self, world: &World, heading: DVec3) -> Option<(f64, f64)> {
        let [l, r] = self.reaches(world, heading);
        l.zip(r).map(|(l, r)| (det::min(l.0, r.0), det::max(l.1, r.1)))
    }

    /// How far behind and ahead of the ankles' midpoint, along `heading`, each foot's sole reaches.
    fn reaches(&self, world: &World, heading: DVec3) -> [Option<(f64, f64)>; 2] {
        let reach = Stance::of(&self.layout).foot;
        let mid = self.ankles(world).unwrap_or(DVec3::ZERO);
        [(Segment::FootLeft, Joint::AnkleLeft), (Segment::FootRight, Joint::AnkleRight)].map(|(foot, ankle)| {
            let forward = world.pose(self.body(foot)?)?.rotation * DVec3::X;
            let ankle = self.ankle(world, ankle)?;
            let along = |d: f64| (ankle + forward * d - mid).dot(heading);
            Some((along(-reach.behind.value()), along(reach.ahead.value())))
        })
    }

    /// The ankle `joint`'s centre, world.
    #[must_use]
    pub fn ankle(&self, world: &World, joint: Joint) -> Option<DVec3> {
        let place = self.layout.joint(joint)?;
        let shank = world.pose(self.body(joint.parent())?)?;
        let standing = self.layout.segment(joint.parent())?;
        Some(shank.position + shank.rotation * (standing.rotation.inverse() * (place.anchor - standing.centre)))
    }

    /// The torque the `foot`'s sole can carry about its ankle bearing `share` of the weight: the weight's part
    /// along the sole's normal times the reach to the heel (toes up), to the toe (toes down) and to the side.
    #[must_use]
    pub fn sole_support(&self, world: &World, foot: Segment, stance: &Stance, share: f64) -> Option<[f64; 3]> {
        let pose = world.pose(self.body(foot)?)?;
        let along = det::max((pose.rotation * DVec3::Y).y, 0.0);
        let load = share * stance.mass.value() * self.gravity(world) * along;
        let reach = stance.foot;
        Some([load * reach.behind.value(), load * reach.ahead.value(), load * 0.5 * 0.8 * stance.sole_width.value()])
    }

    /// The pelvis's position, world.
    #[must_use]
    pub fn pelvis(&self, world: &World) -> Option<DVec3> {
        self.body(Segment::Pelvis).and_then(|b| world.pose(b)).map(|p| p.position)
    }

    /// The ankles' midpoint, world.
    #[must_use]
    pub fn ankles(&self, world: &World) -> Option<DVec3> {
        Some((self.ankle(world, Joint::AnkleLeft)? + self.ankle(world, Joint::AnkleRight)?) * 0.5)
    }
}
