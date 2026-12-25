//! Falling and lying still in the world (§4.1, §4.2): `kn-person-balance`'s [`Fall`] machine fed from the bodies,
//! and the braced posture it asks for.
//!
//! Each step the person's state is sensed from the bodies ([`Person::sense`]) and the machine moves on. The body's
//! kinetic energy is read over the ground it bears on, so a person lying on a moving deck lies still on it; a knock
//! and the vertical speeds stay in the world (`docs/decisions.md` §377). Standing, the
//! balance law ([`Person::standing_posture`]) is in charge, and a drop's landing ([`crate::land`]) from the moment
//! the feet leave the ground until the body stands straight again. Falling and lying, every drive keeps the machine's share
//! of its standing stiffness (15 %) at its damping ratio (0.7), and the protective reflex reaches both arms down and
//! ahead along the fall, 45° below the horizontal, so the hands meet the ground first (Hsiao & Robinovitch 1998), while the neck
//! keeps its strength and holds the head up off the ground (§911).
//! Once the body lies still the machine goes on to get up: face down, the push-up onto hands and feet
//! ([`crate::getup`]), then a foot stepped up under the chest and the body carried up over it ([`crate::lunge`]); face up,
//! first the roll onto the front ([`crate::roll`]).

use kn_math::{DMat3, DQuat, DVec3, det};
use kn_person_balance::fall::{Fall, Mode, Sense, Stage, State};
use kn_person_balance::lipm::{G, Stance};
use kn_person_body::{Joint, Segment};
use kn_physics::{BodyId, World};

use crate::hold::Posture;
use crate::leg::Leg;
use crate::rig::Person;
use crate::slope::Slope;
use crate::step::Gait;
use crate::walk::turn::between;
use crate::water::AFLOAT;

/// How far from the way asked a person may face and still balance about it, rad (estimate, §711): a fall's twist.
const FACES: f64 = 0.35;

/// The arms' share of the stiffness they hang the body on a rung by, while they reach out to catch it: at 0.15 a head
/// met the floor in one backward fall in five and at 0.4 the arms folded under the body (trials, §911).
const ARMS: f64 = 0.25;
/// How fast a body already on the ground still sinks when it has a fall to catch, m/s (§955): slower, it is down, and
/// the arms stop reaching. Reaching on toward wherever it slid, they kept it rolling along the floor at 1.4 m/s for
/// good.
const SINKS: f64 = 0.1;
/// How far a neck bends to keep the head off the ground, rad: 50°, inside its range forward and back (the reflex is
/// what spares most people's heads in a fall: Hsiao & Robinovitch 1998).
const NECK: f64 = 50.0 * core::f64::consts::PI / 180.0;

/// What the senses keep from one step to the next.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Senses {
    /// The centre of mass's velocity last step.
    velocity: Option<DVec3>,
    /// The centre of mass's height when the last contact was lost.
    lost_at: Option<f64>,
    /// The downward speed while off the ground, for the landing's impact.
    falling: f64,
    /// The ground's height and the centre of mass's height over it, standing.
    standing: Option<(f64, f64)>,
    /// The ground the body lies on, or came up from (§1308).
    pub(crate) lies: Option<Slope>,
}

impl Senses {
    /// Takes the ground they stood or lie on along as it has moved, `up` higher, m.
    pub(crate) fn go_along(&mut self, by: impl Fn(DVec3) -> DVec3, up: f64) {
        self.standing = self.standing.map(|(ground, tall)| (ground + up, tall));
        self.lies = self.lies.map(|s| s.moved(by));
    }

    /// Forgets the last step's: after a gait that did not sense it.
    pub(crate) fn forget(&mut self) {
        (self.velocity, self.lost_at, self.falling) = (None, None, 0.0);
    }
}

impl Person {
    /// The posture that keeps the person up, or braces their fall: [`Person::standing_posture`] while the machine
    /// stands, the braced posture once it falls. Moves the machine on by one step of the world. `heading` is a
    /// horizontal unit vector, world.
    #[must_use]
    pub fn balance_posture(&mut self, world: &World, heading: DVec3) -> Posture {
        self.at_one_look(world, |person| person.balances(world, heading))
    }

    fn balances(&mut self, world: &World, heading: DVec3) -> Posture {
        self.read_blows(world);
        self.goes_along(world);
        if let Some(posture) = self.hanging(world) {
            return posture;
        }
        if let Some(posture) = self.climbing_over(world, heading) {
            return posture;
        }
        if let Some(posture) = self.swimming(world, (heading, 0.0), None) {
            self.leap = None;
            return posture;
        }
        if self.is_steadying() {
            return self.standing_posture(world, self.facing());
        }
        // Crouched they come up before they turn on the spot.
        let turns = between(self.facing(), crate::step::flat(heading).normalize_or(DVec3::X)).abs() > FACES;
        if turns
            && self.crouched_by().value() > 0.0
            && self.fall.state() == State::Standing
            && let Some(posture) = self.crouching(world, self.facing(), 0.0)
        {
            return posture;
        }
        let heading = self.faced(world, heading);
        let sense = self.sense(world, heading);
        let mode = self.fall.step(&sense);
        self.fall_mode = mode;
        // A jump they fell out of is over.
        if !matches!(mode.state, State::Standing | State::Airborne | State::Landing) {
            self.leap = None;
        }
        if let Some(posture) = self.landing_posture(world, heading, mode.state) {
            return posture;
        }
        // A roll that has not brought them onto their front, nor the pushing after it, is begun again.
        if mode.state == State::GettingUp(Stage::Roll) {
            self.roll = self.roll.filter(|r| !r.failed()).map(|r| r.waits(world.settings().step.value()));
        }
        match mode.state {
            State::Standing | State::Airborne | State::Landing => match self
                .leaping(world, heading)
                .or_else(|| self.landing_posture(world, heading, mode.state))
                .or_else(|| self.crouching(world, heading, f64::INFINITY))
            {
                Some(posture) => posture,
                None => self.standing_posture(world, heading),
            },
            State::Falling | State::Lying { .. } => {
                self.gait = Gait::Standing;
                (self.getup, self.roll) = (None, None);
                self.braced(world, &mode)
            }
            // Face up, the roll onto the front, gone through whole before the push-up (`crate::roll`).
            State::GettingUp(Stage::Roll | Stage::PushUp)
                if self.roll.map_or(mode.state == State::GettingUp(Stage::Roll), |r| !r.over()) =>
            {
                self.gait = Gait::Standing;
                self.getup = None;
                self.rolling(world)
            }
            // On hands and feet, a foot steps up under the chest and the body comes up over it (`crate::lunge`).
            State::GettingUp(Stage::Rise) => {
                if !matches!(self.gait, Gait::Lunging(_)) {
                    self.support.velocity = self.borne_along(world);
                    match self.rising(world, heading) {
                        Some(lunge) => self.gait = Gait::Lunging(lunge),
                        None => return self.braced(world, &mode),
                    }
                }
                self.getup = None;
                self.standing_posture(world, heading)
            }
            // Face down, the push-up (`crate::getup`).
            State::GettingUp(_) => {
                self.gait = Gait::Standing;
                let (ahead, left) = self.lying_frame(world);
                // A body that rolled over, or fell twisted, lies another way than it stood: it gets up that way.
                if self.getup.is_none_or(|t| t < crate::getup::PLACING) {
                    self.face(between(self.facing(), ahead));
                }
                // A push that brings them up no farther is begun again, the hands placed anew, as is a roll.
                let t = self.getup.filter(|t| !(mode.stuck && *t > crate::getup::PUSHED));
                let t = t.map_or(0.0, |t| self.push_up_time(world, t, ahead, left));
                self.getup = Some(t);
                self.pushing_up(world, t, ahead, left)
            }
        }
    }

    /// The heading to balance about: `asked`, or, got up facing another way ([`FACES`]), the way the person faces,
    /// turning on the spot toward `asked` once they stand (§711).
    fn faced(&mut self, world: &World, asked: DVec3) -> DVec3 {
        let toward = crate::step::flat(asked).normalize_or(DVec3::X);
        let down = matches!(self.fall.state(), State::GettingUp(_));
        if !down && between(self.facing(), toward).abs() <= FACES && !self.is_turning() {
            return asked;
        }
        let level = self.ground_height(world, 0);
        let turning = self.fall.state() == State::Standing;
        let turned = if turning { self.stand_facing(world, toward, None, &|_: f64, _: f64| level) } else { None };
        turned.unwrap_or_else(|| self.facing())
    }

    /// The fall machine's state.
    #[must_use]
    pub fn fall_state(&self) -> State {
        self.fall.state()
    }

    /// What the machine reads this step, from the bodies.
    pub(crate) fn sense(&mut self, world: &World, heading: DVec3) -> Sense {
        let (com, v) = self.centre_of_mass(world);
        let dt = world.settings().step.value();
        let feet = [0, 1].map(|s| self.ground_under(world, Leg::of(s).foot).is_some());
        let hands = [Segment::HandLeft, Segment::HandRight].map(|h| self.touches_ground(world, h));
        let touching = feet.iter().chain(&hands).any(|t| *t);
        let first = self.senses.standing.is_none().then(|| {
            let g = det::min(self.ground_height(world, 0), self.ground_height(world, 1));
            // The body's own standing height, not its height now: it may be down when it is first read.
            (g, self.layout.centre_of_mass().y)
        });
        // The level under the body is read again where it stands on both feet, and where it lies.
        let level = match self.fall.state() {
            State::Standing if feet.iter().all(|f| *f) && self.walk.is_none() && !self.is_lunging() => {
                Some(det::min(self.ground_height(world, 0), self.ground_height(world, 1)))
            }
            State::Lying { .. } => {
                self.senses.lies = self.bears_on(world).or(self.senses.lies);
                self.senses.lies.map(|s| s.height(com))
            }
            // Getting up it may slide, or turn, down a slope.
            State::GettingUp(_) => self.senses.lies.map(|s| s.height(com)),
            _ => None,
        };
        let (ground, standing) = *self.senses.standing.get_or_insert(first.unwrap_or_default());
        let ground = level.unwrap_or(ground);
        self.senses.standing = Some((ground, standing));
        let knock = self.senses.velocity.map_or(0.0, |last| (v - last - world.settings().gravity * dt).length());
        self.senses.velocity = Some(v);
        let landed = self.senses.lost_at.is_some() && touching;
        let impact = if landed { self.senses.falling } else { 0.0 };
        if touching {
            self.senses.lost_at = None;
        } else if self.senses.lost_at.is_none() {
            self.senses.lost_at = Some(com.y);
        }
        self.senses.falling = det::max(-v.y, 0.0);
        let stance = Stance::of(&self.layout);
        let (xi, _) = self.whole_capture(world, ground);
        let escape = [Joint::AnkleLeft, Joint::AnkleRight]
            .iter()
            .filter_map(|j| self.ankle(world, *j))
            .map(|a| {
                let to = xi - crate::step::flat(a);
                (to - to.clamp_length_max(stance.longest_step.value())).length()
            })
            .fold(f64::INFINITY, det::min);
        let spin = self.tumble(world).length();
        let (heel, toe) = self.reach_along(world, heading);
        let mid = self.ankles(world).unwrap_or(com);
        let along = (xi - crate::step::flat(mid)).dot(heading);
        Sense {
            held_down: self.held_down(),
            touching,
            escape: if escape.is_finite() { escape } else { 0.0 },
            drop: self.senses.lost_at.map_or(0.0, |h| det::max(h - com.y, 0.0)),
            down_speed: det::max(-v.y, 0.0),
            impact_speed: impact,
            knock,
            spin,
            kinetic: self.kinetic_per_kg_on(world, self.bearing(world)),
            afloat: self.gravity(world) < AFLOAT * G,
            facing_up: self.facing_up(world),
            height: if standing > 0.0 { (com.y - ground) / standing } else { 1.0 },
            captured: feet.iter().all(|f| *f) && along >= heel && along <= toe,
            crouched: self.crouched(world),
        }
    }

    /// The whole body's rate of turn about its centre of mass, world, rad/s: its angular momentum about the centre
    /// over its inertia there, `ω = I⁻¹ L`. §4.1's tumble is the body's; a push at the pelvis whips the torso back
    /// against its own joint at 7 rad/s under 80 N·s while the body as a whole turns at a fraction of that.
    #[must_use]
    pub fn tumble(&self, world: &World) -> DVec3 {
        let (c, vc) = self.centre_of_mass(world);
        let (mut l, mut inertia) = (DVec3::ZERO, DMat3::ZERO);
        for (s, &b) in self.layout.segments.iter().zip(&self.bodies) {
            let (Some(p), Some((v, w))) = (world.pose(b), world.velocity(b)) else { continue };
            let m = s.mass.value();
            let r = DMat3::from_quat(p.rotation);
            let [a, b2, c2] = s.inertia.map(|x| x.value());
            let own = r * DMat3::from_diagonal(DVec3::new(a, b2, c2)) * r.transpose();
            let d = p.position - c;
            // The parallel axis: m (|d|² 1 − d dᵀ).
            let shift = DMat3::from_diagonal(DVec3::splat(d.length_squared())) - outer(d, d);
            inertia += own + shift * m;
            l += d.cross(v - vc) * m + own * w;
        }
        if inertia.determinant().abs() > 1e-12 { inertia.inverse() * l } else { DVec3::ZERO }
    }

    /// The body the person bears on hardest, not one of their own: the ground they stand or lie on, whose motion
    /// the senses read the body's own against (§377).
    pub(crate) fn bearing(&self, world: &World) -> Option<BodyId> {
        let mut touches = Vec::new();
        let mut pushes: Vec<(BodyId, f64)> = Vec::new();
        for (_, &b) in self.bodies.iter().enumerate().filter(|(i, _)| self.may_touch(world, *i)) {
            world.touches(b, &mut touches);
            for t in touches.iter().filter(|t| !self.bodies.contains(&t.other)) {
                let push = det::max(t.force.dot(t.normal), 0.0);
                match pushes.iter_mut().find(|(o, _)| *o == t.other) {
                    Some((_, sum)) => *sum += push,
                    None => pushes.push((t.other, push)),
                }
            }
        }
        pushes
            .into_iter()
            .fold(None, |best: Option<(BodyId, f64)>, (b, p)| match best {
                Some((_, q)) if q >= p => best,
                _ => Some((b, p)),
            })
            .map(|(b, _)| b)
    }

    /// The height of the ground the person last stood or came to lie on, world, m.
    pub(crate) fn lies_on(&self) -> f64 {
        self.senses.standing.map_or(0.0, |(ground, _)| ground)
    }

    /// The way the head lies from the hips on the ground plane, and the trunk's left side, world.
    pub(crate) fn lying_frame(&self, world: &World) -> (DVec3, DVec3) {
        let (Some(pose), Some(spawned)) =
            (self.body(Segment::Torso).and_then(|b| world.pose(b)), self.spawned.get(Segment::Torso.index()))
        else {
            return (self.facing(), DVec3::NEG_Z);
        };
        let turn = pose.rotation * spawned.inverse();
        let ahead = crate::step::flat(turn * DVec3::Y).normalize_or(self.facing());
        (ahead, turn * (self.upright * DVec3::NEG_Z))
    }

    /// The trunk's forward axis dotted with up: positive face up.
    pub(crate) fn facing_up(&self, world: &World) -> f64 {
        let (Some(pose), Some(spawned)) =
            (self.body(Segment::Torso).and_then(|b| world.pose(b)), self.spawned.get(Segment::Torso.index()))
        else {
            return 0.0;
        };
        let forward = self.facing();
        (pose.rotation * (spawned.inverse() * forward)).y
    }

    /// The way the person faced at the spawn, horizontal, world: the pelvis's own axis back to front (its local −y, its
    /// x running up the trunk).
    pub(crate) fn facing(&self) -> DVec3 {
        crate::step::flat(self.upright * DVec3::NEG_Y).normalize_or(DVec3::X)
    }

    /// Whether `segment` touches anything that is not the person's own.
    fn touches_ground(&self, world: &World, segment: Segment) -> bool {
        let Some(body) = self.body(segment).filter(|_| self.may_touch(world, segment.index())) else { return false };
        let mut touches = Vec::new();
        world.touches(body, &mut touches);
        touches.iter().any(|t| !self.bodies.contains(&t.other))
    }

    /// Whether the body itself lies on something: its trunk, its head or a thigh, not only its hands, shanks and feet.
    fn is_down(&self, world: &World) -> bool {
        [Segment::Pelvis, Segment::Torso, Segment::HeadNeck, Segment::ThighLeft, Segment::ThighRight]
            .into_iter()
            .any(|s| self.touches_ground(world, s))
    }

    /// The braced posture: every joint held at rest at the machine's stiffness share and damping ratio, the arms
    /// reaching down and ahead along the fall.
    fn braced(&mut self, world: &World, mode: &Mode) -> Posture {
        let mut posture =
            Posture { stiffness: mode.stiffness, damping_ratio: mode.damping_ratio, ..Posture::default() };
        if mode.limp {
            return posture;
        }
        let (_, v) = self.centre_of_mass(world);
        // Down and falling no farther, there is nothing left to catch.
        if v.y > -SINKS && self.is_down(world) {
            return posture;
        }
        let ahead = DVec3::new(v.x, 0.0, v.z).normalize_or(self.facing());
        let reach = (ahead - DVec3::Y).normalize_or(DVec3::NEG_Y);
        posture.neck = Some((1.0, mode.damping_ratio));
        // They reach out as hard as they will have to catch the body.
        (posture.bearing, posture.arms) = ([true; 2], Some((ARMS, mode.damping_ratio)));
        if let Some(offset) = self.head_up(world) {
            posture.set(Joint::Neck, offset);
        }
        for shoulder in [Joint::ShoulderLeft, Joint::ShoulderRight] {
            if let (Some(o), Some(q)) =
                (posture.offsets.get_mut(shoulder.index()), self.arm_toward(world, shoulder, reach))
            {
                *o = q;
            }
        }
        posture
    }

    /// The neck's offset that holds the head up off the ground the body falls to, whichever way it falls: tipped from
    /// the trunk's line toward the vertical as far as a neck bends.
    fn head_up(&self, world: &World) -> Option<DQuat> {
        let torso = world.pose(self.body(Segment::Torso)?)?.rotation;
        let along = torso * (self.spawned.get(Segment::Torso.index())?.inverse() * DVec3::Y);
        let tip = DQuat::from_rotation_arc(along, DVec3::Y);
        let bent = DQuat::IDENTITY.slerp(tip, (NECK / tip.angle_between(DQuat::IDENTITY).max(NECK)).min(1.0));
        Some(torso.inverse() * bent * torso)
    }

    /// The shoulder's offset that points its upper arm along `toward` (world), turned from the way it hung at the
    /// spawn by the shortest arc: the target `R_torso · offset · rest` is that rotation.
    fn arm_toward(&self, world: &World, shoulder: Joint, toward: DVec3) -> Option<DQuat> {
        let torso = world.pose(self.body(shoulder.parent())?)?.rotation;
        let spawned = *self.spawned.get(shoulder.child().index())?;
        let rest = *self.rest.get(shoulder.index())?;
        let want = DQuat::from_rotation_arc(DVec3::NEG_Y, toward) * spawned;
        Some(torso.inverse() * want * rest.inverse())
    }
}

/// `a bᵀ`.
fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}

/// A new fall machine stepped at the world's rate.
pub(crate) fn machine(world: &World) -> Fall {
    let dt = world.settings().step.value();
    let rate = (1_u32..=100_000).find(|n| f64::from(*n) * dt >= 1.0 - 1e-9).unwrap_or(240);
    Fall::new(rate)
}
