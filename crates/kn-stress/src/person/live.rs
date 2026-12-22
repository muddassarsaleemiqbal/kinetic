//! Three workers who each take hold of a machine whose insulation has failed to its steel casing (`person-physiology-camera.md` §1.3, decisions §898).
//!
//! All three are on one 230 V supply behind a 16 A type B miniature breaker each. The first machine's earth wire is sound, so the fault itself trips its
//! breaker before anyone comes near. The other two's is broken, and the fault waits: the second has a 30 mA residual-current device before it, the third
//! has none. The person closes that circuit through the hand, the body, the boots and the floor, as a part of the network; what trips, and whether the
//! hand comes off, is what the current does.

use kn_couple_person::Person;
use kn_couple_person::live::LiveHand;
use kn_math::{Complex, DQuat, DVec3};
use kn_net::ac::{Breaker, Line, ResidualCurrentDevice, Source, Touch};
use kn_net::protection::{Curve, Residual};
use kn_net::{Domain, Handle, Network, Node};
use kn_person::balance::fall::GOOD;
use kn_person::body::skeleton::Side;
use kn_person::body::{Build, Layout};
use kn_person::interact::reach::Grip;
use kn_physics::{BodyDesc, BodyId, Material, Pose, Shape, World};
use kn_units::{Amps, Henries, Ohms, Radians, RadiansPerSecond, Seconds, Volts};

use super::walker::SiteError;
use crate::rig::cylinder;

/// The mains, V and rad/s.
const MAINS: f64 = 230.0;
const OMEGA: f64 = 100.0 * core::f64::consts::PI;
/// The wire out to each machine, its earth wire back where it is whole, and the failed insulation, Ω (estimates: 40 m of 2.5 mm² copper, and a wire that has
/// chafed through onto the steel).
const WIRE: f64 = 0.4;
const CHAFED: f64 = 0.5;
/// The boots and the damp concrete they stand on, Ω (an estimate: IEC 60364-4-41 reckons with 1,000 for a floor that conducts).
const FLOOR: f64 = 1_000.0;
/// What each machine draws, Ω: a 2 kW heater's.
const HEATER: f64 = MAINS * MAINS / 2_000.0;
/// The casing, m; how far its handle is ahead of the ankles, how far its face is behind the handle (room for the fingers), and the height, the length and
/// the radius of the handle.
const CASING: DVec3 = DVec3::new(0.6, 1.3, 0.7);
const AHEAD: f64 = 0.40;
const BEHIND: f64 = 0.12;
const HANDLE: f64 = 1.05;
const BAR: [f64; 2] = [0.2, 0.012];
/// When the first reaches out, s, how much later each next one, and how near a hand closes, m; the trunk's lean at most, rad; and a grasp's cap, N.
const FIRST: f64 = 1.0;
const NEXT: f64 = 1.0;
const CLOSES: f64 = 0.03;
const LEAN: f64 = 0.3;
const GRASP: f64 = 100.0;
/// How far a pelvis may be from over the ankles, m, and how low against its standing height, before that is a fall.
const OVER: f64 = 0.2;
const LOW: f64 = 0.6;

/// How a machine is protected.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Guarded {
    /// Its earth wire is whole.
    Earthed,
    /// Its earth wire is broken, and there is a residual-current device.
    Residual,
    /// Its earth wire is broken, and there is none.
    Bare,
}

/// A worker's part of the network.
#[derive(Clone, Copy, Debug)]
struct Circuit {
    breaker: Handle<Breaker>,
    residual: Option<Handle<ResidualCurrentDevice>>,
    touch: Handle<Touch>,
}

/// A worker before a machine.
#[derive(serde::Serialize, serde::Deserialize)]
struct Stand {
    guarded: Guarded,
    person: Person,
    handle: BodyId,
    grip: DVec3,
    hand: LiveHand,
    standing: f64,
    most: f64,
}

/// What a worker's instruments show.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shocked {
    /// How the machine is protected.
    pub guarded: Guarded,
    /// The casing's voltage to earth, V.
    pub casing: f64,
    /// The current through them now and at the most, mA.
    pub current: [f64; 2],
    /// Whether the hand is on the casing, held shut by the current, and drawn away burnt.
    pub hand: [bool; 3],
    /// The share they have had of what stops one heart in two hundred, and whether theirs has.
    pub heart: (f64, bool),
    /// Whether the supply to the machine is still on.
    pub on: bool,
    /// Whether they have fallen, to the ground or against the machine.
    pub fallen: bool,
}

/// The three.
pub struct Live {
    net: Network<Complex>,
    circuits: Vec<Circuit>,
    stands: Vec<Stand>,
    time: f64,
}

/// [`Live`]'s save: its mains, and its people.
pub type Saved = (Vec<u8>, Vec<u8>);

/// `ohms` from `a` to `b`.
fn wire(net: &mut Network<Complex>, a: Node, b: Node, ohms: f64) {
    net.add(Line::new(&[a], &[b], Ohms::new(ohms), Henries::new(0.0)));
}

/// The supply and a circuit for each of `guards`, its casing's node the third.
fn circuits(guards: &[Guarded]) -> (Network<Complex>, Vec<(Circuit, Node)>) {
    let mut net = Network::<Complex>::default();
    net.set_frequency(RadiansPerSecond::new(OMEGA));
    let three = |net: &mut Network<Complex>| [(); 3].map(|()| net.node(Domain::Electric));
    let [a, b, c] = three(&mut net);
    let star = Node::REFERENCE;
    net.add(Source::balanced([a, b, c, star], Volts::new(MAINS), 0.0, Ohms::new(0.05), Henries::new(0.0)));
    let made = guards.iter().map(|&guarded| {
        let [phase, spare, other] = three(&mut net);
        let rating = Amps::new(16.0);
        let breaker = net.add(Breaker::miniature([a, b, c, phase, spare, other], rating, Curve::B));
        let mut fed = [phase, star];
        let residual = (guarded == Guarded::Residual).then(|| {
            let after = [net.node(Domain::Electric), net.node(Domain::Electric)];
            let device = ResidualCurrentDevice::new(&fed, &after, Residual::general(Amps::new(0.030)));
            fed = after;
            net.add(device)
        });
        let ([feed, neutral], live) = (fed, net.node(Domain::Electric));
        wire(&mut net, feed, live, WIRE);
        wire(&mut net, live, neutral, HEATER);
        let casing = net.node(Domain::Electric);
        wire(&mut net, live, casing, CHAFED);
        if guarded == Guarded::Earthed {
            wire(&mut net, casing, star, WIRE);
        }
        let touch = net.add(Touch::new([casing, star], Ohms::new(FLOOR)));
        (Circuit { breaker, residual, touch }, casing)
    });
    let made = made.collect();
    (net, made)
}

impl Live {
    /// The three on level concrete round `at`, 2.5 m apart, in collision groups from `group`.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub fn new(world: &mut World, at: DVec3, mut group: impl FnMut() -> u32) -> Result<Self, SiteError> {
        let guards = [Guarded::Earthed, Guarded::Residual, Guarded::Bare];
        let (net, circuits) = circuits(&guards);
        let mut stands = Vec::new();
        for (n, &guarded) in (0_u32..).zip(&guards) {
            let foot = at + DVec3::Z * (2.5 * (f64::from(n) - 1.0));
            let layout = Layout::standing(Build::REFERENCE);
            let group = group();
            let person = Person::spawn(world, layout, Pose::at(foot), DVec3::Y, group).map_err(|_| SiteError)?;
            let ankles = person.ankles(world).ok_or(SiteError)?;
            let shoulder = 0.18;
            let grip = DVec3::new(ankles.x + AHEAD, foot.y + HANDLE, foot.z + shoulder);
            let place = DVec3::new(grip.x + BEHIND + 0.5 * CASING.x, foot.y + 0.5 * CASING.y, foot.z);
            let mut fixed = |shape: Shape, pose: Pose| {
                world.add_body(&BodyDesc::fixed(shape, Material::STEEL, pose)).map_err(|_| SiteError)
            };
            fixed(Shape::cuboid(CASING), Pose::at(place))?;
            let across = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
            let handle = fixed(cylinder(BAR[1], BAR[0]), Pose::new(grip, across))?;
            // The fingers close round it, which boxes for hands cannot.
            world.set_group(handle, group);
            let standing = person.pelvis(world).ok_or(SiteError)?.y - ankles.y;
            stands.push(Stand { guarded, person, handle, grip, hand: LiveHand::default(), standing, most: 0.0 });
        }
        let circuits = circuits.into_iter().map(|(c, _)| c).collect();
        Ok(Self { net, circuits, stands, time: 0.0 })
    }

    /// The people.
    pub fn people(&self) -> impl Iterator<Item = &Person> {
        self.stands.iter().map(|s| &s.person)
    }

    /// Their instruments.
    #[must_use]
    pub fn read(&self, world: &World) -> Vec<Shocked> {
        let each = self.stands.iter().zip(&self.circuits).map(|(s, c)| {
            let touch = self.net.get(c.touch);
            let node = touch.and_then(|t| kn_net::Element::terminals(t).first().copied());
            let shock = s.hand.shock();
            Shocked {
                guarded: s.guarded,
                casing: node.map_or(0.0, |n| self.net.potential(n).abs()),
                current: [touch.map_or(0.0, |t| 1e3 * t.current().value()), 1e3 * s.most],
                hand: [s.hand.on(), s.hand.on() && shock.held(), s.hand.burnt()],
                heart: (shock.dose(), shock.stopped()),
                on: self.net.get(c.breaker).is_some_and(Breaker::closed)
                    && c.residual.is_none_or(|r| self.net.get(r).is_some_and(ResidualCurrentDevice::closed)),
                fallen: s.fallen(world),
            }
        });
        each.collect()
    }

    /// Throws the main switch: every breaker opened, by somebody who has the sense to.
    pub fn switch_off(&mut self) {
        for c in &self.circuits {
            if let Some(b) = self.net.get_mut(c.breaker) {
                b.open();
            }
        }
    }

    /// Before the world's step of `h` s: the mains, the hands, and each body's drives.
    pub fn control(&mut self, world: &mut World) {
        let h = world.settings().step;
        for (s, c) in self.stands.iter().zip(&self.circuits) {
            if let Some(t) = self.net.get_mut(c.touch) {
                t.touching = s.hand.on();
            }
        }
        let _ = self.net.step(h);
        let mut from = FIRST;
        for (s, c) in self.stands.iter_mut().zip(&self.circuits) {
            let current = self.net.get(c.touch).map_or(Amps::new(0.0), Touch::current);
            s.most = s.most.max(current.value());
            s.control(world, current, h, self.time >= from);
            from += NEXT;
        }
        self.time += h.value();
    }

    /// Their save: the mains, and the people with their hands.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Saved, String> {
        let net = self.net.save().map_err(|e| format!("saving the live machines' mains: {e}"))?;
        Ok((net, crate::save::part::write(&(&self.stands, self.time), "the shocked")?))
    }

    /// Reads [`Live::save`]'s bytes back.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save.
    pub fn load((net, stands): &Saved) -> Result<Self, String> {
        let (stands, time): (Vec<Stand>, f64) = crate::save::part::read(stands, "the shocked")?;
        let guards: Vec<Guarded> = stands.iter().map(|s| s.guarded).collect();
        let (mut own, circuits) = circuits(&guards);
        own.load(net).map_err(|e| format!("reading the live machines' mains: {e}"))?;
        Ok(Self { net: own, circuits: circuits.into_iter().map(|(c, _)| c).collect(), stands, time })
    }
}

impl Stand {
    /// Whether the body is no longer over its feet.
    fn fallen(&self, world: &World) -> bool {
        let (Some(pelvis), Some(ankles)) = (self.person.pelvis(world), self.person.ankles(world)) else { return true };
        let off = pelvis - ankles;
        off.with_y(0.0).length() > OVER || off.y < LOW * self.standing
    }

    /// One worker's step of `h` with `current` through them; `reaches` for the handle, unless it has burnt them.
    fn control(&mut self, world: &mut World, current: Amps, h: Seconds, reaches: bool) {
        self.hand.step(world, current, h);
        if self.hand.shock().stopped() && !self.person.is_out() {
            self.person.put_out(GOOD);
        }
        let mut posture = self.person.balance_posture(world, DVec3::X);
        if reaches && !self.hand.burnt() && !self.person.is_out() {
            let hand = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
            let grip = Grip { point: self.grip, hand };
            let _ = self.person.free_reach_posture(world, Side::Right, &grip, Radians::new(LEAN), &mut posture);
            let miss = self.person.grip_point(world, Side::Right).map_or(f64::INFINITY, |p| (p - self.grip).length());
            if miss < CLOSES
                && !self.hand.on()
                && let Ok(grasp) = self.person.grasp(world, Side::Right, self.handle, self.grip, [GRASP; 3])
            {
                self.hand.takes(grasp);
            }
        }
        self.person.hold(world, &posture);
    }
}

#[cfg(test)]
mod tests {
    use crate::person::PersonBench;

    /// The first machine's breaker is open before anyone touches it. At the second, 226 V through 1,000 Ω of floor and a dry body of some 1,240 at its share
    /// of the voltage is 101 mA: the device opens within its 40 ms, the hand comes off, and the heart has had a hundredth of what stops one. At the third
    /// nothing opens: the hand is held shut, and at `−5 ln(1 − (0.165/0.101)²/5)` = 3.8 s the heart stops and they fall against the machine, still holding on, until the supply is
    /// switched off.
    #[test]
    fn a_residual_current_device_is_what_saves_them() {
        let mut site = PersonBench::Shock.build(false).unwrap();
        let read = |site: &crate::person::Site| site.live().unwrap().read(site.world());
        let (mut held, mut stops) = (None, None);
        for frame in 0..60 * 10 {
            let _ = site.frame();
            let t = f64::from(frame) / 60.0;
            let r = read(&site);
            held = held.or(r[2].hand[1].then_some(t));
            stops = stops.or(r[2].heart.1.then_some(t));
        }
        let r = read(&site);
        println!("held at {held:?}, stopped at {stops:?}: {r:.3?}");
        assert!(!r[0].on && r[0].current[1] < 0.1 && !r[0].fallen);
        assert!(
            !r[1].on && (95.0..120.0).contains(&r[1].current[1]) && r[1].hand[2] && r[1].heart.0 < 0.03 && !r[1].fallen
        );
        assert!(r[2].on && r[2].hand[1] && r[2].fallen);
        assert!((stops.unwrap() - held.unwrap() - 3.83).abs() < 0.1);
        site.switch_off();
        for _ in 0..60 {
            let _ = site.frame();
        }
        assert!(!read(&site)[2].hand[0] && read(&site)[2].current[0] < 1e-3);
    }
}
