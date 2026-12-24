//! One jumps a flat battery: four clamps, in the order that keeps the last one's spark off a battery's vents, and then the starter turns.

use kn_couple_machines::{Clipped, LeadSpec, Leads, PackLink, strikes};
use kn_couple_person::Person;
use kn_couple_person::stoop::AtWork;
use kn_math::{DQuat, DVec3};
use kn_net::dc::Resistor;
use kn_net::{Domain, Handle, Network, Node};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, Material, Pose, Shape, World};
use kn_storage::pack::Pack;
use kn_units::{Kelvin, Ohms, Seconds, Volts};

use super::drawn::{self, LEAD, ToolPart, slung};
use super::glide::Carried;
use super::{fixed, person, rest};
use crate::machines::specs::starting_battery;
use crate::person::walker::SiteError;
use crate::rig::cylinder;
use crate::save::part::{read, write};

/// A clamp: how long and how thick, m, and where the palm is along it.
const LONG: f64 = 0.16;
const THICK: f64 = 0.013;
const PALM: f64 = -0.05;
/// Where the clamps lie, from the ankles' middle, m: x, y, and z by clamp.
const LIE: [f64; 2] = [0.36, 0.94];
const LIES: [f64; 4] = [0.36, -0.36, -0.22, 0.22];
/// The two batteries' posts and the block, m: the flat one's plus, the donor's plus and minus, and the engine's lifting eye.
const POSTS: [DVec3; 4] = [
    DVec3::new(0.60, 0.93, 0.34),
    DVec3::new(0.60, 0.93, -0.40),
    DVec3::new(0.60, 0.93, -0.18),
    DVec3::new(0.62, 0.90, 0.12),
];
/// How far over a post a clamp is brought before it goes down on it, m, and how steeply it points down, rad.
const OVER: f64 = 0.09;
const DOWN: f64 = 0.6;
/// The starter against a cold engine, Ω, and how long it is turned, s; the least that turns it over, V.
const STARTER: f64 = 0.030;
const TURNS: f64 = 3.0;
const LEAST: f64 = 9.0;
/// The flat battery's temperature and the donor's, °C.
const COLD: [f64; 2] = [5.0, 10.0];

/// What the one at the batteries is at.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Clamping {
    /// Taking the clamp of that number.
    Taking(u8),
    /// Carrying it over its post, and down on it.
    Over(u8),
    /// See `Over`.
    On(u8),
    /// All four on.
    Done,
}

/// What the leads do.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Jumped {
    /// What they are at.
    pub clamping: Clamping,
    /// The flat battery's voltage and the donor's, V, and what goes through the leads, A.
    pub volts: [f64; 2],
    /// See `volts`.
    pub amps: f64,
    /// Whether the last clamp sparked.
    pub sparked: bool,
    /// The least the starter stood at while it was turned, V, and whether that turns the engine over.
    pub cranked: f64,
    /// See `cranked`.
    pub turned: bool,
}

/// The batteries, the leads and the starter.
struct Circuit {
    net: Network<f64>,
    packs: [Pack; 2],
    links: [PackLink; 2],
    leads: Leads,
    starter: Handle<Resistor>,
}

impl core::fmt::Debug for Circuit {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Circuit").field("leads", &self.leads).finish_non_exhaustive()
    }
}

/// The one at the batteries.
#[derive(Debug, serde::Serialize, serde::Deserialize)]
pub struct Jumper {
    /// The body.
    pub person: Person,
    clamps: [Carried; 4],
    posts: [Pose; 4],
    /// What they are at.
    pub clamping: Clamping,
    /// The batteries and the leads: a network, which is kept by itself.
    #[serde(skip)]
    circuit: Option<Circuit>,
    bench: BodyId,
    amps: f64,
    volts: [f64; 2],
    sparked: bool,
    since: f64,
    cranked: f64,
    time: f64,
}

impl Circuit {
    /// A battery that has run flat, a good one in another car, and the leads between them, not on yet.
    fn new() -> Option<Self> {
        let mut net = Network::default();
        let [flat, plus, minus] = [(); 3].map(|()| net.node(Domain::Electric));
        let links = [PackLink::new(&mut net, flat, Node::REFERENCE), PackLink::new(&mut net, plus, minus)];
        let air = Kelvin::from_celsius(COLD[0])?;
        let leads = Leads::new(&mut net, [plus, minus], [flat, Node::REFERENCE], air);
        let starter = net.add(Resistor::new(flat, Node::REFERENCE, Ohms::new(OPEN)));
        let mut packs = [starting_battery(COLD[0])?, starting_battery(COLD[1])?];
        let spec = packs[0].spec().clone();
        packs[0].cells_mut().iter_mut().for_each(|c| c.set_state_of_charge(&spec, LEFT));
        Some(Self { net, packs, links, leads, starter })
    }

    /// Its save: the network, the batteries and the leads.
    fn save(&self) -> Result<Vec<u8>, String> {
        let net = self.net.save().map_err(|e| format!("saving the jump leads' circuit: {e}"))?;
        write(&(net, &self.packs, &self.leads), "the jump leads")
    }

    /// Reads [`Self::save`]'s bytes back.
    fn load(bytes: &[u8]) -> Result<Self, String> {
        let mut own = Self::new().ok_or("a battery that cannot be made")?;
        let (net, packs, leads): (Vec<u8>, _, _) = read(bytes, "the jump leads")?;
        own.net.load(&net).map_err(|e| format!("reading the jump leads' circuit: {e}"))?;
        (own.packs, own.leads) = (packs, leads);
        Ok(own)
    }

    /// A step of `h`, the starter turned or not: the flat battery's voltage and the donor's, V, and the leads' amperes.
    fn step(&mut self, starts: bool, h: Seconds) -> ([f64; 2], f64) {
        if let Some(r) = self.net.get_mut(self.starter) {
            r.set_resistance(Ohms::new(if starts { STARTER } else { OPEN }));
        }
        for (link, pack) in self.links.iter().zip(&mut self.packs) {
            link.before(&mut self.net, pack, h);
        }
        let _ = self.net.step(h);
        let mut volts = [0.0; 2];
        for ((link, pack), v) in self.links.iter().zip(&mut self.packs).zip(&mut volts) {
            *v = link.after(&self.net, pack, h).voltage.value();
        }
        self.leads.step(&mut self.net, h);
        (volts, self.leads.current(&self.net).value())
    }
}

impl Jumper {
    /// The one at `at`, facing +x, the two batteries before them and the leads at their hands.
    pub(super) fn new(world: &mut World, at: DVec3, group: u32) -> Result<Self, SiteError> {
        let person = person(world, at, group)?;
        let from = DVec3::new(person.ankles(world).ok_or(SiteError)?.x, at.y, at.z);
        // The two batteries on a bench, and the block between them.
        let bench = fixed(world, DVec3::new(0.4, 0.68, 1.2), from + DVec3::new(0.70, 0.34, 0.0), group)?;
        for z in [0.30, -0.29] {
            fixed(world, DVec3::new(0.18, 0.2, 0.3), from + DVec3::new(0.62, 0.78, z), group)?;
        }
        let ahead = DQuat::from_rotation_z(-DOWN);
        let mut posts = [Pose::IDENTITY; 4];
        let mut clamps = Vec::with_capacity(4);
        let forward = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        for (k, (lies, post)) in LIES.into_iter().zip(POSTS).enumerate() {
            let pose = Pose::at(from + DVec3::new(LIE[0], LIE[1], lies));
            let body = world.add_body(&BodyDesc::dynamic(cylinder(THICK, LONG), Material::STEEL, pose));
            let body = body.map_err(|_| SiteError)?;
            world.set_group(body, group);
            rest(world, pose.position + DVec3::X * 0.055, THICK)?;
            clamps.push(Carried::new(body, (DVec3::X * PALM, forward), lies > 0.0));
            if let Some(b) = posts.get_mut(k) {
                *b = Pose::new(from + post - ahead * DVec3::X * (0.5 * LONG), ahead);
            }
        }
        Ok(Self {
            person,
            clamps: clamps.try_into().map_err(|_| SiteError)?,
            posts,
            clamping: Clamping::Taking(0),
            circuit: Some(Circuit::new().ok_or(SiteError)?),
            bench,
            amps: 0.0,
            volts: [0.0; 2],
            sparked: false,
            since: 0.0,
            cranked: f64::INFINITY,
            time: 0.0,
        })
    }

    /// The circuit's save.
    pub(super) fn save(&self) -> Result<Option<Vec<u8>>, String> {
        self.circuit.as_ref().map(Circuit::save).transpose()
    }

    /// Reads it back.
    pub(super) fn load(&mut self, circuit: Option<&[u8]>) -> Result<(), String> {
        self.circuit = circuit.map(Circuit::load).transpose()?;
        Ok(())
    }

    /// What there is to read.
    #[must_use]
    pub fn read(&self) -> Jumped {
        Jumped {
            clamping: self.clamping,
            volts: self.volts,
            amps: self.amps,
            sparked: self.sparked,
            cranked: self.cranked,
            turned: self.cranked.is_finite() && self.cranked > LEAST,
        }
    }

    /// The two leads, each from clamp to clamp.
    pub(super) fn parts(&self, world: &World) -> Vec<(ToolPart, Shape, Pose)> {
        let [red, other, black, last] = &self.clamps;
        let lead = |part, a: &Carried, b: &Carried| {
            let ends = drawn::on(world, a.tool, -0.5 * LONG).zip(drawn::on(world, b.tool, -0.5 * LONG));
            ends.map_or(Vec::new(), |(a, b)| slung(part, [a, b], DVec3::new(-0.10, -0.16, 0.0), LEAD.value()))
        };
        let mut out = lead(ToolPart::Red, red, other);
        out.extend(lead(ToolPart::Black, black, last));
        out
    }

    pub(super) fn control(&mut self, world: &mut World) {
        let h = world.settings().step;
        self.time += h.value();
        let mut posture = self.person.balance_posture(world, DVec3::X);
        let mut hands = AtWork::default();
        if self.time >= super::STARTS {
            self.clamping = self.clip(world, &mut hands);
        }
        self.person.work(world, &hands, &mut posture);
        let starts = self.clamping == Clamping::Done && self.since > 1.0 && self.since < 1.0 + TURNS;
        if self.clamping == Clamping::Done {
            self.since += h.value();
        }
        if let Some(circuit) = &mut self.circuit {
            (self.volts, self.amps) = circuit.step(starts, h);
        }
        if starts {
            self.cranked = self.cranked.min(self.volts[0]);
        }
        self.person.hold(world, &posture);
    }

    /// The hands' step.
    fn clip(&mut self, world: &mut World, hands: &mut AtWork) -> Clamping {
        let (Clamping::Taking(k) | Clamping::Over(k) | Clamping::On(k)) = self.clamping else { return Clamping::Done };
        let i = usize::from(k);
        let (Some(clamp), Some(&post)) = (self.clamps.get_mut(i), self.posts.get(i)) else { return Clamping::Done };
        let person = &self.person;
        let over = Pose { position: post.position + DVec3::Y * OVER, ..post };
        match self.clamping {
            Clamping::Taking(_) if clamp.take(world, person, hands) => Clamping::Over(k),
            Clamping::Over(_) if clamp.carry(world, (over, DVec3::ZERO), hands) => Clamping::On(k),
            Clamping::On(_) if clamp.carry(world, (post, DVec3::ZERO), hands) => {
                clamp.drop(world);
                // It bites on its post, and holds there.
                if let (Some(on), Some(bench)) = (world.pose(clamp.tool), world.pose(self.bench)) {
                    let mut bite = JointDesc::new(
                        JointKind::Fixed,
                        bench.inverse().transform_point(on.position),
                        DVec3::ZERO,
                        DVec3::X,
                    );
                    (bite.frame_parent, bite.frame_child) = (bench.rotation.inverse() * on.rotation, DQuat::IDENTITY);
                    let _ = world.add_joint(self.bench, clamp.tool, &bite);
                }
                if k < 3 {
                    return Clamping::Taking(k + 1);
                }
                self.sparked = strikes(Volts::new(self.volts[1] - self.volts[0]));
                if let Some(c) = &mut self.circuit {
                    c.leads.clip(&mut c.net, LeadSpec::STOUT, Clipped::Rightly);
                }
                Clamping::Done
            }
            now => now,
        }
    }
}

/// The starter's circuit open, Ω, and what charge the flat battery has left.
const OPEN: f64 = 1e9;
const LEFT: f64 = 0.05;

#[cfg(test)]
mod tests {
    use super::super::tests::{alone, stands};
    use super::*;

    /// All four clamps are on in their order, each on its post within a finger's breadth; the last sparks; and the starter that the flat battery alone would not turn gets some 300 A through the leads and
    /// stays over nine volts.
    #[test]
    fn a_flat_battery_is_jumped() {
        let (mut world, mut jumper) = alone(Jumper::new);
        let mut alone = Circuit::new().unwrap();
        let flat = (0..240).map(|_| alone.step(true, Seconds::new(1.0 / 240.0)).0[0]).fold(f64::INFINITY, f64::min);
        let mut most = 0.0_f64;
        for _ in 0..240 * 24 {
            jumper.control(&mut world);
            world.step();
            most = most.max(jumper.read().amps);
            assert!(stands(&jumper.person, &world));
        }
        let read = jumper.read();
        println!("{read:?}, most {most} A, alone {flat} V");
        assert!(read.clamping == Clamping::Done && read.sparked && read.turned && flat < LEAST, "{read:?} {flat}");
        assert!((250.0..400.0).contains(&most), "{most}");
        for (clamp, post) in jumper.clamps.iter().zip(jumper.posts) {
            let off = (world.pose(clamp.tool).unwrap().position - post.position).length();
            assert!(off < 0.03, "{off}");
        }
    }
}
