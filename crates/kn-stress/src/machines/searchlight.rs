//! Bench 2's searchlight on a lorry (`docs/catalogue/electrical-protection.md`, `slip_ring`; `electrical.md`, `connector`; `electric-machines.md`,
//! `actuator_electric`): a 250 W lamp on a turntable, tilted by an electric jack, everything up there fed through two slip rings and one plug.
//!
//! - **The rings** drop two or three tenths of a volt between them. Dirt on them puts the lamp out at the same places every turn, and the jack stops there.
//! - **The plug** under the turntable, pushed not quite home, stays in on a good road and walks out of its socket on a bad one: the light goes, first
//!   now and then and then for good.
//! - **The lamp's relay** closes on a cold filament's rush of five times what the lamp burns, and each closing and opening takes a little of its contacts ([`RelayWear`]). One rated
//!   for the lamp and no more welds at the first, and the lamp won't go out by its switch.
//! - **A blown fuse** says so to a look, and a spare goes in ([`FuseSlot`]).
//! - **The jack** holds the light's weight on its screw with no power. Its limit switches stop it at its ends; without them its motor stalls there and blows
//!   its fuse, or cooks behind too big a one. Frozen in, a weak battery does not tear it out.

use core::f64::consts::{PI, TAU};

use kn_couple_damage::{FuseSlot, RelayWear};
use kn_couple_machines::MotorHeat;
use kn_drivetrain::screw::{Jack, Screw};
use kn_electric_machine::thermal::{Bodies, Cooling, InsulationClass, MachineHeat};
use kn_fault::{Inspect, Service};
use kn_net::dc::{Battery, DcMachine, Fuse, Lamp, Plug, PlugSpec, Relay, SlipRing, Switch};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_units::{
    Amps, Coulombs, Henries, JoulesPerKelvin, Kelvin, KilogramMetersSquared, Meters, MetersPerSecondSquared,
    NewtonMeters, Newtons, Ohms, Radians, RadiansPerSecond, Seconds, VoltSecondsPerRadian, Volts, Watts,
    WattsPerKelvin,
};
use kn_wear::{Contact, Load};

const DT: f64 = 1.0 / 240.0;
/// The lamp's power, W, on the lorry's 24 V; and the fuses of the whole and of the jack, A.
const LAMP: f64 = 250.0;
const FUSES: (f64, f64) = (40.0, 15.0);
/// The lamp's relay, by what its contacts are rated for, A: its own, and one too small for a cold filament's rush; and the resistor that gives its 12 V coil half of the bus, Ω.
const RELAYS: [f64; 2] = [40.0, 10.0];
const HALVES: f64 = 85.0;
/// A ring's drop, V, the current that comes in at, A, how much of a turn its brush covers, and the turning that wears it out, rad: some 300,000 turns.
const RING: (f64, f64, f64, f64) = (0.12, 5.0, 0.05, 2e6);
/// The jack's gear and that's efficiency, its rod's stroke, m, its motor's inertia, kg·m², and its seals' drag, N·m.
const GEAR: (f64, f64) = (12.0, 0.8);
const STROKE: f64 = 0.15;
const INERTIA: f64 = 3e-5;
const DRAG: f64 = 0.008;
/// What the light's weight puts on its rod, N, as the keys step it.
pub const WEIGHTS: [f64; 4] = [0.0, 500.0, 1_500.0, 3_000.0];
/// How fast the turntable goes, turns a minute, as the keys step it.
pub const TURNS: [f64; 4] = [0.0, 2.0, 10.0, 30.0];
/// A bad road's shaking of the lorry's floor, m/s², and at how many hertz.
const ROAD: (f64, f64) = (75.0, 20.0);
/// How far short of home the plug is left, m: its pins just reach.
const SHORT: f64 = 0.0024;
/// The bond of a rod frozen into its seal, N.
const ICE: f64 = 4_000.0;

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SearchlightReading {
    /// Time, s.
    pub time: f64,
    /// The lamp's power, W, and its glow, a share of its rated.
    pub lamp: (f64, f64),
    /// The lamp's relay: whether it is told to close, whether its contacts have welded, how much of their life is gone, and what they drop, V.
    pub relay: (bool, bool, f64, f64),
    /// The turntable's angle, °, and speed, r/min.
    pub table: (f64, f64),
    /// The rings: what the two drop, V, how much of them is dirty, and how many times they have lost their brushes.
    pub rings: (f64, f64, u32),
    /// The plug: whether it is latched, how far it stands out, mm, its pin's resistance, mΩ, and how many times it has parted.
    pub plug: (bool, f64, f64, u32),
    /// The jack's rod: how far out, mm, and how fast, mm/s.
    pub rod: (f64, f64),
    /// The jack's motor: its current, A, its speed, r/min, and its winding, °C.
    pub motor: (f64, f64, f64),
    /// Whether each fuse has blown: the whole's and the jack's.
    pub fuses: [bool; 2],
    /// What a look at them finds, in plain words.
    pub found: Option<&'static str>,
    /// The bond the rod is frozen in by, N.
    pub ice: f64,
    /// Whether every step's network has settled.
    pub settled: bool,
}

/// The parts' handles.
struct Parts {
    rings: [Handle<SlipRing>; 2],
    plug: Handle<Plug>,
    fuses: [Handle<Fuse>; 2],
    lamp: Handle<Lamp>,
    /// What tells the lamp's relay to close, the relay's terminals, and its contacts.
    told: Handle<Switch>,
    pins: [Node; 4],
    relay: Handle<Relay>,
    wear: RelayWear,
    /// The jack's bridge: out by the first pair, in by the second.
    bridge: [Handle<Switch>; 4],
    motor: Handle<DcMachine>,
}

/// The searchlight.
pub struct Searchlight {
    net: Network<f64>,
    parts: Parts,
    heat: MotorHeat<DcMachine>,
    jack: Jack,
    /// How far its jack's motor has turned, rad, which the bench draws its shaft by.
    screwed: f64,
    way: f64,
    limits: bool,
    weight: usize,
    turns: usize,
    angle: f64,
    rough: bool,
    reading: SearchlightReading,
}

fn wire(net: &mut Network<f64>) -> Parts {
    let t = Node::REFERENCE;
    let [post, fused, ring, up, live, back, tool, a, b, fed, coil, lit] = [(); 12].map(|()| net.node(Domain::Electric));
    net.add(Battery::lead_acid(post, t, 12, Ohms::new(0.012), Coulombs::from_amp_hours(110.0)));
    let whole = net.add(Fuse::blade(post, fused, Amps::new(FUSES.0)));
    let (drop, comes, width, life) = RING;
    let brush = |ends: [Node; 2]| SlipRing::new(ends, Volts::new(drop), Amps::new(comes), width, Radians::new(life));
    let plug = net.add(Plug::new([fused, ring], PlugSpec::LOOM, Ohms::new(0.004)));
    let rings = [net.add(brush([ring, up])), net.add(brush([back, t]))];
    net.add(kn_net::dc::Resistor::new(up, live, Ohms::new(0.01)));
    let told = net.add(Switch::new(live, fed));
    net.add(kn_net::dc::Resistor::new(fed, coil, Ohms::new(HALVES)));
    let pins = [coil, back, live, lit];
    let relay = net.add(Relay::automotive(pins));
    if let Some(s) = net.get_mut(told) {
        s.closed = true;
    }
    let wear = RelayWear::new(Contact::relay(Amps::new(RELAYS[0])), Load::Resistive, relay);
    let lamp = net.add(Lamp::new(lit, back, Volts::new(24.0), Watts::new(LAMP)));
    let own = net.add(Fuse::blade(live, tool, Amps::new(FUSES.1)));
    let bridge = [(tool, a), (b, back), (tool, b), (a, back)].map(|(from, to)| net.add(Switch::new(from, to)));
    let k = VoltSecondsPerRadian::new(0.065);
    let motor = net.add(DcMachine::permanent(a, b, k, Ohms::new(0.45), Henries::new(4e-4)));
    Parts { rings, plug, fuses: [whole, own], lamp, told, pins, relay, wear, bridge, motor }
}

/// The jack's motor's heat: 0.6 kg with no fan (estimates of its class, rated for a quarter of the time).
fn warmth() -> Option<MachineHeat> {
    let bodies = Bodies {
        winding: JoulesPerKelvin::new(45.0),
        frame: Some((JoulesPerKelvin::new(230.0), WattsPerKelvin::new(0.6))),
        rotor: None,
    };
    let cooling = Cooling {
        natural: WattsPerKelvin::new(0.25),
        fan: WattsPerKelvin::ZERO,
        rated_speed: RadiansPerSecond::new(350.0),
    };
    let ambient = Kelvin::from_celsius(5.0)?;
    Some(MachineHeat::new(bodies, cooling, InsulationClass::F, InsulationClass::F, ambient))
}

impl Searchlight {
    /// The light lit, its turntable still, its rod in the middle of its stroke. `None` if a part cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut net = Network::<f64>::default();
        let parts = wire(&mut net);
        let heat = MotorHeat::new(warmth()?, parts.motor, None);
        let inertia = KilogramMetersSquared::new(INERTIA);
        let jack = Jack::new(Screw::TR12, GEAR, Meters::new(STROKE), inertia, NewtonMeters::new(DRAG));
        Some(Self {
            net,
            parts,
            heat,
            jack,
            screwed: 0.0,
            way: 0.0,
            limits: true,
            weight: 1,
            turns: 0,
            angle: 0.0,
            rough: false,
            reading: SearchlightReading { settled: true, ..SearchlightReading::default() },
        })
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> SearchlightReading {
        self.reading
    }

    /// Runs the jack out, 1, in, −1, or not.
    pub const fn tilt(&mut self, way: f64) {
        self.way = way.clamp(-1.0, 1.0);
    }

    /// Which way the jack is told to go.
    #[must_use]
    pub const fn way(&self) -> f64 {
        self.way
    }

    /// Steps the turntable's speed up or down; says what it is, r/min.
    pub fn turn(&mut self, more: bool) -> f64 {
        self.turns = if more { (self.turns + 1).min(TURNS.len() - 1) } else { self.turns.saturating_sub(1) };
        self.speed()
    }

    fn speed(&self) -> f64 {
        TURNS.get(self.turns).copied().unwrap_or(0.0)
    }

    /// The next weight on its rod round; says which, N.
    pub fn weigh(&mut self) -> f64 {
        self.weight = (self.weight + 1) % WEIGHTS.len();
        self.weight()
    }

    fn weight(&self) -> f64 {
        WEIGHTS.get(self.weight).copied().unwrap_or(0.0)
    }

    /// Lets a third more of the rings get dirty, or, all of them so, cleans them and fits new brushes; says how much is.
    pub fn foul(&mut self) -> f64 {
        let was = self.reading.rings.1;
        let to = if was > 0.85 { 0.0 } else { was + 0.3 };
        for r in self.parts.rings {
            if let Some(r) = self.net.get_mut(r) {
                if to > 0.0 { r.foul(to) } else { r.renew() }
            }
        }
        self.reading.rings.1 = to;
        to
    }

    /// Leaves the plug not quite home, or pushes it in till it clicks; says whether it is latched.
    pub fn plug(&mut self) -> bool {
        let Some(p) = self.net.get_mut(self.parts.plug) else { return false };
        let latched = p.stands().0;
        p.push(latched.then_some(Meters::new(SHORT)));
        !latched
    }

    /// Onto a bad road, or off it; says which.
    pub const fn rough(&mut self) -> bool {
        self.rough = !self.rough;
        self.rough
    }

    /// Whether it is on a bad road.
    #[must_use]
    pub const fn shaken(&self) -> bool {
        self.rough
    }

    /// Bridges the jack's limit switches, or takes the bridge out; says whether they work.
    pub const fn bridge(&mut self) -> bool {
        self.limits = !self.limits;
        self.limits
    }

    /// Whether its limit switches work.
    #[must_use]
    pub const fn limited(&self) -> bool {
        self.limits
    }

    /// A night of freezing rain on the rod.
    pub const fn freeze(&mut self) {
        self.jack.freeze(Newtons::new(ICE));
    }

    /// Tells the lamp's relay to close, or to open; and says which.
    pub fn switch(&mut self) -> bool {
        self.net.get_mut(self.parts.told).is_some_and(|s| {
            s.closed = !s.closed;
            s.closed
        })
    }

    /// Puts a new relay in for its lamp: one too small for the lamp's cold filament, or its own again; says whether it is the small one.
    pub fn swap_relay(&mut self) -> bool {
        let [own, small] = RELAYS;
        let to = if self.parts.wear.contact.rating.value() > small { small } else { own };
        self.parts.wear = RelayWear::new(Contact::relay(Amps::new(to)), Load::Resistive, self.parts.relay);
        if let Some(r) = self.net.get_mut(self.parts.relay) {
            *r = Relay::automotive(self.parts.pins);
        }
        to < own
    }

    /// Its lamp switched on and off `nights` more, each onto a cold filament's rush of `rush` A.
    pub fn nights(&mut self, nights: u32, rush: f64) {
        for _ in 0..nights {
            let _ = self.parts.wear.contact.close(Amps::new(rush), Load::Resistive);
        }
    }

    /// What a look at its fuses finds, in plain words.
    fn look(&mut self) -> Option<&'static str> {
        let mut found = Vec::new();
        for f in self.parts.fuses {
            if let Some(f) = self.net.get_mut(f) {
                FuseSlot(f).faults(&mut found);
            }
        }
        found.first().map(|f| f.plain)
    }

    /// New fuses, and the plug home.
    pub fn mend(&mut self) {
        for f in self.parts.fuses {
            if let Some(f) = self.net.get_mut(f) {
                FuseSlot(f).service();
            }
        }
        if let Some(p) = self.net.get_mut(self.parts.plug) {
            p.push(None);
        }
    }

    /// How far its jack's motor has turned, rad, and how fast it turns now, rad/s. The bench draws its shaft by
    /// this, so that a motor which has stalled or run back shows it.
    #[must_use]
    pub fn screw(&self) -> (f64, f64) {
        (self.screwed, self.jack.turns().value())
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let dt = Seconds::new(DT);
        self.screwed += self.jack.turns().value() * DT;
        let rate = self.speed() * TAU / 60.0;
        self.angle = libm::fmod(self.angle + rate * DT, TAU);
        let turning = |r: Handle<SlipRing>, net: &mut Network<f64>| {
            if let Some(r) = net.get_mut(r) {
                r.turn(Radians::new(rate * DT));
            }
        };
        for r in self.parts.rings {
            turning(r, &mut self.net);
        }
        let shakes = if self.rough { ROAD.0 * libm::sin(TAU * ROAD.1 * self.reading.time) } else { 0.0 };
        if let Some(p) = self.net.get_mut(self.parts.plug) {
            p.shake(MetersPerSecondSquared::new(shakes), dt);
        }
        let [home, out] = self.jack.ends();
        let stops = self.limits && ((self.way > 0.0 && out) || (self.way < 0.0 && home));
        let way = if stops { 0.0 } else { self.way };
        // Let go, both its leads go to the negative and its motor brakes itself.
        let closed = [way > 0.0, way >= 0.0, way < 0.0, way <= 0.0];
        for (s, closed) in self.parts.bridge.iter().zip(closed) {
            if let Some(s) = self.net.get_mut(*s) {
                s.closed = closed;
            }
        }
        let turning = |rate: RadiansPerSecond| PortMotion::Turning { angle: Radians::ZERO, rate };
        self.net.set_motion(self.parts.motor, turning(self.jack.turns()));
        let settled = self.net.solve(dt).is_ok_and(|r| r.converged);
        if let Some(PortDrive::Torque { torque, damping }) = self.net.drive(self.parts.motor) {
            self.jack.step(torque, damping.value(), Newtons::new(self.weight()), dt);
        }
        self.net.set_motion(self.parts.motor, turning(self.jack.turns()));
        self.net.commit();
        let _ = self.parts.wear.sample(&mut self.net);
        self.heat.step(&mut self.net, dt);
        self.reading.settled &= settled;
        self.reading.time += DT;
        self.read();
    }

    fn read(&mut self) {
        let net = &self.net;
        let r = &mut self.reading;
        r.lamp = net.get(self.parts.lamp).map_or((0.0, 0.0), |l| (l.power().value(), l.glow()));
        r.relay = net.get(self.parts.relay).map_or_else(Default::default, |k| {
            let told = net.get(self.parts.told).is_some_and(|s| s.closed);
            let drop = k.contact_current().value() * k.contact().value();
            (told, k.welded(), self.parts.wear.contact.eroded(), drop)
        });
        r.table = (self.angle.to_degrees(), TURNS.get(self.turns).copied().unwrap_or(0.0));
        let rings = self.parts.rings.map(|h| net.get(h));
        let drop =
            |s: &SlipRing| if s.bears() > 0.0 { RING.0 * (s.current().value().abs() / RING.1).min(1.0) } else { 0.0 };
        let [a, b] = rings;
        r.rings = (
            a.map_or(0.0, drop) + b.map_or(0.0, drop),
            a.map_or(0.0, |s| s.harm().0),
            a.map_or(0, SlipRing::breaks).max(b.map_or(0, SlipRing::breaks)),
        );
        r.plug = net.get(self.parts.plug).map_or((true, 0.0, 0.0, 0), |p| {
            let (latched, out) = p.stands();
            (latched, 1e3 * out.value(), 1e3 * p.resistance().value(), p.breaks())
        });
        let (at, speed) = self.jack.rod();
        r.rod = (1e3 * at.value(), 1e3 * speed.value());
        let amps = net.get(self.parts.motor).map_or(0.0, |m| m.current().value());
        r.motor = (amps, self.jack.turns().value() * 30.0 / PI, self.heat.heat().winding().to_celsius());
        r.fuses = self.parts.fuses.map(|f| net.get(f).is_some_and(Fuse::blown));
        r.ice = self.jack.frozen().value();
        let blown = r.fuses.contains(&true);
        self.reading.found = if blown { self.look() } else { None };
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.reading.time + seconds;
        while self.reading.time < end - 0.5 * DT {
            self.step();
        }
    }
}

#[cfg(test)]
mod tests;
