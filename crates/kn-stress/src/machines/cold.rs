//! Bench 1's cold start (`machines.md` §6.2; ENG-02, EM-01, ST-02 together): MECH-05's 4.5 L diesel, cold-soaked, on
//! a shaft with its starter through the ring gear; the starter a series DC machine on a DC network fed by a lead-acid
//! battery through the Norton handoff, by the key and its solenoid's contacts, which let go when the battery sags, and back by the
//! engine's earth strap, which the road's salt eats ([`kn_couple_damage::Terminal`]); the engine breathing the air `kn-atmo` gives at its intake. The glow plugs
//! draw from the same battery before and during the crank, so the battery's sag is the starter's and the plugs' load.
//!
//! Each step, in the five-phase order (machines.md §2.2): the battery stamps its Thevenin line; the network solves at
//! the shaft's motion and hands the starter's drive; the engine steps on the intake's air; the shaft takes both
//! drives implicitly (with the engine's breakaway hold at rest, as `kn-engine`'s rig); the network commits at the new
//! motion and the battery advances with the current it carried.
//!
//! On a flat battery somebody may bring another car's, on jump leads ([`ColdStart::jump`]).

mod jump;

pub use jump::{Help, Jumping};

use core::f64::consts::PI;

use kn_atmo::{Air, Cloud, SurfaceWeather};
use kn_corrosion::layer::YEAR;
use kn_corrosion::{Class, Segment};
use kn_couple_damage::Terminal;
use kn_couple_damage::terminal::CLEAN;
use kn_couple_machines::{IntakeAir, IntakeMouth, MotorHeat, PackLink, intake_air};
use kn_engine::engine::{Engine, Inputs};
use kn_engine::governor::Governor;
use kn_math::DVec3;
use kn_net::control::Kind;
use kn_net::dc::{DcMachine, Resistor, Solenoid, SolenoidSpec, Switch, TimeRelay};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_storage::pack::Pack;
use kn_units::{
    Coulombs, CubicMetersPerSecond, DeltaKelvin, Kelvin, Meters, MetersPerSecond, Ohms, Pascals, Radians,
    RadiansPerSecond, Seconds, Volts,
};

use jump::Donor;

use super::specs::{STARTER_INERTIA, STARTER_RATIO, four_five, starter, starter_heat, starting_battery};

const DT: f64 = 1.0 / 240.0;
/// The starter lets go above this crank speed (rad/s): 500 rpm.
const RELEASE: f64 = 500.0 * PI / 30.0;
/// The longest crank before the starter is let go (a starter's 15 s duty limit; an estimate of a common rating), unless
/// the key is held ([`ColdStart::hold`]).
const CRANK_LIMIT: f64 = 15.0;
/// The voltage the plugs' relay is made for: it works from four fifths of that, 6.8 V, which the batteries keep while they crank.
const GLOW_RELAY: Volts = Volts::new(8.5);
/// Four glow plugs' resistance in parallel, Ω: about 12 A each at 11 V (an estimate of a sheathed plug's hot current).
const GLOW_PLUGS: f64 = 0.23;

/// How the cold start is set up.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ColdSettings {
    /// The day's temperature, °C: the air, the engine and the battery soaked at it.
    pub celsius: f64,
    /// The battery's state of charge, 0 to 1.
    pub charge: f64,
    /// Whether the glow plugs are used: a pre-glow before the crank and on through it.
    pub glow: bool,
    /// The pre-glow's length, s.
    pub pre_glow: f64,
    /// How long the plugs' time relay ([`TimeRelay`]) keeps them on once the starter has let go, s. An engine that already fires on every cylinder gains nothing by them.
    pub after_glow: f64,
    /// The block's and the coolant's temperature with a jacket heater on it, °C; `None` without one, soaked at the day's. Its
    /// oil films, on that metal, are as warm.
    pub jacket: Option<f64>,
    /// Starting batteries in parallel (a diesel of this size in a cold climate carries two).
    pub batteries: usize,
    /// How many years the engine's earth strap has hung over salted roads, never cleaned.
    pub strap_years: f64,
}

impl Default for ColdSettings {
    /// −18 °C (SAE J537's cranking temperature), two full batteries, 5 s of pre-glow.
    fn default() -> Self {
        Self {
            celsius: -18.0,
            charge: 1.0,
            glow: true,
            pre_glow: 5.0,
            after_glow: 0.0,
            jacket: None,
            batteries: 2,
            strap_years: 0.0,
        }
    }
}

/// Where the start stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// The plugs heating before the crank.
    Glowing,
    /// The starter turning the engine.
    Cranking,
    /// Started: the starter let go above 500 rpm.
    Running,
    /// The starter let go at its duty limit without a start.
    Failed,
}

/// What the bench shows each step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ColdReading {
    /// Time since the bench started, s.
    pub time: f64,
    /// Crank speed, rpm.
    pub rpm: f64,
    /// The batteries' terminal voltage.
    pub volts: f64,
    /// The batteries' current, A (discharge positive).
    pub amps: f64,
    /// The starter's current, A.
    pub starter_amps: f64,
    /// The starter's torque at the crank, N·m.
    pub starter_torque: f64,
    /// The lowest battery voltage since the crank began.
    pub least_volts: f64,
    /// The intake air's temperature, K.
    pub intake: f64,
    /// Where the start stands.
    pub phase: Phase,
    /// The rack, 0 to 1.
    pub rack: f64,
    /// How often the starter's solenoid has clicked.
    pub clicks: u32,
    /// The starter's armature's temperature, °C.
    pub starter_celsius: f64,
    /// Whether the armature is burnt open.
    pub burnt: bool,
    /// The share of the starter's brushes gone.
    pub brushes: f64,
    /// The earth strap's resistance, Ω, and the heat it makes, W.
    pub strap: (f64, f64),
}

/// The cold-start bench.
pub struct ColdStart {
    settings: ColdSettings,
    engine: Engine,
    packs: Vec<(Pack, PackLink)>,
    donor: Option<Donor>,
    live: Node,
    net: Network<f64>,
    key: Handle<Switch>,
    solenoid: Handle<Solenoid>,
    step: f64,
    glow: Handle<Switch>,
    plugs: Handle<TimeRelay>,
    strap: Terminal,
    starter: Handle<DcMachine>,
    heat: MotorHeat<DcMachine>,
    held: bool,
    fuel: bool,
    air: Air<'static>,
    mouth: IntakeMouth,
    theta: f64,
    omega: f64,
    time: f64,
    crank_from: f64,
    phase: Phase,
    reading: ColdReading,
}

/// A calm day at `celsius` at sea level: the weather's temperature offset from ISA's 15 °C (`kn-atmo`).
fn day(celsius: f64) -> Air<'static> {
    Air {
        weather: SurfaceWeather {
            pressure_offset: Pascals::ZERO,
            temperature_offset: DeltaKelvin::new(celsius - 15.0),
            ..SurfaceWeather::STANDARD
        },
        humidity: 0.6,
        wind10: DVec3::ZERO,
        roughness: Meters::new(0.03),
        high_sigma: MetersPerSecond::new(0.0),
        decks: Default::default(),
        cloud: Cloud::default(),
        shelters: &[],
        gusts: &[],
        bursts: &[],
        field: None,
        emitters: &[],
        vortices: &[],
    }
}

impl ColdStart {
    /// The bench, everything soaked at `settings.celsius`. `None` if the engine or the battery cannot be built.
    #[must_use]
    pub fn new(settings: ColdSettings) -> Option<Self> {
        Self::at(settings, DT)
    }

    /// The bench stepping `step` seconds, for a finer reference of itself.
    pub(super) fn at(settings: ColdSettings, step: f64) -> Option<Self> {
        let air = day(settings.celsius);
        let mouth = IntakeMouth::still(DVec3::new(0.0, 1.5, 0.0), DVec3::Y, Meters::ZERO);
        let sampled = intake_air(&air, &mouth, Seconds::ZERO);
        let t = sampled.temperature.value();
        // The ENG-02 governor: 800 rpm idle, isochronous, placed on the crank's inertia.
        let spec = four_five(Some(Governor::placed(800.0 * PI / 30.0, 0.0, 1.6, 600.0, 6.0)))?;
        let theta = 0.3;
        let block = settings.jacket.map_or(t, |c| c + 273.15);
        let engine = Engine::new(spec, theta, sampled.pressure.value(), t, block).ok()?;
        let mut net = Network::<f64>::default();
        let battery = net.node(Domain::Electric);
        let motor = net.node(Domain::Electric);
        let plugs = net.node(Domain::Electric);
        let charge = settings.charge.clamp(0.0, 1.0);
        let mut packs = Vec::with_capacity(settings.batteries.max(1));
        for _ in 0..settings.batteries.max(1) {
            let mut pack = starting_battery(settings.celsius)?;
            let pack_spec = pack.spec().clone();
            for cell in pack.cells_mut() {
                cell.set_state_of_charge(&pack_spec, charge);
            }
            packs.push((pack, PackLink::new(&mut net, battery, Node::REFERENCE)));
        }
        // Everything on the engine goes to earth by its strap: drawn here in the way there, which is the same circuit.
        let live = net.node(Domain::Electric);
        let mut strap = Terminal::new(net.add(Resistor::new(battery, live, CLEAN)));
        // Salted roads all the year: ISO 9223's C4.
        let hung = Seconds::new(settings.strap_years.max(0.0) * YEAR);
        strap.weather(hung, &[Segment { duration: hung, class: Class::C4 }]);
        strap.apply(&mut net);
        let turned = net.node(Domain::Electric);
        let key = net.add(Switch::new(live, turned));
        let solenoid = net.add(Solenoid::new([live, turned, motor, Node::REFERENCE], SolenoidSpec::heavy()));
        let starter = net.add(starter(motor));
        let heat = MotorHeat::new(starter_heat(Kelvin::from_celsius(settings.celsius)?), starter, None);
        let asks = net.node(Domain::Electric);
        let glow = net.add(Switch::new(live, asks));
        let holds = Seconds::new(settings.after_glow.max(0.0));
        // It is wired between the batteries and the plugs, its coil on what asks for them.
        let relay = TimeRelay::new([asks, Node::REFERENCE, live, plugs], GLOW_RELAY, Kind::OffDelay, holds);
        let relay = net.add(relay);
        net.add(Resistor::new(plugs, Node::REFERENCE, Ohms::new(GLOW_PLUGS)));
        let phase = if settings.glow && settings.pre_glow > 0.0 { Phase::Glowing } else { Phase::Cranking };
        let reading = ColdReading {
            time: 0.0,
            rpm: 0.0,
            volts: 0.0,
            amps: 0.0,
            starter_amps: 0.0,
            starter_torque: 0.0,
            least_volts: f64::INFINITY,
            intake: t,
            phase,
            rack: 0.0,
            clicks: 0,
            starter_celsius: settings.celsius,
            burnt: false,
            brushes: 0.0,
            strap: (strap.resistance().value(), 0.0),
        };
        Some(Self {
            settings,
            engine,
            packs,
            donor: None,
            live,
            net,
            key,
            solenoid,
            step,
            glow,
            plugs: relay,
            strap,
            starter,
            heat,
            held: false,
            fuel: true,
            air,
            mouth,
            theta,
            omega: 0.0,
            time: 0.0,
            crank_from: if phase == Phase::Glowing { settings.pre_glow } else { 0.0 },
            phase,
            reading,
        })
    }

    /// Holds the key round past the starter's 15 s, or goes back to letting it go then.
    pub const fn hold(&mut self) {
        self.held = !self.held;
    }

    /// Gives the engine its fuel, or cuts it.
    pub const fn fuel(&mut self, on: bool) {
        self.fuel = on;
    }

    /// Whether it has its fuel.
    #[must_use]
    pub const fn fuelled(&self) -> bool {
        self.fuel
    }

    /// Whether the key is held past the starter's 15 s.
    #[must_use]
    pub const fn held(&self) -> bool {
        self.held
    }

    /// Turns the key again: after a crank that failed, or on an engine that has stopped.
    pub const fn again(&mut self) {
        if matches!(self.phase, Phase::Failed | Phase::Running) {
            self.phase = Phase::Cranking;
            self.crank_from = self.time;
        }
    }

    /// Brings another car's battery on `help`, its last clamp on the block, or takes the leads off.
    pub fn jump(&mut self, help: Help) {
        if self.donor.is_none() {
            let air = Kelvin::from_celsius(self.settings.celsius).unwrap_or(Kelvin::STANDARD_AMBIENT);
            self.donor = Donor::new(&mut self.net, self.live, air);
        }
        let air = Kelvin::STANDARD_AMBIENT;
        let gas = self.packs.first().map_or(0.0, |(p, _)| p.power().hydrogen(air).value());
        let flat = self.packs.first().and_then(|(p, _)| p.companion(Seconds::new(1.0))).map_or(Volts::ZERO, |(e, _)| e);
        if let Some(donor) = &mut self.donor {
            donor.clip(&mut self.net, help, flat, CubicMetersPerSecond::new(gas));
        }
    }

    /// What the leads do, once somebody has brought any.
    #[must_use]
    pub fn jumping(&self) -> Option<Jumping> {
        self.donor.as_ref().map(Donor::now)
    }

    /// Wears the starter's brushes as `starts` one-second starts at 700 A would, or fits new ones on brushes already gone.
    pub fn wear_brushes(&mut self, starts: f64) {
        if let Some(m) = self.net.get_mut(self.starter) {
            if m.brushes_worn() >= 1.0 {
                m.renew_brushes();
                return;
            }
            m.wear_brushes(Coulombs::new(700.0 * starts), Radians::new(300.0 * starts));
        }
    }

    /// The settings it was built with.
    #[must_use]
    pub const fn settings(&self) -> ColdSettings {
        self.settings
    }

    /// The last step's reading.
    #[must_use]
    pub const fn reading(&self) -> ColdReading {
        self.reading
    }

    /// The engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// How many times as fast as the crank a starter's pinion in the ring gear turns.
    pub const PINION: f64 = STARTER_RATIO;

    /// Whether its starter's pinion is in the ring gear.
    #[must_use]
    pub fn cranks(&self) -> bool {
        self.engaged()
    }

    /// The batteries, to read.
    pub fn batteries(&self) -> impl Iterator<Item = &Pack> {
        self.packs.iter().map(|(p, _)| p)
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    fn engaged(&self) -> bool {
        self.phase == Phase::Cranking
    }

    /// Whether its glow plugs are on.
    #[must_use]
    pub fn glows(&self) -> bool {
        self.net.get(self.plugs).is_some_and(TimeRelay::closed)
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let h = self.step;
        let dt = Seconds::new(h);
        if self.phase == Phase::Glowing && self.time >= self.crank_from {
            self.phase = Phase::Cranking;
        }
        let engaged = self.engaged();
        let glowing = self.settings.glow && matches!(self.phase, Phase::Glowing | Phase::Cranking);
        if let Some(s) = self.net.get_mut(self.key) {
            s.closed = engaged;
        }
        if let Some(s) = self.net.get_mut(self.glow) {
            s.closed = glowing;
        }
        let glowing = self.glows();
        for (pack, link) in &mut self.packs {
            link.before(&mut self.net, pack, dt);
        }
        if let Some(donor) = &mut self.donor {
            donor.before(&mut self.net, dt);
        }
        let n = if engaged { STARTER_RATIO } else { 0.0 };
        self.move_starter(n * self.theta, n * self.omega);
        let solved = self.net.solve(dt).is_ok();
        let (tau, damping) = match self.net.drive(self.starter) {
            Some(PortDrive::Torque { torque, damping }) if solved && engaged => {
                (n * torque.value(), n * n * damping.value())
            }
            _ => (0.0, 0.0),
        };
        let air: IntakeAir = intake_air(&self.air, &self.mouth, Seconds::new(self.time));
        let mut inputs = Inputs::warm(self.theta, self.omega, h, 0.0);
        air.apply(&mut inputs);
        let soak = self.settings.celsius + 273.15;
        let jacket = self.settings.jacket.map_or(soak, |c| c + 273.15);
        // The films at the rings and the bearings stand on the block's metal, so they are as warm as it is.
        (inputs.t_coolant, inputs.t_oil, inputs.glow, inputs.fuel_on) = (jacket, jacket, glowing, self.fuel);
        let out = self.engine.step(&inputs);
        let j = self.engine.spec.inertia + if engaged { n * n * STARTER_INERTIA } else { 0.0 };
        let w0 = self.omega;
        let mut w1 = (j * w0 + h * (out.torque + tau)) / (j + h * (out.damping + damping));
        // The hold at or through rest (`kn-engine`'s rig): breakaway friction holds the gas, inertia and starter torque.
        if (w0 * w1 <= 0.0 || w1.abs() < 0.05) && w1.abs() < 1.0 && (out.gas + out.inertia + tau).abs() <= out.hold {
            w1 = 0.0;
        }
        if !w1.is_finite() {
            w1 = 0.0;
        }
        self.omega = w1;
        self.theta += w1 * h;
        self.move_starter(n * self.theta, n * self.omega);
        if solved {
            self.net.commit();
            self.heat.step(&mut self.net, dt);
        }
        let (mut volts, mut amps) = (0.0, 0.0);
        for (pack, link) in &mut self.packs {
            let b = link.after(&self.net, pack, dt);
            (volts, amps) = (b.voltage.value(), amps + b.current.value());
        }
        if let Some(donor) = &mut self.donor {
            donor.after(&mut self.net, dt);
        }
        self.time += h;
        if engaged {
            if self.omega > RELEASE {
                self.phase = Phase::Running;
            } else if !self.held && self.time - self.crank_from > CRANK_LIMIT {
                self.phase = Phase::Failed;
            }
        }
        let motor = self.net.get(self.starter);
        let r = &mut self.reading;
        r.time = self.time;
        r.rpm = self.omega * 30.0 / PI;
        r.volts = volts;
        r.amps = amps;
        r.starter_amps = motor.map_or(0.0, |m| m.current().value());
        r.starter_torque = if engaged { STARTER_RATIO * motor.map_or(0.0, |m| m.torque().value()) } else { 0.0 };
        if engaged {
            r.least_volts = r.least_volts.min(r.volts);
        }
        r.intake = air.temperature.value();
        r.phase = self.phase;
        r.rack = self.engine.rack;
        r.clicks = self.net.get(self.solenoid).map_or(0, Solenoid::clicks);
        r.starter_celsius = self.heat.heat().winding().to_celsius();
        r.burnt = motor.is_some_and(DcMachine::open);
        r.strap.1 = self.strap.heat(&self.net).value();
        r.brushes = motor.map_or(0.0, DcMachine::brushes_worn);
    }

    fn move_starter(&mut self, angle: f64, rate: f64) {
        let motion = PortMotion::Turning { angle: Radians::new(angle), rate: RadiansPerSecond::new(rate) };
        self.net.set_motion(self.starter, motion);
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.time + seconds;
        while self.time < end - 0.5 * self.step {
            self.step();
        }
    }
}

#[cfg(test)]
mod tests;
