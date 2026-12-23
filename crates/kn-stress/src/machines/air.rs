//! Bench 4's site air (`PLAN.md` §23.1's pneumatics; `docs/catalogue/pneumatics.md`): a towed compressor started on air, the breakers it
//! feeds and a wrench on a lorry's wheel nut.
//!
//! - **The compressor:** the 4.5 L diesel turns a screw air end of 10 m³/min at 7 bar into its oil separator. As the line fills, the
//!   regulator shuts the inlet to what leaks back and lets the engine down from 2,000 to some 1,400 r/min.
//! - **Its start** is an air motor on the ring gear, fed from a bottle that the compressor filled before. A bottle has so many tries in it
//!   and no more.
//! - **Up to eight breakers**, each on 20 m of 19 mm hose, take some 1.6 m³/min each. Six keep the compressor at its full
//!   delivery; with the seventh and eighth the line sinks until what they all take is what it gives, and all of them hit softer.
//! - **The wrench**, on 10 m of hose, brings the nut up to what its hammer has in it at the pressure that reaches it, and no
//!   further: on a long thin hose ([`SiteAir::thin`]) to about a sixth less than on a short one.
//! - **What its air goes through** ([`Unit`]): nothing, and the water that the line's air drops washes the oil off its vanes; a filter, regulator and
//!   lubricator of its size, whose bowl has to be drained; or an airbrush's small one, behind which it starves.
//! - **A regulator that sticks** open lets the line climb until its safety valve blows. With that valve painted shut too, only the
//!   shell of the starting bottle holds it, and one that was never drained has rusted from inside ([`Bottled`]).

use core::f64::consts::PI;

use kn_couple_machines::{AirStarter, AirWrench};
use kn_engine::engine::{Engine, Inputs};
use kn_engine::governor::Governor;
use kn_net::fluid::{
    AIR, ATMOSPHERE, AirHammer, AirMotor, AirMotorSpec, GasCheck, HammerSpec, Pipe, REFERENCE_DENSITY, Receiver,
    ScrewCompressor, ScrewSpec, Treatment, TreatmentSpec, Valve, Walls,
};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_structure::{Bolt, Nut};
use kn_units::{
    CubicMeters, CubicMetersPerSecond, CubicMetersPerSecondPascal, Kelvin, Meters, NewtonMeters, NewtonsPerMeter,
    Pascals, Radians, RadiansPerSecond, Seconds, SquareMeters, Watts,
};

use super::specs::four_five;

mod treated;
mod vessel;
use treated::Treated;
pub use treated::Unit;
pub use vessel::Bottled;
use vessel::Vessel;

const DT: f64 = 1.0 / 240.0;
const RPM: f64 = PI / 30.0;
/// The engine's speeds unloaded and at full delivery, rad/s, and how fast its regulator moves it between them, 1/s.
const SPEEDS: (f64, f64) = (1_300.0 * RPM, 2_000.0 * RPM);
const FOLLOWS: f64 = 1.0;
/// The crank's inertia with the air end's rotors, kg·m² (estimate).
const INERTIA: f64 = 1.9;
/// What the air end delivers at full speed, m³/s, and at what pressure.
const DELIVERY: f64 = 10.0 / 60.0;
const RATED: f64 = 7.0;
/// The separator's and the starting bottle's volumes, m³, and what the bottle is filled to before the first start, bar.
const SEPARATOR: f64 = 0.060;
const BOTTLE: f64 = 0.100;
const FILLED: f64 = 8.0;
/// The starter's power at 6.3 bar, W, its best speed, rad/s, and its turns for one of the crank (estimates of a vane starter's for an
/// engine of this size).
const STARTER: (f64, f64, f64) = (6_000.0, 420.0, 14.0);
/// The crank's speed at which the starter is let go.
const FIRES: f64 = 550.0 * RPM;
/// The most breakers, their hoses, bore and length, m, and the wrench's two.
const MOST: usize = 8;
const HOSE: (f64, f64) = (0.019, 20.0);
const LEADS: [(f64, f64); 2] = [(0.013, 10.0), (0.006, 30.0)];
/// The air that a hose and what hangs on it hold, m³.
const HELD: f64 = 2e-3;
/// What ices a breaker's exhaust: the share of the water through it that freezes at the port, the ice that shuts
/// the port, kg, and how long a mild day takes to thaw it, s. All three are **estimates**: makers sell antifreeze
/// for the line and say only that wet air in the cold ices a tool up.
const ICING: (f64, f64, f64) = (0.5, 3e-3, 300.0);
/// What the wheel nut is done up to at first, N·m.
const NUT: f64 = 300.0;

/// Which way the wrench runs.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Wrenching {
    /// Its trigger is up.
    #[default]
    Idle,
    /// Doing the nut up.
    On,
    /// Undoing it.
    Off,
}

/// What the station shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AirReading {
    /// Time, s.
    pub time: f64,
    /// The engine's speed, r/min, and its torque over its pulses, N·m.
    pub engine: (f64, f64),
    /// Whether its starter is turning it, and how often it has been tried.
    pub cranking: bool,
    /// The tries.
    pub tries: u32,
    /// The bottle's and the line's gauge pressures, bar.
    pub bottle: f64,
    /// The line's.
    pub line: f64,
    /// What the air end delivers, m³/min of free air, how far its inlet is open, 0 to 1, and the power it takes, kW.
    pub delivery: (f64, f64, f64),
    /// The breakers at work, the pressure that reaches them, bar, their blows a second and what each blow gives, J.
    pub breakers: (usize, f64, f64, f64),
    /// How far the worst breaker's exhaust is iced over, 0 clear to 1 shut.
    pub frost: f64,
    /// The pressure that reaches the wrench, bar, its exhaust, °C, its blows and its last one's torque, N·m.
    pub wrench: (f64, f64, u64, f64),
    /// The wrench's unit's bowl of water and its oil, 0 to 1, and whether the bowl is ice.
    pub bowl: (f64, f64, bool),
    /// The film of oil on the wrench's vanes, 0 to 1, and whether it freezes.
    pub film: (f64, bool),
    /// The wheel nut's preload, kN, the torque on it, N·m, and whether its stud has parted.
    pub nut: (f64, f64, bool),
    /// The starting bottle's shell and the line's safety valve.
    pub vessel: Bottled,
    /// Whether every step's network has settled.
    pub settled: bool,
}

/// The site.
pub struct SiteAir {
    engine: Engine,
    net: Network<f64>,
    screw: Handle<ScrewCompressor>,
    separator: Handle<Receiver>,
    bottle: Handle<Receiver>,
    starter: AirStarter,
    breakers: Vec<(Handle<AirHammer>, Node)>,
    at_work: usize,
    /// The ice at each breaker's exhaust, kg.
    frost: Vec<f64>,
    wrench: AirWrench,
    lead: Node,
    leads: [Handle<Valve>; 2],
    thin: bool,
    treated: Treated,
    vessel: Vessel,
    wrenching: Wrenching,
    nut: Nut,
    /// The crank's angle and speed.
    shaft: (f64, f64),
    /// The speed its governor is set to.
    set: f64,
    cranking: bool,
    key: bool,
    torque: f64,
    reading: AirReading,
}

/// The nut: M22 × 1.5 of class 10.9 with 90 mm of stud in it, as a lorry's ten are.
fn wheel_nut() -> Nut {
    let bolt = Bolt {
        pitch: Meters::new(1.5e-3),
        pitch_diameter: Meters::new(21.03e-3),
        stress_area: SquareMeters::new(333e-6),
        head_radius: Meters::new(14e-3),
        thread_friction: 0.12,
        head_friction: 0.12,
        ultimate: Pascals::new(1_040e6),
        shear_factor: 0.5,
    };
    Nut::tightened(bolt, NewtonMeters::new(NUT), NewtonsPerMeter::new(4e8), Meters::new(24e-3))
}

impl SiteAir {
    /// Its engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// The compressor standing, its bottle full and its line empty. `None` if the engine cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let warm = Kelvin::STANDARD_AMBIENT;
        let air = (ATMOSPHERE, warm);
        let mut net = Network::<f64>::default();
        let mut node = || net.node(Domain::Pneumatic);
        let (line, bottled, fed, lead) = (node(), node(), node(), node());
        let hold = |n: Node, v: f64| Receiver::new(n, CubicMeters::new(v), AIR, Walls::Isothermal, warm);
        let sonic = CubicMetersPerSecondPascal::new;
        let (idle, full) = SPEEDS;
        let spec = ScrewSpec::delivering(CubicMetersPerSecond::new(DELIVERY), Pascals::from_bar(RATED), full);
        let screw = net.add(ScrewCompressor::new(line, spec, AIR, air));
        let separator = net.add(hold(line, SEPARATOR));
        let bottle = net.add(hold(bottled, BOTTLE).charged(Pascals::from_bar(FILLED)));
        net.add(GasCheck::new(line, bottled, sonic(5e-8), 0.35));
        let vessel = Vessel::new(&mut net, (line, bottled), BOTTLE);
        // The starter behind its own short 25 mm line.
        let (power, best, ratio) = STARTER;
        net.add(Valve::new(bottled, fed, sonic(1.5e-6), 0.35));
        net.add(hold(fed, HELD));
        let motor = AirMotorSpec::of(Watts::new(power), RadiansPerSecond::new(best));
        let motor = net.add(AirMotor::new([fed, Node::REFERENCE], motor, AIR, warm));
        let starter = AirStarter::new(motor, ratio);
        let hose = |net: &mut Network<f64>, a: Node, b: Node, (bore, long): (f64, f64)| {
            net.add(Pipe::new(a, b, (Meters::new(bore), Meters::new(long)), AIR, warm));
        };
        let breakers = (0..MOST)
            .map(|_| {
                let end = net.node(Domain::Pneumatic);
                hose(&mut net, line, end, HOSE);
                net.add(hold(end, HELD));
                (net.add(AirHammer::new(end, HammerSpec::PAVING, AIR, warm)), end)
            })
            .collect();
        // What the wrench's air goes through, or the pipe round it.
        let fed = net.node(Domain::Pneumatic);
        net.add(hold(fed, 2e-4));
        let plain = net.add(Valve::new(line, fed, sonic(1.2e-6), 0.35));
        let unit = net.add(Treatment::new(line, fed, TreatmentSpec::HALF, Treated::set()));
        let treated = Treated::new(&mut net, unit, plain);
        // Its two hoses, one shut off at a time.
        let leads = LEADS.map(|size| {
            let start = net.node(Domain::Pneumatic);
            let tap = net.add(Valve::new(fed, start, sonic(6e-7), 0.35));
            net.add(hold(start, 2e-4));
            hose(&mut net, start, lead, size);
            tap
        });
        net.add(hold(lead, 5e-4));
        let (motor, impact) = AirWrench::half_inch();
        let motor = net.add(AirMotor::new([lead, Node::REFERENCE], motor, AIR, warm));
        let governor = Governor::placed(idle, 0.03, INERTIA, 500.0, 6.0);
        let engine = Engine::new(four_five(Some(governor))?, 0.3, 101_325.0, 293.15, 333.15).ok()?;
        let mut site = Self {
            engine,
            net,
            screw,
            separator,
            bottle,
            starter,
            breakers,
            at_work: 0,
            frost: vec![0.0; MOST],
            wrench: AirWrench::new(motor, impact),
            lead,
            leads,
            thin: false,
            treated,
            vessel,
            wrenching: Wrenching::Idle,
            nut: wheel_nut(),
            shaft: (0.3, 0.0),
            set: idle,
            cranking: false,
            key: false,
            torque: 0.0,
            reading: AirReading { settled: true, ..AirReading::default() },
        };
        site.lay_lead(false);
        site.read();
        Some(site)
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> AirReading {
        self.reading
    }

    /// Turns the engine's key: cranks it on its starter, or stops it.
    pub fn turn_key(&mut self) {
        self.key = !self.key;
        self.cranking = self.key;
        self.reading.tries += u32::from(self.key);
    }

    /// Lets the starter go before it has fired.
    pub const fn let_go(&mut self) {
        (self.key, self.cranking) = (false, false);
    }

    /// Puts `count` breakers to work, up to eight.
    pub fn set_breakers(&mut self, count: usize) {
        self.at_work = count.min(MOST);
        for (k, (hammer, _)) in self.breakers.iter().enumerate() {
            if let Some(h) = self.net.get_mut(*hammer) {
                h.set_trigger(k < self.at_work);
            }
        }
    }

    /// How many are at work.
    #[must_use]
    pub const fn breakers(&self) -> usize {
        self.at_work
    }

    /// Runs the wrench one way or lets it stop.
    pub fn wrench(&mut self, way: Wrenching) {
        self.wrenching = way;
        let valve = match way {
            Wrenching::Idle => 0.0,
            Wrenching::On => 1.0,
            Wrenching::Off => -1.0,
        };
        if let Some(m) = self.net.get_mut(self.wrench.motor()) {
            m.set_valve(valve);
        }
    }

    /// Which way the wrench runs.
    #[must_use]
    pub const fn wrenching(&self) -> Wrenching {
        self.wrenching
    }

    /// Whether the wrench is on 30 m of 6 mm hose and not 10 m of 13 mm.
    #[must_use]
    pub const fn thin(&self) -> bool {
        self.thin
    }

    /// Puts the wrench on its other hose.
    pub fn swap_lead(&mut self) {
        self.lay_lead(!self.thin);
    }

    /// Which unit is on the wrench's lead.
    #[must_use]
    pub const fn unit(&self) -> Unit {
        self.treated.unit()
    }

    /// Puts `unit` on it.
    pub fn fit(&mut self, unit: Unit) {
        self.treated.fit(&mut self.net, unit);
    }

    /// Drains its unit's bowl: `None` with no unit on it, and otherwise whether it would drain.
    pub fn drain(&mut self) -> Option<bool> {
        self.treated.drain(&mut self.net)
    }

    /// A frosty night, or a mild day again; says whether it is cold.
    pub const fn weather(&mut self) -> bool {
        self.treated.weather()
    }

    /// Sticks the regulator's inlet valve open, or frees it; says whether it is stuck.
    pub fn stick(&mut self) -> bool {
        self.net.get_mut(self.screw).is_some_and(|s| {
            s.stuck = !s.stuck;
            s.stuck
        })
    }

    /// Paints the line's safety valve shut, or frees it; says whether it is stuck.
    pub fn seize(&mut self) -> bool {
        self.vessel.seize(&mut self.net)
    }

    /// Leaves the starting bottle undrained for `years` more.
    pub fn neglect(&mut self, years: f64) {
        self.vessel.rust(years);
    }

    fn lay_lead(&mut self, thin: bool) {
        self.thin = thin;
        for (k, tap) in self.leads.iter().enumerate() {
            if let Some(v) = self.net.get_mut(*tap) {
                v.set_opening(if (k == 1) == thin { 1.0 } else { 0.0 });
            }
        }
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let (theta, omega) = self.shaft;
        let speed = RadiansPerSecond::new(omega);
        if omega > FIRES {
            self.cranking = false;
        }
        if let Some(m) = self.net.get_mut(self.starter.motor()) {
            m.set_valve(if self.cranking { 1.0 } else { 0.0 });
        }
        let turning = |rate: f64| PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(rate) };
        self.starter.sense(&mut self.net, speed);
        self.wrench.sense(&mut self.net);
        self.net.set_motion(self.screw, turning(omega.max(0.0)));
        let dt = Seconds::new(DT);
        let solved = self.net.solve(dt).is_ok_and(|r| r.converged);
        let mut inputs = Inputs::warm(theta, omega, DT, 0.0);
        inputs.fuel_on = self.key;
        self.regulate();
        let out = self.engine.step(&inputs);
        let (start, slope) = self.starter.gives(&mut self.net, speed);
        let (load, eases) = match self.net.drive(self.screw) {
            Some(PortDrive::Torque { torque, damping }) => (torque.value(), damping.value()),
            _ => (0.0, 0.0),
        };
        let push = out.torque + start.value() + load;
        let mut next = (INERTIA * omega + DT * push) / (INERTIA + DT * (out.damping + slope + eases));
        let still = (omega * next <= 0.0 || next.abs() < 0.05) && next.abs() < 1.0;
        if still && (out.gas + out.inertia + start.value()).abs() <= out.hold {
            next = 0.0;
        }
        self.shaft = (theta + next * DT, next);
        self.torque += (out.torque - out.damping * next - self.torque) * DT / 0.25;
        let way: f64 = match self.wrenching {
            Wrenching::Idle => 0.0,
            Wrenching::On => 1.0,
            Wrenching::Off => -1.0,
        };
        let nut = (way.abs() > 0.0).then_some(&mut self.nut);
        self.wrench.step(&mut self.net, nut, way, dt);
        self.net.commit();
        let _ = self.vessel.step(&mut self.net, self.bottle);
        let line = self.net.get(self.separator).map_or(Pascals::ZERO, |r| r.pressure());
        self.treated.step(&mut self.net, line, self.wrench.motor(), dt);
        self.ice();
        self.reading.time += DT;
        self.reading.settled &= solved;
        self.read();
    }

    /// Ices the breakers' exhausts. What leaves a tool has expanded from the line to the air and is far below
    /// freezing, so the water the line's air drops freezes at the port rather than blowing away with it. The ice
    /// grows with the water each tool passes and thaws on a mild day; what it does to the tool is the hammer's own
    /// (`kn_net_fluid::AirHammer::set_ice`).
    fn ice(&mut self) {
        let (wet, celsius) = self.treated.wet();
        let (catches, shuts, thaws) = ICING;
        for (k, (hammer, _)) in self.breakers.iter().enumerate() {
            let Some(ice) = self.frost.get_mut(k) else { break };
            let flow = self.net.get(*hammer).map_or(0.0, |h| h.flow().value());
            *ice += if celsius < 0.0 { catches * flow * wet * DT } else { -shuts / thaws * DT };
            *ice = ice.clamp(0.0, shuts);
            if let Some(h) = self.net.get_mut(*hammer) {
                h.set_ice(*ice / shuts);
            }
        }
    }

    /// The regulator lets the engine down as it shuts the inlet.
    fn regulate(&mut self) {
        let (idle, full) = SPEEDS;
        let open = self.net.get(self.screw).map_or(1.0, ScrewCompressor::opening);
        let wants = idle + (full - idle) * open;
        self.set += (wants - self.set) * DT * FOLLOWS;
        if let Some(g) = self.engine.governor.as_mut() {
            g.setpoint = self.set * (1.0 + g.droop * g.output);
        }
    }

    fn read(&mut self) {
        let bar = |n: Node| 1e-5 * self.net.potential(n);
        let held = |r: Handle<Receiver>| self.net.get(r).map_or(0.0, |r| 1e-5 * r.pressure().value());
        let omega = self.shaft.1;
        let screw = self.net.get(self.screw);
        let delivery = screw
            .map_or((0.0, 0.0, 0.0), |s| (60.0 * s.free_air().value(), s.opening(), 1e-3 * s.torque().value() * omega));
        let worst = self.frost.iter().copied().fold(0.0_f64, f64::max) / ICING.1;
        let first = self.breakers.first().filter(|_| self.at_work > 0);
        let breakers = first.map_or((0, 0.0, 0.0, 0.0), |(h, at)| {
            let (rate, energy) = self.net.get(*h).map_or((0.0, 0.0), |h| (h.rate().value(), h.struck().1.value()));
            (self.at_work, bar(*at), rate, energy)
        });
        let (blows, torque) = self.wrench.struck();
        let cold = self.net.get(self.wrench.motor()).map_or(20.0, |m| m.exhaust().to_celsius());
        self.reading = AirReading {
            engine: (omega / RPM, self.torque),
            cranking: self.cranking,
            bottle: held(self.bottle),
            line: held(self.separator),
            delivery,
            breakers,
            frost: worst,
            wrench: (bar(self.lead), cold, blows, torque.value()),
            bowl: self.treated.bowls(&self.net),
            film: (self.treated.film(), self.treated.cold()),
            vessel: self.vessel.reading(&self.net),
            nut: (1e-3 * self.nut.preload().value(), self.nut.resists(true).value(), self.nut.parted()),
            ..self.reading
        };
    }

    /// The free air each breaker at work takes, m³/min.
    #[must_use]
    pub fn takes(&self) -> f64 {
        let first = self.breakers.first().and_then(|(h, _)| self.net.get(*h));
        first.map_or(0.0, |h| 60.0 * h.flow().value() / REFERENCE_DENSITY.value())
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
