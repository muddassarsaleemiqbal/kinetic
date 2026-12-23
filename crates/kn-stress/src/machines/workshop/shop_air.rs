//! The compressor that the workshop motor turns, with its tank: a pump of two pistons on the motor's own shaft
//! ([`PistonCompressor`]), a head pipe with a check valve into a 24 L tank, a pressure switch, and the tap that somebody draws from.
//!
//! The pressure switch stops the motor at 8 bar and starts it again at 6. As it stops, a little valve on it lets the head pipe's air
//! out, so that the pump starts against nothing: that is the hiss after a compressor stops. Stuck shut, the pipe stays full and the first stroke
//! meets the whole pressure. A single-phase motor just gets over it from the wall; on a long lead it cannot, and hums until its protector has it.

use kn_net::fluid::{
    AIR as GAS, ATMOSPHERE, GasCheck, PistonCompressor, PistonSpec, REFERENCE_DENSITY, Receiver, Valve, Walls,
};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_units::{
    CubicMeters, CubicMetersPerSecondPascal, Kelvin, Pascals, Radians, RadiansPerSecond, Seconds, WattsPerKelvin,
};

/// What its pistons sweep in a turn, m³, and its rated speed, rad/s.
const SWEPT: f64 = 160e-6;
const RATED: f64 = super::OMEGA_50 / 2.0;
/// The head pipe's and the tank's volumes, m³.
const PIPE: f64 = 2.5e-4;
const TANK: f64 = 0.024;
/// The pressure switch's cut-in and cut-out, bar.
const SWITCH: [f64; 2] = [6.0, 8.0];
/// Sonic conductances, m³/(s Pa): the check valve's, the unloading valve's, and the open tap's, which draws at 7 bar what the pump gives there.
const CHECK: f64 = 6e-8;
const UNLOADS: f64 = 1.5e-9;
const TAP: f64 = 3.0e-9;

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ShopAirReading {
    /// The tank's and the head pipe's gauge pressures, bar.
    pub bar: [f64; 2],
    /// Its head's temperature and its air's as it leaves, °C.
    pub hot: [f64; 2],
    /// What the pump gives and what the tap takes, L/min of free air.
    pub free: [f64; 2],
    /// The torque it takes, N·m.
    pub torque: f64,
    /// The carbon on its valves, 0 to 1.
    pub carbon: f64,
    /// Whether the tap is open, whether the pressure switch has it running, and whether its unloading valve is stuck.
    pub tap: bool,
    /// Whether the pressure switch is closed.
    pub calls: bool,
    /// Whether its unloading valve is stuck shut.
    pub stuck: bool,
}

/// The pump, its pipe and its tank.
pub(super) struct ShopAir {
    net: Network<f64>,
    pump: Handle<PistonCompressor>,
    pipe: Handle<Receiver>,
    tank: Handle<Receiver>,
    unloads: Handle<Valve>,
    tap: Handle<Valve>,
    /// The shaft's angle, rad.
    pub angle: f64,
    pub reading: ShopAirReading,
}

impl ShopAir {
    /// With its tank at `bar`, its tap open, in air of `around`.
    pub fn new(bar: f64, around: Kelvin) -> Self {
        let mut net = Network::<f64>::default();
        let [head, store] = [(); 2].map(|()| net.node(Domain::Pneumatic));
        let spec = PistonSpec::single(CubicMeters::new(SWEPT), 2, RadiansPerSecond::new(RATED));
        let pump = net.add(PistonCompressor::new(head, spec, GAS, (ATMOSPHERE, around)));
        let pipe = net.add(Receiver::new(head, CubicMeters::new(PIPE), GAS, Walls::Isothermal, around));
        let walls = Walls::Conducting(WattsPerKelvin::new(5.0));
        let tank = Receiver::new(store, CubicMeters::new(TANK), GAS, walls, around).charged(Pascals::from_bar(bar));
        let tank = net.add(tank);
        let sonic = CubicMetersPerSecondPascal::new;
        net.add(GasCheck::new(head, store, sonic(CHECK), 0.4));
        let unloads = net.add(Valve::new(head, Node::REFERENCE, sonic(UNLOADS), 0.4));
        let tap = net.add(Valve::new(store, Node::REFERENCE, sonic(TAP), 0.4));
        let reading = ShopAirReading { tap: true, calls: true, bar: [bar, 0.0], ..ShopAirReading::default() };
        Self { net, pump, pipe, tank, unloads, tap, angle: 0.0, reading }
    }

    /// Moves the pressure switch: whether the motor is to run.
    pub fn calls(&mut self) -> bool {
        let [low, high] = SWITCH;
        let r = &mut self.reading;
        r.calls = if r.calls { r.bar[0] < high } else { r.bar[0] < low };
        r.calls
    }

    /// Solves its step of `dt` with the shaft at `rate`, the motor `live` or not: the torque it gives the shaft, and how that falls with the rate.
    pub fn solve(&mut self, rate: f64, live: bool, dt: f64) -> (f64, f64) {
        let r = self.reading;
        if let Some(v) = self.net.get_mut(self.unloads) {
            v.set_opening(if live || r.stuck { 0.0 } else { 1.0 });
        }
        if let Some(v) = self.net.get_mut(self.tap) {
            v.set_opening(if r.tap { 1.0 } else { 0.0 });
        }
        self.turn(rate);
        match self.net.solve(Seconds::new(dt)).ok().and_then(|_| self.net.drive(self.pump)) {
            Some(PortDrive::Torque { torque, damping }) => (torque.value(), damping.value()),
            _ => (0.0, 0.0),
        }
    }

    /// Sets its shaft's rate.
    fn turn(&mut self, rate: f64) {
        let motion = PortMotion::Turning { angle: Radians::new(self.angle), rate: RadiansPerSecond::new(rate) };
        self.net.set_motion(self.pump, motion);
    }

    /// Ends the step, the shaft having gone from the rate it was solved at to `next`.
    pub fn commit(&mut self, was: f64, next: f64, dt: f64) {
        let mean = 0.5 * (was + next);
        self.turn(mean);
        self.net.commit();
        self.angle = (self.angle + mean * dt).rem_euclid(core::f64::consts::TAU);
        let bar = |h: Handle<Receiver>| self.net.get(h).map_or(0.0, |t| t.pressure().value() / 1e5);
        let drawn = self.net.get(self.tap).map_or(0.0, |v| v.flow().value() / REFERENCE_DENSITY.value());
        let r = &mut self.reading;
        r.bar = [self.tank, self.pipe].map(bar);
        if let Some(p) = self.net.get(self.pump) {
            r.hot = p.temperatures().map(Kelvin::to_celsius);
            r.free = [6e4 * p.free_air().value(), 6e4 * drawn];
            (r.torque, r.carbon) = (p.torque().value(), p.carbon());
        }
    }

    /// Its valves full of carbon, or new ones.
    pub fn coke(&mut self) {
        if let Some(p) = self.net.get_mut(self.pump) {
            p.set_carbon(if p.carbon() > 0.5 { 0.0 } else { 1.0 });
        }
    }
}
