//! Scene M5's machine-only part: EV packs cell by cell behind their BMS, each driving its load in staggered bursts;
//! ST-02's cold-crank rigs at −18 °C, each a starting battery into its 10 mΩ crank load for 30 s in each minute; all
//! on one `kn-net-dc` network through `PackLink`; and rail tank wagons, half baffled, braked from 10 m/s by a force
//! as bodies along their track, their slosh pushing back (on rails through the rail coupling after plan 1.14).

use std::time::Instant;

use kn_couple_machines::PackLink;
use kn_math::DVec3;
use kn_net::dc::{Resistor, Switch};
use kn_net::{Domain, Handle, Network, Node};
use kn_storage::cell::Chemistry;
use kn_storage::lithium::cell;
use kn_storage::pack::{Bms, Pack, Thermal};
use kn_storage::tank::{Tank, TankSpec};
use kn_units::{CubicMeters, JoulesPerKelvin, Kelvin, Ohms, Seconds, WattsPerKelvin};

use super::Split;
use crate::machines::specs::starting_battery;

const DT: f64 = 1.0 / 240.0;
const G: f64 = 9.81;
/// An EV pack: 96 NMC cells of 50 Ah in series (about 355 V, 18 kWh; an estimate of a small car's).
const SERIES: usize = 96;
const AMP_HOURS: f64 = 50.0;
/// Its burst load: 2C at its nominal voltage.
const BURST: f64 = 3.7 * 96.0 / (2.0 * AMP_HOURS);
/// The cold-crank rig's load, Ω (ST-02's, §308: about 760 A).
const CRANK: f64 = 0.01;
/// A wagon's tare, kg, and its brake's deceleration of the laden wagon, m/s² (estimates).
const TARE: f64 = 25_000.0;
const BRAKING: f64 = 1.0;

/// A pack or a battery on the network, switched into its load.
struct Loaded {
    pack: Pack,
    link: PackLink,
    switch: Handle<Switch>,
    /// When in each period it switches in, s, and for how long.
    at: f64,
    on: f64,
    period: f64,
}

/// A tank wagon along its track.
struct Wagon {
    tank: Tank,
    speed: f64,
    /// The slosh's push on the wagon last step, N.
    push: f64,
    /// When its brake goes on, s.
    brake_at: f64,
}

/// The yard's state for the tests and the lab.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct YardReading {
    /// Time, s.
    pub time: f64,
    /// The lowest and highest cell voltage in the EV packs, V.
    pub cells: (f64, f64),
    /// The lowest cold-crank battery voltage, V.
    pub cranking: f64,
    /// The largest slosh push on a bare and on a baffled wagon so far, N.
    pub surge: (f64, f64),
    /// Wagons still rolling.
    pub rolling: usize,
}

/// The yard.
pub struct Yard {
    net: Network<f64>,
    packs: Vec<Loaded>,
    rigs: Vec<Loaded>,
    wagons: Vec<Wagon>,
    time: f64,
    reading: YardReading,
}

/// `k` of `n` as a fraction, for staggering.
fn share(k: usize, n: usize) -> f64 {
    let at = |x: usize| f64::from(u32::try_from(x).unwrap_or(u32::MAX));
    at(k) / at(n.max(1))
}

/// An EV pack behind its BMS (the design's NMC window, 400 A, 60 °C, no charge below 0 °C), contactors closed.
fn ev_pack() -> Option<Pack> {
    let thermal = Thermal {
        heat_capacity: JoulesPerKelvin::new(900.0),
        adjacent: WattsPerKelvin::new(1.0),
        cooling: WattsPerKelvin::new(2.0),
        coolant: Kelvin::from_celsius(25.0)?,
    };
    let mut pack = Pack::new(cell(Chemistry::Nmc, AMP_HOURS), SERIES, thermal).with_bms(Bms::new(
        (2.8, 4.2),
        400.0,
        273.15 + 60.0,
        273.15,
    ));
    pack.bms_mut()?.close();
    Some(pack)
}

/// A pack on the network into a load through a switch.
fn load(net: &mut Network<f64>, pack: Pack, ohms: f64, (at, on, period): (f64, f64, f64)) -> Loaded {
    let (pos, out) = (net.node(Domain::Electric), net.node(Domain::Electric));
    let link = PackLink::new(net, pos, Node::REFERENCE);
    let switch = net.add(Switch::new(pos, out));
    net.add(Resistor::new(out, Node::REFERENCE, Ohms::new(ohms)));
    Loaded { pack, link, switch, at, on, period }
}

/// A 95 m³ wagon barrel (ST-06's: 14 × 2.6 × 2.6 m of diesel) half full, with `baffles`, settled at rest.
fn wagon(baffles: u16, brake_at: f64) -> Wagon {
    let spec =
        TankSpec { size: DVec3::new(14.0, 2.6, 2.6), density: 840.0, baffles, pickup: DVec3::new(0.0, -1.28, 0.0) };
    let mut tank = Tank::new(spec, CubicMeters::new(0.5 * 14.0 * 2.6 * 2.6));
    tank.settle(DVec3::new(0.0, G, 0.0));
    Wagon { tank, speed: 10.0, push: 0.0, brake_at }
}

impl Yard {
    /// `packs` EV packs, `rigs` cold-crank rigs and `wagons` wagons. `None` if a battery cannot be built.
    #[must_use]
    pub fn new(packs: usize, rigs: usize, wagons: usize) -> Option<Self> {
        let mut net = Network::<f64>::default();
        let mut p = Vec::with_capacity(packs);
        for k in 0..packs {
            p.push(load(&mut net, ev_pack()?, BURST, (10.0 * share(k, packs), 4.0, 10.0)));
        }
        let mut r = Vec::with_capacity(rigs);
        for k in 0..rigs {
            r.push(load(&mut net, starting_battery(-18.0)?, CRANK, (60.0 * share(k, rigs), 30.0, 60.0)));
        }
        let w = (0..wagons).map(|k| wagon(if k % 2 == 0 { 0 } else { 3 }, 1.0 + 4.0 * share(k, wagons))).collect();
        Some(Self { net, packs: p, rigs: r, wagons: w, time: 0.0, reading: YardReading::default() })
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> YardReading {
        self.reading
    }

    /// One 240 Hz step; the models' share of its time and its whole, s.
    pub fn step(&mut self) -> (f64, f64) {
        let start = Instant::now();
        let dt = Seconds::new(DT);
        let mut models = 0.0;
        for l in self.packs.iter().chain(&self.rigs) {
            let phase = (self.time - l.at).rem_euclid(l.period);
            if let Some(s) = self.net.get_mut(l.switch) {
                s.closed = self.time >= l.at && phase < l.on;
            }
            l.link.before(&mut self.net, &l.pack, dt);
        }
        let mark = Instant::now();
        if self.net.solve(dt).is_ok() {
            self.net.commit();
        }
        let solved = Instant::now();
        let (mut low, mut high, mut cranking) = (f64::INFINITY, 0.0_f64, f64::INFINITY);
        for l in &mut self.packs {
            l.link.after(&self.net, &mut l.pack, dt);
            for &v in l.pack.volts() {
                (low, high) = (low.min(v), high.max(v));
            }
        }
        for l in &mut self.rigs {
            cranking = cranking.min(l.link.after(&self.net, &mut l.pack, dt).voltage.value());
        }
        let mut r = self.reading;
        r.rolling = 0;
        for (k, w) in self.wagons.iter_mut().enumerate() {
            let mass = TARE + w.tank.payload().0.value();
            let braking = self.time >= w.brake_at && w.speed > 0.0;
            let force = if braking { -BRAKING * mass } else { 0.0 };
            // Stopped, its brake holds it.
            let a = if w.speed > 0.0 { (force + w.push) / mass } else { 0.0 };
            w.speed = (w.speed + a * DT).max(0.0);
            let [along, _] = w.tank.advance(DVec3::new(a, G, 0.0), DT);
            w.push = along.0.x;
            let surge = if k % 2 == 0 { &mut r.surge.0 } else { &mut r.surge.1 };
            *surge = surge.max(w.push.abs());
            r.rolling += usize::from(w.speed > 0.0);
        }
        let end = Instant::now();
        models += mark.duration_since(start).as_secs_f64() + end.duration_since(solved).as_secs_f64();
        self.time += DT;
        (r.time, r.cells, r.cranking) = (self.time, (low, high), cranking);
        self.reading = r;
        (models, end.duration_since(start).as_secs_f64())
    }

    /// One 60 fps frame: four steps, timed.
    pub fn frame(&mut self) -> Split {
        let mut split = Split::default();
        for _ in 0..4 {
            let (machines, total) = self.step();
            split.machines += machines * 1e3;
            split.total += total * 1e3;
        }
        split
    }
}
