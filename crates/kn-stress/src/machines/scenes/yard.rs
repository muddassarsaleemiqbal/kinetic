//! Scene M5's machine-only part: EV packs cell by cell behind their BMS, each driving its load in staggered bursts;
//! ST-02's cold-crank rigs at −18 °C, each a starting battery into its 10 mΩ crank load for 30 s in each minute; all
//! on one `kn-net-dc` network through `PackLink`; and rail tank wagons, half baffled, on plan 1.14's rails, braked
//! from 10 m/s by their air brakes over the first 4 s, staggered, their slosh pushing back
//! ([`crate::machines::tanker`], plan 1.19).

use std::time::Instant;

use kn_couple_machines::PackLink;
use kn_net::dc::{Resistor, Switch};
use kn_net::{Domain, Handle, Network, Node};
use kn_storage::pack::Pack;
use kn_terrain_world::least;
use kn_units::{Ohms, Seconds};
use rayon::prelude::*;

use super::Split;
use crate::machines::specs::{EV_AMP_HOURS, ev_pack, starting_battery};
use crate::machines::tanker::Siding;
use crate::save::part;

const DT: f64 = 1.0 / 240.0;
/// The EV pack's burst load: 2C at its nominal voltage.
const BURST: f64 = 3.7 * 96.0 / (2.0 * EV_AMP_HOURS);
/// The cold-crank rig's load, Ω (ST-02's, §308: about 760 A).
const CRANK: f64 = 0.01;
/// About how long a pack takes before or after the network's step, µs.
const PACK: usize = 4;
/// The wagons' speed before their brakes, m/s.
const SPEED: f64 = 10.0;

/// A pack or a battery on the network, switched into its load.
#[derive(serde::Serialize, serde::Deserialize)]
struct Loaded {
    pack: Pack,
    link: PackLink,
    switch: Handle<Switch>,
    /// When in each period it switches in, s, and for how long.
    at: f64,
    on: f64,
    period: f64,
}

/// The yard's state for the tests and the lab.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct YardReading {
    /// Time, s.
    pub time: f64,
    /// The lowest and highest cell voltage in the EV packs, V.
    pub cells: (f64, f64),
    /// The lowest cold-crank battery voltage, V.
    pub cranking: f64,
    /// The largest braking surge on a bare and on a baffled wagon so far, N.
    pub surge: (f64, f64),
    /// Wagons still rolling.
    pub rolling: usize,
}

/// The yard.
pub struct Yard {
    net: Network<f64>,
    packs: Vec<Loaded>,
    rigs: Vec<Loaded>,
    wagons: Siding,
    /// When each wagon's brake goes on, s.
    brakes: Vec<f64>,
    time: f64,
    reading: YardReading,
}

/// `k` of `n` as a fraction, for staggering.
fn share(k: usize, n: usize) -> f64 {
    let at = |x: usize| f64::from(u32::try_from(x).unwrap_or(u32::MAX));
    at(k) / at(n.max(1))
}

/// A pack on the network into a load through a switch.
fn load(net: &mut Network<f64>, pack: Pack, ohms: f64, (at, on, period): (f64, f64, f64)) -> Loaded {
    let (pos, out) = (net.node(Domain::Electric), net.node(Domain::Electric));
    let link = PackLink::new(net, pos, Node::REFERENCE);
    let switch = net.add(Switch::new(pos, out));
    net.add(Resistor::new(out, Node::REFERENCE, Ohms::new(ohms)));
    Loaded { pack, link, switch, at, on, period }
}

impl Yard {
    /// `packs` EV packs, `rigs` cold-crank rigs and `wagons` wagons. `None` if a battery or a wagon cannot be built.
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
        let baffles: Vec<u16> = (0..wagons).map(|k| if k % 2 == 0 { 0 } else { 3 }).collect();
        let siding = Siding::new(&baffles, SPEED)?;
        let brakes = (0..wagons).map(|k| 1.0 + 4.0 * share(k, wagons)).collect();
        let reading = YardReading::default();
        Some(Self { net, packs: p, rigs: r, wagons: siding, brakes, time: 0.0, reading })
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> YardReading {
        self.reading
    }

    /// Each wagon: how fast its first axle turns, rad/s, and whether it still rolls and is being braked.
    pub fn wagons(&self) -> impl Iterator<Item = (f64, bool, bool)> {
        self.brakes.iter().enumerate().map(|(k, &at)| {
            let rolls = self.wagons.reading(k).is_some_and(|w| w.stopped.is_none());
            (self.wagons.axle(k).unwrap_or(0.0), rolls, self.time >= at)
        })
    }

    /// One 240 Hz step; the models' share of its time and its whole, s.
    pub fn step(&mut self) -> (f64, f64) {
        let start = Instant::now();
        let dt = Seconds::new(DT);
        let mut models = 0.0;
        // The packs are looked at side by side, and put on the network in their order.
        let few = least(self.packs.len() + self.rigs.len(), PACK);
        let mut all: Vec<&mut Loaded> = self.packs.iter_mut().chain(&mut self.rigs).collect();
        let lines: Vec<_> = all.par_iter_mut().with_min_len(few).map(|l| l.pack.stamp(dt)).collect();
        for (l, line) in all.into_iter().zip(lines) {
            let phase = (self.time - l.at).rem_euclid(l.period);
            if let Some(s) = self.net.get_mut(l.switch) {
                s.closed = self.time >= l.at && phase < l.on;
            }
            l.link.stamp(&mut self.net, line);
        }
        let mark = Instant::now();
        if self.net.solve(dt).is_ok() {
            self.net.commit();
        }
        let solved = Instant::now();
        let net = &self.net;
        let mut all: Vec<&mut Loaded> = self.packs.iter_mut().chain(&mut self.rigs).collect();
        let after = |l: &mut &mut Loaded| l.link.after(net, &mut l.pack, dt).voltage.value();
        let across: Vec<f64> = all.par_iter_mut().with_min_len(few).map(after).collect();
        let (mut low, mut high) = (f64::INFINITY, 0.0_f64);
        for &v in self.packs.iter().flat_map(|l| l.pack.volts()) {
            (low, high) = (low.min(v), high.max(v));
        }
        let cranking = across.iter().skip(self.packs.len()).fold(f64::INFINITY, |low, &v| low.min(v));
        let packed = Instant::now();
        for (k, &at) in self.brakes.iter().enumerate() {
            if self.time >= at {
                self.wagons.brake_one(k);
            }
        }
        let (wagons, _) = self.wagons.step_timed();
        let mut r = self.reading;
        r.rolling = 0;
        for k in 0..self.wagons.len() {
            let Some(w) = self.wagons.reading(k) else { continue };
            let surge = if k % 2 == 0 { &mut r.surge.0 } else { &mut r.surge.1 };
            *surge = surge.max(w.surge);
            r.rolling += usize::from(w.stopped.is_none());
        }
        let end = Instant::now();
        models += mark.duration_since(start).as_secs_f64() + packed.duration_since(solved).as_secs_f64() + wagons;
        self.time += DT;
        (r.time, r.cells, r.cranking) = (self.time, (low, high), cranking);
        self.reading = r;
        (models, end.duration_since(start).as_secs_f64())
    }

    /// One 60 fps frame: four steps, timed.
    pub fn frame(&mut self) -> Split {
        kn_physics::wide(|| {
            let mut split = Split::default();
            for _ in 0..4 {
                let (machines, total) = self.step();
                split.machines += machines * 1e3;
                split.total += total * 1e3;
            }
            split
        })
    }

    /// Its save: its network's, its packs, its wagons' and where it is in its schedule.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let net = self.net.save().map_err(|e| format!("saving the yard's network: {e}"))?;
        let at = (self.time, self.reading);
        part::write(&(net, &self.packs, &self.rigs, self.wagons.save()?, at), "the yard")
    }

    /// Reads [`Self::save`]'s bytes back into a yard of the same packs, rigs and wagons.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save; what was read before the error is then kept, and it is not to be stepped.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (net, packs, rigs, wagons, at): (Vec<u8>, Vec<Loaded>, Vec<Loaded>, Vec<u8>, _) =
            part::read(bytes, "the yard")?;
        part::same("the packs", packs.len(), self.packs.len())?;
        part::same("the rigs", rigs.len(), self.rigs.len())?;
        self.net.load(&net).map_err(|e| format!("reading the yard's network: {e}"))?;
        self.wagons.load(&wagons)?;
        (self.packs, self.rigs) = (packs, rigs);
        (self.time, self.reading) = at;
        Ok(())
    }
}
