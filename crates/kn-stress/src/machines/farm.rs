//! Bench 2's genset farm (`machines.md` §6.2; MECH-06, AC-08, AC-09, EM-04 through the coupling): MECH-06's sets, each
//! its engine, its alternator on `kn-net-ac` through the Norton handoff and its AVR, on one 400 V bus through their own
//! breakers, with the load in switchable blocks.
//!
//! - **Frames.** The sets on the bus share its frame, at their centre of inertia (`sharing::reference`); a set whose
//!   breaker is open turns in its own (Kundur §13.1; `docs/decisions.md` §199). The synchroscope compares the two.
//! - **Synchronising** (`machines-electric.md` §4.3): an auto-synchroniser trims the incoming set's governor to a slip of
//!   +0.05 Hz over the bus and its AVR to the bus's voltage, and closes its breaker the step the sync-check relay
//!   permits (IEEE 1547's 3 %, 0.1 Hz, 10°).
//! - **Sharing.** On their droop lines alone, or over a load-share line: each closed set's governor trims its set speed
//!   toward the mean per-unit load and the bus back to 50 Hz (an isochronous load-sharing controller; the gains are
//!   estimates).
//! - **Protection.** Each set's relay opens its breaker when the others turn it as a motor (its fuel cut, [`Set::fuel`]), when it
//!   has lost its field ([`Set::excite`]), or when it slips a pole (`synchronous::protection`). Its breaker can be shut on the bus out of
//!   phase by hand ([`Farm::force`]).

mod set;
mod warmth;

pub use kn_electric_machine::synchronous::protection::Trip;
use kn_electric_machine::synchronous::sharing::{Rotor, reference};
use kn_electric_machine::synchronous::synchroscope::{Reading, Side, SyncCheck, read};
use kn_math::Complex;
use kn_net::ac::{Breaker, Load};
use kn_net::{Domain, Handle, Network, Node};
use kn_units::{Hertz, KilogramMetersSquared, Radians, RadiansPerSecond, Seconds, Volts, Watts};

use set::NOMINAL;
pub use set::{Set, SetReading};
pub use warmth::WarmthReading;

use crate::machines::specs::{Genset, SET_SPEED};
use crate::save::part;

const DT: f64 = 1.0 / 240.0;
/// Load blocks: ten, each a tenth of a set's 100 kVA at 0.8 PF lagging.
const BLOCKS: usize = 10;
/// The synchroniser's slip over the bus, Hz: the incoming set a little fast, so it takes load as it closes.
const SLIP: f64 = 0.05;

/// How far each set's speed pickup reads off, a share of rated: one a little high, the next a little low (an estimate of
/// two untrimmed governors').
const PICKUP: f64 = 3e-4;

/// How closed sets share the load.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Sharing {
    /// Each on its governor's droop line alone.
    Droop,
    /// Over a load-share line, the frequency restored to 50 Hz.
    Line,
}

/// The farm's reading.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FarmReading {
    /// Time, s.
    pub time: f64,
    /// The bus's frequency, Hz.
    pub hertz: f64,
    /// The bus's voltage, per unit.
    pub volts: f64,
    /// The load switched in, a fraction of the farm's rated load (one set's rating, or every set's in a fleet).
    pub load: f64,
    /// The synchroscope on the set being synchronised, if any.
    pub scope: Option<(usize, Reading)>,
}

/// A farm of gensets on one bus.
pub struct Farm {
    make: Genset,
    net: Network<Complex>,
    bus: [Node; 3],
    sets: Vec<Set>,
    blocks: Vec<Handle<Load>>,
    frame: (f64, f64),
    time: f64,
    sharing: Sharing,
    /// The set cut off the load-share line, if any.
    cut: Option<usize>,
    synchronising: Option<usize>,
    check: SyncCheck,
    load: f64,
    /// Seconds spent in the network's solve since last taken.
    solving: f64,
    reading: FarmReading,
}

impl Farm {
    /// A farm of sets at `rpms` with governor droop `droop`, the first `closed` of them on the bus. `None` if an engine
    /// cannot be built.
    #[must_use]
    pub fn new(rpms: &[f64], droop: f64, closed: usize) -> Option<Self> {
        Self::build(Genset::Hundred, (rpms, droop), closed, 1)
    }

    /// `count` sets on 4 % droop, all on the bus, the load blocks each a tenth of the farm's rating: scene M3's.
    #[must_use]
    pub fn fleet(count: usize) -> Option<Self> {
        Self::fleet_of(Genset::Hundred, count)
    }

    /// [`Self::fleet`] of another size of set.
    #[must_use]
    pub fn fleet_of(make: Genset, count: usize) -> Option<Self> {
        let rpms = vec![SET_SPEED * 30.0 / core::f64::consts::PI; count];
        Self::build(make, (&rpms, 0.04), count, count)
    }

    /// The farm, its blocks each a tenth of `rated` sets' rating.
    fn build(make: Genset, (rpms, droop): (&[f64], f64), closed: usize, rated: usize) -> Option<Self> {
        let mut net = Network::<Complex>::default();
        net.set_frequency(RadiansPerSecond::new(NOMINAL));
        let bus: [Node; 3] = core::array::from_fn(|_| net.node(Domain::Electric));
        let mut sets = Vec::with_capacity(rpms.len());
        for (k, &rpm) in rpms.iter().enumerate() {
            sets.push(Set::new(&mut net, make, bus, (rpm, droop), k < closed)?);
        }
        let phase = make.alternator().phase_voltage();
        let block = Watts::new(0.8 * make.alternator().rating.value() * count(rated) / f64::from(10_u8) / 3.0);
        let blocks = (0..BLOCKS)
            .map(|_| {
                let mut load =
                    Load::star([bus[0], bus[1], bus[2], Node::REFERENCE], [block; 3], 0.8, Volts::new(phase), NOMINAL);
                load.on = [false; 3];
                net.add(load)
            })
            .collect();
        let reading = FarmReading { time: 0.0, hertz: 50.0, volts: 0.0, load: 0.0, scope: None };
        Some(Self {
            make,
            net,
            bus,
            sets,
            blocks,
            frame: (0.0, NOMINAL),
            time: 0.0,
            sharing: Sharing::Droop,
            cut: None,
            synchronising: None,
            check: SyncCheck::IEEE_1547,
            load: 0.0,
            solving: 0.0,
            reading,
        })
    }

    /// One isochronous set on the bus: MECH-06's block-load bench.
    #[must_use]
    pub fn single() -> Option<Self> {
        Self::new(&[1500.0], 0.0, 1)
    }

    /// Two sets on 4 % droop, the second off the bus and turning at 1,485 rpm: the synchronising bench.
    #[must_use]
    pub fn pair() -> Option<Self> {
        Self::new(&[1500.0, 1485.0], 0.04, 1)
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// Its network and its bus, for a load of the caller's own (a motor's motion is set before [`Self::step_with`], which hands back the
    /// network to read its torque).
    pub(crate) const fn wiring(&mut self) -> (&mut Network<Complex>, [Node; 3]) {
        (&mut self.net, self.bus)
    }

    /// The sets.
    #[must_use]
    pub fn sets(&self) -> &[Set] {
        &self.sets
    }

    /// The sets, to command.
    pub fn sets_mut(&mut self) -> &mut [Set] {
        &mut self.sets
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> FarmReading {
        self.reading
    }

    /// How closed sets share.
    pub fn set_sharing(&mut self, sharing: Sharing) {
        self.sharing = sharing;
    }

    /// Cuts set `k` off the load-share line, or joins the line up again.
    pub const fn cut_line(&mut self, k: Option<usize>) {
        self.cut = k;
    }

    /// The set cut off the load-share line, if any.
    #[must_use]
    pub const fn line_cut(&self) -> Option<usize> {
        self.cut
    }

    /// Switches in the load blocks nearest `fraction` of one set's rating (0 to 1, in tenths).
    pub fn set_load(&mut self, fraction: f64) {
        let on = fraction.clamp(0.0, 1.0) * 10.0;
        for (k, &b) in self.blocks.iter().enumerate() {
            let lit = f64::from(u8::try_from(k).unwrap_or(u8::MAX)) + 0.5 < on;
            if let Some(l) = self.net.get_mut(b) {
                l.on = [lit; 3];
            }
        }
        self.load =
            count((0..BLOCKS).filter(|&k| f64::from(u8::try_from(k).unwrap_or(u8::MAX)) + 0.5 < on).count()) / 10.0;
    }

    /// One step, and the seconds its network's solve took.
    pub fn step_timed(&mut self) -> f64 {
        self.step();
        core::mem::take(&mut self.solving)
    }

    /// Starts synchronising set `k` onto the bus.
    pub fn synchronise(&mut self, k: usize) {
        if let Some(s) = self.sets.get_mut(k).filter(|s| !s.reading().closed) {
            s.reset();
            self.synchronising = Some(k);
        }
    }

    /// The bus's frame, its angle and electrical frequency, for another source on its network. With no set on the bus nothing turns it but
    /// what else feeds it, so it stands at 50 Hz.
    pub(crate) fn settle_frame(&mut self) -> (f64, f64) {
        if !(0..self.sets.len()).any(|k| self.closed(k)) {
            self.frame.1 = NOMINAL;
        }
        self.frame
    }

    /// Closes set `k`'s breaker by hand, whatever the synchroscope says.
    pub fn force(&mut self, k: usize) {
        self.synchronising = None;
        let Some(s) = self.sets.get_mut(k).filter(|s| !s.reading().closed) else { return };
        s.reset();
        if let Some(b) = self.net.get_mut(s.breaker) {
            b.close();
        }
    }

    /// The synchroscope on set `k` against the bus.
    #[must_use]
    pub fn scope(&self, k: usize) -> Option<Reading> {
        let [a, _, _] = self.bus;
        let bus = Side {
            voltage: self.net.potential(a),
            frame: Radians::new(self.frame.0),
            frequency: RadiansPerSecond::new(self.frame.1),
        };
        let set = self.sets.get(k)?;
        let own =
            Side { voltage: set.phasor(), frame: Radians::new(set.own.0), frequency: RadiansPerSecond::new(set.own.1) };
        Some(read(own, bus))
    }

    /// Opens set `k`'s breaker.
    pub fn open(&mut self, k: usize) {
        if let Some(b) = self.sets.get(k).map(|s| s.breaker)
            && let Some(b) = self.net.get_mut(b)
        {
            b.open();
        }
    }

    fn closed(&self, k: usize) -> bool {
        self.sets.get(k).and_then(|s| self.net.get(s.breaker)).is_some_and(Breaker::closed)
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        self.step_with(|_| {});
    }

    /// [`Self::step`], `read` looking at the network once it is solved and before it is committed: what a motor on it gives its shaft.
    pub(crate) fn step_with(&mut self, read: impl FnOnce(&Network<Complex>)) {
        let on: Vec<bool> = (0..self.sets.len()).map(|k| self.closed(k)).collect();
        let rotors: Vec<Rotor> = self
            .sets
            .iter()
            .zip(&on)
            .filter(|(_, c)| **c)
            .map(|(s, _)| Rotor {
                inertia: KilogramMetersSquared::new(self.make.inertia()),
                poles: self.make.alternator().poles,
                speed: RadiansPerSecond::new(s.omega),
            })
            .collect();
        self.frame.1 = reference(&rotors).map_or(self.frame.1, |w| w.value());
        self.net.set_frequency(RadiansPerSecond::new(self.frame.1));
        let frames: Vec<(f64, f64)> =
            self.sets.iter().zip(&on).map(|(s, &c)| if c { self.frame } else { s.own }).collect();
        for (s, &f) in self.sets.iter_mut().zip(&frames) {
            s.stamp(&mut self.net, f);
        }
        let solve = std::time::Instant::now();
        if self.net.solve(Seconds::new(DT)).is_ok() {
            read(&self.net);
            self.net.commit();
        }
        self.solving += solve.elapsed().as_secs_f64();
        for (s, &f) in self.sets.iter_mut().zip(&frames) {
            s.advance(&mut self.net, f, DT);
        }
        for k in 0..self.sets.len() {
            if self.sets.get(k).is_some_and(|s| s.trip().is_some()) {
                self.open(k);
            }
        }
        let scope = self.synchronise_step();
        if self.sharing == Sharing::Line {
            self.share(&on);
        }
        self.frame.0 += DT * self.frame.1;
        for s in &mut self.sets {
            s.own = (s.own.0 + DT * s.electrical(), s.electrical());
        }
        self.time += DT;
        let [a, _, _] = self.bus;
        let v = self.net.potential(a);
        self.reading = FarmReading {
            time: self.time,
            hertz: self.frame.1 / (2.0 * core::f64::consts::PI),
            volts: v.abs() / self.make.alternator().phase_voltage(),
            load: self.load,
            scope,
        };
    }

    /// The auto-synchroniser's step: reads the scope, trims the incoming set, closes when the relay permits.
    fn synchronise_step(&mut self) -> Option<(usize, Reading)> {
        let k = self.synchronising?;
        let r = self.scope(k)?;
        let [a, _, _] = self.bus;
        let bus = self.net.potential(a).abs();
        let set = self.sets.get_mut(k)?;
        let target = self.frame.1 + 2.0 * core::f64::consts::PI * SLIP;
        let p = f64::from(self.make.alternator().poles) / 2.0;
        let trim = 0.5 * (target - set.electrical()) / p;
        set.set_setpoint(set.setpoint() + DT * trim);
        set.set_voltage(bus / self.make.alternator().phase_voltage());
        if bus > 0.0 && self.check.permits(&r) {
            if let Some(b) = self.net.get_mut(set.breaker) {
                b.close();
            }
            set.set_voltage(1.0);
            self.synchronising = None;
        }
        Some((k, r))
    }

    /// The load-share line: each closed set's set speed moves toward the mean per-unit load of those on the line and the
    /// bus toward 50 Hz, as its own pickup reads it. A set cut off the line hears only itself, so its governor and the
    /// rest's each put the frequency right by its own pickup, and the load walks from the one to the other for good.
    fn share(&mut self, on: &[bool]) {
        let rated = 0.8 * self.make.alternator().rating.value();
        let mean = |loads: &[f64]| loads.iter().sum::<f64>() / count(loads.len()).max(1.0);
        let heard: Vec<f64> = self
            .sets
            .iter()
            .zip(on)
            .enumerate()
            .filter(|(k, (_, c))| **c && self.cut != Some(*k))
            .map(|(_, (s, _))| s.reading().power / rated)
            .collect();
        let restore = (NOMINAL - self.frame.1) / NOMINAL;
        for (k, (s, _)) in self.sets.iter_mut().zip(on).enumerate().filter(|(_, (_, c))| **c) {
            let own = s.reading().power / rated;
            let of = if self.cut == Some(k) { own } else { mean(&heard) };
            let pickup = if k % 2 == 0 { PICKUP } else { -PICKUP };
            let trim = (0.5 * (of - own) + 0.5 * (restore + pickup)) * SET_SPEED;
            s.set_setpoint(s.setpoint() + DT * trim);
        }
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.time + seconds;
        while self.time < end - 0.5 * DT {
            self.step();
        }
    }

    /// The synchroniser's set, while one is synchronising.
    #[must_use]
    pub const fn synchronising(&self) -> Option<usize> {
        self.synchronising
    }

    /// The bus frequency, Hz.
    #[must_use]
    pub fn hertz(&self) -> Hertz {
        Hertz::new(self.reading.hertz)
    }

    /// Its save: its network's, its sets and its controls.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let net = self.net.save().map_err(|e| format!("saving the farm's network: {e}"))?;
        let at = (self.frame, self.time, self.sharing, self.synchronising, self.load);
        part::write(&(net, &self.sets, at, self.reading), "the farm")
    }

    /// Reads [`Self::save`]'s bytes back into a farm of the same sets.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save; what was read before the error is then kept, and it is not to be stepped.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (net, sets, at, reading): (Vec<u8>, Vec<Set>, _, _) = part::read(bytes, "the farm")?;
        part::same("the sets", sets.len(), self.sets.len())?;
        self.net.load(&net).map_err(|e| format!("reading the farm's network: {e}"))?;
        (self.frame, self.time, self.sharing, self.synchronising, self.load) = at;
        (self.sets, self.reading) = (sets, reading);
        Ok(())
    }
}

/// A count as a float.
fn count(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap_or(u32::MAX))
}

#[cfg(test)]
mod tests;
