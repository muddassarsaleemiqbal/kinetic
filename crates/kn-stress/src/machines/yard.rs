//! Bench 2's switchyard (`docs/catalogue/ac-power.md`, `power-electronics.md`; `PLAN.md` §17.6a, §23.1): an 11 kV feeder, a 630 kVA transformer and
//! the 400 V board of a workshop with a big drive and a bank of capacitors.
//!
//! - **Switching the transformer on** magnetises its cores from wherever the wave and the flux they kept stand (`Magnetising`): up to ten times its
//!   rated current for some tenths of a second, never twice the same. **The yard's relay** sees it through its current transformers, and set
//!   low enough to see an arc on the board it takes it for a short circuit, unless it looks for the second harmonic that only an inrush has.
//! - **A spanner on the bars** strikes an arc (`Arc`). It draws half of a bolted fault's current, so the board's breaker, set by the bolted fault,
//!   waits on its bimetal while the arc burns, and the relay counts; the relay's low setting or the breaker's maintenance switch end it in a twentieth of a second. What
//!   that is worth is in joules a square centimetre on whoever holds the spanner.
//! - **The bank** brings the board's power factor up and stands in parallel with the transformer's reactance, so that the two resonate near the
//!   drive's seventh harmonic with all its steps in. The drive's harmonics run on networks of their own, one each, at their own frequencies; the
//!   cans carry the sum, heat, and lose a step when its over-pressure disconnector opens. A reactor in each step moves the resonance under the fifth.
//! - **A surge** that lightning sends down the feeder leaves six kilovolts on the board, and the drive takes two and a half. Its three surge protectors ([`SurgeProtector`]) let through one, and wear by it, until they leak, warm and let go.
//! - **A lead off** the relay's current transformers and the relay is blind, with thousands of volts on the lead's two ends.

use kn_math::Complex;
use kn_net::Handle;
use kn_net::ac::{Cabinet, CurrentTransformer, Injection, Leak, SurgeProtector};
use kn_net::control::Regulator;
use kn_net::protection::{Dependence, InverseTime, Relay};
use kn_units::{Amps, Kelvin, Meters, Ohms, RadiansPerSecond, Seconds, Volts, Watts};

use super::specs::OMEGA_50;

mod wiring;
use wiring::{BOARD, HIGH, PHASE, RATING, Rest, STEP, STEPS, TRIPS, Wires, harmonic, lay, rest};

const DT: f64 = 1.0 / 240.0;
/// The harmonics that are followed.
const ORDERS: [u32; 4] = [5, 7, 11, 13];
/// The current transformers: primary amps to one, their knee, V, and their burden, Ω. And the feeder's inductance over its resistance with the
/// transformer's, s.
const CTS: (f64, f64, f64) = (40.0, 100.0, 3.0);
const LASTS: f64 = 0.02;
/// The relay's pickup, a multiple of the transformer's rated current, its dial, long enough for the breakers on the board to go first, and its instantaneous stage set by the bolted fault and by an arc.
const PICKUP: (f64, f64) = (1.5, 0.4);
const STAGES: (f64, f64) = (30.0, 3.0);
/// The second harmonic that holds it, a share of the fundamental.
const SECOND: f64 = 0.15;
/// How long the yard's breaker takes to open, s.
const OPENS: f64 = 0.06;
/// What a can's disconnector opens by: 1.3 times its rated current for good (IEC 60831-1), its heat's time shortened for the bench to two minutes.
const CANS: InverseTime = InverseTime { exponent: 2.0, k: 1.3, tau: Seconds::new(120.0) };
/// Where whoever holds the spanner stands, m.
const STANDS: f64 = 0.45;
/// The drive's steps, W, the voltage it gives up under, a share of rated, and how long after that it tries again, s.
pub const DRIVES: [f64; 6] = [0.0, 60e3, 120e3, 180e3, 240e3, 300e3];
const GIVES_UP: f64 = 0.65;
const TRIES: f64 = 5.0;
/// A surge down the feeder: its crest through the protectors, A, what it leaves on a board without them, V, and what the drive takes (IEC 60664-1's category II at 400 V), V.
const SURGE: (f64, f64, f64) = (32e3, 6_000.0, 2_500.0);

/// How the yard's relay is set.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Setting {
    /// Its instantaneous stage over anything a fault on the board can draw.
    #[default]
    Bolted,
    /// Low enough to see an arc on the board.
    Low,
    /// The same, held while the current's second harmonic is an inrush's.
    Held,
}

impl Setting {
    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Bolted => Self::Low,
            Self::Low => Self::Held,
            Self::Held => Self::Bolted,
        }
    }

    fn relay(self) -> Relay {
        let rated = RATING / (libm::sqrt(3.0) * HIGH);
        let stage = if matches!(self, Self::Bolted) { STAGES.0 } else { STAGES.1 };
        let restraint = matches!(self, Self::Held).then_some(SECOND);
        let pickup = Amps::new(PICKUP.0 * rated);
        Relay::new(Dependence::Extremely, pickup, PICKUP.1, Some(Amps::new(stage * rated)), restraint)
    }
}

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct YardReading {
    /// Time, s.
    pub time: f64,
    /// Whether the yard's breaker and the board's are closed.
    pub closed: [bool; 2],
    /// The feeder's worst line: its RMS current and its wave's peak, multiples of the transformer's rated current.
    pub feeds: (f64, f64),
    /// The most that peak has been since the transformer was last switched on.
    pub inrush: f64,
    /// The second harmonic over the fundamental, and the cores' constant fluxes, multiples of rated.
    pub second: f64,
    /// Those fluxes.
    pub flux: [f64; 3],
    /// What the relay's current transformers tell it, multiples of rated, how far it has counted, and whether the harmonic holds it.
    pub relay: (f64, f64, bool),
    /// The board's voltage, a share of rated, and its distortion.
    pub board: (f64, f64),
    /// What the board draws, W and var, and the drive's part, W.
    pub draws: (f64, f64),
    /// The drive's power, W.
    pub drive: f64,
    /// The steps that are in and those lost, and a step's current, a multiple of its rated.
    pub bank: (usize, usize),
    /// That current.
    pub cans: f64,
    /// The arc: whether it burns, its current, kA, how long it has burnt, s, and what it has left on whoever stands before it, J/cm².
    pub arc: (bool, f64, f64, f64),
    /// How far away it burns skin, m.
    pub reach: f64,
    /// The surge protectors: how worn they are, a share of their lives, how warm, °C, whether their windows are red, and the last surge that the board saw, V.
    pub surge: (f64, f64, bool, f64),
    /// Whether that has killed the drive.
    pub dead: bool,
    /// What is on the open ends of the relay's current transformers, V; nothing with their loops closed.
    pub ends: f64,
    /// Whether every step's networks have settled.
    pub settled: bool,
}

/// The bench.
pub struct Yard {
    wires: Wires,
    rest: Rest,
    orders: Vec<(Wires, Handle<Injection>, u32)>,
    detuned: bool,
    cts: [CurrentTransformer; 3],
    setting: Setting,
    relay: Relay,
    /// How long until the yard's breaker has opened, once told to.
    opening: Option<f64>,
    regulator: Regulator,
    /// Each step's cans' heat and whether it is lost.
    cans: [(f64, bool); STEPS],
    drive: usize,
    /// How long until the drive tries again.
    rests: f64,
    maintenance: bool,
    burnt: f64,
    /// The surge protectors, one for each phase, and what they leak.
    guards: [SurgeProtector; 3],
    leaks: [Handle<Leak>; 3],
    reading: YardReading,
}

fn most(v: [f64; 3]) -> f64 {
    v.into_iter().fold(0.0, f64::max)
}

impl Yard {
    /// The yard live and its board loaded, its bank with reactors if `detuned`.
    #[must_use]
    pub fn new(detuned: bool) -> Self {
        let mut wires = lay(1, detuned);
        let rest = rest(&mut wires);
        let bars = wires.bars;
        let leaks = bars.map(|n| wires.net.add(Leak::new(n, kn_net::Node::REFERENCE)));
        let orders = ORDERS.map(|n| {
            let (w, i) = harmonic(n, detuned);
            (w, i, n)
        });
        let (ratio, knee, burden) = CTS;
        let ct = CurrentTransformer::new(ratio, Volts::new(knee), RadiansPerSecond::new(OMEGA_50), Ohms::new(burden));
        let steps = [STEP; STEPS];
        Self {
            wires,
            rest,
            orders: orders.into(),
            detuned,
            cts: [ct; 3],
            setting: Setting::default(),
            relay: Setting::default().relay(),
            opening: None,
            regulator: Regulator::new(0.98, &steps, Seconds::new(1.5), Seconds::new(20.0)),
            cans: [(0.0, false); STEPS],
            drive: 2,
            rests: 0.0,
            maintenance: false,
            burnt: 0.0,
            guards: [SurgeProtector::class_two(Kelvin::STANDARD_AMBIENT); 3],
            leaks,
            reading: YardReading { settled: true, ..YardReading::default() },
        }
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> YardReading {
        self.reading
    }

    /// Whether its bank has reactors.
    #[must_use]
    pub const fn detuned(&self) -> bool {
        self.detuned
    }

    /// How its relay is set.
    #[must_use]
    pub const fn setting(&self) -> Setting {
        self.setting
    }

    /// Sets its relay.
    pub fn set(&mut self, setting: Setting) {
        self.setting = setting;
        self.relay = setting.relay();
    }

    /// Opens or closes the yard's breaker, 0, or the board's, 1, by hand; says whether it is closed.
    pub fn throw(&mut self, which: usize) -> bool {
        let Some(b) = self.wires.breakers.get(which).and_then(|b| self.wires.net.get_mut(*b)) else { return false };
        if b.closed() {
            b.open();
        } else {
            b.close();
        }
        let closed = b.closed();
        if which == 0 {
            self.opening = None;
            self.relay.reset();
            self.reading.inrush = 0.0;
        }
        closed
    }

    /// The board's breaker's maintenance switch, on or off; says which.
    pub fn maintain(&mut self) -> bool {
        self.maintenance = !self.maintenance;
        let times = if self.maintenance { TRIPS.1 } else { TRIPS.0 };
        if let Some(b) = self.wires.net.get_mut(self.wires.breakers[1]) {
            b.set_magnetic(Amps::new(times * BOARD));
        }
        self.maintenance
    }

    /// Whether that switch is on.
    #[must_use]
    pub const fn maintenance(&self) -> bool {
        self.maintenance
    }

    /// Lets a spanner fall across the board's bars.
    pub fn drop_spanner(&mut self) {
        if let Some(a) = self.wires.net.get_mut(self.rest.arc) {
            a.strike();
        }
        self.burnt = 0.0;
    }

    /// Steps the drive's power up or down; says what it takes, W.
    pub fn push(&mut self, more: bool) -> f64 {
        self.drive = if more { (self.drive + 1).min(DRIVES.len() - 1) } else { self.drive.saturating_sub(1) };
        self.takes()
    }

    fn takes(&self) -> f64 {
        if self.reading.dead { 0.0 } else { DRIVES.get(self.drive).copied().unwrap_or(0.0) }
    }

    /// New cans in every step that has lost its own, new cartridges in the surge protectors and a new drive.
    pub fn mend(&mut self) {
        self.cans = [(0.0, false); STEPS];
        self.guards = [SurgeProtector::class_two(Kelvin::STANDARD_AMBIENT); 3];
        (self.reading.dead, self.reading.surge.3) = (false, 0.0);
    }

    /// Lightning strikes near the feeder; says what the board saw of it, V.
    pub fn surge(&mut self) -> f64 {
        let (crest, bare, takes) = SURGE;
        let left = self.guards.each_mut().map(|g| g.surge(Amps::new(crest)).map_or(bare, |c| c.residual.value()));
        let worst = most(left);
        self.reading.surge.3 = worst;
        self.reading.dead |= worst > takes;
        worst
    }

    /// Takes the lead off the relay's current transformers, or puts it back; says whether it is off.
    pub fn unlead(&mut self) -> bool {
        let open = !self.cts[0].open;
        for ct in &mut self.cts {
            ct.open = open;
        }
        open
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let dt = Seconds::new(DT);
        self.switch(dt);
        self.feed();
        let settled = self.wires.net.step(dt).is_ok_and(|r| r.converged);
        self.reading.settled &= settled;
        self.relays(dt);
        let (volts, cans) = self.resonate(dt);
        self.heat(cans, dt);
        self.guard(dt);
        self.reading.time += DT;
        self.read(volts, cans);
    }

    /// The bank's regulator, and every network's switches as the first's stand.
    fn switch(&mut self, dt: Seconds) {
        let live = self.reading.board.0 > 0.8;
        self.regulator.step(self.reading.draws, !live, dt);
        for ((s, on), (_, lost)) in self.wires.bank.iter().zip(self.regulator.steps()).zip(self.cans) {
            if let Some(k) = self.wires.net.get_mut(s.switch) {
                if on && !lost { k.close() } else { k.open() }
            }
        }
        let closed = self.wires.breakers.map(|b| self.wires.net.get(b).is_some_and(|b| b.closed()));
        self.reading.closed = closed;
        let steps: Vec<bool> =
            self.wires.bank.iter().map(|s| self.wires.net.get(s.switch).is_some_and(|k| k.closed())).collect();
        for (w, ..) in &mut self.orders {
            for (b, closed) in w.breakers.iter().zip(closed) {
                if let Some(b) = w.net.get_mut(*b) {
                    if closed { b.close() } else { b.open() }
                }
            }
            for (s, on) in w.bank.iter().zip(&steps) {
                if let Some(k) = w.net.get_mut(s.switch) {
                    if *on { k.close() } else { k.open() }
                }
            }
        }
    }

    /// The drive: it lets go of a board that sags, and tries again after a rest.
    fn feed(&mut self) {
        let volts = self.reading.board.0;
        self.rests = if volts < GIVES_UP { TRIES } else { (self.rests - DT).max(0.0) };
        let takes = if self.rests > 0.0 { 0.0 } else { self.takes() };
        if let Some(b) = self.wires.net.get_mut(self.rest.bridge) {
            b.set_power(Watts::new(takes));
        }
        self.reading.drive = takes;
    }

    /// The yard's current transformers and its relay, and its breaker on its way open.
    fn relays(&mut self, dt: Seconds) {
        let net = &self.wires.net;
        let Some(core) = net.get(self.rest.core) else { return };
        let through = net.get(self.wires.transformer).map_or([Complex::ZERO; 3], |t| t.high_phasors());
        let drawn = core.fundamental();
        let line: [Complex; 3] = core::array::from_fn(|k| {
            through.get(k).copied().unwrap_or(Complex::ZERO) + drawn.get(k).copied().unwrap_or(Complex::ZERO)
        });
        for (ct, i) in self.cts.iter_mut().zip(line) {
            ct.step(i, RadiansPerSecond::new(OMEGA_50), Seconds::new(LASTS), dt);
        }
        let rated = RATING / (libm::sqrt(3.0) * HIGH);
        let seen = most(self.cts.each_ref().map(|c| c.seen().value()));
        let second = most(core.harmonic(2).map(|i| i.abs()));
        let first = most(line.map(|i| i.abs()));
        // The wave: the load's, its mean and what the cores draw.
        let felt = core.felt();
        let peak = most(core::array::from_fn(|k| {
            let load = through.get(k).map_or(0.0, |i| i.abs());
            libm::sqrt(2.0) * load + felt.get(k).map_or(0.0, |f| f.0.value())
        }));
        let trips = self.relay.step(Amps::new(seen), Amps::new(second), dt);
        let closed = self.reading.closed[0];
        if trips && closed && self.opening.is_none() {
            self.opening = Some(OPENS);
        }
        if let Some(left) = self.opening {
            let left = left - dt.value();
            self.opening = Some(left).filter(|l| *l > 0.0);
            if left <= 0.0
                && let Some(b) = self.wires.net.get_mut(self.wires.breakers[0])
            {
                b.open();
                self.relay.reset();
            }
        }
        let r = &mut self.reading;
        r.feeds = (first / rated, peak / rated);
        r.inrush = r.inrush.max(r.feeds.1);
        r.second = if first > 0.01 * rated { second / first } else { 0.0 };
        r.relay = (seen / rated, self.relay.count(), self.relay.held());
    }

    /// The drive's harmonics on their networks: the bars' voltage and a step's current, each its square summed over them.
    fn resonate(&mut self, dt: Seconds) -> (f64, f64) {
        let mut volts = 0.0;
        let mut cans = 0.0;
        for (w, injection, order) in &mut self.orders {
            let draws = self.wires.net.get(self.rest.bridge).map_or([Complex::ZERO; 3], |b| b.harmonic(*order));
            if let Some(i) = w.net.get_mut(*injection) {
                i.draws = draws;
            }
            self.reading.settled &= w.net.step(dt).is_ok_and(|r| r.converged);
            volts += most(w.bars.map(|n| w.net.potential(n).norm_sqr()));
            cans += carried(w);
        }
        (volts, cans)
    }

    /// The surge protectors at the board's voltage.
    fn guard(&mut self, dt: Seconds) {
        for ((guard, leak), bar) in self.guards.iter_mut().zip(self.leaks).zip(self.wires.bars) {
            let volts = Volts::new(self.wires.net.potential(bar).abs());
            let leaks = guard.step(volts, Kelvin::STANDARD_AMBIENT, dt);
            if let Some(leak) = self.wires.net.get_mut(leak) {
                leak.set(leaks);
            }
        }
        let r = &mut self.reading;
        let [first, ..] = &self.guards;
        (r.surge.0, r.surge.1) = (first.worn(), first.heat().to_celsius());
        r.surge.2 = self.guards.iter().any(SurgeProtector::red);
        r.ends = if self.cts[0].open {
            most(self.cts.each_ref().map(|c| c.across(RadiansPerSecond::new(OMEGA_50)).value()))
        } else {
            0.0
        };
    }

    /// The cans' heat: each step that is in carries what the most loaded does.
    fn heat(&mut self, harmonics: f64, dt: Seconds) {
        let rated = STEP / (3.0 * PHASE);
        let carries = libm::sqrt(carried(&self.wires) + harmonics) / rated;
        for ((theta, lost), s) in self.cans.iter_mut().zip(&self.wires.bank) {
            let on = self.wires.net.get(s.switch).is_some_and(|k| k.closed());
            *lost |= CANS.step(theta, if on { carries } else { 0.0 }, dt);
        }
    }

    fn read(&mut self, harmonics: f64, cans: f64) {
        let net = &self.wires.net;
        let bars = self.wires.bars.map(|n| net.potential(n));
        let volts = most(bars.map(|v| v.abs()));
        let r = &mut self.reading;
        r.board = (volts / PHASE, if volts > 1.0 { libm::sqrt(harmonics) / volts } else { 0.0 });
        let carries = net.get(self.wires.transformer).map_or([Complex::ZERO; 3], |t| t.phasors());
        let s = bars.iter().zip(carries).fold(Complex::ZERO, |s, (v, i)| s + *v * i.conj());
        r.draws = if r.closed[1] { (s.re, s.im) } else { (0.0, 0.0) };
        r.flux = net.get(self.rest.core).map_or([0.0; 3], |c| c.flux().map(|f| f.0));
        let on = self.wires.bank.iter().filter(|s| net.get(s.switch).is_some_and(|k| k.closed())).count();
        r.bank = (on, self.cans.iter().filter(|c| c.1).count());
        r.cans = libm::sqrt(carried(&self.wires) + cans) / (STEP / (3.0 * PHASE));
        if let Some(a) = net.get(self.rest.arc) {
            let energy = a.gives().1;
            if a.burning() {
                self.burnt += DT;
            }
            let on = 1e-4 * Cabinet::Switchboard.on(energy, Meters::new(STANDS)).value();
            r.arc = (a.burning(), 1e-3 * most(a.currents().map(|i| i.value())), self.burnt, on);
            r.reach = Cabinet::Switchboard.reach(energy).value();
        }
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.reading.time + seconds;
        while self.reading.time < end - 0.5 * DT {
            self.step();
        }
    }
}

/// The most loaded can's current in `w`, squared.
fn carried(w: &Wires) -> f64 {
    let cans = w.bank.iter().filter_map(|s| w.net.get(s.cans));
    cans.map(|c| most(c.current_phasors().map(|i| i.norm_sqr()))).fold(0.0, f64::max)
}

#[cfg(test)]
mod tests;
