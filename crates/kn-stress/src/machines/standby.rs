//! Bench 2's standby power (`PLAN.md` §23.1): a site on the mains with a 100 kVA diesel set behind an automatic transfer switch, a
//! capacitor bank on its regulator, a UPS, and a pit whose two pumps a small controller runs.
//!
//! - **The transfer switch** (`kn_net::control::Transfer`) starts the set a second after the mains go. The set cranks, comes up to speed,
//!   closes its own breaker and is right for two seconds before the board is put on it. Its way back is shortened here to twenty seconds of
//!   good mains, and the set's cooling to thirty.
//! - **The regulator** (`Regulator`) brings the board's power factor from 0.75 or so to 0.98 with four steps, and takes them all out while
//!   the set carries the board.
//! - **Its contactors** ([`bank`]) put resistance wire in before their tips. Plain ones weld, and then the bank stays in on the set. Fifty kilovolt-amperes reactive on a set that carries
//!   next to nothing are more than it takes: with no field at all its voltage climbs until its own relay trips it.
//! - **The UPS** ([`kn_couple_machines::Ups`]) carries a rack of 2 kW and the panel's 24 V, so neither knows of it.
//! - **The panel** is a [`LogicUnit`] running [`PROGRAM`]: floats in the pit call the pumps, which take turns; after a failure they
//!   start one after the other, so that the set is not asked for both at once. With the panel's supply moved off the UPS it stops with the
//!   mains, and starts from nothing.
//!
//! The mains' phase turns against the set's frame at their difference in speed, so the load meets either at whatever angle it stands.

use core::f64::consts::TAU;

use kn_couple_machines::UpsReading;
use kn_math::Complex;
use kn_net::ac::InductionMotor;
use kn_net::control::{Position, Regulator, Settings, Supply, Transfer};
use kn_net::dc::LogicUnit;
use kn_net::{Network, Node, NortonEquivalent, PortDrive, PortMotion};
use kn_units::{Ohms, Radians, RadiansPerSecond, Seconds, Volts};

use super::farm::{Farm, SetReading};
use super::specs::OMEGA_50;

mod bank;
use bank::Bank;
mod wiring;
pub use wiring::PROGRAM;
use wiring::{Board, CONTACT, PHASE, Panel, SPEED, STEPS, board, panel};

const DT: f64 = 1.0 / 240.0;
/// A pump's shaft's inertia, kg·m², its torque at full speed, N·m, and what it lifts there, m³/s.
const INERTIA: f64 = 0.03;
const TORQUE: f64 = 34.0;
const LIFTS: f64 = 0.012;
/// The pit's floor, m², its floats' heights and its brim, m, and what a float gives before it falls, m.
const FLOOR: f64 = 1.5;
const FLOATS: [f64; 3] = [0.5, 1.4, 1.9];
const BRIM: f64 = 2.4;
const GIVES: f64 = 0.05;
/// What runs into the pit, m³/s, as the keys step it.
pub const INFLOWS: [f64; 4] = [0.0, 0.005, 0.010, 0.018];
/// The speed at which the set's own controller closes its breaker, a share of rated.
const UP: f64 = 0.97;

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StandbyReading {
    /// Time, s.
    pub time: f64,
    /// The mains' and the board's voltage, a share of rated.
    pub mains: f64,
    /// The board's.
    pub board: f64,
    /// Where the transfer switch stands: 0 on the mains, 1 open, 2 on the set.
    pub position: u8,
    /// The set.
    pub set: SetReading,
    /// What the board draws, W and var, and the bank's steps that are in.
    pub draws: (f64, f64),
    /// The bank's part, var at rated voltage.
    pub bank: f64,
    /// How many of the bank's contactors have welded shut, the last inrush through one and what welds its tips, A.
    pub contactors: (usize, f64, f64),
    /// The UPS.
    pub ups: UpsReading,
    /// The panel: whether its controller runs, and its two outputs.
    pub panel: (bool, [bool; 2]),
    /// The pumps' speeds, r/min, and the pit's level, m.
    pub pumps: [f64; 2],
    /// The level.
    pub level: f64,
    /// What has run over the pit's brim, m³.
    pub over: f64,
    /// Whether every step has settled.
    pub settled: bool,
}

impl StandbyReading {
    /// The power factor of what the board draws.
    #[must_use]
    pub fn factor(&self) -> f64 {
        let (p, q) = self.draws;
        let s = kn_math::det::hypot(p, q);
        if s > 1.0 { p / s } else { 1.0 }
    }
}

/// The bench.
pub struct Standby {
    farm: Farm,
    board: Board,
    panel: Panel,
    transfer: Transfer,
    regulator: Regulator,
    bank: Bank,
    /// Whether the works stand still for the night.
    night: bool,
    /// The mains' phase, rad, and whether they are there.
    phase: f64,
    live: bool,
    /// Whether the panel hangs on the UPS, and what its supply gives, V.
    behind: bool,
    speeds: [f64; 2],
    floats: [bool; 3],
    level: f64,
    inflow: usize,
    reading: StandbyReading,
}

fn turning(rate: f64) -> PortMotion {
    PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(rate) }
}

impl Standby {
    /// The site on its mains, its set at rest. `None` if its engine or its motors cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut farm = Farm::single()?;
        farm.open(0);
        farm.sets_mut().first_mut()?.rest();
        let (net, bus) = farm.wiring();
        let board = board(net, bus)?;
        let short = Settings { back: Seconds::new(20.0), cools: Seconds::new(30.0), ..Settings::STANDBY };
        let regulator = Regulator::new(0.98, &STEPS, Seconds::new(2.0), Seconds::new(20.0));
        Some(Self {
            farm,
            board,
            panel: panel()?,
            transfer: Transfer::new(short),
            regulator,
            bank: Bank::new(),
            night: false,
            phase: 0.0,
            live: true,
            behind: true,
            speeds: [0.0; 2],
            floats: [false; 3],
            level: 0.9,
            inflow: 1,
            reading: StandbyReading { settled: true, level: 0.9, ..StandbyReading::default() },
        })
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> StandbyReading {
        self.reading
    }

    /// Cuts the mains, or brings them back; says whether they are there.
    pub const fn cut(&mut self) -> bool {
        self.live = !self.live;
        self.live
    }

    /// Moves the panel's supply off the UPS onto the board, or back; says whether it is on the UPS.
    pub const fn swap_supply(&mut self) -> bool {
        self.behind = !self.behind;
        self.behind
    }

    /// Runs the set's fuel out, or fills it; says whether it has any.
    pub fn starve(&mut self) -> bool {
        self.farm.sets_mut().first_mut().is_some_and(super::farm::Set::starve)
    }

    /// Stops the works for the night or starts them again; says whether they stand.
    pub const fn stop_works(&mut self) -> bool {
        self.night = !self.night;
        self.night
    }

    /// Gives the bank plain contactors or capacitor contactors with resistance wire, new either way; says whether they have the wire.
    pub const fn swap_contactors(&mut self) -> bool {
        self.bank.wired = !self.bank.wired;
        self.bank.mend();
        self.bank.wired
    }

    /// Switches the bank to hand, all of it in whatever the board draws, or back to its regulator; says whether it is by hand.
    pub const fn hand(&mut self) -> bool {
        self.bank.by_hand = !self.bank.by_hand;
        self.bank.by_hand
    }

    /// Steps what runs into the pit up or down; says what does, m³/s.
    pub fn pour(&mut self, more: bool) -> f64 {
        self.inflow = if more { (self.inflow + 1).min(INFLOWS.len() - 1) } else { self.inflow.saturating_sub(1) };
        self.runs_in()
    }

    fn runs_in(&self) -> f64 {
        INFLOWS.get(self.inflow).copied().unwrap_or(0.0)
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let dt = Seconds::new(DT);
        self.switch(dt);
        self.control(dt);
        let frame = self.farm.settle_frame();
        self.phase += OMEGA_50 * DT;
        let (net, _) = self.farm.wiring();
        if let Some(m) = net.get_mut(self.board.mains) {
            m.set_balanced(Volts::new(if self.live { PHASE } else { 0.0 }), self.phase - frame.0);
        }
        self.board.ups.before(net, frame);
        for ((_, m), w) in self.board.pumps.iter().zip(self.speeds) {
            net.set_motion(*m, turning(w));
        }
        let pumps = self.board.pumps;
        let mut drives = [(0.0, 0.0); 2];
        let mut solved = false;
        self.farm.step_with(|net| {
            solved = true;
            for (d, (_, m)) in drives.iter_mut().zip(pumps) {
                if let Some(PortDrive::Torque { torque, damping }) = net.drive(m) {
                    *d = (torque.value(), damping.value());
                }
            }
        });
        for (w, (push, eases)) in self.speeds.iter_mut().zip(drives) {
            // The water's torque goes with the square of the speed, its bearings' and its fan's drag with it.
            let load = (TORQUE + self.board.drag) * *w / (SPEED * SPEED);
            *w = ((INERTIA * *w + DT * push) / (INERTIA + DT * (eases + load))).max(0.0);
        }
        let (net, _) = self.farm.wiring();
        self.board.ups.after(net, frame, dt);
        self.fill();
        self.reading.settled &= solved;
        self.reading.time += DT;
        self.read(frame);
    }

    /// The transfer switch, the set's own controller and the bank's regulator.
    fn switch(&mut self, dt: Seconds) {
        let r = self.reading;
        let mains = Supply { volts: r.mains, hertz: if self.live { 50.0 } else { 0.0 } };
        let set = Supply { volts: if r.set.closed { r.set.volts } else { 0.0 }, hertz: r.set.hertz };
        let stands = self.transfer.step(mains, set, dt);
        let runs = self.transfer.runs();
        if let Some(s) = self.farm.sets_mut().first_mut() {
            s.run(runs);
        }
        if runs && !r.set.closed && r.set.trip.is_none() && r.set.hertz > UP * 50.0 && r.set.volts > UP {
            self.farm.force(0);
        } else if !runs && r.set.closed {
            self.farm.open(0);
        }
        self.regulator.step(r.draws, stands != Position::Mains, dt);
        let (net, _) = self.farm.wiring();
        for (k, at) in self.board.transfer.iter().zip([Position::Mains, Position::Standby]) {
            if let Some(k) = net.get_mut(*k) {
                if stands == at { k.close() } else { k.open() }
            }
        }
        if let Some(k) = net.get_mut(self.board.works) {
            if self.night { k.open() } else { k.close() }
        }
        self.reading.bank = self.bank.switch(net, &self.board, (self.regulator.steps(), r.board), dt);
    }

    /// The panel: its supply, its floats and its relay, its controller's scan and the pumps' contactors.
    fn control(&mut self, dt: Seconds) {
        for ((f, at), k) in self.floats.iter_mut().zip(FLOATS).zip([0, 1, 2]) {
            *f = self.level > if *f { at - GIVES } else { at };
            contact(&mut self.panel, k, *f);
        }
        let board = self.reading.board;
        contact(&mut self.panel, 3, board > 0.8);
        // Its power supply holds 24 V from 85 V of its mains up.
        let feeds = if self.behind { self.reading.ups.output } else { board } > 0.4;
        let p = &mut self.panel;
        if let Some(s) = p.net.get_mut(p.supply) {
            let on = NortonEquivalent::thevenin(24.0, 0.05).filter(|_| feeds);
            s.set(on.unwrap_or_else(|| NortonEquivalent::two_terminal(1.0, 0.0)));
        }
        self.reading.settled &= p.net.step(dt).is_ok();
        let holds = p.coils.map(|c| p.net.potential(c) > 17.0);
        let (net, _) = self.farm.wiring();
        for ((k, _), on) in self.board.pumps.iter().zip(holds) {
            // A contactor's coil on the board holds nothing in without the board.
            if let Some(k) = net.get_mut(*k) {
                if on { k.close() } else { k.open() }
            }
        }
    }

    /// The pit: what runs in, what the pumps lift, and what goes over its brim.
    fn fill(&mut self) {
        let lifts: f64 = self.speeds.iter().map(|w| LIFTS * ((w / SPEED - 0.6) / 0.4).clamp(0.0, 1.1)).sum();
        let dry = if self.level > 0.1 { lifts } else { 0.0 };
        self.level += (self.runs_in() - dry) * DT / FLOOR;
        if self.level > BRIM {
            self.reading.over += (self.level - BRIM) * FLOOR;
            self.level = BRIM;
        }
    }

    fn read(&mut self, _: (f64, f64)) {
        let set = self.farm.sets().first().map(super::farm::Set::reading).unwrap_or_default();
        let (net, _) = self.farm.wiring();
        let least = |nodes: [Node; 3], net: &Network<Complex>| {
            nodes.iter().map(|&n| net.potential(n).abs() / PHASE).fold(f64::MAX, f64::min)
        };
        let r = &mut self.reading;
        (r.mains, r.board) = (least(self.board.incoming, net), least(self.board.bars, net));
        // What the board draws, by whichever contactor carries it.
        let carries = self.board.transfer.iter().filter_map(|k| net.get(*k)).find(|k| k.closed());
        r.draws = carries.map_or((0.0, 0.0), |k| {
            let v = self.board.bars.map(|n| net.potential(n));
            let s = v.iter().zip(k.phasors()).fold(Complex::ZERO, |s, (v, i)| s + *v * i.conj());
            (s.re, s.im)
        });
        r.set = set;
        r.position = match self.transfer.position() {
            Position::Mains => 0,
            Position::Open => 1,
            Position::Standby => 2,
        };
        r.contactors = (self.bank.welded(), self.bank.rushed.0, self.bank.rushed.1);
        r.ups = self.board.ups.reading();
        let unit = self.panel.net.get(self.panel.unit);
        r.panel = unit.map_or((false, [false; 2]), |u: &LogicUnit| (u.runs(), [u.output(0), u.output(1)]));
        r.pumps = self.speeds.map(|w| w * 60.0 / TAU);
        r.level = self.level;
    }

    /// The pumps' line currents, A.
    #[must_use]
    pub fn currents(&mut self) -> [f64; 2] {
        let pumps = self.board.pumps;
        let (net, _) = self.farm.wiring();
        pumps.map(|(_, m)| net.get(m).map_or(0.0, |m: &InductionMotor| m.currents()[0].value()))
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.reading.time + seconds;
        while self.reading.time < end - 0.5 * DT {
            self.step();
        }
    }
}

/// Closes or opens the panel's contact `k`.
fn contact(p: &mut Panel, k: usize, closed: bool) {
    let Some(r) = p.contacts.get(k).and_then(|c| p.net.get_mut(*c)) else { return };
    r.set_resistance(Ohms::new(if closed { CONTACT.1 } else { CONTACT.0 }));
}

#[cfg(test)]
mod tests;
