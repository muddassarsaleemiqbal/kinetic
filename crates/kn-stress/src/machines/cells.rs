//! Bench 5's cell lab (`machines.md` §6.2; ST-03 and ST-04 coupled): M5's EV pack, 96 NMC 50 Ah cells behind their
//! BMS, on a `kn-net-dc` network through `PackLink`, resting, discharging at 1 C into a resistor or charging from a
//! constant-voltage charger (4.2 V a cell behind 2 Ω, so its current tapers as the pack fills). One cell can be made
//! weak (15 % less capacity, ST-03's) or nailed (a 5 mΩ internal short, ST-04's), the row fenced by fire barriers
//! (the conductance between neighbouring cells from 3 W/K to 0.2 W/K), and its coolant pump stopped (each cell's
//! cold plate, 2 W/K, down to the pack's still air, 0.3 W/K); the BMS balances, cuts off and opens on its faults as
//! it was built to. Pumped, the cold plate alone holds a nailed cell's neighbours below their onset; stopped, the
//! runaway spreads along a bare row of charged cells and the barriers arrest it; half charged, one cell has too little in it to set off the next. The pack's power balance (§322) is kept over each second. The bench takes any step, so the lab can run
//! hours of balancing in minutes.

use kn_couple_machines::{PackLink, PackMeter, PowerBalance};
pub use kn_net::dc::Stage;
use kn_net::dc::{FastCharger, Rating, Request, Resistor, Switch};
use kn_net::{Domain, Handle, Network, Node, Norton, NortonEquivalent};
use kn_storage::lithium::reactions;
use kn_storage::pack::{Contactors, Fault, Pack};
use kn_units::{Amps, Ohms, Seconds, Volts, WattsPerKelvin};

use super::specs::{EV_AMP_HOURS, EV_SERIES, ev_pack};

/// The bench's real-time step, s.
pub const DT: f64 = 1.0 / 240.0;
/// The cell made weak or nailed: the middle of the row.
pub const SUSPECT: usize = EV_SERIES / 2;
/// The 1 C load at the pack's nominal 3.7 V a cell, Ω.
const LOAD: f64 = 3.7 * 96.0 / EV_AMP_HOURS;
/// The charger: 4.2 V a cell behind 2 Ω, about 0.4 C into the half-charged pack (an estimate of a simple
/// constant-voltage charger).
const CHARGER: (f64, f64) = (4.2 * 96.0, 2.0);
/// The most the pack is let ask of a fast charger, C, and to what voltage a cell: a little under the BMS's own limit.
const FAST: f64 = 3.0;
const FULL: f64 = 4.18;
/// A nail's short, Ω (ST-04's).
const NAIL: f64 = 0.005;
/// The conductance between neighbouring cells, W/K, bare and through a fire barrier (estimates for 50 Ah prismatic
/// cells about 0.03 m² of face apart on spacers, and through 3 mm of aerogel sheet at about 0.02 W/(m K)). M5's
/// packs keep 1 W/K (§311).
const BARE: f64 = 3.0;
const BARRIER: f64 = 0.2;
/// Each cell's cooling, W/K: on its cold plate with the pump running (the EV pack's, §311), and to the pack's still
/// air with it stopped (an estimate).
const PUMPED: f64 = 2.0;
const STILL: f64 = 0.3;
/// A cell whose decomposition has released more than this share of its heat has run away.
const RUN_AWAY: f64 = 0.5;

/// What the pack is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Duty {
    /// Its terminals open: it only balances.
    Rest,
    /// Into its 1 C load.
    Discharge,
    /// From its charger.
    Charge,
    /// From a motorway's fast charger, plugged in and asked for what the BMS allows, up to 3 C.
    Fast,
}

impl Duty {
    /// Its name on a panel.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Rest => "resting",
            Self::Discharge => "discharging at 1 C",
            Self::Charge => "charging to 4.2 V a cell",
            Self::Fast => "on a fast charger",
        }
    }
}

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CellReading {
    /// Time, s.
    pub time: f64,
    /// The pack's terminal voltage, V.
    pub volts: f64,
    /// The pack's current, A (discharge positive).
    pub amps: f64,
    /// The lowest and highest cell voltage, V.
    pub cells: (f64, f64),
    /// The lowest and highest cell state of charge.
    pub charge: (f64, f64),
    /// The hottest cell's temperature, °C, and which it is.
    pub hottest: (f64, usize),
    /// Cells that have run away.
    pub runaway: usize,
    /// Cells bleeding.
    pub bleeding: usize,
    /// Ah the pack has given out since it was built (charge negative).
    pub amp_hours: f64,
}

/// How the bench is set up: the suspect cell weak or nailed, barriers in the row, the coolant pump running.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[expect(clippy::struct_excessive_bools, reason = "four independent switches on a bench")]
pub struct Setup {
    /// The suspect cell has 15 % less capacity.
    pub weak: bool,
    /// The suspect cell is nailed.
    pub nailed: bool,
    /// Fire barriers between the cells.
    pub barrier: bool,
    /// The coolant pump runs.
    pub pump: bool,
}

/// The cell lab.
pub struct CellLab {
    pack: Pack,
    net: Network<f64>,
    link: PackLink,
    load: Handle<Switch>,
    charger: Handle<Norton<f64>>,
    /// The fast charger and the contactors its plug's pins feed, once it has been brought.
    fast: Option<(Handle<FastCharger>, Handle<Switch>)>,
    supply: Node,
    duty: Duty,
    setup: Setup,
    meter: PackMeter,
    balance: PowerBalance,
    time: f64,
    reading: CellReading,
}

impl CellLab {
    /// The pack at 50 % charge, resting, its contactors closing. `None` if the pack cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut pack = ev_pack()?;
        pack.thermal_mut().adjacent = WattsPerKelvin::new(BARE);
        pack.thermal_mut().cooling = WattsPerKelvin::new(PUMPED);
        let spec = pack.spec().clone();
        for c in pack.cells_mut() {
            c.set_state_of_charge(&spec, 0.5);
        }
        let mut net = Network::<f64>::default();
        let (pos, out) = (net.node(Domain::Electric), net.node(Domain::Electric));
        let link = PackLink::new(&mut net, pos, Node::REFERENCE);
        let load = net.add(Switch::new(pos, out));
        net.add(Resistor::new(out, Node::REFERENCE, Ohms::new(LOAD)));
        let charger = net.add(Norton::new(&[pos, Node::REFERENCE]));
        Some(Self {
            pack,
            net,
            link,
            load,
            charger,
            fast: None,
            supply: pos,
            duty: Duty::Rest,
            setup: Setup { pump: true, ..Setup::default() },
            meter: PackMeter::new(),
            balance: PowerBalance::default(),
            time: 0.0,
            reading: CellReading::default(),
        })
    }

    /// Sets what the pack does.
    pub fn set_duty(&mut self, duty: Duty) {
        if duty == Duty::Fast {
            let (net, supply) = (&mut self.net, self.supply);
            let (charger, _) = *self.fast.get_or_insert_with(|| {
                let plug = net.node(Domain::Electric);
                let charger = net.add(FastCharger::new([plug, Node::REFERENCE], Rating::MOTORWAY));
                (charger, net.add(Switch::new(plug, supply)))
            });
            if let Some(c) = net.get_mut(charger) {
                c.unplug();
                c.plug();
            }
        } else if let Some(c) = self.fast.and_then(|(c, _)| self.net.get_mut(c)) {
            c.stop();
        }
        self.duty = duty;
    }

    /// The fast charger, once it has been brought.
    #[must_use]
    pub fn fast(&self) -> Option<&FastCharger> {
        self.fast.and_then(|(c, _)| self.net.get(c))
    }

    /// Tells the fast charger what the BMS asks for and works the charge contactors as it says.
    fn talk(&mut self) {
        let Some((charger, contactors)) = self.fast else { return };
        let volts: f64 = self.pack.volts().iter().sum();
        let allowed = self.pack.bms().map_or(0.0, |b| b.limits(self.pack.volts(), self.pack.temperatures()).1);
        let request = Request {
            volts: Volts::new(FULL * 96.0),
            amps: Amps::new(allowed.min(FAST * EV_AMP_HOURS)),
            battery: Volts::new(volts),
            insulation: Ohms::new(1e7),
        };
        let mut closes = false;
        if let Some(c) = self.net.get_mut(charger) {
            c.hears(Some(request));
            closes = c.closes();
        }
        if let Some(s) = self.net.get_mut(contactors) {
            s.closed = closes;
        }
    }

    /// What the pack does.
    #[must_use]
    pub const fn duty(&self) -> Duty {
        self.duty
    }

    /// Makes the suspect cell weak: 15 % less capacity (ST-03's).
    pub fn weaken(&mut self) {
        if let Some(c) = self.pack.cells_mut().get_mut(SUSPECT) {
            c.set_spread(0.85, 1.0);
            self.setup.weak = true;
        }
    }

    /// Nails the suspect cell: a 5 mΩ internal short (ST-04's) that stays.
    pub fn nail(&mut self) {
        if let Some(c) = self.pack.cells_mut().get_mut(SUSPECT) {
            c.set_short(NAIL);
            self.setup.nailed = true;
        }
    }

    /// Fire barriers between the cells, or none.
    pub fn set_barrier(&mut self, on: bool) {
        self.setup.barrier = on;
        self.pack.thermal_mut().adjacent = WattsPerKelvin::new(if on { BARRIER } else { BARE });
    }

    /// Runs or stops the coolant pump.
    pub fn set_pump(&mut self, on: bool) {
        self.setup.pump = on;
        self.pack.thermal_mut().cooling = WattsPerKelvin::new(if on { PUMPED } else { STILL });
    }

    /// How the bench is set up.
    #[must_use]
    pub const fn setup(&self) -> Setup {
        self.setup
    }

    /// Clears a latched BMS fault and asks its contactors to close again.
    pub fn reset(&mut self) {
        if let Some(b) = self.pack.bms_mut() {
            b.reset();
            b.close();
        }
    }

    /// The pack, to read.
    #[must_use]
    pub const fn pack(&self) -> &Pack {
        &self.pack
    }

    /// The BMS's contactors and its latched fault.
    #[must_use]
    pub fn bms(&self) -> (Contactors, Option<Fault>) {
        self.pack.bms().map_or((Contactors::Closed, None), |b| (b.contactors(), b.fault()))
    }

    /// The pack's balance over the last whole second.
    #[must_use]
    pub const fn balance(&self) -> PowerBalance {
        self.balance
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> CellReading {
        self.reading
    }

    /// One step of `step` seconds ([`DT`] in real time).
    pub fn step(&mut self, step: f64) {
        let dt = Seconds::new(step);
        if let Some(s) = self.net.get_mut(self.load) {
            s.closed = self.duty == Duty::Discharge;
        }
        let charger = if self.duty == Duty::Charge {
            NortonEquivalent::thevenin(CHARGER.0, CHARGER.1).unwrap_or_else(|| NortonEquivalent::open(2))
        } else {
            NortonEquivalent::open(2)
        };
        if let Some(c) = self.net.get_mut(self.charger) {
            c.set(charger);
        }
        self.talk();
        self.link.before(&mut self.net, &mut self.pack, dt);
        if self.net.solve(dt).is_ok() {
            self.net.commit();
        }
        let r = self.link.after(&self.net, &mut self.pack, dt);
        self.meter.record(&self.pack, &r, dt);
        if self.meter.time().value() >= 1.0 - 0.5 * step {
            self.balance = self.meter.balance();
            self.meter = PackMeter::new();
        }
        self.time += step;
        self.read(r.voltage.value(), r.current.value(), step);
    }

    fn read(&mut self, volts: f64, amps: f64, step: f64) {
        let p = &self.pack;
        let range = |xs: &mut dyn Iterator<Item = f64>| {
            xs.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| (lo.min(x), hi.max(x)))
        };
        let burning = reactions(p.spec().chemistry);
        let hottest = p
            .temperatures()
            .iter()
            .enumerate()
            .fold((f64::NEG_INFINITY, 0), |(t, k), (j, &x)| if x > t { (x, j) } else { (t, k) });
        self.reading = CellReading {
            time: self.time,
            volts,
            amps,
            cells: range(&mut p.volts().iter().copied()),
            charge: range(&mut p.cells().iter().map(kn_storage::cell::Cell::state_of_charge)),
            hottest: (hottest.0 - 273.15, hottest.1),
            runaway: p.reactants().iter().filter(|r| r.spent(burning) > RUN_AWAY).count(),
            bleeding: p.bleeding().iter().filter(|b| **b).count(),
            amp_hours: self.reading.amp_hours + amps * step / 3600.0,
        };
    }

    /// Runs `seconds` more in steps of `step`.
    pub fn run(&mut self, seconds: f64, step: f64) {
        let end = self.time + seconds;
        while self.time < end - 0.5 * step {
            self.step(step);
        }
    }
}

#[cfg(test)]
mod tests;
