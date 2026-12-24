//! A string of cells in series (`machines-storage.md` §3.1): every cell carries the string's current, plus its own
//! bleed while it balances, so the whole string is one Thevenin line at its two terminals, `E = Σ E_i`, `R = Σ R_i`,
//! while every cell keeps its own charge, polarisation, hysteresis, temperature, age and reactants.
//!
//! A cell here is one series group (its parallel cells lumped: capacity times `N_p`, resistance over `N_p`). A 12 V
//! lead-acid battery is six; a 350 V pack about 96. A pack may have a BMS (`bms`) and holds its cells' heat
//! (`thermal`); a lithium-ion pack's cells can run away (`lithium::runaway`).

mod bms;
mod fuse;
mod poles;
mod power;
mod spot;
mod spread;
#[cfg(test)]
mod tests;
mod thermal;

pub use bms::{Bms, Contactors, Fault, RESTING};
pub use fuse::Fuse;
pub use power::Power;
pub use spot::Spot;
pub use spread::SplitMix64;
pub use thermal::Thermal;

use kn_units::{Amps, Ohms, Seconds, Volts, Watts};

use crate::cell::state::{Start, Warmth};
use crate::cell::{Cell, CellSpec, Chemistry};
use crate::lithium::{Aged, Ageing, Reactants, ageing, reactions, stress};

/// How much more than the mean of a fire's heat a pack's nearest cell takes (estimate).
const NEAREST: f64 = 1.5;

/// A series string of cells.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Pack {
    spec: CellSpec,
    cells: Vec<Cell>,
    reactants: Vec<Reactants>,
    /// Where a short through a cell heats it.
    #[serde(default)]
    spots: Vec<Spot>,
    ageing: Option<Ageing>,
    aged: Vec<Aged>,
    /// Each cell's terminal voltage and heat at the last step, V and W.
    volts: Vec<f64>,
    heat: Vec<f64>,
    temperatures: Vec<f64>,
    bleeding: Vec<bool>,
    thermal: Thermal,
    bms: Option<Bms>,
    #[serde(default)]
    fuse: Option<Fuse>,
    current: f64,
    to_coolant: f64,
    /// Heat falling on it from outside, W.
    #[serde(default)]
    outside: f64,
    #[serde(default)]
    power: Power,
    #[serde(skip)]
    scratch: Vec<(f64, f64)>,
    /// Where each cell's next step begins, worked out ahead for a step this long (s), as long as nothing has touched the
    /// cells since.
    #[serde(skip)]
    ahead: Option<f64>,
    #[serde(skip)]
    starts: Vec<Start>,
}

impl Pack {
    /// `count` new cells of `spec` in series, full and at the coolant's temperature, without a BMS.
    #[must_use]
    pub fn new(spec: CellSpec, count: usize, thermal: Thermal) -> Self {
        let t = thermal.coolant.value();
        let cell = Cell::new(&spec, t);
        let volts = vec![cell.open_circuit(&spec); count];
        Self {
            cells: vec![cell; count],
            reactants: vec![Reactants::default(); count],
            spots: vec![Spot::default(); count],
            ageing: ageing(spec.chemistry),
            aged: vec![Aged::default(); count],
            volts,
            heat: vec![0.0; count],
            temperatures: vec![t; count],
            bleeding: vec![false; count],
            thermal,
            bms: None,
            fuse: None,
            current: 0.0,
            to_coolant: 0.0,
            outside: 0.0,
            power: Power::default(),
            scratch: Vec::with_capacity(count),
            ahead: None,
            starts: Vec::new(),
            spec,
        }
    }

    /// Fits a BMS (its contactors start open).
    #[must_use]
    pub fn with_bms(mut self, bms: Bms) -> Self {
        self.bms = Some(bms);
        self
    }

    /// Fits a main fuse of `rated` amps, or a new one for one that has blown.
    pub const fn fit_fuse(&mut self, rated: Amps) {
        self.fuse = Some(Fuse::new(rated));
    }

    /// Fits `fuse` for its main one.
    pub const fn put_fuse(&mut self, fuse: Fuse) {
        self.fuse = Some(fuse);
    }

    /// Its main fuse, if fitted.
    #[must_use]
    pub const fn fuse(&self) -> Option<&Fuse> {
        self.fuse.as_ref()
    }

    /// Gives every cell a manufacturing spread, drawn from `seed`: capacity within ±`capacity` and resistance within
    /// ±`resistance` of the spec (fractions), uniformly (`machines.md` §4: seeded, never the wall clock).
    pub fn spread(&mut self, seed: u64, capacity: f64, resistance: f64) {
        self.ahead = None;
        let mut rng = SplitMix64::new(seed);
        for cell in &mut self.cells {
            let (a, b) = (rng.symmetric(), rng.symmetric());
            cell.set_spread(1.0 + capacity * a, 1.0 + resistance * b);
        }
    }

    /// Its Thevenin line over a step of `dt`, `(E_eq, R_eq)`: its terminal voltage at the step's end is
    /// `E_eq − R_eq I` (discharge positive). `None` while its contactors are open, its fuse has blown or a cell is frozen.
    #[must_use]
    pub fn companion(&self, dt: Seconds) -> Option<(Volts, Ohms)> {
        self.line(|_, cell| cell.companion(&self.spec, dt.value()))
    }

    /// Its line as [`Pack::companion`] gives it, its cells' part of the step after it kept: a pack whose next step is
    /// `dt` long is stamped and then stepped for the cost of one of them.
    pub fn stamp(&mut self, dt: Seconds) -> Option<(Volts, Ohms)> {
        let dt = dt.value();
        if self.ahead != Some(dt) {
            let mut starts = core::mem::take(&mut self.starts);
            starts.clear();
            let mut warmth = Warmth::new(&self.spec, self.cells.first().map_or(crate::cell::T_REF, Cell::temperature));
            starts.extend(self.cells.iter().map(|c| c.start(&self.spec, dt, &mut warmth)));
            (self.starts, self.ahead) = (starts, Some(dt));
        }
        let open = (0.0, f64::INFINITY);
        self.line(|k, c| self.starts.get(k).filter(|_| !c.open()).map_or(open, |s| c.terminals(s)))
    }

    /// Its line from its cells' own.
    fn line(&self, each: impl Fn(usize, &Cell) -> (f64, f64)) -> Option<(Volts, Ohms)> {
        let mut r_extra = 0.0;
        if let Some(b) = &self.bms {
            r_extra = b.path()?;
        }
        let bleed = self.bms.as_ref().map_or(f64::INFINITY, |b| b.bleed);
        let (mut e, mut r) = (0.0, r_extra);
        for (k, ((cell, &bleeding), &v)) in self.cells.iter().zip(&self.bleeding).zip(&self.volts).enumerate() {
            let (ei, ri) = each(k, cell);
            if !ri.is_finite() {
                return None;
            }
            let b = if bleeding { v / bleed } else { 0.0 };
            e += ei - ri * b;
            r += ri;
        }
        let (drop, roots) = self.fuse.map_or(Some((0.0, 0.0)), |f| f.path(e))?;
        Some((Volts::new(e - drop), Ohms::new(r + roots)))
    }

    /// Advances it over `dt` carrying `current` at its terminals (discharge positive; nothing flows while it is
    /// open): every cell, the reactions and ageing in lithium-ion cells, the heat,
    /// then the BMS. Returns its terminal voltage.
    pub fn advance(&mut self, current: Amps, dt: Seconds) -> Volts {
        let dt = dt.value();
        let extra = self.bms.as_ref().map_or(0.0, |b| b.path().unwrap_or(0.0));
        let line = self.stamp(Seconds::new(dt)).map(|(e, r)| (e.value(), r.value() - extra));
        let open = line.is_none();
        if let Some(b) = &mut self.bms {
            // The pre-charge resistor stands in the way of an inrush, and so does an open contactor.
            b.make(line.unwrap_or((0.0, f64::INFINITY)));
        }
        let i = if open { 0.0 } else { current.value() };
        // What a fuse that burns on takes off its voltage.
        let emf: f64 = self.volts.iter().sum();
        let arc = if open {
            0.0
        } else {
            self.fuse.and_then(|f| f.path(emf)).map_or(0.0, |(v, r)| if v > 0.0 { v + r * i } else { 0.0 })
        };
        let bleed = self.bms.as_ref().map_or(f64::INFINITY, |b| b.bleed);
        let lithium = self.spec.chemistry != Chemistry::LeadAcid;
        let burning = reactions(self.spec.chemistry);
        let ah = self.spec.capacity.to_amp_hours();
        let count = f64::from(u32::try_from(self.cells.len().max(1)).unwrap_or(u32::MAX));
        let (each, mut place) = (self.outside / count, 0.5);
        let holds = self.thermal.heat_capacity.value();
        self.spots.resize(self.cells.len(), Spot::default());
        let mut total = 0.0;
        let mut power = Power::default();
        self.ahead = None;
        for (((((((cell, start), v), q), r), &bleeding), aged), spot) in self
            .cells
            .iter_mut()
            .zip(&self.starts)
            .zip(&mut self.volts)
            .zip(&mut self.heat)
            .zip(&mut self.reactants)
            .zip(&self.bleeding)
            .zip(&mut self.aged)
            .zip(&mut self.spots)
        {
            let b = if bleeding { *v / bleed } else { 0.0 };
            let step = cell.advance_from(start, &self.spec, i + b, dt);
            *v = step.terminal;
            *q = step.heat;
            let mut stays = 0.0;
            if lithium {
                stays = spot.step(step.terminal * step.terminal * cell.short, holds, dt);
                let charge = (ah, cell.state_of_charge());
                let taken = spot.burns(burning, charge, (cell.temperature(), holds), dt);
                let (burnt, kept) = r.advance(burning, charge, (cell.temperature(), taken), dt);
                cell.keep(kept);
                *q += burnt;
                power.reactions += burnt;
            }
            if let Some(law) = &self.ageing
                && aged.gather(law, ah, cell.temperature(), step.current, dt)
            {
                let (fade, growth) = aged.age(law, ah, stress(cell.state_of_charge()));
                cell.set_ageing(fade, growth);
            }
            total += step.terminal;
            power.chemical += step.equilibrium * step.current;
            power.side += step.equilibrium * (step.drained - step.current);
            power.gas += step.gas;
            power.heat += *q;
            *q -= stays;
            *q += each * (NEAREST - 2.0 * (NEAREST - 1.0) * place / count);
            place += 1.0;
            power.reversible += step.reversible;
            power.bleed += step.terminal * b;
        }
        self.to_coolant = self.thermal.step(&mut self.temperatures, &self.heat, dt, &mut self.scratch);
        for (cell, &t) in self.cells.iter_mut().zip(&self.temperatures) {
            cell.set_temperature(&self.spec, t);
        }
        if let Some(f) = &mut self.fuse {
            f.step(i, dt);
        }
        if let Some(b) = &mut self.bms {
            b.carried(i);
            b.guard(self.volts.iter().sum(), dt);
            b.check(&self.volts, &self.temperatures, i);
            b.balance(&self.volts, i, &mut self.bleeding);
        }
        self.current = i;
        let terminal = total - extra * i - arc;
        (power.precharge, power.arc) = (extra * i * i, arc * i);
        power.terminal = terminal * i;
        self.power = power;
        Volts::new(terminal)
    }

    /// Its books over the last step: what its chemistry gave, its heat and where else its energy went.
    #[must_use]
    pub const fn power(&self) -> Power {
        self.power
    }

    /// The cells' spec.
    #[must_use]
    pub const fn spec(&self) -> &CellSpec {
        &self.spec
    }

    /// The cells.
    #[must_use]
    pub fn cells(&self) -> &[Cell] {
        &self.cells
    }

    /// The cells, to change (a short, a state of charge, a temperature).
    pub fn cells_mut(&mut self) -> &mut [Cell] {
        self.ahead = None;
        &mut self.cells
    }

    /// Each cell's terminal voltage at the last step, V.
    #[must_use]
    pub fn volts(&self) -> &[f64] {
        &self.volts
    }

    /// Each cell's temperature, K.
    #[must_use]
    pub fn temperatures(&self) -> &[f64] {
        &self.temperatures
    }

    /// Sets every cell's temperature, K (and the row the heat steps from).
    pub fn set_temperature(&mut self, t: f64) {
        self.ahead = None;
        for (cell, slot) in self.cells.iter_mut().zip(&mut self.temperatures) {
            cell.set_temperature(&self.spec, t);
            *slot = t;
        }
    }

    /// Each cell's hot spot, where something has gone through it.
    #[must_use]
    pub fn spots(&self) -> &[Spot] {
        &self.spots
    }

    /// Each cell's reactants.
    #[must_use]
    pub fn reactants(&self) -> &[Reactants] {
        &self.reactants
    }

    /// Each cell's age (its calendar, cycle and plating fade), and the law it ages by (`None` for lead-acid).
    #[must_use]
    pub fn aged(&self) -> (&[Aged], Option<&Ageing>) {
        (&self.aged, self.ageing.as_ref())
    }

    /// Which cells bleed.
    #[must_use]
    pub fn bleeding(&self) -> &[bool] {
        &self.bleeding
    }

    /// The heat it gave its coolant over the last step.
    #[must_use]
    pub const fn to_coolant(&self) -> Watts {
        Watts::new(self.to_coolant)
    }

    /// The heat a fire beside it puts into it from now on: the most into its first cells, the least into its last.
    pub const fn set_outside(&mut self, heat: Watts) {
        self.outside = heat.value();
    }

    /// Its heat and coolant settings, to change (a fire barrier, a cooling failure, the coolant's temperature).
    pub const fn thermal_mut(&mut self) -> &mut Thermal {
        &mut self.thermal
    }

    /// The BMS, if fitted.
    #[must_use]
    pub const fn bms(&self) -> Option<&Bms> {
        self.bms.as_ref()
    }

    /// The BMS, to command.
    pub const fn bms_mut(&mut self) -> Option<&mut Bms> {
        self.bms.as_mut()
    }

    /// The current limits the BMS publishes now (discharge, charge), A; without a BMS, none.
    #[must_use]
    pub fn limits(&self) -> Option<(Amps, Amps)> {
        self.bms.as_ref().map(|b| {
            let (d, c) = b.limits(&self.volts, &self.temperatures);
            (Amps::new(d), Amps::new(c))
        })
    }
}
