//! A manual synchromesh gearbox (`gearbox_layshaft`, `machines-drivetrain.md` §4.1): each gear's Borg–Warner cone
//! synchroniser brings the input (the clutch disc and input shaft) to the gear's speed before its dog goes in.
//!
//! The box is one geared row from input to output, its ratio set each step (`Plan::set_ratios`). Asked for gear `g`
//! with the fork pushing `F`, the cone is a friction row of capacity `τ_sync = F μ r / sin α` across
//! `ω_in − i_g ω_out` (a cone clutch's torque, Budynas and Nisbett, *Shigley's Mechanical Engineering Design*, 10th
//! ed. 2015, §16.6; the synchroniser's, Naunheimer et al., *Automotive Transmissions*, 2nd ed. 2011, §9.2). While the
//! slip is wider than `index`, the blocker ring balks the sleeve; once within it the dog goes home and the row turns
//! rigid. Neutral opens it. The cone's slip work is its heat.

use kn_units::{Joules, Meters, NewtonMeters, Newtons, Radians, RadiansPerSecond};

use crate::line::{Driveline, Motion, Part, Plan, RIGID, RowId, RowKind, Shaft, Solved};

/// A synchromesh box's make.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SynchroSpec {
    /// Each gear's ratio, `ω_in / ω_out`.
    pub gears: Vec<f64>,
    /// The cones' friction (about 0.1 for brass in gear oil).
    pub mu: f64,
    /// The cones' mean radius.
    pub radius: Meters,
    /// The cones' half angle (about 6–7°).
    pub angle: Radians,
    /// The slip within which the blocker ring lets the sleeve through.
    pub index: RadiansPerSecond,
}

impl SynchroSpec {
    /// The cone's torque under a fork force of `fork`, `F μ r / sin α`.
    #[must_use]
    pub fn capacity(&self, fork: Newtons) -> NewtonMeters {
        let sin = self.angle.value().sin();
        let f = fork.value().max(0.0);
        NewtonMeters::new(if sin > 0.0 { f * self.mu * self.radius.value() / sin } else { 0.0 })
    }
}

/// Where a synchromesh box stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Synchro {
    /// No gear asked.
    Neutral,
    /// A gear asked, its cone slipping.
    Syncing(usize),
    /// A gear's dog home.
    Engaged(usize),
}

/// A manual synchromesh gearbox.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SynchroBox {
    spec: SynchroSpec,
    input: Shaft,
    output: Shaft,
    row: RowId,
    state: Synchro,
    fork: f64,
    start_slip: f64,
    heat: f64,
    torque: f64,
}

impl SynchroBox {
    /// A box from `input` to `output`, in neutral.
    pub fn new(line: &mut Driveline, input: Shaft, output: Shaft, spec: SynchroSpec) -> Self {
        let row = line.row((input, 1.0), Some((output, -1.0)), RowKind::OPEN);
        Self { spec, input, output, row, state: Synchro::Neutral, fork: 0.0, start_slip: 0.0, heat: 0.0, torque: 0.0 }
    }

    /// Asks for a gear with the fork pushing `fork`, or neutral (taken at once). Asking for the gear already in
    /// changes nothing.
    pub fn select(&mut self, gear: Option<usize>, fork: Newtons) {
        self.fork = fork.value().max(0.0);
        self.state = match gear.filter(|&g| g < self.spec.gears.len()) {
            None => Synchro::Neutral,
            Some(g) if self.state == Synchro::Engaged(g) => self.state,
            Some(g) => Synchro::Syncing(g),
        };
    }

    /// Where it stands.
    #[must_use]
    pub const fn state(&self) -> Synchro {
        self.state
    }

    /// The torque it put on its input over the last step.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// The heat its cones have made.
    #[must_use]
    pub const fn heat_made(&self) -> Joules {
        Joules::new(self.heat)
    }
}

impl Part for SynchroBox {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        let gear = match self.state {
            Synchro::Neutral => None,
            Synchro::Syncing(g) | Synchro::Engaged(g) => Some(g),
        };
        let Some((g, i)) = gear.and_then(|g| Some((g, *self.spec.gears.get(g)?))) else {
            self.start_slip = 0.0;
            plan.set(self.row, RowKind::OPEN);
            return;
        };
        self.start_slip = motion.rate(self.input) - i * motion.rate(self.output);
        if self.state == Synchro::Syncing(g) && self.start_slip.abs() <= self.spec.index.value() {
            self.state = Synchro::Engaged(g);
        }
        plan.set_ratios(self.row, 1.0, -i);
        let cap = match self.state {
            Synchro::Engaged(_) => RIGID,
            _ => self.spec.capacity(Newtons::new(self.fork)).value(),
        };
        plan.set(self.row, RowKind::friction(cap));
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        self.torque = solved.force(self.row);
        if matches!(self.state, Synchro::Syncing(_)) {
            let end = solved.rate(self.row);
            self.heat += (-self.torque * 0.5 * (self.start_slip + end) * motion.step()).max(0.0);
        }
    }

    fn heat(&self) -> f64 {
        self.heat
    }
}
