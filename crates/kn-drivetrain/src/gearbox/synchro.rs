//! A manual synchromesh gearbox (`gearbox_layshaft`, `machines-drivetrain.md` §4.1): each gear's Borg–Warner cone
//! synchroniser brings the input (the clutch disc and input shaft) to the gear's speed before its dog goes in.
//!
//! The box is one geared row from input to output, its ratio set each step (`Plan::set_ratios`). Asked for gear `g`
//! with the fork pushing `F`, the cone is a friction row of capacity `τ_sync = F μ r / sin α` across
//! `ω_in − i_g ω_out` (a cone clutch's torque, Budynas and Nisbett, *Shigley's Mechanical Engineering Design*, 10th
//! ed. 2015, §16.6; the synchroniser's, Naunheimer et al., *Automotive Transmissions*, 2nd ed. 2011, §9.2). While the
//! slip is wider than `index`, the blocker ring balks the sleeve; once within it the dog goes home and the row turns
//! rigid. Neutral opens it. The cone's slip work is its heat.
//!
//! A box given its [`BoxStrength`] can be broken: a sleeve forced past its ring, or let through by a worn one, clashes
//! home at whatever slip there is; a gear's row holds no more than its teeth do; and a gear whose teeth are off drives
//! nothing.

use kn_units::{Joules, Meters, NewtonMeters, Newtons, Radians, RadiansPerSecond, Seconds};

use super::strength::{BoxStrength, Condition};
use crate::clutch::stuck;
use crate::line::{Driveline, Motion, Part, Plan, RIGID, RowId, RowKind, Shaft, Solved};

/// The spells that long work is counted in.
const SPELLS: u32 = 200;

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
        let sin = libm::sin(self.angle.value());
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
    forced: bool,
    /// Its sleeve went home out of step at this step's start, its teeth holding: the step turns the input to speed.
    meeting: bool,
    clash: f64,
    condition: Option<Condition>,
}

impl SynchroBox {
    /// A box from `input` to `output`, in neutral.
    pub fn new(line: &mut Driveline, input: Shaft, output: Shaft, spec: SynchroSpec) -> Self {
        let row = line.row((input, 1.0), Some((output, -1.0)), RowKind::OPEN);
        Self {
            spec,
            input,
            output,
            row,
            state: Synchro::Neutral,
            fork: 0.0,
            start_slip: 0.0,
            heat: 0.0,
            torque: 0.0,
            forced: false,
            meeting: false,
            clash: 0.0,
            condition: None,
        }
    }

    /// The box with gears and rings that can break and wear.
    #[must_use]
    pub fn with_strength(mut self, strength: BoxStrength) -> Self {
        self.condition = Some(Condition::new(strength, self.spec.gears.len()));
        self
    }

    /// Asks for a gear with the fork pushing `fork`, or neutral (taken at once). Asking for the gear already in
    /// changes nothing.
    pub fn select(&mut self, gear: Option<usize>, fork: Newtons) {
        self.fork = fork.value().max(0.0);
        self.forced = false;
        self.state = match gear.filter(|&g| g < self.spec.gears.len()) {
            None => Synchro::Neutral,
            Some(g) if self.state == Synchro::Engaged(g) => self.state,
            Some(g) => Synchro::Syncing(g),
        };
    }

    /// Drives gear `gear`'s sleeve home past its blocker ring, at whatever speeds the shafts turn.
    pub fn force(&mut self, gear: usize) {
        if gear < self.spec.gears.len() && self.state != Synchro::Engaged(gear) {
            self.state = Synchro::Syncing(gear);
            self.forced = true;
        }
    }

    /// Fits new gears and rings.
    pub fn renew(&mut self) {
        if let Some(c) = &mut self.condition {
            c.renew();
        }
    }

    /// Whether a gear's teeth are off.
    #[must_use]
    pub fn broken(&self, gear: usize) -> bool {
        self.condition.as_ref().is_some_and(|c| c.broken(gear))
    }

    /// The share of a gear's teeth's life gone.
    #[must_use]
    pub fn spent(&self, gear: usize) -> f64 {
        self.condition.as_ref().map_or(0.0, |c| c.spent(gear))
    }

    /// The share of a gear's faces that is pits: failed by the usual measure at [`PITTED`](super::PITTED), and heard as a whine.
    #[must_use]
    pub fn pitted(&self, gear: usize) -> f64 {
        self.condition.as_ref().map_or(0.0, |c| c.pitted(gear))
    }

    /// Works the gear that is in for `time` more, with `torque` on the box's input at `rate`.
    pub fn work(&mut self, torque: NewtonMeters, rate: RadiansPerSecond, time: Seconds) {
        let (Synchro::Engaged(g), Some(c)) = (self.state, &mut self.condition) else { return };
        // In spells, since each spell's pits leave the next less face.
        for _ in 0..SPELLS {
            let turns = c.turns(g, rate.value(), time.value() / f64::from(SPELLS));
            c.load(g, torque.value(), turns);
        }
    }

    /// The input torque that snaps a gear's teeth, if it was given their strength.
    #[must_use]
    pub fn holds(&self, gear: usize) -> Option<NewtonMeters> {
        self.condition.as_ref().and_then(|c| c.holds(gear)).map(NewtonMeters::new)
    }

    /// The input torque of the last sleeve to clash home out of step.
    #[must_use]
    pub const fn clash(&self) -> NewtonMeters {
        NewtonMeters::new(self.clash)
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

impl SynchroBox {
    /// Gear `g`'s sleeve goes home out of step: its teeth take the clash.
    fn meet(&mut self, g: usize, ratio: f64) {
        if let Some(c) = &mut self.condition {
            self.clash = c.clash(ratio, RadiansPerSecond::new(self.start_slip));
            c.load(g, self.clash, 1.0);
            self.meeting = true;
        }
    }
}

impl Part for SynchroBox {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        let gear = match self.state {
            Synchro::Neutral => None,
            Synchro::Syncing(g) | Synchro::Engaged(g) => Some(g),
        };
        self.meeting = false;
        let Some((g, i)) = gear.and_then(|g| Some((g, *self.spec.gears.get(g)?))) else {
            self.start_slip = 0.0;
            plan.set(self.row, RowKind::OPEN);
            return;
        };
        self.start_slip = motion.rate(self.input) - i * motion.rate(self.output);
        if self.state == Synchro::Syncing(g) {
            let matched = self.start_slip.abs() <= self.spec.index.value();
            let balked = !self.forced && self.condition.as_ref().is_none_or(|c| c.balks(g));
            if matched || !balked {
                self.state = Synchro::Engaged(g);
                self.forced = false;
                if !matched {
                    self.meet(g, i);
                }
            }
        }
        plan.set_ratios(self.row, 1.0, -i);
        let teeth = if self.meeting { None } else { self.holds(g) };
        let cap = match self.state {
            Synchro::Engaged(_) if self.broken(g) => {
                plan.set(self.row, RowKind::OPEN);
                return;
            }
            Synchro::Engaged(_) => teeth.map_or(RIGID, NewtonMeters::value),
            _ => self.spec.capacity(Newtons::new(self.fork)).value(),
        };
        plan.set(self.row, RowKind::friction(cap));
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        self.torque = solved.force(self.row);
        let end = solved.rate(self.row);
        match self.state {
            Synchro::Syncing(g) => {
                let rubbed = (-self.torque * 0.5 * (self.start_slip + end) * motion.step()).max(0.0);
                self.heat += rubbed;
                if let Some(c) = &mut self.condition {
                    c.rub(g, rubbed);
                }
            }
            Synchro::Engaged(g) => {
                let turning = motion.rate(self.input);
                if let Some(c) = &mut self.condition
                    && let Some(most) = c.holds(g).filter(|_| !self.meeting && !c.broken(g))
                {
                    // Slipping at the teeth's own cap: they were asked for more than they hold.
                    if self.torque.abs() >= most * (1.0 - 1e-9) && !stuck(end, motion.fastest()) {
                        c.shear(g);
                    } else {
                        c.load(g, self.torque, c.turns(g, turning, motion.step()));
                    }
                }
            }
            Synchro::Neutral => {}
        }
    }

    fn heat(&self) -> f64 {
        self.heat
    }
}
