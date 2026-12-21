//! A heavy truck's compound gearbox (`gearbox_compound`, `machines-drivetrain.md` §4.3; Naunheimer et al. ch. 5): a
//! front splitter, a main section of dog gears and a rear range, the input driving the output through the product of
//! the three sections' engaged ratios.
//!
//! The box is one geared row from input to output, rigid while a main gear is in and open in neutral; its ratio is
//! set each step (`Plan::set_ratios`). A main gear's dog goes in only within `ω_dog` of its synchronous speed,
//! `|ω_in − i ω_out| ≤ ω_dog`; outside it the dog clashes and stays out (a non-synchronised main section, rev-matched
//! by the driver or the AMT). The splitter and the range are pneumatic and preselected: they move in neutral (the
//! clutch dip), and only with air at or above the lockout pressure, 5.5 bar; the range's **neutral interlock** keeps
//! it from moving while any main gear is in. Below the lockout both stay where they are.

use kn_units::{NewtonMeters, Pascals, RadiansPerSecond};

use crate::line::{Driveline, Motion, Part, Plan, RIGID, RowId, RowKind, Shaft, Solved};

/// A compound box's make.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CompoundSpec {
    /// The splitter's two ratios, input over main shaft.
    pub split: [f64; 2],
    /// The main section's gears.
    pub main: Vec<f64>,
    /// The range's two ratios (high, low).
    pub range: [f64; 2],
    /// How near its synchronous speed a dog goes in.
    pub dog: RadiansPerSecond,
    /// The air pressure below which the splitter and the range stay put.
    pub lockout: Pascals,
}

impl CompoundSpec {
    /// The overall ratio for a splitter, main gear and range, `ω_in / ω_out`, if all three exist.
    #[must_use]
    pub fn ratio(&self, split: usize, main: usize, range: usize) -> Option<f64> {
        Some(self.split.get(split)? * self.main.get(main)? * self.range.get(range)?)
    }

    /// How many speeds it has.
    #[must_use]
    pub fn speeds(&self) -> usize {
        2 * self.main.len() * 2
    }
}

/// A compound box.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct CompoundBox {
    spec: CompoundSpec,
    input: Shaft,
    output: Shaft,
    row: RowId,
    split: usize,
    range: usize,
    main: Option<usize>,
    want: [usize; 2],
    asked: Option<usize>,
    air: f64,
    clashes: u64,
    torque: f64,
}

impl CompoundBox {
    /// A box from `input` to `output`, in neutral with the splitter and range in their first positions and no air.
    pub fn new(line: &mut Driveline, input: Shaft, output: Shaft, spec: CompoundSpec) -> Self {
        let row = line.row((input, 1.0), Some((output, -1.0)), RowKind::OPEN);
        Self {
            spec,
            input,
            output,
            row,
            split: 0,
            range: 0,
            main: None,
            want: [0, 0],
            asked: None,
            air: 0.0,
            clashes: 0,
            torque: 0.0,
        }
    }

    /// The air supply's pressure.
    pub fn set_air(&mut self, pressure: Pascals) {
        self.air = pressure.value();
    }

    /// Preselects the splitter (0 or 1).
    pub fn preselect_split(&mut self, split: usize) {
        self.want[0] = split.min(1);
    }

    /// Preselects the range (0 high, 1 low).
    pub fn preselect_range(&mut self, range: usize) {
        self.want[1] = range.min(1);
    }

    /// Asks for a main gear, or neutral (which is taken at once).
    pub fn select(&mut self, main: Option<usize>) {
        self.asked = main.filter(|&g| g < self.spec.main.len());
        if self.asked.is_none() {
            self.main = None;
        }
    }

    /// The engaged main gear.
    #[must_use]
    pub const fn main(&self) -> Option<usize> {
        self.main
    }

    /// The splitter's and the range's positions.
    #[must_use]
    pub const fn sections(&self) -> [usize; 2] {
        [self.split, self.range]
    }

    /// The overall ratio now, if a gear is in.
    #[must_use]
    pub fn ratio(&self) -> Option<f64> {
        self.spec.ratio(self.split, self.main?, self.range)
    }

    /// How many times a dog has clashed.
    #[must_use]
    pub const fn clashes(&self) -> u64 {
        self.clashes
    }

    /// The torque the box put on its input over the last step.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }
}

impl Part for CompoundBox {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        // The pneumatic sections move only in neutral, with air.
        if self.main.is_none() && self.air >= self.spec.lockout.value() {
            [self.split, self.range] = self.want;
        }
        if let Some(g) = self.asked
            && self.main != Some(g)
            && let Some(i) = self.spec.ratio(self.split, g, self.range)
        {
            let slip = motion.rate(self.input) - i * motion.rate(self.output);
            if slip.abs() <= self.spec.dog.value() {
                self.main = Some(g);
            } else {
                self.clashes += 1;
            }
        }
        match self.ratio() {
            Some(i) => {
                plan.set_ratios(self.row, 1.0, -i);
                plan.set(self.row, RowKind::friction(RIGID));
            }
            None => plan.set(self.row, RowKind::OPEN),
        }
    }

    fn settle(&mut self, _motion: &Motion<'_>, solved: &Solved<'_>) {
        self.torque = solved.force(self.row);
    }
}
