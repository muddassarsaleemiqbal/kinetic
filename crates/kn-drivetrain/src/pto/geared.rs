//! The PTOs a sliding collar engages (`pto`, `pto_tractor`'s ground-speed option; `machines-drivetrain.md` §5.3): a
//! truck's transmission PTO off its gearbox's countershaft (SAE J704), and a tractor's stub geared to its engine at 540
//! or 1,000 rpm or to its own wheels. Each choice is a shaft of the driveline and a ratio: off the countershaft it turns
//! only while the main clutch does, off the wheels it turns so many times a metre, faster as the tractor is and
//! backwards in reverse (Renius, *Fundamentals of Tractor Design*, 2020, ch. 5).
//!
//! The collar's dogs go in only where the two turn nearly alike. Pushed together turning unlike they grind, dragging the
//! stub along with a small torque until it has come up to within what they take, then drop in.

use kn_units::NewtonMeters;

use crate::line::{Driveline, Motion, Part, Plan, RIGID, RowId, RowKind, Shaft, Solved};

/// The difference in speed at the stub that the dogs still go in at, rad/s (a tooth in about a tenth of a second at a
/// dozen dogs, this crate's choice).
const MEETS: f64 = 5.0;

/// A stub shaft geared by a collar to one of several shafts, or to none.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct GearedPto {
    stub: Shaft,
    /// Each choice's shaft, its turns for one of the stub's, and its row.
    choices: Vec<(Shaft, f64, RowId)>,
    /// The torque the dogs drag the stub with while they grind.
    grind: f64,
    asked: Option<usize>,
    engaged: bool,
    ground: f64,
    torque: f64,
}

impl GearedPto {
    /// A stub geared to one of `choices`, each a shaft and how often it turns for one turn of the stub (negative for one
    /// that turns the other way), its dogs dragging it with `grind` until they are in. In neutral.
    pub fn new(line: &mut Driveline, stub: Shaft, choices: &[(Shaft, f64)], grind: NewtonMeters) -> Self {
        let choices = choices
            .iter()
            .map(|&(shaft, turns)| {
                let row = line.row((stub, 1.0), Some((shaft, -inverse(turns))), RowKind::friction(0.0));
                (shaft, turns, row)
            })
            .collect();
        Self { stub, choices, grind: grind.value().abs(), asked: None, engaged: false, ground: 0.0, torque: 0.0 }
    }

    /// Pushes the collar toward a choice, or to neutral; a choice there is not is neutral.
    pub fn select(&mut self, choice: Option<usize>) {
        let choice = choice.filter(|&c| c < self.choices.len());
        if choice != self.asked {
            self.asked = choice;
            self.engaged = false;
        }
    }

    /// The choice its dogs are in.
    #[must_use]
    pub fn engaged(&self) -> Option<usize> {
        self.asked.filter(|_| self.engaged)
    }

    /// The angle its dogs have ground past each other through since it was built, rad: what wears them.
    #[must_use]
    pub const fn ground(&self) -> f64 {
        self.ground
    }

    /// The torque it put on the stub over the last step.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }
}

/// `1 / x`, none for a ratio of none.
fn inverse(x: f64) -> f64 {
    if x == 0.0 { 0.0 } else { 1.0 / x }
}

impl Part for GearedPto {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        for (k, &(shaft, turns, row)) in self.choices.iter().enumerate() {
            let cap = if self.asked == Some(k) {
                let apart = (motion.rate(self.stub) - motion.rate(shaft) * inverse(turns)).abs();
                self.engaged |= apart < MEETS;
                if self.engaged {
                    RIGID
                } else {
                    self.ground += apart * motion.step();
                    self.grind
                }
            } else {
                0.0
            };
            plan.set(row, RowKind::friction(cap));
        }
    }

    fn settle(&mut self, _: &Motion<'_>, solved: &Solved<'_>) {
        self.torque = self.choices.iter().map(|c| solved.force(c.2)).sum();
    }
}
