//! A driveline (`machines-drivetrain.md` §1.1, §6.1): its shafts, the rows and ratio couplings its parts ask the
//! multibody solver for, and its parts.
//!
//! Every shaft is a leaf hinge on its housing in the solver that steps it, joined to the others only by rows and
//! couplings, so no driveline shaft splits the world's step (`machines-drivetrain.md` §1.1). This crate knows no
//! solver: each step a seam (`kn-couple-machines`) gives [`Driveline::prepare`] the shafts' motion, puts the rows,
//! couplings and shaft drives it gets back to the solver, steps it, and gives [`Driveline::settle`] what it solved.

mod part;
mod row;
mod save;

use core::marker::PhantomData;

pub use part::{Motion, Part, Plan, ShaftDrive, Solved};
pub use row::{Coupling, CouplingId, Row, RowId, RowKind, Shaft};
pub use save::PartSave;

/// A rigid row's cap, N·m: far above any shaft's strength, so the row never slips, but finite, as the solver takes
/// only finite caps (`docs/decisions.md` §203).
pub const RIGID: f64 = 1e12;

/// A typed handle on a part in a driveline, saved as the part's index.
#[derive(Debug, serde::Serialize, serde::Deserialize)]
#[serde(bound = "")]
pub struct Handle<T> {
    index: usize,
    kind: PhantomData<fn() -> T>,
}

impl<T> Clone for Handle<T> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<T> Copy for Handle<T> {}

/// A driveline: shafts, rows, couplings and the parts that own them.
#[derive(Default)]
pub struct Driveline {
    shafts: usize,
    rows: Vec<Row>,
    couplings: Vec<Coupling>,
    parts: Vec<Box<dyn Part>>,
    drives: Vec<ShaftDrive>,
    applied: Vec<ShaftDrive>,
}

impl core::fmt::Debug for Driveline {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Driveline")
            .field("shafts", &self.shafts)
            .field("rows", &self.rows.len())
            .field("couplings", &self.couplings.len())
            .field("parts", &self.parts.len())
            .finish()
    }
}

impl Driveline {
    /// An empty driveline.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Makes a shaft. The seam maps it to a hinge in its solver, in the order shafts are made.
    pub fn shaft(&mut self) -> Shaft {
        self.shafts += 1;
        self.drives.push(ShaftDrive::default());
        self.applied.push(ShaftDrive::default());
        Shaft(self.shafts - 1)
    }

    /// How many shafts it has.
    #[must_use]
    pub const fn shafts(&self) -> usize {
        self.shafts
    }

    /// Makes a row on one shaft (`second` `None`) or two, holding `kind`.
    pub fn row(&mut self, first: (Shaft, f64), second: Option<(Shaft, f64)>, kind: RowKind) -> RowId {
        self.rows.push(Row {
            first,
            second,
            kind,
            changed: false,
            moved: false,
            force: 0.0,
            rate: 0.0,
            position: None,
        });
        RowId(self.rows.len() - 1)
    }

    /// Makes a ratio coupling, `Σ ratioₖ ωₖ = 0`, held for good.
    pub fn couple(&mut self, terms: &[(Shaft, f64)]) -> CouplingId {
        self.couplings.push(Coupling { terms: terms.to_vec(), force: 0.0 });
        CouplingId(self.couplings.len() - 1)
    }

    /// Its rows, in the order made.
    #[must_use]
    pub fn rows(&self) -> &[Row] {
        &self.rows
    }

    /// Its couplings, in the order made.
    #[must_use]
    pub fn couplings(&self) -> &[Coupling] {
        &self.couplings
    }

    /// The shafts' drives as the last [`Driveline::prepare`] summed them.
    #[must_use]
    pub fn drives(&self) -> &[ShaftDrive] {
        &self.drives
    }

    /// Adds a part; it is prepared and settled each step in the order parts are added.
    pub fn add<T: Part>(&mut self, part: T) -> Handle<T> {
        self.parts.push(Box::new(part));
        Handle { index: self.parts.len() - 1, kind: PhantomData }
    }

    /// A part.
    #[must_use]
    pub fn get<T: Part>(&self, handle: Handle<T>) -> Option<&T> {
        let part: &dyn core::any::Any = self.parts.get(handle.index)?.as_ref();
        part.downcast_ref::<T>()
    }

    /// A part, to change its controls.
    pub fn get_mut<T: Part>(&mut self, handle: Handle<T>) -> Option<&mut T> {
        let part: &mut dyn core::any::Any = self.parts.get_mut(handle.index)?.as_mut();
        part.downcast_mut::<T>()
    }

    /// Sets a torque on a shaft from outside the driveline (an engine, a motor, a load), `effort − damping ω`, held
    /// until changed and added to the parts' own each step.
    pub fn apply(&mut self, shaft: Shaft, effort: f64, damping: f64) {
        if let Some(d) = self.applied.get_mut(shaft.0) {
            *d = ShaftDrive { effort, damping: if damping > 0.0 { damping } else { 0.0 } };
        }
    }

    /// The heat every part has made, J.
    #[must_use]
    pub fn heat(&self) -> f64 {
        self.parts.iter().map(|p| p.heat()).sum()
    }

    /// Before a step of `step` seconds: every part sets its rows and adds its torques from the shafts' `angle` and
    /// `rate` (by shaft index). The rows whose kind changed are marked ([`Row::changed`]) until the seam clears them.
    pub fn prepare(&mut self, angle: &[f64], rate: &[f64], step: f64) {
        self.drives.clone_from(&self.applied);
        let motion = Motion { angle, rate, step, fastest: fastest(rate) };
        let mut plan = Plan { rows: &mut self.rows, drives: &mut self.drives };
        for part in &mut self.parts {
            part.prepare(&motion, &mut plan);
        }
    }

    /// Marks every row as taken by the solver.
    pub fn taken(&mut self) {
        for r in &mut self.rows {
            r.changed = false;
            r.moved = false;
        }
    }

    /// After the step: the solver's force, rate and position for each row and force for each coupling are written
    /// back (`row` gives a row's by index, `coupling` a coupling's), then every part settles from the shafts' `angle`
    /// and `rate` at the step's end.
    pub fn settle(
        &mut self,
        angle: &[f64],
        rate: &[f64],
        step: f64,
        row: impl Fn(usize) -> (f64, f64, Option<f64>),
        coupling: impl Fn(usize) -> f64,
    ) {
        for (i, r) in self.rows.iter_mut().enumerate() {
            (r.force, r.rate, r.position) = row(i);
        }
        for (i, c) in self.couplings.iter_mut().enumerate() {
            c.force = coupling(i);
        }
        let motion = Motion { angle, rate, step, fastest: fastest(rate) };
        let solved = Solved { rows: &self.rows, couplings: &self.couplings, drives: &self.drives };
        for part in &mut self.parts {
            part.settle(&motion, &solved);
        }
    }
}

/// The fastest shaft's speed, rad/s, over every shaft the solver has.
fn fastest(rate: &[f64]) -> f64 {
    rate.iter().fold(0.0, |m: f64, r| m.max(r.abs()))
}
