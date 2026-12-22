//! Half a feeder, from one breaker to the next or to its end: the piece of the town's grid that is reduced while nobody
//! is near and nothing is wrong on it (`lod-networks.md` §3.1, §6.2). Its lines, loads and flash points are linear, so
//! the equivalent that stands in for them is exact, and the breakers, the vehicles and the rest of the grid, all kept,
//! see the same currents either way. A strike inside it wakes it before the step is solved.

use kn_lod_net::Reduction;
use kn_math::Complex;
use kn_net::Network;
use kn_net::ac::Fault;
use kn_net::{Handle, SolveError};

/// Steps a street stays whole after the last thing that woke it, a second.
pub(super) const REST: u64 = 240;

/// Where a lightning flashover puts its fault: at a bus, on the map.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Flash {
    pub(super) fault: Handle<Fault>,
    pub(super) street: usize,
    pub(super) at: (f64, f64),
}

/// A street of the grid.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Street {
    /// The feeder it is half of.
    pub(super) feeder: usize,
    /// Its ends on the map, east and north, m.
    pub(super) ends: [(f64, f64); 2],
    /// Its interior, reduced or let go; none in a scene that keeps every street whole.
    reduction: Option<Reduction<Complex>>,
    /// The step it was last disturbed, or somebody was last near.
    pub(super) disturbed: Option<u64>,
}

impl Street {
    /// A street whose interior is `elements`, reduced at once if `reduced`.
    ///
    /// # Errors
    ///
    /// [`SolveError::Singular`] if its interior cannot be reduced.
    pub(super) fn new(
        net: &mut Network<Complex>,
        feeder: usize,
        ends: [(f64, f64); 2],
        elements: Option<&[usize]>,
    ) -> Result<Self, SolveError> {
        let reduction = elements.map(|e| Reduction::attach(net, e, usize::MAX)).transpose()?;
        Ok(Self { feeder, ends, reduction, disturbed: None })
    }

    /// How far `from` is from it, m.
    pub(super) fn distance(&self, from: (f64, f64)) -> f64 {
        let [(ax, ay), (bx, by)] = self.ends;
        let (dx, dy) = (bx - ax, by - ay);
        let square = dx * dx + dy * dy;
        let along = if square > 0.0 { ((from.0 - ax) * dx + (from.1 - ay) * dy) / square } else { 0.0 };
        let along = kn_math::det::clamp(along, 0.0, 1.0);
        libm::hypot(from.0 - ax - along * dx, from.1 - ay - along * dy)
    }

    /// Whether an equivalent stands in for it now.
    pub(super) fn reduced(&self) -> bool {
        self.reduction.as_ref().is_some_and(Reduction::stands)
    }

    /// The nodes its reduction eliminates.
    pub(super) fn eliminated(&self) -> usize {
        self.reduction.as_ref().map_or(0, Reduction::eliminated)
    }

    /// Notes that it was disturbed at `step` and brings its interior back into the solve; whether it was reduced.
    pub(super) fn wake(&mut self, net: &mut Network<Complex>, step: u64) -> bool {
        self.disturbed = Some(step);
        let was = self.reduced();
        if let Some(r) = self.reduction.as_mut() {
            r.release(net);
        }
        was
    }

    /// Reduces it again once it has been quiet for [`REST`] steps; whether it was.
    ///
    /// # Errors
    ///
    /// [`SolveError::Singular`] if it cannot be reduced as it now stands: it stays whole.
    pub(super) fn settle(&mut self, net: &mut Network<Complex>, step: u64) -> Result<bool, SolveError> {
        let Some(r) = self.reduction.as_mut().filter(|r| !r.stands()) else { return Ok(false) };
        if self.disturbed.is_some_and(|at| step < at + REST) {
            return Ok(false);
        }
        r.renew(net)?;
        Ok(true)
    }

    /// Its interior's potentials, from the equivalent or as they stand.
    pub(super) fn interior(&self, net: &Network<Complex>) -> Vec<(kn_net::Node, Complex)> {
        self.reduction.as_ref().map_or_else(Vec::new, |r| r.interior(net))
    }
}
