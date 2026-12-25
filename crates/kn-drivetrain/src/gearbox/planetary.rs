//! A simple planetary set (`gearbox_planetary`, `machines-drivetrain.md` §4.2): sun, ring and carrier held to the
//! Willis equation `ω_s + k ω_r − (1 + k) ω_c = 0`, `k = z_r / z_s` (Naunheimer et al., *Automotive Transmissions*, 2nd
//! ed. 2011, ch. 5; Wilson and Sadler ch. 10), one three-term ratio coupling. A member with no shaft is held to the
//! housing: with the ring held, sun in and carrier out, it is a `1 + k` reduction, whose mesh loss the set takes on its
//! sun.

use kn_units::NewtonMeters;

use super::mesh::MeshLoss;
use crate::line::{CouplingId, Driveline, Motion, Part, Plan, Shaft, Solved};

/// A planetary set.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Planetary {
    sun: Option<Shaft>,
    ratio: f64,
    coupling: CouplingId,
    loss: Option<MeshLoss>,
    force: f64,
}

impl Planetary {
    /// A set of `z_s` sun and `z_r` ring teeth on `sun`, `ring` and `carrier` (a member that is `None` is held); a
    /// set of only two members turning takes the mesh loss `efficiency` on its sun, if the sun turns.
    pub fn new(
        line: &mut Driveline,
        (sun, ring, carrier): (Option<Shaft>, Option<Shaft>, Option<Shaft>),
        (z_s, z_r): (f64, f64),
        efficiency: f64,
    ) -> Self {
        let k = if z_s > 0.0 { z_r / z_s } else { 0.0 };
        let terms: Vec<_> =
            [(sun, 1.0), (ring, k), (carrier, -(1.0 + k))].into_iter().filter_map(|(s, r)| s.map(|s| (s, r))).collect();
        let coupling = line.couple(&terms);
        let loss = (terms.len() == 2).then_some(sun).flatten().map(|s| MeshLoss::new(line, s, efficiency));
        Self { sun, ratio: k, coupling, loss, force: 0.0 }
    }

    /// `k = z_r / z_s`.
    #[must_use]
    pub const fn k(&self) -> f64 {
        self.ratio
    }

    /// The torque the set put on its sun over the last step (the carrier's is `−(1 + k)` times it, the ring's `k`).
    #[must_use]
    pub const fn sun_torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.force)
    }
}

impl Part for Planetary {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        if let (Some(loss), Some(sun)) = (&mut self.loss, self.sun) {
            loss.prepare(plan, self.force, motion.rate(sun));
        }
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        self.force = solved.coupling(self.coupling);
        if let Some(loss) = &mut self.loss {
            loss.settle(motion, solved);
        }
    }

    fn heat(&self) -> f64 {
        self.loss.map_or(0.0, |l| l.heat())
    }
}
