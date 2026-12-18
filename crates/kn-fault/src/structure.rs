//! Rust and fatigue cracks: structural faults that Quick Service lists and never resets
//! (`damage-wear-wear-faults.md` §3, §4.1; `damage-wear-structure.md` §5.3).

use kn_corrosion::Surface;
use kn_fatigue::{HotSpot, Stage};
use kn_units::Meters;

use crate::fault::{Fault, Fix, Reading, Tool};
use crate::workshop::{Inspect, Service};

/// Rust shows once a micrometre of the base metal has gone.
pub const RUST_VISIBLE: Meters = Meters::new(1e-6);

const LOOK: &[Tool] = &[Tool::TORCH];

impl Inspect for Surface {
    fn faults(&self, found: &mut Vec<Fault>) {
        if self.loss() >= RUST_VISIBLE {
            found.push(Fault {
                part: "metal surface",
                plain: "rusting through its finish: cut back, treat and repaint",
                tools: LOOK,
                reading: Reading::Length(self.loss()),
                fix: Fix::Repair,
            });
        }
    }
}

impl Service for Surface {}

impl Inspect for HotSpot {
    fn faults(&self, found: &mut Vec<Fault>) {
        let stage = self.stage();
        let plain = match stage {
            Stage::Initiating { .. } => return,
            Stage::Growing { .. } => "cracked at the weld toe: grind out and re-weld, or plate it",
            Stage::Fractured => "broken through: replace the section or weld in a repair plate",
        };
        found.push(Fault {
            part: "weld",
            plain,
            tools: LOOK,
            reading: Reading::Share(stage.ratio()),
            fix: Fix::Repair,
        });
    }
}

impl Service for HotSpot {}
