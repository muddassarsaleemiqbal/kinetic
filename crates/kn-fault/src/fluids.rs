//! Engine and hydraulic oil, filter elements and hoses (`damage-wear-wear-faults.md` §2.5–2.7, §4.1).

use kn_units::{DeltaKelvin, Kelvin, SquareMeters};
use kn_wear::{Filter, Hose, Oil};

use crate::fault::{Fault, Fix, Reading, Tool};
use crate::workshop::{Inspect, Service};

/// Oil is due at this much soot, below the 4 % where it starts to thicken.
pub const SOOT_SERVICE: f64 = 0.03;

/// Oil is due when its viscosity at 100 °C has moved this far from new, thickened or sheared.
pub const VISCOSITY_SERVICE: f64 = 0.25;

/// Its oxidation life all used: the drain interval reached.
const OXIDATION_SERVICE: f64 = 1.0;

/// The hot reference temperature, 100 °C.
const HOT: Kelvin = Kelvin::STANDARD_AMBIENT.saturating_add(DeltaKelvin::new(80.0));

const OIL_TOOLS: &[Tool] = &[Tool::TORCH, Tool::DIAGNOSTIC];
const FILTER_TOOLS: &[Tool] = &[Tool::TORCH, Tool::TEST_GAUGE];
const HOSE_TOOLS: &[Tool] = &[Tool::TORCH, Tool::TEST_GAUGE];

/// The oil's spent measure and the plain words for it, when it is due.
fn spent(oil: &Oil) -> Option<(&'static str, f64)> {
    let change = oil.viscosity(HOT).value() / oil.hot.value().max(1e-12) - 1.0;
    if oil.oxidation() >= OXIDATION_SERVICE {
        Some(("has reached its drain interval: drain and refill", oil.oxidation()))
    } else if oil.soot() >= SOOT_SERVICE {
        Some(("black with soot: drain and refill", oil.soot()))
    } else if change.abs() >= VISCOSITY_SERVICE {
        Some(("has lost its grade's viscosity: drain and refill", change.abs()))
    } else {
        None
    }
}

impl Inspect for Oil {
    fn faults(&self, found: &mut Vec<Fault>) {
        if let Some((plain, share)) = spent(self) {
            found.push(Fault {
                part: "oil",
                plain,
                tools: OIL_TOOLS,
                reading: Reading::Share(share),
                fix: Fix::Refill,
            });
        }
    }
}

impl Service for Oil {
    fn service(&mut self) {
        if spent(self).is_some() {
            self.renew();
        }
    }
}

/// Whether the element's clogging indicator shows red: its own drop at rated flow at the terminal drop or above.
fn clogged(filter: &Filter) -> bool {
    filter.element_drop(filter.flow, filter.viscosity) >= filter.terminal
}

impl Inspect for Filter {
    fn faults(&self, found: &mut Vec<Fault>) {
        if clogged(self) {
            found.push(Fault {
                part: "filter element",
                plain: "clogged, its indicator red: fit a new element",
                tools: FILTER_TOOLS,
                reading: Reading::Pressure(self.element_drop(self.flow, self.viscosity)),
                fix: Fix::Swap,
            });
        }
    }
}

impl Service for Filter {
    fn service(&mut self) {
        if clogged(self) {
            self.renew();
        }
    }
}

impl Inspect for Hose {
    fn faults(&self, found: &mut Vec<Fault>) {
        let leak = self.leak();
        if leak <= SquareMeters::new(0.0) {
            return;
        }
        let plain = if self.burst() {
            "burst and spraying: replace the hose and top up"
        } else {
            "cracked and weeping at the fitting: replace the hose and top up"
        };
        found.push(Fault {
            part: "hose",
            plain,
            tools: HOSE_TOOLS,
            reading: Reading::Share(self.age()),
            fix: Fix::Replace,
        });
    }
}

impl Service for Hose {}
