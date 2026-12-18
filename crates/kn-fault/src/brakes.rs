//! Brake pads and brake fluid (`damage-wear-wear-faults.md` §2.2, §4.1).

use kn_units::Meters;
use kn_wear::{BrakeFluid, Pad};

use crate::fault::{Fault, Fix, Reading, Tool};
use crate::workshop::{Inspect, Service};

/// Pads are due when a quarter of the lining is left: past this the service swaps them.
pub const PAD_SERVICE: f64 = 0.75;

/// Brake fluid is due at 3 % water: a wet DOT 4 boils near 155 °C at 3.7 %, so it is changed before it gets there.
pub const FLUID_SERVICE: f64 = 0.03;

const PAD_TOOLS: &[Tool] = &[Tool::TORCH];
const FLUID_TOOLS: &[Tool] = &[Tool::TEST_GAUGE];

impl Inspect for Pad {
    fn faults(&self, found: &mut Vec<Fault>) {
        let left = Meters::new((self.lining.value() - self.worn().value()).max(0.0));
        let plain = if self.on_backing() {
            "worn to the metal backing and grinding: fit new pads and check the disc"
        } else if self.worn().value() >= PAD_SERVICE * self.lining.value() {
            "worn thin: fit new pads"
        } else {
            return;
        };
        found.push(Fault {
            part: "brake pad",
            plain,
            tools: PAD_TOOLS,
            reading: Reading::Length(left),
            fix: Fix::Swap,
        });
    }
}

impl Service for Pad {
    fn service(&mut self) {
        if self.worn().value() >= PAD_SERVICE * self.lining.value() {
            self.renew();
        }
    }
}

impl Inspect for BrakeFluid {
    fn faults(&self, found: &mut Vec<Fault>) {
        if self.water >= FLUID_SERVICE {
            found.push(Fault {
                part: "brake fluid",
                plain: "has taken up water and boils early under hard braking: flush and bleed",
                tools: FLUID_TOOLS,
                reading: Reading::Share(self.water),
                fix: Fix::Refill,
            });
        }
    }
}

impl Service for BrakeFluid {
    fn service(&mut self) {
        if self.water >= FLUID_SERVICE {
            *self = Self::fresh(self.grade);
        }
    }
}
