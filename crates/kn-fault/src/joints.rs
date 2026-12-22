//! Bushes, bearings, the clutch's driven plate and cutting edges (`damage-wear-wear-faults.md` §2.3, §2.4, §2.8,
//! §4.1).

use kn_wear::{Bearing, BearingStage, Bush, Clutch, Cover, Edge};

use crate::fault::{Fault, Fix, Reading, Tool};
use crate::workshop::{Inspect, Service};

/// A joint reads dry below this share of fresh grease.
pub const DRY: f64 = 0.25;

/// A bush knocks and is due for replacement once its clearance has grown to this many times its new clearance.
pub const PLAY: f64 = 2.0;

/// A clutch facing slips once oil has soaked into it past this share of its friction.
pub const OILED: f64 = 0.05;

const BUSH_DRY_TOOLS: &[Tool] = &[Tool::TORCH];
const BUSH_PLAY_TOOLS: &[Tool] = &[Tool::WRENCH];
const BEARING_TOOLS: &[Tool] = &[Tool::JACK, Tool::TEST_GAUGE];
const CLUTCH_TOOLS: &[Tool] = &[Tool::DIAGNOSTIC];
const EDGE_TOOLS: &[Tool] = &[Tool::TORCH];

impl Inspect for Bush {
    fn faults(&self, found: &mut Vec<Fault>) {
        if self.grease < DRY {
            found.push(Fault {
                part: "pin bush",
                plain: "dry and squeaking: grease it",
                tools: BUSH_DRY_TOOLS,
                reading: Reading::Share(self.grease.max(0.0)),
                fix: Fix::Grease,
            });
        }
        if self.clearance_now().value() >= PLAY * self.clearance.value() {
            found.push(Fault {
                part: "pin bush",
                plain: "knocks, with play at the pin: fit a new bush",
                tools: BUSH_PLAY_TOOLS,
                reading: Reading::Length(self.clearance_now()),
                fix: Fix::Replace,
            });
        }
    }
}

impl Service for Bush {
    /// Every nipple is greased, due or not.
    fn service(&mut self) {
        self.grease = 1.0;
    }
}

impl Inspect for Bearing {
    fn faults(&self, found: &mut Vec<Fault>) {
        // Rocked, a spalling one shows its play on a dial gauge; a seized one does not turn.
        let (plain, reading) = match self.stage() {
            BearingStage::Sound => return,
            BearingStage::Spalling => {
                ("whines with speed and has play when rocked: fit a new bearing", Reading::Length(self.play()))
            }
            BearingStage::Seized => ("seized and running hot: fit a new bearing", Reading::Share(self.consumed())),
        };
        found.push(Fault {
            part: "bearing",
            plain,
            tools: BEARING_TOOLS,
            reading,
            fix: Fix::Replace,
        });
    }
}

impl Service for Bearing {}

/// What is wrong with the driven plate, when it is due.
fn slipping(clutch: &Clutch) -> Option<&'static str> {
    let limit = match clutch.cover {
        Cover::Diaphragm(limit) | Cover::SelfAdjusting(limit) => limit,
    };
    if clutch.oil >= OILED {
        Some("oil on the facings and slipping: fix the leak and fit a new plate")
    } else if clutch.glazed() {
        Some("facings glazed and slipping: fit a new plate")
    } else if clutch.worn() >= limit {
        Some("facings worn and slipping: fit a new plate")
    } else {
        None
    }
}

impl Inspect for Clutch {
    fn faults(&self, found: &mut Vec<Fault>) {
        if let Some(plain) = slipping(self) {
            found.push(Fault {
                part: "clutch plate",
                plain,
                tools: CLUTCH_TOOLS,
                reading: Reading::Length(self.worn()),
                fix: Fix::Swap,
            });
        }
    }
}

impl Service for Clutch {
    fn service(&mut self) {
        if slipping(self).is_some() {
            self.renew();
        }
    }
}

impl Inspect for Edge {
    fn faults(&self, found: &mut Vec<Fault>) {
        if self.tip() >= self.blunt {
            found.push(Fault {
                part: "cutting edge",
                plain: "blunt and pushing instead of cutting: fit a new edge",
                tools: EDGE_TOOLS,
                reading: Reading::Length(self.tip()),
                fix: Fix::Swap,
            });
        }
    }
}

impl Service for Edge {
    fn service(&mut self) {
        if self.tip() >= self.blunt {
            self.renew();
        }
    }
}
