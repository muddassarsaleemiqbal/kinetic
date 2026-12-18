//! Relay contacts and insulation (`damage-wear-wear-faults.md` §2.9, §4.1).

use kn_units::Ohms;
use kn_wear::{Contact, Insulation};

use crate::fault::{Fault, Fix, Reading, Tool};
use crate::workshop::{Inspect, Service};

/// A contact is burnt once its resistance passes this: ten times a new contact's 5 mΩ.
pub const BURNT: Ohms = Ohms::new(0.05);

/// Insulation fails its test below 1 MΩ, the IEC 60364-6 minimum for circuits up to 500 V.
pub const INSULATION_MINIMUM: Ohms = Ohms::new(1e6);

const METER: &[Tool] = &[Tool::MULTIMETER];

impl Inspect for Contact {
    fn faults(&self, found: &mut Vec<Fault>) {
        let plain = if self.welded() {
            "contacts welded shut and stuck on: replace the relay"
        } else if self.resistance() > BURNT {
            "contacts burnt, dropping volts and running hot: replace the relay"
        } else {
            return;
        };
        found.push(Fault {
            part: "relay",
            plain,
            tools: METER,
            reading: Reading::Resistance(self.resistance()),
            fix: Fix::Replace,
        });
    }
}

impl Service for Contact {}

impl Inspect for Insulation {
    fn faults(&self, found: &mut Vec<Fault>) {
        let plain = if self.broken_down() {
            "insulation broken down into a short: replace the cable or motor"
        } else if self.resistance() < INSULATION_MINIMUM {
            "insulation failing its test, tripping the RCD: replace the cable or motor"
        } else {
            return;
        };
        found.push(Fault {
            part: "insulation",
            plain,
            tools: METER,
            reading: Reading::Resistance(self.resistance()),
            fix: Fix::Replace,
        });
    }
}

impl Service for Insulation {}
