//! A fuse as a service insert for the workshop (`damage-wear-wear-faults.md` §4.1): its blown link shows through the
//! housing and to a meter's continuity test, and a spare of the same rating plugs in.

use kn_fault::{Fault, Fix, Inspect, Reading, Service, Tool};
use kn_net_dc::Fuse;
use kn_units::Ohms;

const FUSE_TOOLS: &[Tool] = &[Tool::TORCH, Tool::MULTIMETER];

/// A fuse in its holder, borrowed from its network.
#[derive(Debug)]
pub struct FuseSlot<'a>(pub &'a mut Fuse);

impl Inspect for FuseSlot<'_> {
    fn faults(&self, found: &mut Vec<Fault>) {
        if self.0.blown() {
            found.push(Fault {
                part: "fuse",
                plain: "blown, its link melted and the circuit dead: find the short, then fit a spare",
                tools: FUSE_TOOLS,
                reading: Reading::Resistance(Ohms::new(f64::INFINITY)),
                fix: Fix::Swap,
            });
        }
    }
}

impl Service for FuseSlot<'_> {
    fn service(&mut self) {
        if self.0.blown() {
            self.0.replace();
        }
    }
}
