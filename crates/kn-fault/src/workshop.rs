//! Inspection with the tools in hand, and Quick Service (`damage-wear-wear-faults.md` §4.2).

use crate::fault::{Fault, Tool};

/// A part whose faults can be read from its physical state.
pub trait Inspect {
    /// Pushes every fault its state shows now, with what each reads. A part in good order pushes none.
    fn faults(&self, found: &mut Vec<Fault>);
}

/// A part the workshop's Quick Service works on.
pub trait Service: Inspect {
    /// Does the service operations due on it: swaps an insert past its service threshold, drains and refills a spent
    /// fluid, greases a joint. It never touches wear or damage that needs a new module or a structural repair; a part
    /// with nothing to service keeps this default.
    fn service(&mut self) {}
}

/// What Quick Service did and what it leaves.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Report {
    /// The faults it put right, as they read before.
    pub done: Vec<Fault>,
    /// The faults still there, listed for repair or replacement.
    pub listed: Vec<Fault>,
}

/// The faults a person holding `kit` finds on `parts`: each part's faults that one of those tools shows.
#[must_use]
pub fn inspect(parts: &[&dyn Inspect], kit: &[Tool]) -> Vec<Fault> {
    let mut all = Vec::new();
    for part in parts {
        part.faults(&mut all);
    }
    all.retain(|fault| fault.found_with(kit));
    all
}

/// The workshop bay's Quick Service (§4.2 step 4): the same physical operations a person would do, on every part at
/// once. It is never a respawn: what it cannot service stays exactly as it was and is listed.
pub fn quick_service(parts: &mut [&mut dyn Service]) -> Report {
    let mut report = Report::default();
    for part in parts.iter_mut() {
        let mut before = Vec::new();
        part.faults(&mut before);
        part.service();
        let mut after = Vec::new();
        part.faults(&mut after);
        report.done.extend(before.into_iter().filter(|fault| !after.iter().any(|left| left.same(fault))));
        report.listed.extend(after);
    }
    report
}
