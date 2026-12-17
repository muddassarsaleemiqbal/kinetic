//! The step's phases, in their one order.

/// One phase of the 240 Hz step. Every step runs them in [`Phase::ORDER`]; a domain does its part of each in its
/// phase, and reads another domain's values only as an earlier phase of this step, or the last step, left them. The
/// order is the machines' five phases (`docs/design/machines.md` §2.2), which the other designs' orders agree with
/// (`docs/research/prevalidate-machines.md` §4).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Phase {
    /// Read-only: every domain reads the state it needs from the step's start (joint positions and rates, body
    /// accelerations, network node states, controller commands). The networks' ports sense their joints here.
    Read,
    /// The machines step their own state (engines, electric machines, drivetrains, storage) and set their network
    /// elements' parameters. No domain has a part here yet.
    Machines,
    /// The networks solve, and their ports give their joints implicit drive lines; ports that push each other through
    /// a part's nodes are coupled as compliant rows the world solves with its joints (`kn-couple`, `Groups`).
    Networks,
    /// The multibody world steps under those drives.
    Physics,
    /// The networks' ports settle on the joints' mean rates over the step, and every domain commits its state.
    Settle,
}

impl Phase {
    /// The phases in the order each step runs them.
    pub const ORDER: [Self; 5] = [Self::Read, Self::Machines, Self::Networks, Self::Physics, Self::Settle];
}
