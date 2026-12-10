//! The labs (plan, section 13.2): a test bench for each core system, played by hand and by the agent player before
//! anything is built on the system. `--lab NAME` boots straight into one.

pub(crate) mod camera;
pub(crate) mod draw;
pub(crate) mod networks;
pub(crate) mod physics;

/// A lab the game can boot into.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Lab {
    /// The rigid-body core: bodies, joints, contacts, stress, breaking and gears.
    Physics,
    /// The network solver: DC, three-phase AC, hydraulics, fuel and coolant, each coupled to real shafts.
    Networks,
}

impl Lab {
    /// The lab named after `--lab`, if the game was started with one.
    pub(crate) fn from_args(mut args: impl Iterator<Item = String>) -> Option<Self> {
        while let Some(arg) = args.next() {
            if arg == "--lab" {
                return match args.next().as_deref() {
                    Some("physics") => Some(Self::Physics),
                    Some("networks") => Some(Self::Networks),
                    _ => None,
                };
            }
        }
        None
    }
}
