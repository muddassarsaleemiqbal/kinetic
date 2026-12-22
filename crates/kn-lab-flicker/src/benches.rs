//! The lab's benches: the clean one and the planted faults, each by the name the flicker test finds it under.

use kn_shell::Bench;

/// What is wrong with the bench on show.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Fault {
    /// Nothing.
    #[default]
    None,
    /// Two boxes whose tops lie in one plane.
    Coplanar,
    /// The ground patch taken away a frame before its next mesh is there.
    Gap,
    /// The crate drawn half a metre aside for one frame in forty.
    Jump,
    /// A small lamp whose light is not a number.
    NotANumber,
    /// A block placed in single precision before the camera's place is taken from it.
    Shake,
}

impl Fault {
    /// Each bench's, from bench 1.
    pub(crate) const ALL: [Self; 6] =
        [Self::None, Self::Coplanar, Self::Gap, Self::Jump, Self::NotANumber, Self::Shake];

    /// What the flicker test calls what it sees of it.
    const fn seen_as(self) -> Option<&'static str> {
        match self {
            Self::None => None,
            Self::Coplanar => Some("boil"),
            Self::Gap | Self::Jump => Some("flash"),
            Self::NotANumber => Some("hole"),
            Self::Shake => Some("far"),
        }
    }
}

/// Every bench: the clean one and the five planted faults.
#[must_use]
pub fn benches() -> Vec<Bench> {
    let bench = |(n, fault): (u8, Fault)| {
        let bench = Bench::new(format!("{n}-{fault:?}"), &[&format!("Digit{n}")]);
        fault.seen_as().map_or_else(|| Bench::new("1-clean", &["Digit1"]), |seen| bench.planted(seen))
    };
    (1..).zip(Fault::ALL).map(bench).collect()
}
