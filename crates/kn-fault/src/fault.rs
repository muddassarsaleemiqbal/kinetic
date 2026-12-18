//! A fault: what a part's physical state shows, the tools that find it, what it reads and how it is put right
//! (`damage-wear-wear-faults.md` §4.1).

use core::fmt;

use kn_units::{Meters, Ohms, Pascals};

/// A tool family a person carries (`docs/catalogue/tools.md`), named by its catalogue id so that a new tool needs no
/// edit here.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Tool(pub &'static str);

impl Tool {
    /// Eyes and a `torch`: drips, cracks, rust, indicators and a pad seen through its caliper's window.
    pub const TORCH: Self = Self("torch");
    /// A `multimeter`: continuity, volt drop under load and, on its insulation tester preset, megohms.
    pub const MULTIMETER: Self = Self("multimeter");
    /// The `test_gauge_kit`: pressure, flow and filter drop, fluid tests and the infrared thermometer.
    pub const TEST_GAUGE: Self = Self("test_gauge_kit");
    /// A `jack`: the wheel lifted and rocked for play, and spun to hear its bearing.
    pub const JACK: Self = Self("jack");
    /// The `wrench_set`'s pry bar: a pin levered for play.
    pub const WRENCH: Self = Self("wrench_set");
    /// The `diagnostic_tool`: the controllers' own data, such as clutch slip and the oil-life count.
    pub const DIAGNOSTIC: Self = Self("diagnostic_tool");
}

/// How a fault is put right.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Fix {
    /// Swap a service insert (pads, a filter element, a clutch plate, a fuse, an edge).
    Swap,
    /// Drain and refill a fluid.
    Refill,
    /// Grease the joint.
    Grease,
    /// Replace the module (a hose, a relay, a bearing, a cable).
    Replace,
    /// Repair the structure: cut out, weld, treat and repaint.
    Repair,
}

impl Fix {
    /// Whether Quick Service does it (§4.2 step 4): inserts, fluids and grease, never modules or structure.
    #[must_use]
    pub const fn quick(self) -> bool {
        matches!(self, Self::Swap | Self::Refill | Self::Grease)
    }
}

/// What the tool reads, for the engineering layer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Reading {
    /// A thickness, depth, clearance or radius.
    Length(Meters),
    /// A pressure or pressure drop.
    Pressure(Pascals),
    /// A resistance.
    Resistance(Ohms),
    /// A share, from 0 to 1: water in a fluid, life used, a crack's length over its critical length.
    Share(f64),
}

impl fmt::Display for Reading {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Length(length) if length.value() < 1e-3 => write!(f, "{:.0} µm", length.value() * 1e6),
            Self::Length(length) => write!(f, "{:.1} mm", length.value() * 1e3),
            Self::Pressure(pressure) => write!(f, "{:.2} bar", pressure.value() * 1e-5),
            Self::Resistance(ohms) if !ohms.value().is_finite() => f.write_str("open circuit"),
            Self::Resistance(ohms) if ohms.value() >= 1e6 => write!(f, "{:.1} MΩ", ohms.value() * 1e-6),
            Self::Resistance(ohms) if ohms.value() < 1.0 => write!(f, "{:.0} mΩ", ohms.value() * 1e3),
            Self::Resistance(ohms) => write!(f, "{:.1} Ω", ohms.value()),
            Self::Share(share) => write!(f, "{:.1} %", share * 100.0),
        }
    }
}

/// One fault on one part.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fault {
    /// The part, in plain words: "brake pad".
    pub part: &'static str,
    /// What is wrong and what to do, in plain words for the default layer.
    pub plain: &'static str,
    /// The tools that find it: any one of them is enough.
    pub tools: &'static [Tool],
    /// What the tool reads.
    pub reading: Reading,
    /// How it is put right.
    pub fix: Fix,
}

impl Fault {
    /// Whether a person holding `kit` finds it.
    #[must_use]
    pub fn found_with(&self, kit: &[Tool]) -> bool {
        self.tools.iter().any(|tool| kit.contains(tool))
    }

    /// The engineering layer's line: the part and its measured reading.
    #[must_use]
    pub fn engineering(&self) -> String {
        format!("{}: {}", self.part, self.reading)
    }

    /// Whether it is the same fault on the same part as `other`, whatever either reads now.
    #[must_use]
    pub fn same(&self, other: &Self) -> bool {
        self.part == other.part && self.plain == other.plain
    }
}
