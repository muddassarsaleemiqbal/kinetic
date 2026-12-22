//! A validation case: what it is, how the engine runs it, what it must read, and how an outside tool solves it.

use crate::outside::Outside;

/// When a case runs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tier {
    /// On every `just ci`: milliseconds.
    Ci,
    /// On `just validate` only.
    Gate,
}

/// How far a reading may be from its value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Tolerance {
    /// A fraction of the value.
    Fraction(f64),
    /// In the reading's own unit.
    Absolute(f64),
}

impl Tolerance {
    /// The most `got` may be from `want`.
    #[must_use]
    pub fn margin(self, want: f64) -> f64 {
        match self {
            Self::Fraction(f) => f * want.abs(),
            Self::Absolute(a) => a,
        }
    }
}

/// What a reading must be.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Want {
    /// This value, from the case's hand calculation or its source, to a tolerance. An outside tool's answer to the same
    /// reading is held to the same tolerance.
    Near(f64, Tolerance),
    /// Between these bounds, inclusive: a standard's band.
    Within(f64, f64),
}

/// One thing a case reads off the engine.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    /// Its name, the one an outside tool's deck prints it under: lower case, no spaces.
    pub name: &'static str,
    /// What the engine gave.
    pub got: f64,
    /// What it must be.
    pub want: Want,
    /// Its unit.
    pub unit: &'static str,
}

impl Reading {
    /// Whether it is what it must be. A reading that is not a number never is.
    #[must_use]
    pub fn pass(&self) -> bool {
        match self.want {
            Want::Near(value, tolerance) => (self.got - value).abs() <= tolerance.margin(value),
            Want::Within(lo, hi) => (lo..=hi).contains(&self.got),
        }
    }

    /// Whether it agrees with an outside tool's `other`, to its own tolerance; a band's reading has none, so an outside
    /// answer to it must be in the band too.
    #[must_use]
    pub fn agrees(&self, other: f64) -> bool {
        match self.want {
            Want::Near(_, tolerance) => (self.got - other).abs() <= tolerance.margin(other),
            Want::Within(lo, hi) => (lo..=hi).contains(&other),
        }
    }
}

/// A reading that must be within a `fraction` of `value`.
#[must_use]
pub fn near(name: &'static str, got: f64, value: f64, fraction: f64, unit: &'static str) -> Reading {
    Reading { name, got, want: Want::Near(value, Tolerance::Fraction(fraction)), unit }
}

/// A reading that must be within `margin`, in its unit, of `value`.
#[must_use]
pub fn beside(name: &'static str, got: f64, value: f64, margin: f64, unit: &'static str) -> Reading {
    Reading { name, got, want: Want::Near(value, Tolerance::Absolute(margin)), unit }
}

/// A reading that must be in the band `lo` to `hi`.
#[must_use]
pub fn within(name: &'static str, got: f64, lo: f64, hi: f64, unit: &'static str) -> Reading {
    Reading { name, got, want: Want::Within(lo, hi), unit }
}

/// What a run gives: its readings, or why the engine could not be run.
pub type Run = Result<Vec<Reading>, String>;

/// A validation case.
#[derive(Clone, Copy, Debug)]
pub struct Case {
    /// Its number in `validation.md`.
    pub id: &'static str,
    /// What it checks.
    pub about: &'static str,
    /// Where its values come from.
    pub source: &'static str,
    /// When it runs.
    pub tier: Tier,
    /// Runs it on the engine.
    pub run: fn() -> Run,
    /// The outside tools that solve it too.
    pub outside: &'static [Outside],
}
