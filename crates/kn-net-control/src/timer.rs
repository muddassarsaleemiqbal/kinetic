//! The three timers of IEC 61131-3 (section 2.5.2.3.4) and of a time relay (IEC 61812-1's functions a, d and e).

use kn_units::Seconds;

/// What a timer does with its input.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Kind {
    /// On once its input has been on for its time, off with it (TON).
    OnDelay,
    /// On with its input, off once that has been off for its time (TOF).
    OffDelay,
    /// On for its time from its input's coming on, whatever that does meanwhile (TP).
    Pulse,
}

/// A timer.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Timer {
    kind: Kind,
    preset: f64,
    /// The time it has counted, s, its input at the last step, and its output.
    counted: f64,
    input: bool,
    output: bool,
}

impl Timer {
    /// A timer of `kind` set to `preset`, at rest.
    #[must_use]
    pub fn new(kind: Kind, preset: Seconds) -> Self {
        Self { kind, preset: preset.value().max(0.0), counted: 0.0, input: false, output: false }
    }

    /// Whether it is on.
    #[must_use]
    pub const fn on(&self) -> bool {
        self.output
    }

    /// The time it has counted toward its preset.
    #[must_use]
    pub const fn counted(&self) -> Seconds {
        Seconds::new(self.counted)
    }

    /// Goes on by `dt` with its input at `input`, and gives its output. A time is up to within a millionth of a second, so that so many
    /// steps make it whatever their rounding.
    pub fn step(&mut self, input: bool, dt: Seconds) -> bool {
        const NEAR: f64 = 1e-6;
        let rose = input && !self.input;
        self.input = input;
        let counts = match self.kind {
            Kind::OnDelay => input,
            Kind::OffDelay => !input && self.output,
            Kind::Pulse => self.output || rose,
        };
        if rose && !(self.kind == Kind::Pulse && self.output) {
            // A pulse once begun runs out on its own.
            self.counted = 0.0;
        }
        self.counted = if counts { (self.counted + dt.value()).min(self.preset) } else { 0.0 };
        let up = self.counted >= self.preset - NEAR;
        self.output = match self.kind {
            Kind::OnDelay => input && up,
            Kind::OffDelay => input || (self.output && !up),
            Kind::Pulse => counts && !up,
        };
        self.output
    }

    /// Back to rest, as when its supply goes.
    pub const fn reset(&mut self) {
        (self.counted, self.input, self.output) = (0.0, false, false);
    }
}

#[cfg(test)]
mod tests {
    use kn_units::Seconds;

    use super::{Kind, Timer};

    /// The steps, of ten a second, at which a timer of half a second is on, its input on as `input` says.
    fn on(kind: Kind, input: &[bool]) -> Vec<usize> {
        let mut t = Timer::new(kind, Seconds::new(0.5));
        let out: Vec<bool> = input.iter().map(|&i| t.step(i, Seconds::new(0.1))).collect();
        (0..out.len()).filter(|&k| out[k]).collect()
    }

    /// The standard's three timing diagrams: on for seven steps, off for eight, on for two and off for seven.
    #[test]
    fn timers_keep_the_standards_diagrams() {
        let input: Vec<bool> = [(true, 7), (false, 8), (true, 2), (false, 7)]
            .iter()
            .flat_map(|&(v, n)| std::iter::repeat_n(v, n))
            .collect();
        assert_eq!(on(Kind::OnDelay, &input), [4, 5, 6]);
        let off: Vec<usize> = (0..11).chain(15..21).collect();
        assert_eq!(on(Kind::OffDelay, &input), off);
        let pulses: Vec<usize> = (0..4).chain(15..19).collect();
        assert_eq!(on(Kind::Pulse, &input), pulses);
    }
}
