//! What an inverter's or a soft starter's devices do with their own heat (`machines-electric.md` §3.2, §5.2).
//!
//! Two lumps in a row (Mohan, Undeland and Robbins, *Power Electronics*, 3rd ed., ch. 29): the chips, which hold next to nothing and stand over their heat
//! sink by `P R` within tenths of a second; and the sink, which takes minutes and gives its heat to the air or the coolant. Silicon is good to some 175 °C: its
//! controller begins to let go of current at the first of two temperatures and has let go of it all, and trips, at the second. The chips' temperature is
//! solved exactly over a step in which their loss is steady.

use kn_units::{JoulesPerKelvin, Kelvin, Seconds, Watts, WattsPerKelvin};

/// A power stage's thermal make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HeatSinkSpec {
    /// From the chips to the sink, all of them together, and what the chips hold.
    pub chips: (WattsPerKelvin, JoulesPerKelvin),
    /// From the sink to what cools it, and what the sink holds.
    pub sink: (WattsPerKelvin, JoulesPerKelvin),
    /// The chips' temperatures at which it begins to hold back and at which it stops.
    pub holds: [Kelvin; 2],
}

/// A power stage's devices on their heat sink.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HeatSink {
    spec: HeatSinkSpec,
    chips: f64,
    sink: f64,
    /// How well it is cooled: 1 as made, less with its fins full of dust or its fan stopped.
    pub cooled: f64,
    tripped: bool,
}

impl HeatSink {
    /// One of `spec`, all at `at`.
    #[must_use]
    pub const fn new(spec: HeatSinkSpec, at: Kelvin) -> Self {
        Self { spec, chips: at.value(), sink: at.value(), cooled: 1.0, tripped: false }
    }

    /// Steps it over `dt` with its devices losing `loss`, cooled by something at `coolant`.
    pub fn step(&mut self, loss: Watts, coolant: Kelvin, dt: Seconds) {
        let ((over, chip), (out, mass)) = (self.spec.chips, self.spec.sink);
        let (over, chip) = (over.value().max(1e-9), chip.value().max(1e-9));
        let settles = self.sink + loss.value() / over;
        let kept = kn_math::det::exp(-over / chip * dt.value());
        let before = self.chips;
        self.chips = settles + (before - settles) * kept;
        let into = loss.value() * dt.value() - chip * (self.chips - before);
        let out = out.value() * self.cooled.max(0.0) * dt.value();
        self.sink = (mass.value() * self.sink + into + out * coolant.value()) / (mass.value() + out);
        let [_, stops] = self.spec.holds;
        self.tripped |= self.chips >= stops.value();
    }

    /// The share of its current its controller allows it.
    #[must_use]
    pub fn allows(&self) -> f64 {
        let [begins, stops] = self.spec.holds.map(Kelvin::value);
        if self.tripped { 0.0 } else { ((stops - self.chips) / (stops - begins).max(1e-9)).clamp(0.0, 1.0) }
    }

    /// Whether it has tripped on its chips' heat.
    #[must_use]
    pub const fn tripped(&self) -> bool {
        self.tripped
    }

    /// Lets it start again, if its chips have cooled to where it would not hold back; and says whether it may.
    pub fn reset(&mut self) -> bool {
        self.tripped &= self.chips >= self.spec.holds[0].value();
        !self.tripped
    }

    /// Its chips' temperature.
    #[must_use]
    pub fn chips(&self) -> Kelvin {
        Kelvin::new(self.chips).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// Its sink's.
    #[must_use]
    pub fn sink(&self) -> Kelvin {
        Kelvin::new(self.sink).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 2 kW through 60 W/K and 40 W/K from 65 °C coolant: 148.3 °C, by hand; the chips' share, 33.3 K, is there within a second and the rest takes minutes. It
    /// holds back from 125 °C, and what it is let have settles between.
    #[test]
    fn chips_lead_their_sink_and_hold_back() {
        let c = |t: f64| Kelvin::from_celsius(t).unwrap();
        let spec = HeatSinkSpec {
            chips: (WattsPerKelvin::new(60.0), JoulesPerKelvin::new(12.0)),
            sink: (WattsPerKelvin::new(40.0), JoulesPerKelvin::new(4_000.0)),
            holds: [c(125.0), c(150.0)],
        };
        let mut h = HeatSink::new(spec, c(65.0));
        let dt = Seconds::new(1.0 / 240.0);
        let run = |h: &mut HeatSink, loss: f64, seconds: u32| {
            for _ in 0..240 * seconds {
                h.step(Watts::new(loss), c(65.0), dt);
            }
            (h.chips().to_celsius(), h.sink().to_celsius())
        };
        let (chips, sink) = run(&mut h, 2_000.0, 2);
        assert!((chips - sink - 2_000.0 / 60.0).abs() < 0.2 && sink < 66.1, "{chips} {sink}");
        let (chips, sink) = run(&mut h, 2_000.0, 1_200);
        assert!((sink - 115.0).abs() < 0.1 && (chips - 148.33).abs() < 0.1, "{chips} {sink}");
        assert!((h.allows() - (150.0 - chips) / 25.0).abs() < 1e-9 && !h.tripped());
        run(&mut h, 2_400.0, 1_200);
        assert!(h.tripped() && h.allows() == 0.0 && !h.reset());
        run(&mut h, 0.0, 600);
        assert!(h.reset() && h.allows() == 1.0);
    }
}
