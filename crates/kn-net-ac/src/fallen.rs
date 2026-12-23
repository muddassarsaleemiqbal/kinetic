//! A bare wire that lies on the ground, and what stands round it.
//!
//! It is an earth electrode, and a poor one: half a long cylinder in the ground's surface, `R = ρ / (π L) (ln(2 L / a) − 1)` (Sunde, *Earth Conduction Effects in Transmission Systems*, 1949, for a wire in the surface). What it
//! passes into the soil lifts that all along it, `ρ I / (π L) asinh(L / 2 r)` a distance `r` beside its middle, and a pace towards it takes some of that from one foot to the other. The body and the feet are IEEE Std 80-2013's:
//! 1,000 Ω, and 6 `ρ` for a pair of feet.
//!
//! On dry ground so little goes that no relay which looks at current sees it.

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{Amps, Meters, Ohms, Volts};

/// A body's resistance, Ω, and a pair of feet's on ground of 1 Ω·m.
const BODY: f64 = 1_000.0;
const FEET: f64 = 6.0;

/// A wire on the ground.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Fallen {
    /// How much of it lies there.
    pub length: Meters,
    /// Its radius.
    pub radius: Meters,
    /// The ground's resistivity, Ω·m.
    pub soil: f64,
}

impl Fallen {
    /// Its resistance to the earth far off.
    #[must_use]
    pub fn resistance(&self) -> Ohms {
        let (l, a) = (self.length.value().max(1e-3), self.radius.value().max(1e-4));
        Ohms::new(self.soil / (PI * l) * (det::ln(2.0 * l / a) - 1.0).max(0.5))
    }

    /// What the ground stands at `away` beside its middle, with `current` going into it.
    #[must_use]
    pub fn stands(&self, current: Amps, away: Meters) -> Volts {
        let l = self.length.value().max(1e-3);
        let share = 0.5 * l / away.value().abs().max(self.radius.value());
        // asinh.
        let along = det::ln(share + det::sqrt(share * share + 1.0));
        Volts::new(self.soil * current.value() / (PI * l) * along)
    }

    /// What goes up one leg and down the other of somebody whose nearer foot is `away` and whose other is a `pace` farther: the voltage between their feet, and the current.
    #[must_use]
    pub fn step(&self, current: Amps, (away, pace): (Meters, Meters)) -> (Volts, Amps) {
        let across = self.stands(current, away) - self.stands(current, away + pace);
        (across, Amps::new(across.value() / (BODY + FEET * self.soil)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 40 m of 9 mm wire by hand: on wet loam of 100 Ω·m `0.796 · (ln 17 778 − 1)` = 6.99 Ω, so 11 kV's 6,350 V drives some hundreds of amperes; on dry asphalt of 10⁶ Ω·m seventy thousand ohms and a tenth of an ampere. With 500 A
    /// in the loam a pace from 2 m to 3 m off takes `398 · (asinh 10 − asinh 6.667)` = 160 V, and one of 0.1 m a tenth or so of it.
    #[test]
    fn a_wire_on_the_ground_is_a_poor_electrode() {
        let on = |soil: f64| Fallen { length: Meters::new(40.0), radius: Meters::new(4.5e-3), soil };
        let wet = on(100.0);
        println!("{} Ω, {} Ω", wet.resistance().value(), on(1e6).resistance().value());
        assert!((wet.resistance().value() - 6.99).abs() < 0.02);
        assert!((5e4..1e5).contains(&on(1e6).resistance().value()));
        let step = |pace: f64| wet.step(Amps::new(500.0), (Meters::new(2.0), Meters::new(pace)));
        println!("{:?}, {:?}", step(1.0), step(0.1));
        assert!((step(1.0).0.value() / 160.0 - 1.0).abs() < 0.01 && (step(1.0).1.value() - 0.100).abs() < 0.002);
        assert!(step(0.1).0.value() < 0.14 * step(1.0).0.value());
        // Close beside it the ground stands nearly as high as the wire.
        let wire = 500.0 * wet.resistance().value();
        assert!((wet.stands(Amps::new(500.0), wet.radius).value() / wire - 1.0).abs() < 0.05);
    }
}
