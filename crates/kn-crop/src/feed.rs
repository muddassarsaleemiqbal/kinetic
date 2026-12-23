//! From the swath into the chamber: a pick-up's tines, and a rotor that drags the crop on over its floor (`docs/decisions.md` §987).

use kn_units::RadiansPerSecond;
use kn_units::{Kilograms, KilogramsPerCubicMeter, KilogramsPerSecond, Meters, MetersPerSecond, NewtonMeters, Seconds};

use crate::Crop;

/// A reel of spring tines that combs the swath up off the stubble.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pickup {
    /// How far its tines' tips run over the ground, as its gauge wheels are set; under it where that is negative.
    pub height: Meters,
    /// How fast its tines go.
    pub tines: MetersPerSecond,
}

impl Pickup {
    /// How far the stubble holds a swath off the ground: mown at some 7 cm, the swath's weight lays the lowest of it a little under that (an estimate).
    pub const STUBBLE: f64 = 0.05;

    /// The share it lifts of a swath `thick` high, driven over it at `speed`: what lies under its tines stays, and driven faster than they comb it pushes the rest ahead of it.
    #[must_use]
    pub fn lifts(&self, thick: Meters, speed: MetersPerSecond) -> f64 {
        let under = ((self.height.value() - Self::STUBBLE) / thick.value().max(1e-3)).clamp(0.0, 1.0);
        let keeps_up = (self.tines.value() / speed.value().max(1e-3)).min(1.0);
        (1.0 - under) * keeps_up
    }

    /// Whether its tines comb the soil, which breaks them.
    #[must_use]
    pub fn digs(&self) -> bool {
        self.height.value() < 0.0
    }
}

/// The channel between a feed rotor and the floor under it, and the crop in it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Channel {
    /// Its width and length, and how far the floor stands from the rotor's core.
    pub size: [Meters; 3],
    /// The rotor's radius to its stars' tips.
    pub radius: Meters,
    /// How far the floor has dropped.
    pub dropped: Meters,
    /// The crop in it.
    pub holds: Kilograms,
}

impl Channel {
    /// A baler's: 1.2 m wide and 0.5 m long over a 0.1 m gap, under a rotor of 0.5 m (makers' drawings for the class).
    pub const BALER: Self = Self {
        size: [Meters::new(1.2), Meters::new(0.5), Meters::new(0.1)],
        radius: Meters::new(0.25),
        dropped: Meters::new(0.0),
        holds: Kilograms::new(0.0),
    };

    /// How dense the crop in it lies.
    #[must_use]
    pub fn density(&self) -> KilogramsPerCubicMeter {
        let [wide, long, gap] = self.size.map(Meters::value);
        KilogramsPerCubicMeter::new(self.holds.value() / (wide * long * (gap + self.dropped.value())).max(1e-9))
    }

    /// What the rotor takes to drag the crop through: the push of `crop` pressed into the channel, on the floor and on the core alike, times its friction.
    #[must_use]
    pub fn drags(&self, crop: &Crop) -> NewtonMeters {
        let [wide, long, _] = self.size.map(Meters::value);
        let push = crop.pressure(self.density()).value() * wide * long;
        NewtonMeters::new(2.0 * crop.friction * push * self.radius.value())
    }

    /// A step of `dt`: takes `comes` in and gives what the rotor, turning at `omega`, drags out of its far end.
    pub fn step(&mut self, comes: KilogramsPerSecond, omega: RadiansPerSecond, dt: Seconds) -> Kilograms {
        let [_, long, _] = self.size.map(Meters::value);
        let share = (omega.value().max(0.0) * self.radius.value() * dt.value() / long.max(1e-9)).min(1.0);
        let goes = self.holds.value() * share;
        self.holds = Kilograms::new(self.holds.value() - goes + comes.value().max(0.0) * dt.value());
        Kilograms::new(goes)
    }
}
