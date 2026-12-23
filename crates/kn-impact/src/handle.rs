//! A door's pull handle and what keeps the door out while it shuts (`damage-wear-impacts.md` §6;
//! `person-motion-interaction.md` §2.2, `handle_lock`).
//!
//! - **The handle** is a bar on a pivot with a spring that puts it back. Turned far enough its rod lifts the latch's pawl off
//!   the claw and the door is free; locked, it turns and lifts nothing. The spring is preloaded for a crash: the bar's own
//!   mass, thrown outward at 30 g, must not turn it and open the door (FMVSS 206, S5.1.1.4; UN Regulation No. 11), so
//!   `T₀ ≥ m · 30 g · r`. That is why a car's handle takes tens of newtons to start.
//! - **The pawl drags** on the claw it lifts off, in proportion to what the striker carries, so a door that hangs in its latch
//!   takes a harder pull.
//! - **The seals** push a shut door back out. What it takes to hold three cars' doors shut at the latch was measured as 213,
//!   249 and 256 N, their weatherstrips' and the latch's and its buffers' together (*PLOS One*, 2025,
//!   doi:10.1371/journal.pone.0336802, table 6). The strips' own curves there (table 3, their load 2 mm short of and past the
//!   shut line) fall by a tenth of the shut load a millimetre on average, so the push is gone 10 mm out.

use kn_units::{Kilograms, Meters, MetersPerSecondSquared, NewtonMeters, Newtons, Radians};

/// Standard gravity, m/s².
const G: f64 = 9.806_65;

/// A pull handle.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Handle {
    /// The bar's mass, and how far its centre stands from its pivot.
    pub bar: (Kilograms, Meters),
    /// Where fingers pull, from its pivot.
    pub grip: Meters,
    /// How far it turns before its rod has lifted the pawl clear.
    pub release: Radians,
    /// How far it turns before it meets its stop.
    pub throw: Radians,
    /// Its spring's torque at rest and against its stop.
    pub spring: [NewtonMeters; 2],
    /// The torque the pawl drags on the handle with for each newton on the striker, m.
    pub pawl: Meters,
}

impl Handle {
    /// A car's outside pull handle: a 0.2 kg bar 180 mm long on a pivot at its front end, pulled at 120 mm, 29 mm of travel
    /// there, the pawl clear two thirds of the way. Its spring holds the bar at 35 g, a sixth over the regulation's 30, and
    /// comes to half as much again at the stop. The bar's size and the pawl's drag are estimates: half the striker's load on
    /// a pawl 15 mm from its pivot, at a friction of 0.15.
    pub const CAR: Self = Self {
        bar: (Kilograms::new(0.2), Meters::new(0.08)),
        grip: Meters::new(0.12),
        release: Radians::new(0.16),
        throw: Radians::new(0.24),
        spring: [NewtonMeters::new(0.2 * 0.08 * 35.0 * G), NewtonMeters::new(1.5 * 0.2 * 0.08 * 35.0 * G)],
        pawl: Meters::new(0.5 * 0.15 * 0.015),
    };

    /// The torque that turns it to `turned` with `load` on the striker: past the release the pawl is off the claw.
    #[must_use]
    pub fn torque(&self, turned: Radians, load: Newtons) -> NewtonMeters {
        let share = (turned.value() / self.throw.value()).clamp(0.0, 1.0);
        let [rest, stop] = self.spring;
        rest + (stop - rest) * share + self.drag(turned, load)
    }

    /// The pawl's part of that.
    #[must_use]
    pub fn drag(&self, turned: Radians, load: Newtons) -> NewtonMeters {
        let on = if turned < self.release { self.pawl.value() } else { 0.0 };
        NewtonMeters::new(on * load.value().abs())
    }

    /// Whether it has lifted the pawl.
    #[must_use]
    pub fn lifted(&self, turned: Radians) -> bool {
        turned >= self.release
    }

    /// The door's acceleration away from the bar at which the bar's own mass starts to turn it.
    #[must_use]
    pub fn holds(&self) -> MetersPerSecondSquared {
        let (mass, centre) = self.bar;
        MetersPerSecondSquared::new(self.spring[0].value() / (mass.value() * centre.value()))
    }
}

/// What pushes a shut door out at its latch.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Seal {
    /// The push shut.
    pub push: Newtons,
    /// How far out it has gone.
    pub depth: Meters,
}

impl Seal {
    /// A car's side door's: the three measured ones' mean, gone 10 mm out.
    pub const CAR: Self = Self { push: Newtons::new(239.0), depth: Meters::new(0.010) };
}

#[cfg(test)]
mod tests {
    use kn_units::{Newtons, Radians};

    use super::Handle;

    /// 0.2 kg at 80 mm holds to 35 g on 5.49 N·m, 45.8 N at the fingers. With the seals' 239 N on the striker the pawl adds
    /// 2.2 N; with 9 kN on it, 84 N, until it is lifted.
    #[test]
    fn a_handle_holds_past_thirty_g_and_takes_a_hand_to_pull() {
        let h = Handle::CAR;
        assert!((h.holds().value() / 9.806_65 - 35.0).abs() < 1e-9);
        let pull = |turned: f64, load: f64| h.torque(Radians::new(turned), Newtons::new(load)).value() / h.grip.value();
        assert!((pull(0.0, 0.0) - 45.76).abs() < 0.01, "{}", pull(0.0, 0.0));
        assert!((pull(0.0, 239.0) - 48.0).abs() < 0.05);
        assert!((pull(0.0, 9_000.0) - 130.1).abs() < 0.1);
        assert!((pull(0.24, 9_000.0) - 68.65).abs() < 0.01);
        assert!(!h.lifted(Radians::new(0.15)) && h.lifted(Radians::new(0.17)));
    }
}
