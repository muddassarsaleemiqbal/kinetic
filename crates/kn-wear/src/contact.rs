//! Switching contacts in relays, contactors and switches: arc erosion and welding (`damage-wear-wear-faults.md` §2.9).
//!
//! Holm (*Electric Contacts*, 4th ed., 1967) gives the material an arc removes as growing with the switched current to
//! about the 1.6th power, Δm ∝ I^1.6 t_arc. Normalised to the device's electrical endurance, N_e operations at its
//! rated current on a resistive load (IEC 60947-4-1, IEC 61810-1), each operation at current I spends
//! (I / I_r)^1.6 / N_e of the contact life, three times that on an inductive load, whose stored energy keeps the
//! arc burning longer. The contact resistance rises linearly with the life spent, from 5 mΩ new to 100 mΩ worn out.
//! Closing into more than the device's making capacity welds the contacts shut.

use kn_math::det;
use kn_units::{Amps, Ohms};

/// Holm's exponent on the switched current.
const HOLM: f64 = 1.6;

/// How much longer an inductive load's arc burns.
const INDUCTIVE: f64 = 3.0;

/// What a contact switches.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Load {
    /// Lamps, heaters: the arc dies with the current.
    Resistive,
    /// Coils, motors, solenoids: stored energy feeds the arc.
    Inductive,
}

/// One set of switching contacts.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Contact {
    /// The rated current.
    pub rating: Amps,
    /// The electrical endurance at the rated current on a resistive load, in operations.
    pub endurance: f64,
    /// The current above which closing welds the contacts.
    pub making: Amps,
    /// The contact resistance when new.
    pub new: Ohms,
    /// The contact resistance worn out.
    pub worn: Ohms,
    /// The share of the contact life spent.
    eroded: f64,
    /// Whether the contacts have welded shut.
    welded: bool,
}

impl Contact {
    /// An automotive-style relay: 100,000 operations at its rating, making capacity four times its rating.
    #[must_use]
    pub const fn relay(rating: Amps) -> Self {
        Self {
            rating,
            endurance: 1e5,
            making: Amps::new(4.0 * rating.value()),
            new: Ohms::new(5e-3),
            worn: Ohms::new(0.1),
            eroded: 0.0,
            welded: false,
        }
    }

    /// The share of the contact life one operation at this current spends.
    #[must_use]
    pub fn erosion(&self, current: Amps, load: Load) -> f64 {
        let factor = match load {
            Load::Resistive => 1.0,
            Load::Inductive => INDUCTIVE,
        };
        let share = current.value().abs() / self.rating.value().max(1e-9);
        factor * det::pow(share, HOLM) / self.endurance.max(1.0)
    }

    /// Closes onto this current: over the making capacity the contacts weld. Gives whether they welded now.
    pub fn close(&mut self, current: Amps, load: Load) -> bool {
        self.eroded += self.erosion(current, load);
        let now = !self.welded && current.value().abs() > self.making.value();
        self.welded |= now;
        now
    }

    /// Opens under this current.
    pub fn open(&mut self, current: Amps, load: Load) {
        self.eroded += self.erosion(current, load);
    }

    /// The share of the contact life spent.
    #[must_use]
    pub const fn eroded(&self) -> f64 {
        self.eroded
    }

    /// Whether the contacts have welded shut.
    #[must_use]
    pub const fn welded(&self) -> bool {
        self.welded
    }

    /// The closed contact resistance now.
    #[must_use]
    pub fn resistance(&self) -> Ohms {
        let spent = self.eroded.clamp(0.0, 1.0);
        Ohms::new(self.new.value() + (self.worn.value() - self.new.value()) * spent)
    }
}
