//! A cab's air conditioning (`docs/catalogue/thermal.md`, `ac_compressor`): its refrigerant's circuit (`kn_refrigeration::Circuit`) with its evaporator in the
//! blower's way ahead of the heater's core, and its condenser in the day's air in front of the radiator.
//!
//! So the air it blows is dry as well as cold, and warmed again by the heater clears a misted screen; the vapour it takes out drips on the road; and
//! frost on its evaporator chokes the blower.

use kn_refrigeration::{Blown, Circuit, CircuitSpec, Reading, Runs};
use kn_units::{Kelvin, Kilograms, KilogramsPerSecond, NewtonMeters, RadiansPerSecond, Seconds, SquareMeters};

use super::AIR;

/// Air's density, kg/m³.
const DENSITY: f64 = AIR / 1_005.0;

/// How a cooler is run.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cooling {
    /// How fast its compressor's pulley turns.
    pub speed: RadiansPerSecond,
    /// The day's air through its condenser, by the machine's own speed and its fan.
    pub draught: KilogramsPerSecond,
}

/// A cab's cooler.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cooler {
    circuit: Circuit,
    hole: SquareMeters,
    dripped: f64,
}

impl Cooler {
    pub(super) fn new(spec: CircuitSpec, at: Kelvin) -> Self {
        Self { circuit: Circuit::new(spec, at), hole: SquareMeters::ZERO, dripped: 0.0 }
    }

    /// What its circuit does.
    #[must_use]
    pub fn reading(&self) -> Reading {
        self.circuit.reading()
    }

    /// The torque its compressor takes at its own pulley.
    #[must_use]
    pub fn torque(&self) -> NewtonMeters {
        self.reading().torque
    }

    /// The water it has dripped under the machine.
    #[must_use]
    pub const fn dripped(&self) -> Kilograms {
        Kilograms::new(self.dripped)
    }

    /// Holes its condenser, or mends it: a stone's hole of `area`.
    pub const fn hole(&mut self, area: SquareMeters) {
        self.hole = area;
    }

    /// `dt` of `flow` m³/s blown through it, as `from`, its temperature and vapour, on a day at `outside`; how much comes out, and how.
    pub(super) fn blow(
        &mut self,
        run: Option<Cooling>,
        flow: f64,
        from: (Kelvin, f64),
        outside: Kelvin,
        dt: Seconds,
    ) -> (f64, Kelvin, f64) {
        let set = run.unwrap_or(Cooling { speed: RadiansPerSecond::ZERO, draught: KilogramsPerSecond::new(0.02) });
        let (at, damp) = from;
        let runs = Runs {
            on: run.is_some() && flow > 0.0,
            speed: set.speed,
            inside: Blown { flow: KilogramsPerSecond::new(flow * DENSITY), at, damp },
            outside: Blown { flow: set.draught, at: outside, damp },
        };
        self.circuit.leak(self.hole, dt);
        let out = self.circuit.step(&runs, dt);
        self.dripped += self.circuit.reading().dries.value() * dt.value();
        (out.flow.value() / DENSITY, out.at, out.damp)
    }

    pub(super) fn save(&self) -> Result<Vec<u8>, String> {
        let mut bytes = kn_save::to_bytes(self).map_err(|e| format!("saving a cab's cooler: {e}"))?;
        let length = u32::try_from(bytes.len()).map_err(|_| "a cab's cooler is too long to save".to_owned())?;
        bytes.extend_from_slice(&length.to_le_bytes());
        Ok(bytes)
    }

    /// Goes on from the end of `bytes`; what is left of them.
    pub(super) fn load<'a>(&mut self, bytes: &'a [u8]) -> Result<&'a [u8], String> {
        let short = || "loading a cab's cooler: its bytes are cut short".to_owned();
        let (rest, length) = bytes.split_last_chunk::<4>().ok_or_else(short)?;
        let length = usize::try_from(u32::from_le_bytes(*length)).map_err(|e| e.to_string())?;
        let at = rest.len().checked_sub(length).ok_or_else(short)?;
        let (rest, own) = rest.split_at_checked(at).ok_or_else(short)?;
        *self = kn_save::from_bytes(own).map_err(|e| format!("loading a cab's cooler: {e}"))?;
        Ok(rest)
    }
}
