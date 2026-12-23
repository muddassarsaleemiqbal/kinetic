//! The devices of the soft starter and of the VFD on their heat sinks ([`HeatSink`]), and the fan that blows through the fins.
//!
//! A soft starter's thyristors carry the motor's current only until its bypass closes, so its sink is small. When dust keeps the bypass open too, they carry the motor for good and
//! trip it within minutes.
//! A drive's transistors carry it always: with its fins full of dust it lets the motor have less.

use kn_electric_machine::drive::heatsink::{HeatSink, HeatSinkSpec};
use kn_units::{JoulesPerKelvin, Kelvin, Seconds, Watts, WattsPerKelvin};

use super::{AIR, DT, MotorStart, Rated, Wiring};

/// The soft starter's and the drive's: from the devices to the sink and from that to the air, W/K, what each holds, J/K, and the devices' temperatures at which they
/// hold back and let go, °C (estimates of a 15 kW set's; thyristors are made for 125 °C, transistors for 150 or more).
const SOFT: ([f64; 2], [f64; 2], [f64; 2]) = ([7.5, 4.0], [6.0, 600.0], [115.0, 125.0]);
const DRIVE: ([f64; 2], [f64; 2], [f64; 2]) = ([12.0, 15.0], [6.0, 3_000.0], [125.0, 150.0]);
/// What is left of the cooling with the fins full of dust.
const CLOGGED: f64 = 0.12;
/// The share of its motor's rated power that a drive's devices lose at its rated current, half of it going as the current and half as its square.
const LOSES: f64 = 0.03;

/// The heat sink of `wiring`, if it has one.
pub(super) fn sink(wiring: &Wiring) -> Option<HeatSink> {
    let ([over, out], [chips, mass], [begins, stops]) = match wiring {
        Wiring::Soft(_) => SOFT,
        Wiring::Drive(_) => DRIVE,
        Wiring::Direct | Wiring::StarDelta { .. } => return None,
    };
    let spec = HeatSinkSpec {
        chips: (WattsPerKelvin::new(over), JoulesPerKelvin::new(chips)),
        sink: (WattsPerKelvin::new(out), JoulesPerKelvin::new(mass)),
        holds: [Kelvin::from_celsius(begins)?, Kelvin::from_celsius(stops)?],
    };
    Some(HeatSink::new(spec, Kelvin::from_celsius(AIR)?))
}

/// What a drive's devices lose on `amps` to the motor `rated`, W.
pub(super) fn lost(rated: &Rated, amps: f64) -> f64 {
    let i = amps / rated.amps;
    let shaft = rated.torque * rated.rpm() * core::f64::consts::PI / 30.0;
    0.5 * LOSES * shaft * i * (1.0 + i)
}

impl MotorStart {
    /// Fills its starter with dust, the fins of its heat sink and the contacts of its bypass, or blows them out; `None` if it has none.
    pub fn clog(&mut self) -> Option<bool> {
        let s = self.sink.as_mut()?;
        let clogs = s.cooled >= 1.0;
        s.cooled = if clogs { CLOGGED } else { 1.0 };
        if let Wiring::Soft(s) = &self.wiring
            && let Some(s) = self.net.get_mut(*s)
        {
            s.bypass_dead = clogs;
        }
        Some(clogs)
    }

    /// Heats its starter's devices by the step just taken, and has the drive hold back by them. Whether they trip it.
    pub(super) fn heat_devices(&mut self) -> bool {
        let Some(sink) = &mut self.sink else { return false };
        let loss = match &self.wiring {
            Wiring::Soft(s) => self.net.get(*s).map_or(0.0, |s| s.loss().value()),
            Wiring::Drive(_) if self.from.is_some() => lost(&self.rated, self.reading.amps),
            _ => 0.0,
        };
        let air = Kelvin::from_celsius(AIR).unwrap_or(Kelvin::STANDARD_AMBIENT);
        sink.step(Watts::new(loss), air, Seconds::new(DT));
        if let Wiring::Drive(d) = &mut self.wiring {
            d.limit.allow(sink.allows());
        }
        self.reading.devices = Some((sink.chips().to_celsius(), sink.sink().to_celsius()));
        sink.tripped()
    }
}
