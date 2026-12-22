//! Bench 3's two motors of one size.

use core::f64::consts::PI;

use kn_electric_machine::thermal::{InsulationClass, Losses, MachineHeat};
use kn_net::ac::{MotorCircuit, MotorPlate};
use kn_units::{Hertz, Kelvin, Ohms, RadiansPerSecond, Volts, Watts};

use crate::machines::specs::{OMEGA_50, ac04, ac04_heat};

/// Which motor the bench starts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Model {
    /// AC-04's textbook circuit, one cage with a high resistance.
    Textbook,
    /// A catalogue's 15 kW motor of class IE3, found from its plate: two cages.
    Catalogue,
}

impl Model {
    /// Both, in the bench's order.
    pub const ALL: [Self; 2] = [Self::Textbook, Self::Catalogue];

    /// Its name on a panel.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Textbook => "a textbook's motor",
            Self::Catalogue => "a catalogue's motor",
        }
    }
}

/// What the bench is built round a motor from.
#[derive(Clone, Debug)]
pub(super) struct Rated {
    /// Its star-equivalent circuit.
    pub(super) circuit: MotorCircuit,
    /// Its full-load current, A, slip, and torque with its bearings' and fan's, N·m.
    pub(super) amps: f64,
    pub(super) slip: f64,
    pub(super) torque: f64,
    /// Its rotor's inertia with the bench's fan, kg·m².
    pub(super) inertia: f64,
    /// Its heat, from the air's temperature.
    pub(super) heat: MachineHeat,
}

/// The bench's fan's own inertia, kg·m²: what AC-04's rotor (0.099, as an IE2 motor of 15 kW has) leaves of 0.12.
const FAN: f64 = 0.021;

/// The catalogue's 15 kW motor of four poles: M3BP 160MLB 4 of class IE3 at 400 V and 50 Hz (ABB, *Low voltage process
/// performance motors*, April 2016), and its rotor's inertia, kg·m².
fn catalogue() -> (MotorPlate, f64) {
    let plate = MotorPlate {
        power: Watts::new(15e3),
        volts: Volts::new(400.0),
        frequency: Hertz::new(50.0),
        speed: RadiansPerSecond::from_rpm(1477.0),
        efficiency: 0.921,
        power_factor: 0.82,
        start_current: 8.2,
        start_torque: 3.0,
        peak_torque: 3.7,
    };
    (plate, 0.135)
}

impl Rated {
    /// `model` in air at `ambient`; `None` if no circuit fits its plate.
    pub(super) fn new(model: Model, ambient: Kelvin) -> Option<Self> {
        if model == Model::Textbook {
            return Some(Self {
                circuit: ac04(),
                amps: 22.05,
                slip: 0.028,
                torque: 82.367,
                inertia: 0.12,
                heat: ac04_heat(ambient),
            });
        }
        let (plate, rotor) = catalogue();
        // A plate's figures are those of a motor warm from its full load: class B's rise less its margin over the air.
        let motor = plate.fit(Kelvin::from_celsius(90.0)?)?;
        let [copper, cage, core] = motor.losses;
        let rated = Losses { copper, core, rotor: cage };
        let classes = (InsulationClass::F, InsulationClass::B);
        Some(Self {
            circuit: motor.circuit,
            amps: plate.current().value(),
            slip: 1.0 - plate.speed.value() / (0.5 * OMEGA_50),
            torque: plate.power.value() / plate.speed.value() + motor.drag.value(),
            inertia: rotor + FAN,
            // As heavy as AC-04's (`ac04_heat`): one size of frame.
            heat: MachineHeat::enclosed(19_360.0 / 12_565.2, (&rated, plate.speed), classes, ambient),
        })
    }

    /// The fan's torque against its shaft, which meets the motor at its full load.
    pub(super) fn fan(&self, omega: f64) -> f64 {
        let full = (1.0 - self.slip) * OMEGA_50 / 2.0;
        self.torque * (omega / full) * (omega / full).abs()
    }

    /// What a winding burnt through half-way along leaves between its line and the frame.
    pub(super) fn burnt(&self) -> Ohms {
        Ohms::new(0.5 * self.circuit.r1.value())
    }

    /// Its speed at full load, rpm.
    pub(super) fn rpm(&self) -> f64 {
        (1.0 - self.slip) * OMEGA_50 / 2.0 * 30.0 / PI
    }
}
