//! The air in a cab and in a shut room, and what it does to whoever breathes it ([`kn_person_physio::breath`]).
//!
//! **The driver** who sits in the pickup at the burning meadow (`damage-wear-impacts.md` §7, bench 5) while the smoke comes
//! over the road, and what that air does to them ([`kn_person_physio::breath`]).
//!
//! The windows are open and the engine idles, so the cab's air follows the air outside with a lag of its own: a parked car
//! with its windows open changes its air some twenty times an hour (an estimate out of the measured ranges for cars at
//! rest). What comes in is the smoke's soot and the carbon monoxide that goes with it: a grass fire gives off about 80 g of
//! carbon monoxide and 10 g of fine particles for each kilogram it burns (Urbanski's emission factors for wildland fuels,
//! 2014, and Andreae & Merlet 2001), so eight times the soot's mass in monoxide; and a kilogram of flaming smoke's soot
//! takes about 7,600 m² of light out of the air it is in (Mulholland & Croarkin's measured specific extinction coefficient,
//! *Fire and Materials* 24, 2000). The driver is not drawn.

use kn_fire::room::{AIR_OXYGEN as FRESH, LIMITING_OXYGEN as OUT_OF_AIR};
use kn_math::det;
use kn_person_physio::breath::{Breath, Breathed, Breathing};
use kn_units::{KilogramsPerCubicMeter, Seconds, Watts};

/// How many times an hour a cab with its windows open changes its air: an estimate.
const CHANGES: f64 = 20.0;
/// The monoxide a grass fire gives for each kilogram of soot, kg.
const MONOXIDE: f64 = 8.0;
/// What a kilogram of soot takes out of the light, m².
const TAKES: f64 = 7_600.0;
/// Carbon monoxide's molar mass, kg/mol, and the moles of gas in a cubic metre of air at 20 °C.
const MOLAR: f64 = 0.028;
const MOLES: f64 = 41.6;
/// What a person sitting at the wheel burns, W.
const SITTING: Watts = Watts::new(100.0);

/// The cab's own air and the driver breathing it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Cab {
    /// The soot in the cab now.
    soot: f64,
    /// The driver.
    lungs: Breathing,
}

impl Cab {
    /// A driver at the wheel in clean air.
    pub(super) fn new() -> Self {
        Self { soot: 0.0, lungs: Breathing::fresh() }
    }

    /// A step of `dt` with `outside` of soot in the air at the cab, which the cab's own air follows as it changes.
    pub(super) fn step(&mut self, outside: KilogramsPerCubicMeter, dt: Seconds) {
        let h = det::max(dt.value(), 0.0);
        let kept = det::exp(-CHANGES * h / 3_600.0);
        self.soot = det::max(outside.value(), 0.0) + (self.soot - det::max(outside.value(), 0.0)) * kept;
        self.lungs.step(self.air(), SITTING, dt);
    }

    /// The air in the cab: its soot's own shade and the monoxide that comes with it, over fresh air.
    pub(super) fn air(&self) -> Breathed {
        let ppm = MONOXIDE * self.soot / MOLAR / MOLES * 1e6;
        Breathed { monoxide: ppm, soot: TAKES * self.soot, ..Breathed::FRESH }
    }

    /// What the air is doing to the driver, and the monoxide they breathe, ppm.
    pub(super) fn read(&self) -> (Breath, f64) {
        (self.lungs.breath(), self.air().monoxide)
    }
}

/// The carbon monoxide a diesel pool fire gives for each kilogram it burns, well ventilated: Tewarson's measured yield
/// (*SFPE Handbook*, ch. 3-4).
const YIELD: f64 = 0.013;
/// How many times that it gives as the room's oxygen falls to where the fire goes out: an estimate out of the measured
/// rise in under-ventilated fires, which is of that order.
const STARVED: f64 = 10.0;
/// Diesel's heat of combustion, J/kg.
const DIESEL: f64 = 44.4e6;
/// What somebody fighting a fire by hand burns, W.
const FIGHTING: Watts = Watts::new(400.0);

/// A shut room's air and whoever is in it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Shut {
    /// The carbon monoxide in it, kg/m³.
    monoxide: f64,
    /// The person in it.
    lungs: Breathing,
}

impl Shut {
    /// Somebody in fresh air.
    pub(super) fn new() -> Self {
        Self { monoxide: 0.0, lungs: Breathing::fresh() }
    }

    /// A step of `dt` in a room of `volume` m³ whose air is `oxygen` and `carbon_dioxide` by volume, with a fire releasing
    /// `heat`: the fire's own monoxide gathers, the more the nearer the air is to putting it out, and it is breathed.
    pub(super) fn step(&mut self, (oxygen, carbon_dioxide): (f64, f64), volume: f64, heat: Watts, dt: Seconds) {
        let h = det::max(dt.value(), 0.0);
        let starved = det::clamp((FRESH - oxygen) / (FRESH - OUT_OF_AIR), 0.0, 1.0);
        let gives = YIELD * (1.0 + STARVED * starved) * det::max(heat.value(), 0.0) / DIESEL;
        self.monoxide += gives * h / det::max(volume, 1e-6);
        self.lungs.step(self.air(oxygen, carbon_dioxide), FIGHTING, dt);
    }

    /// The air as it stands, with the room's own oxygen and carbon dioxide.
    pub(super) fn air(&self, oxygen: f64, carbon_dioxide: f64) -> Breathed {
        Breathed { oxygen, carbon_dioxide, monoxide: self.monoxide / MOLAR / MOLES * 1e6, soot: 0.0 }
    }

    /// What the air is doing to them, and the monoxide, ppm.
    pub(super) fn read(&self, oxygen: f64, carbon_dioxide: f64) -> (Breath, f64) {
        (self.lungs.breath(), self.air(oxygen, carbon_dioxide).monoxide)
    }

    /// How long they have breathed air that puts a person out, s.
    pub(super) fn under(&self) -> Seconds {
        self.lungs.under()
    }
}
