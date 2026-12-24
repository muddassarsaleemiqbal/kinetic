//! One person's light physiology, stepped once a second from what they do and where they are.

use kn_person_body::Build;
use kn_units::{
    Hertz, Joules, Kelvin, Kilograms, MetersPerSecond, MetersPerSecondSquared, Seconds, SquareMeters, Watts,
};

use crate::fatigue::{Capacity, Effects, Reserve, breathing};
use crate::metabolic::{Posture, Surface, locomotion, total};
use crate::thermal::{Clothing, Medium, Surroundings, TwoNode, VAPOUR, Wet, body_area};
use crate::vibration::{RideMeter, SeatAcceleration};

/// Breath shows as mist in air colder than this, °C (`person-physiology-camera.md` §1.2).
const MIST_BELOW: f64 = 6.0;
/// The longest a time skip warms or cools the body for: an hour brings it to its shelter's balance.
const SKIP_SETTLE: f64 = 3_600.0;

/// What the person did over the last second.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Activity {
    /// Seated or on the feet.
    pub posture: Posture,
    /// Resting: seated, or standing idle. Only then does W′ refill quickly (§1.1).
    pub resting: bool,
    /// The speed over the ground.
    pub speed: MetersPerSecond,
    /// The ground's grade along the way, rise over run.
    pub grade: f64,
    /// The ground walked on.
    pub surface: Surface,
    /// What is carried.
    pub load: Kilograms,
    /// The arms' mechanical power, `Σ |τ q̇|` over their joints.
    pub mechanical: Watts,
    /// The holding power of the joints' static torques, [`crate::metabolic::isometric`].
    pub holding: Watts,
}

impl Activity {
    /// Sitting still.
    pub const SEATED: Self = Self {
        posture: Posture::Seated,
        resting: true,
        speed: MetersPerSecond::new(0.0),
        grade: 0.0,
        surface: Surface::Paved,
        load: Kilograms::new(0.0),
        mechanical: Watts::new(0.0),
        holding: Watts::new(0.0),
    };
    /// Standing still.
    pub const STANDING: Self = Self { posture: Posture::Standing, ..Self::SEATED };

    /// Moving at `speed` on the flat, not resting.
    #[must_use]
    pub fn moving(speed: MetersPerSecond) -> Self {
        Self { speed, resting: false, ..Self::STANDING }
    }
}

/// What physiology shows: the plain game's cues and the engineering view's numbers (§1.4).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Readout {
    /// The whole metabolic rate, shivering included.
    pub metabolic: Watts,
    /// The anaerobic reserve left.
    pub reserve: Joules,
    /// The exertion, 0 rested to 1 spent.
    pub exertion: f64,
    /// What fatigue does to the body.
    pub effects: Effects,
    /// The breathing rate.
    pub breathing: Hertz,
    /// The core's temperature.
    pub core: Kelvin,
    /// The skin's mean temperature.
    pub skin: Kelvin,
    /// The cold cue: the skin below 30 °C.
    pub cold: bool,
    /// Breath shows as mist.
    pub mist: bool,
    /// The seat's running weighted acceleration, ISO 2631-1's comfort value.
    pub ride: MetersPerSecondSquared,
    /// How soaked the clothes are, 0 to 1.
    pub wetness: f64,
}

/// One person's physiology: the reserve, the two-node body, the clothes and the seat's vibration meter. No hunger,
/// no thirst (`PLAN.md` §12.3).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Physio {
    mass: Kilograms,
    area: SquareMeters,
    capacity: Capacity,
    reserve: Reserve,
    body: TwoNode,
    clothing: Clothing,
    wet: Wet,
    metabolic: Watts,
    mist: bool,
    ride: RideMeter,
}

impl Physio {
    /// A rested, neutral person of `build` in workwear, with the reference capacity.
    #[must_use]
    pub fn new(build: Build) -> Self {
        Self {
            mass: build.mass(),
            area: body_area(build.mass(), build.stature()),
            capacity: Capacity::REFERENCE,
            reserve: Reserve::full(Capacity::REFERENCE),
            body: TwoNode::neutral(),
            clothing: Clothing::WORKWEAR,
            wet: Wet::DRY,
            metabolic: Posture::Standing.basal(),
            mist: false,
            ride: RideMeter::new(),
        }
    }

    /// The clothing worn.
    #[must_use]
    pub fn clothing(&self) -> Clothing {
        self.clothing
    }

    /// Changes the clothing (winter gear on, soaked by a wade, dried indoors).
    pub fn wear(&mut self, clothing: Clothing) {
        self.clothing = clothing;
    }

    /// The rain or the water the person is in from now on.
    pub fn wet(&mut self, wet: Wet) {
        self.wet = wet;
    }

    /// The two-node body.
    #[must_use]
    pub fn body(&self) -> &TwoNode {
        &self.body
    }

    /// Takes one 240 Hz sample of the seat's acceleration, while seated.
    pub fn sample_seat(&mut self, a: SeatAcceleration) {
        self.ride.sample(a);
    }

    /// Advances over `dt` (the design steps once a second): the metabolic rate from `activity` with shivering, the
    /// reserve against critical power cut by the heat of `around` ([`Surroundings::wbgt`]), and the body in it.
    pub fn step(&mut self, activity: &Activity, around: &Surroundings, dt: Seconds) -> Readout {
        let terrain = activity.surface.factor();
        let moving = locomotion(self.mass, activity.load, activity.speed, activity.grade, terrain);
        let moving = if activity.posture == Posture::Seated { Watts::new(0.0) } else { moving };
        let work = total(activity.posture, moving, activity.mechanical, activity.holding);
        let (body, wet) = ((self.area, self.mass), self.wet);
        let exchange = self.body.step_wet(body, (work, activity.mechanical), (around, &wet), self.clothing, dt);
        let dried = Kilograms::new(exchange.drying.value() * dt.value() / VAPOUR);
        self.clothing.soak(&wet, self.area, (around.air_speed, dried), dt.value());
        self.metabolic = work + exchange.shivering;
        let capacity = self.capacity.in_heat(around.wbgt());
        self.reserve.step(capacity, self.metabolic, activity.resting, dt);
        self.mist = around.medium == Medium::Air && around.temperature.to_celsius() < MIST_BELOW;
        self.readout()
    }

    /// What physiology shows now.
    #[must_use]
    pub fn readout(&self) -> Readout {
        let exertion = self.reserve.exertion(self.capacity);
        Readout {
            metabolic: self.metabolic,
            reserve: self.reserve.remaining(),
            exertion,
            effects: Effects::of(exertion),
            breathing: breathing(self.metabolic),
            core: self.body.core(),
            skin: self.body.skin(),
            cold: self.body.cold(),
            mist: self.mist,
            ride: self.ride.comfort(),
            wetness: self.clothing.wetness,
        }
    }

    /// A time skip of `dt` spent resting in `shelter` (sleep, a skipped evening; `PLAN.md` §12.3): the reserve
    /// refilled, the clothes dried if the shelter is indoors (`indoors`), and the body brought towards the
    /// shelter's balance, at most an hour of it simulated.
    pub fn skip(&mut self, dt: Seconds, shelter: &Surroundings, indoors: bool) {
        self.reserve.refill(self.capacity);
        if indoors {
            self.clothing.wetness = 0.0;
        }
        let settle = Seconds::new(dt.value().clamp(0.0, SKIP_SETTLE));
        let rest = Posture::Seated.basal();
        self.body.step((self.area, self.mass), rest, Watts::new(0.0), shelter, self.clothing, settle);
        self.metabolic = rest;
        self.mist = shelter.medium == Medium::Air && shelter.temperature.to_celsius() < MIST_BELOW;
    }
}

#[cfg(test)]
mod tests;
