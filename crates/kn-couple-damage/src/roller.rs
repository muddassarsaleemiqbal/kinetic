//! A hinge's rolling bearing worn out (`damage-wear-wear-faults.md` §2.4): the load the world puts on the hinge and the
//! way it turns spend its [`Bearing`]'s life by ISO 281, and what that life is worth is the hinge's own dry friction
//! ([`World::set_joint_friction`]).
//!
//! **Its drag** is `½ μ P d` (SKF, *Rolling bearings*, PUB BU/P1 17000, "Estimating the frictional moment": μ = 0.0015 for a
//! deep-groove ball bearing in good order), up to ten times that as its film thins and metal meets metal (an estimate). Its
//! raceways spalling, from 80 % of its life on, it drags half as much again to three times; and at the end it seizes: its
//! rings are one, and the hinge turns only where what drives it slips a ring on its seat.
//!
//! **Its heat.** What it drags it warms by, and it gives off 320 W for each square metre of its rings' seats and each kelvin
//! over what is round it, ISO 15312's reference flow (16 kW/m² at 50 K). Its film thins as it warms, as a VG 100 oil
//! does, a third for each 11 K or so, and it drags more. A bearing with a sound film settles; a dry or a spalled one under load can run
//! away, and past 180 °C, where its grease is coke and its inner ring has grown into its balls, it seizes long
//! before its life is spent.
//!
//! **Its play.** From its first spall its rings are loose on their balls, by [`Bearing::play`] side to side, and the hinge
//! is a pin with that much play ([`World::set_joint_clearance`]): what it carries drops into it, and knocks across it where
//! the load turns over. A hinge that a drive, a stop or a spring holds has none the world can give it, and stays a hinge.

use kn_math::det;
use kn_physics::{JointFriction, JointId, JointMotion, World};
use kn_units::{Kelvin, Meters, NewtonMeters, Newtons, Watts};
use kn_wear::{Bearing, BearingStage};

/// The coefficient of friction of a rolling bearing with a full film, on its bore's radius, and how many times that it is with
/// none.
const ROLLING: f64 = 0.0015;
const DRY: f64 = 10.0;
/// How fast metal parts as the film ratio κ grows: all but whole at 1.
const PARTS: f64 = 4.0;
/// How many times that a bearing drags with its first spall, and with its last.
const SPALLED: [f64; 2] = [1.5, 3.0];
/// The share of its life its raceways start to spall at.
const SPALLING: f64 = 0.8;
/// The temperature its film ratio is given at, 70 °C, and the rise that thins it e-fold: 100 mm²/s at 40 °C, 11 at 100.
const WARM: f64 = 343.15;
const THINS: f64 = 27.0;
/// The heat its seats pass on, W/(m² K) (ISO 15312:2018's reference), and the temperature it seizes at.
const SEATS: f64 = 320.0;
const HOTTEST: f64 = 453.15;
/// A bearing's outside and its width over its bore (the 62 series' about its middle sizes), and the share of the ring between
/// that is steel.
const SHAPE: [f64; 2] = [1.9, 0.4];
const STEEL: f64 = 0.6;
/// Steel's heat capacity a cubic metre, J/(m³ K).
const HEAT: f64 = 7_850.0 * 465.0;
/// The change in its friction, as a share, and in its play, that its joint is told of.
const TOLD: f64 = 0.02;
const LOOSER: f64 = 0.05;

/// A hinge's rolling bearing.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WornBearing {
    /// The hinge it is.
    pub joint: JointId,
    /// The bearing and what is left of it.
    pub bearing: Bearing,
    /// Its bore.
    pub bore: Meters,
    /// The torque a ring turns on its seat at: what a seized one still passes.
    pub seat: NewtonMeters,
    /// Its lubricant's viscosity at 70 °C over the least it needs, κ: 1 or more in good order, 0.1 dry.
    pub viscosity: f64,
    /// ISO 281's contamination factor, `e_c`: 0.6 for filtered oil, 0.05 for a torn seal.
    pub cleanness: f64,
    /// What is round it.
    pub ambient: Kelvin,
    /// How much warmer than that it is, K.
    warmer: f64,
    /// The friction its joint has been given, N·m.
    told: f64,
    /// The play its joint has been asked to have, m, side to side.
    #[serde(default)]
    play: f64,
}

impl WornBearing {
    /// The bearing of the hinge `joint`: new or part worn, its bore, and the torque its seat holds; well oiled and clean.
    #[must_use]
    pub const fn new(joint: JointId, bearing: Bearing, bore: Meters, seat: NewtonMeters) -> Self {
        Self {
            joint,
            bearing,
            bore,
            seat,
            viscosity: 1.0,
            cleanness: 0.6,
            ambient: Kelvin::STANDARD_AMBIENT,
            warmer: 0.0,
            told: 0.0,
            play: 0.0,
        }
    }

    /// How hot it is.
    #[must_use]
    pub fn temperature(&self) -> Kelvin {
        Kelvin::new(self.ambient.value() + self.warmer).unwrap_or(self.ambient)
    }

    /// Its film ratio κ as hot as it is.
    #[must_use]
    pub fn film(&self) -> f64 {
        self.viscosity * det::exp((WARM - self.ambient.value() - self.warmer) / THINS)
    }

    /// Its drag under an equivalent load of `load`, N·m.
    fn drag(&self, load: f64) -> f64 {
        let metal = det::exp(-PARTS * self.film());
        let rolling = 0.5 * ROLLING * (1.0 + (DRY - 1.0) * metal) * load * self.bore.value();
        match self.bearing.stage() {
            BearingStage::Sound => rolling,
            BearingStage::Spalling => {
                let [first, last] = SPALLED;
                let along = (self.bearing.consumed() - SPALLING) / (1.0 - SPALLING);
                rolling * (first + (last - first) * along)
            }
            BearingStage::Seized => self.seat.value().max(rolling),
        }
    }

    /// Warms it by `heat` for `step`, s: exactly, over the step at that heat.
    fn warm(&mut self, heat: f64, step: f64) {
        let [outside, wide] = SHAPE;
        let (d, pi) = (self.bore.value(), core::f64::consts::PI);
        let passes = SEATS * pi * wide * d * d * (1.0 + outside);
        let holds = HEAT * STEEL * 0.25 * pi * (outside * outside - 1.0) * wide * d * d * d;
        if passes <= 0.0 || holds <= 0.0 {
            return;
        }
        let settles = heat / passes;
        self.warmer = settles + (self.warmer - settles) * det::exp(-passes * step / holds);
    }

    /// Spends the life of the step `world` has just taken, warms it, and gives the hinge the friction it has now; returns
    /// the heat it made. A hinge that has broken wears no more.
    pub fn step(&mut self, world: &mut World) -> Watts {
        let (Some(JointMotion::Turning { rate, .. }), Some(load)) =
            (world.joint_motion(self.joint), world.joint_load(self.joint))
        else {
            return Watts::new(0.0);
        };
        // The joint's x axis is the shaft's.
        let radial = Newtons::new(libm::hypot(load.force.y, load.force.z));
        let tips = NewtonMeters::new(libm::hypot(load.moment.y, load.moment.z));
        let load = self.bearing.equivalent(radial, Newtons::new(load.force.x), tips);
        let (rate, step) = (rate.value().abs(), world.settings().step.value());
        let turned = rate * step / core::f64::consts::TAU;
        if turned > 0.0 {
            self.bearing.turn(turned, load, self.film(), self.cleanness);
        }
        self.loosen(world);
        let drag = self.drag(load.value());
        if (drag - self.told).abs() > TOLD * self.told {
            let friction = JointFriction { torque: NewtonMeters::new(drag), force: Newtons::new(0.0) };
            if world.set_joint_friction(self.joint, friction) {
                self.told = drag;
            }
        }
        let heat = self.told * rate;
        self.warm(heat, step);
        if self.temperature().value() > HOTTEST {
            self.bearing.seize();
        }
        Watts::new(heat)
    }

    /// Gives its hinge the play its spalled rings have, each time it has grown by [`LOOSER`]. The world lets a pin's centre go
    /// so far from its bush's: half of what rocks from side to side.
    fn loosen(&mut self, world: &mut World) {
        let play = self.bearing.play().value();
        if play > (1.0 + LOOSER) * self.play {
            self.play = play;
            let _ = world.set_joint_clearance(self.joint, Meters::new(0.5 * play));
        }
    }

    /// Fits a new one in its place, well oiled and clean, and frees the hinge.
    pub fn renew(&mut self, world: &mut World) {
        self.bearing.renew();
        (self.viscosity, self.cleanness, self.warmer, self.told) = (1.0, 0.6, 0.0, 0.0);
        if self.play > 0.0 {
            self.play = 0.0;
            let _ = world.set_joint_clearance(self.joint, Meters::new(0.0));
        }
        let _ = world.set_joint_friction(self.joint, JointFriction::default());
    }
}
