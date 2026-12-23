//! A set's alternator as a thing that warms (`machines-electric.md` §6): its winding, its frame and its field by [`MachineHeat`], and its drive-end bearing.
//!
//! It draws its cooling air through louvres with a fan on its own shaft. Stop those up (a tarpaulin sucked onto them) and a set at full load, that ran within its insulation's rise, cooks its
//! winding in an hour, until it burns through to a short at its own terminals. Its regulator's field at the ceiling warms it too.
//!
//! Its bearing rubs by its friction's `M = ½ μ P d` (SKF's *Rolling Bearings* catalogue, 2018, "Bearing friction": μ = 0.0015 for a greased deep-groove ball). Dry, it is steel on
//! steel at some seventy times that, and it warms until it seizes ([`Bearing::seize`]) and stops the shaft with it.

use kn_electric_machine::synchronous::SyncMachine;
use kn_electric_machine::thermal::{InsulationClass, Losses, MachineHeat, Status};
use kn_net::ac::{Fault, FaultKind};
use kn_net::{Handle, Network};
use kn_units::{Kelvin, Newtons, RadiansPerSecond, Seconds, Watts};
use kn_wear::{Bearing, BearingStage};

/// What the 100 kVA set's field and its iron, its fan and its windage lose at rated load, W, the field's voltage there, per unit, and how many times the measured 4 kW motor it
/// weighs (estimates: a 92 % efficient alternator of some 400 kg).
const LOSES: (f64, f64, f64) = (1_500.0, 2_600.0, 2.6);
const HEAVIER: f64 = 10.0;
/// What is left of its fan's air with its louvres stopped up.
const STIFLED: f64 = 0.08;
/// The drive-end bearing: its load, N, its bore, m, its friction greased and dry, what it holds, J/K, and gives its frame and, through its shield, the air outside, W/K, and where its rings' clearance is gone and it
/// seizes, °C (estimates of a 6314's; its steel softens past some 150).
const LOAD: f64 = 1_500.0;
const BORE: f64 = 0.070;
const RUBS: [f64; 2] = [0.001_5, 0.10];
const RING: (f64, f64, f64) = (700.0, 4.0, 2.0);
const SEIZES: f64 = 150.0;
/// A 6314's dynamic rating and fatigue limit, N (SKF's catalogue).
const RATED: (f64, f64) = (111e3, 2_750.0);
/// What a seized bearing holds its shaft by, N·m: its balls weld and its shaft turns in the inner ring.
const WELDED: f64 = 900.0;

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WarmthReading {
    /// Its winding, its frame and its bearing, °C.
    pub celsius: [f64; 3],
    /// Whether its winding has burnt through, and whether its bearing has seized.
    pub burnt: bool,
    /// See above.
    pub seized: bool,
}

/// An alternator's heat.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Warmth {
    heat: MachineHeat,
    /// What its field and its iron lose at rated, W.
    loses: [f64; 2],
    size: f64,
    burns: Handle<Fault>,
    bearing: Bearing,
    ring: f64,
    air: f64,
    /// Whether its louvres are stopped up, and whether its bearing has any grease.
    pub(super) stifled: bool,
    pub(super) greased: bool,
}

impl Warmth {
    /// `machine`'s, at `air`, its winding to burn through at `burns`.
    pub(super) fn new(machine: &SyncMachine, air: Kelvin, burns: Handle<Fault>) -> Self {
        let p = machine.params();
        let size = p.rating.value() / 100e3;
        let (field, iron, _) = LOSES;
        let copper = p.rating.value() * p.ra;
        let rated =
            Losses { copper: Watts::new(copper), core: Watts::new(iron * size), rotor: Watts::new(field * size) };
        let classes = (InsulationClass::H, InsulationClass::F);
        let heat = MachineHeat::enclosed(HEAVIER * size, (&rated, p.rated_speed()), classes, air);
        let (dynamic, limit) = RATED;
        let bearing = Bearing::ball(Newtons::new(dynamic), Newtons::new(limit));
        let ring = air.value();
        Self {
            heat,
            loses: [field * size, iron * size],
            size,
            burns,
            bearing,
            ring,
            air: ring,
            stifled: false,
            greased: true,
        }
    }

    /// What its bearing holds its shaft by at any speed, N·m.
    pub(super) fn rubs(&self) -> f64 {
        if self.bearing.stage() == BearingStage::Seized {
            return WELDED * self.size;
        }
        let [wet, dry] = RUBS;
        0.5 * if self.greased { wet } else { dry } * LOAD * self.size * BORE
    }

    /// Heats it by a step of `dt` at `omega` rad/s, on its `machine`'s current, its field at `field` and its voltage at `volts` per unit; and burns it through on `net` where its insulation has gone.
    pub(super) fn step(
        &mut self,
        net: &mut Network<kn_math::Complex>,
        machine: &SyncMachine,
        (field, volts, omega): (f64, f64, f64),
        dt: Seconds,
    ) {
        let p = machine.params();
        let (d, q) = machine.current_dq();
        let turns = omega.abs() / p.rated_speed().value();
        let [exciter, iron] = self.loses;
        let rated = LOSES.2;
        let losses = Losses {
            copper: Watts::new(p.rating.value() * p.ra * (d * d + q * q)),
            core: Watts::new(iron * (0.5 * volts * volts + 0.5 * turns * turns)),
            rotor: Watts::new(exciter * (field / rated) * (field / rated)),
        };
        // Its fan's air goes as its speed, and as what its louvres let in.
        let breathes = if self.stifled { STIFLED } else { 1.0 };
        self.heat.step(&losses, RadiansPerSecond::new(omega * breathes), dt);
        if self.heat.status() == Status::Failed
            && let Some(f) = net.get_mut(self.burns)
        {
            f.kind = FaultKind::ThreePhase;
        }
        let (holds, gives, sheds) = RING;
        let made = if self.bearing.stage() == BearingStage::Seized { 0.0 } else { self.rubs() * omega.abs() };
        let frame = self.heat.frame().value();
        let lost = self.size * (gives * (self.ring - frame) + sheds * (self.ring - self.air));
        self.ring += dt.value() * (made - lost) / (holds * self.size);
        if self.ring - 273.15 > SEIZES {
            self.bearing.seize();
        }
    }

    /// Whether its winding has burnt through.
    pub(super) fn burnt(&self) -> bool {
        self.heat.status() == Status::Failed
    }

    pub(super) fn reading(&self) -> WarmthReading {
        WarmthReading {
            celsius: [self.heat.winding().to_celsius(), self.heat.frame().to_celsius(), self.ring - 273.15],
            burnt: self.burnt(),
            seized: self.bearing.stage() == BearingStage::Seized,
        }
    }
}
