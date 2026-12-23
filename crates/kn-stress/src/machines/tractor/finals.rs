//! The planetary final drive at the end of the left half-shaft (`machines-drivetrain.md` §5.2), in its own oil: a sun of 18 teeth among three planets of 27 in a ring of
//! 72 that stands, 5:1, behind the axle's bevel pair of 4:1. Its planets, carried round past the bottom of the case, are what stirs the oil and what
//! brings it to the sun.
//!
//! **Its axle's lip seal** ([`Seal`]) sits just under the axle. Torn, it lets the oil out only down to itself: a fifth of it, and the planets still go
//! through the rest. **Its drain plug** lost lets all of it out, and then the case holds [`Inners`] that run dry: the sun's teeth lose six times what they did, scuff,
//! and at last a planet's needles weld.
//!
//! Its sizes, its irons' heat and what the air takes are **estimates** of a 100 kW tractor's.

use kn_couple_machines::{GearOil, GearOilSpec};
use kn_drivetrain::bath::{Dipped, Inners, InnersSpec, Meets, OilBath, Rolling};
use kn_drivetrain::{Handle, Shaft};
use kn_units::{
    CubicMeters, JoulesPerKelvin, Kelvin, Meters, NewtonMeters, NewtonsPerMeter, Pascals, Seconds,
    SquareMetersPerSecond, WattsPerKelvin,
};
use kn_wear::{Oil, Seal};

use super::super::stand::Stand;

/// The bevel pair's ratio, and the sun's and the ring's teeth and the planets.
const BEVEL: f64 = 4.0;
const TEETH: (f64, f64, f64) = (18.0, 72.0, 3.0);
/// The teeth's module, m, and the sun's width, m.
const MODULE: (f64, f64) = (5e-3, 0.060);
/// The set's efficiency.
const MESH: f64 = 0.985;
/// Its oil, m³, its iron and oil's heat, J/K, what the air takes from it and what it warns at, W/K and °C, and the air's temperature, °C.
const OIL: (f64, f64, f64, f64, f64) = (3.5e-3, 45e3, 16.0, 120.0, 20.0);
/// The axle's seal: its shaft and its squeeze, m, what it presses with, Pa, its wear rate, m²/N, its lip along the shaft, m, and how far under the axle's middle it lies, m.
const SEAL: (f64, f64, f64, f64, f64, f64) = (0.100, 0.5e-3, 40e3, 1.5e-17, 4e-3, 0.050);
/// What a stone tears off it, m.
const TORN: f64 = 0.9e-3;
/// How fast it pours out of its drain's hole, of the whole a second.
const POURS: f64 = 0.05;

/// How it stands.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FinalReading {
    /// Its oil's temperature, °C, and how full of it it is.
    pub oil: (f64, f64),
    /// Its gears' temperature and where the sun's teeth meet the planets', °C.
    pub gears: (f64, f64),
    /// How much of them is scuffed, 0 to 1.
    pub scuffed: f64,
    /// Whether a planet's needles have welded.
    pub seized: bool,
    /// What it loses, L/min.
    pub loses: f64,
    /// Whether its seal is torn and whether its plug is out.
    pub open: (bool, bool),
}

/// The final drive.
pub(super) struct FinalDrive {
    bath: Handle<OilBath>,
    oil: GearOil,
    seal: Seal,
    unplugged: bool,
    loses: f64,
}

/// A universal tractor oil of SAE 80W.
fn grade() -> Oil {
    Oil::gear(SquareMetersPerSecond::new(60e-6), SquareMetersPerSecond::new(9.4e-6))
}

/// The radius the planets' tips go round at, m, and how deep they go with the oil up to the axle's middle.
fn sweeps() -> f64 {
    let (sun, ring, _) = TEETH;
    0.5 * MODULE.0 * (sun + (ring - sun))
}

fn inside() -> InnersSpec {
    let (m, w) = (Meters::new, WattsPerKelvin::new);
    let (sun, ring, planets) = TEETH;
    let planet = 0.5 * (ring - sun);
    let meets = Meets::sun((sun, ring), planets, 1.0 / BEVEL);
    InnersSpec {
        heat: JoulesPerKelvin::new(8e3),
        gives: [w(200.0), w(12.0)],
        pinion: m(0.5 * MODULE.0 * sun),
        width: m(MODULE.1),
        teeth: (sun, planet / sun),
        meets,
        bearings: (m(0.050), meets.turns * sun / planet),
        span: (m(0.12), m(0.15e-3)),
        stiffness: NewtonsPerMeter::new(80e6),
        locks: NewtonMeters::new(6e4),
    }
}

impl FinalDrive {
    /// Full, at the air's temperature, turned by the box's `output`.
    pub(super) fn new(stand: &mut Stand, output: Shaft) -> Option<Self> {
        let (litres, heat, gives, warns, air) = OIL;
        let start = Kelvin::from_celsius(air)?;
        let (sun, ring, _) = TEETH;
        let carrier = sun / (sun + ring) / BEVEL;
        let m = Meters::new;
        let swept = sweeps();
        let planets = Dipped { radius: m(swept), width: m(MODULE.1), teeth: ring, depth: m(swept), turns: carrier };
        let axle = vec![Rolling::tapered(m(0.11), carrier), Rolling::tapered(m(0.13), carrier)];
        let oil = (CubicMeters::new(litres), grade().viscosity(start));
        let bath = OilBath::new(&mut stand.line, output, (vec![planets], axle), oil, MESH);
        let bath = bath.holding(&mut stand.line, inside(), start);
        let bath = stand.line.add(bath);
        let warns = Kelvin::from_celsius(warns)?;
        let spec = GearOilSpec::splash(grade(), JoulesPerKelvin::new(heat), WattsPerKelvin::new(gives), warns);
        let (shaft, squeeze, preload, wear, ..) = SEAL;
        let seal = Seal::new(m(shaft), m(squeeze), Pascals::new(preload), wear);
        Some(Self { bath, oil: GearOil::new(spec, start), seal, unplugged: false, loses: 0.0 })
    }

    /// Before the step: it carries half of the `output` torque, N·m.
    pub(super) fn settle(&self, stand: &mut Stand, output: f64) {
        if let Some(b) = stand.line.get_mut(self.bath) {
            b.carries(NewtonMeters::new(0.5 * output));
            b.thickness(self.oil.oil().viscosity(self.oil.temperature()));
            b.cased(self.oil.temperature());
        }
    }

    /// After the step of `dt` with the output at `rate` rad/s: it warms, its seal wears, and it loses what gets out.
    pub(super) fn step(&mut self, stand: &mut Stand, rate: f64, dt: f64) {
        let Some(b) = stand.line.get_mut(self.bath) else { return };
        let air = Kelvin::from_celsius(OIL.4).unwrap_or(Kelvin::STANDARD_AMBIENT);
        self.oil.step(b.heat_given(), air, Seconds::new(dt));
        let (shaft, _, _, _, lip, under) = SEAL;
        let carrier = TEETH.0 / (TEETH.0 + TEETH.1) / BEVEL;
        let _ = self.seal.slide(Pascals::ZERO, Meters::new(0.5 * shaft * (rate * carrier).abs() * dt));
        // Full, its oil stands at the axle's middle; empty, under the planets.
        let level = b.level().value();
        let head = Meters::new((level + under).max(0.0));
        let seeps = self.seal.seeps(head, self.oil.oil().viscosity(self.oil.temperature()), Meters::new(lip));
        let pours = if self.unplugged { POURS * OIL.0 * b.filled() } else { 0.0 };
        self.loses = seeps.value() + pours;
        if self.loses > 0.0 {
            b.fill(b.filled() - self.loses * dt / OIL.0);
        }
    }

    /// Tears its seal, or fits a new one and tops it up; and says whether it is torn.
    pub(super) fn tear(&mut self, stand: &mut Stand) -> bool {
        let torn = self.seal.gap().value() <= 0.0;
        if torn {
            self.seal.tear(Meters::new(TORN));
        } else {
            self.seal.renew();
            self.top_up(stand);
        }
        torn
    }

    /// Loses its drain plug, or gets a new one, fresh oil and, where they seized, new gears; and says whether it is out.
    pub(super) fn unplug(&mut self, stand: &mut Stand) -> bool {
        self.unplugged = !self.unplugged;
        if !self.unplugged {
            self.top_up(stand);
        }
        self.unplugged
    }

    fn top_up(&self, stand: &mut Stand) {
        if let Some(b) = stand.line.get_mut(self.bath) {
            b.fill(1.0);
            if b.inners().is_some_and(Inners::seized) {
                b.renew();
            }
        }
    }

    /// How it stands.
    pub(super) fn reading(&self, stand: &Stand) -> FinalReading {
        let bath = stand.line.get(self.bath);
        let inners = bath.and_then(OilBath::inners);
        let celsius = |t: Kelvin| t.value() - 273.15;
        FinalReading {
            oil: (celsius(self.oil.temperature()), bath.map_or(0.0, OilBath::filled)),
            gears: inners.map_or((0.0, 0.0), |i| (celsius(i.temperature()), celsius(i.contact()))),
            scuffed: inners.map_or(0.0, Inners::scuffed),
            seized: inners.is_some_and(Inners::seized),
            loses: 6e4 * self.loses,
            open: (self.seal.gap().value() > 0.0, self.unplugged),
        }
    }
}
