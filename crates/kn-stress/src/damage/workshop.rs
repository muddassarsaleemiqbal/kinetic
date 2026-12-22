//! The wear and fault workshop bay (`damage-wear.md` §8.2, bench 4): a vehicle's worn parts on stands, each run at its
//! duty faster than real time until it fails, read by the workshop's own instruments, and put right by a quick service.
//!
//! - **Brake dyno**, at ten times real time: one of DW4's organic pads held on an 8 kg disc, taking a 2.5 t vehicle's
//!   share of holding 12 m/s down a 10 % grade (`m g s v / 4` = 7.4 kW). The disc heats at that power less its cooling,
//!   `C dT/dt = P − h (T − T_air)` with DW4's `C` = 3680 J/K and `h` = 15 W/K, toward `T_air + P / h` ≈ 510 °C; past
//!   300 °C the pad fades from μ 0.40 toward 0.30 and wears faster. Dunked, it gives half that until its own heat has dried it.
//! - **Filter and bearing**, at ten minutes a frame: a hydraulic return filter (β 75, 0.1 kg capacity, a bypass
//!   cracking at 3.5 bar) taking 1 L/s of oil carrying 10 mg/L of dirt, feeding a 6208 deep-groove bearing (C 32.5 kN,
//!   fatigue load 1.37 kN) at 3 kN and κ 1. While the element filters, the oil past it is clean (ISO 281's `e_c` 0.6);
//!   as the loaded element sends flow round it, the bearing's oil takes the share bypassed toward severe contamination
//!   (`e_c` 0.1), and its modified life `L₁₀ₘ` falls.
//! - **Hose**, at ten hours a frame: a 275 bar braided nitrile hose in 120 °C oil, past its elastomer's 100 °C limit,
//!   ageing by Arrhenius (its life halving every 10 K) until its crimp weeps; its residual burst pressure falls from
//!   four times its working pressure toward it.
//! - **Winding**, at ten hours a frame: a class F motor winding (155 °C) running at a 175 °C hot spot, ageing by IEC
//!   60085's Arrhenius form; a 1 kV insulation tester reads its resistance and leakage, from 500 MΩ new to a breakdown.
//!
//! The quick service renews the pad, the filter's element and the hose; a winding is rewound, not serviced.

use kn_math::DVec3;
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::{
    CubicMetersPerSecond, Joules, Kelvin, Kilograms, KilogramsPerCubicMeter, Meters, Newtons, PascalSeconds, Pascals,
    Seconds, SquareMeters,
};
use kn_wear::{Bearing, Filter, Hose, Insulation, Pad};

/// A frame, s.
const FRAME: f64 = 1.0 / 60.0;
/// The air, K.
const AIR: f64 = 293.15;
/// A disc's heat capacity, J/K, and its cooling, W/K (DW4's).
const DISC: (f64, f64) = (3680.0, 15.0);
/// The brake power on one disc, W: a quarter of 2500 kg × 9.81 m/s² × 0.1 × 12 m/s.
const POWER: f64 = 2500.0 * 9.81 * 0.1 * 12.0 / 4.0;
/// Each station's time a frame, s.
const PACES: [f64; 4] = [10.0 * FRAME, 600.0, 36_000.0, 36_000.0];
/// The filter's flow, m³/s, the oil's viscosity, Pa·s, and its dirt, kg/m³.
const FLOW: (f64, f64, f64) = (1e-3, 0.03, 0.01);
/// The bearing's load, N, and speed, rev/min.
const BEARING: (f64, f64) = (3000.0, 1500.0);
/// The hose's oil and the winding's hot spot, °C.
const HOT: (f64, f64) = (120.0, 175.0);
/// The insulation tester's voltage, V.
const TESTER: f64 = 1000.0;

/// A stand in the bay.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Stand {
    /// The brake dyno.
    #[default]
    Brakes,
    /// The filter feeding its bearing.
    Filter,
    /// The hose in hot oil.
    Hose,
    /// The motor winding.
    Winding,
}

impl Stand {
    /// The stand after this one, back to the first after the last.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Brakes => Self::Filter,
            Self::Filter => Self::Hose,
            Self::Hose => Self::Winding,
            Self::Winding => Self::Brakes,
        }
    }

    /// Its index into [`PACES`].
    const fn index(self) -> usize {
        match self {
            Self::Brakes => 0,
            Self::Filter => 1,
            Self::Hose => 2,
            Self::Winding => 3,
        }
    }
}

/// What the bay's instruments read.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Instruments {
    /// The brake dyno.
    Brakes {
        /// The disc, °C.
        disc: f64,
        /// The pad's friction now.
        friction: f64,
        /// The lining worn, mm.
        worn: f64,
        /// How wet the pad is, 0 to 1.
        wet: f64,
    },
    /// The filter and its bearing.
    Filter {
        /// The drop across the housing, bar.
        drop: f64,
        /// The share of the flow going round the element.
        bypassed: f64,
        /// The dirt held, g.
        dirt: f64,
        /// The bearing's modified life now and with clean oil, h at its speed.
        life: [f64; 2],
    },
    /// The hose.
    Hose {
        /// Its elastomer's age, 0 to 1.
        age: f64,
        /// Its residual burst pressure, bar.
        burst: f64,
        /// Its leak, mm².
        leak: f64,
    },
    /// The winding under the tester.
    Winding {
        /// Its life consumed, 0 to 1.
        consumed: f64,
        /// Its insulation resistance, MΩ.
        resistance: f64,
        /// The tester's leakage current, µA.
        leakage: f64,
        /// Whether it has broken down.
        broken: bool,
    },
}

/// The workshop bay.
pub struct Workshop {
    world: World,
    /// The stand being watched.
    pub stand: Stand,
    /// Time run on it, s.
    pub run: f64,
    pad: Pad,
    disc: f64,
    filter: Filter,
    drop: f64,
    bypassed: f64,
    bearing: Bearing,
    hose: Hose,
    winding: Insulation,
}

/// A new pad, element and hose.
fn pad() -> Pad {
    Pad::organic(SquareMeters::new(0.004), Meters::new(0.010))
}
fn filter() -> Filter {
    let rated = (CubicMetersPerSecond::new(FLOW.0), PascalSeconds::new(FLOW.1));
    Filter::new(75.0, Kilograms::new(0.1), (Pascals::new(0.3e5), Pascals::new(2.5e5)), rated, Some(Pascals::new(3.5e5)))
}
fn hose() -> Hose {
    Hose::braided(Pascals::new(275e5), SquareMeters::new(core::f64::consts::PI * 64e-6))
}

/// A temperature in °C as kelvin.
fn celsius(c: f64) -> Kelvin {
    Kelvin::from_celsius(c).unwrap_or(Kelvin::STANDARD_AMBIENT)
}

impl Workshop {
    /// The bay with new parts, watching `stand`.
    #[must_use]
    pub fn new(stand: Stand) -> Self {
        let mut world = World::new(Settings::default());
        let fixed = |size: DVec3, at: DVec3| BodyDesc::fixed(Shape::cuboid(size), Material::STEEL, Pose::at(at));
        // The vehicle on its four stands.
        let _ = world.add_body(&fixed(DVec3::new(4.2, 1.2, 1.8), DVec3::Y * 1.4));
        for (x, z) in [(-1.4, -0.7), (-1.4, 0.7), (1.4, -0.7), (1.4, 0.7)] {
            let _ = world.add_body(&fixed(DVec3::new(0.2, 0.8, 0.2), DVec3::new(x, 0.4, z)));
        }
        Self {
            world,
            stand,
            run: 0.0,
            pad: pad(),
            disc: AIR,
            filter: filter(),
            drop: 0.0,
            bypassed: 0.0,
            bearing: Bearing::ball(Newtons::new(32.5e3), Newtons::new(1.37e3)),
            hose: hose(),
            winding: Insulation::class(155.0),
        }
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One 60 fps frame of the stand being watched, at its pace.
    pub fn frame(&mut self) {
        let step = PACES.get(self.stand.index()).copied().unwrap_or(FRAME);
        self.run += step;
        match self.stand {
            Stand::Brakes => {
                // Ten sub-steps of a real frame each, so the disc's heating stays as finely stepped as DW4's.
                for _ in 0..10 {
                    self.pad
                        .absorb(Joules::new(POWER * FRAME), Kelvin::new(self.disc).unwrap_or(Kelvin::STANDARD_AMBIENT));
                    self.disc += (POWER - DISC.1 * (self.disc - AIR)) * FRAME / DISC.0;
                }
            }
            Stand::Filter => {
                let (flow, viscosity) = (CubicMetersPerSecond::new(FLOW.0), PascalSeconds::new(FLOW.1));
                let pass = self.filter.pass(flow, viscosity, KilogramsPerCubicMeter::new(FLOW.2), Seconds::new(step));
                self.drop = pass.drop.value();
                self.bypassed = pass.bypassed;
            }
            Stand::Hose => {
                self.hose.heat(Seconds::new(step), celsius(HOT.0));
                let _ = self.hose.check(Pascals::new(200e5));
            }
            Stand::Winding => self.winding.age(Seconds::new(step), celsius(HOT.1)),
        }
    }

    /// Stands the brake two minutes in water, as a ford or a flooded road does.
    pub fn dunk(&mut self) {
        self.pad.soak(Seconds::new(120.0));
        self.disc = AIR;
    }

    /// The quick service: a new pad on a cooled disc, a new element and a new hose.
    pub fn service(&mut self) {
        self.pad.renew();
        self.disc = AIR;
        self.filter.renew();
        (self.drop, self.bypassed) = (0.0, 0.0);
        self.hose = hose();
    }

    /// The bearing's contamination factor: ISO 281's 0.6 for clean oil, falling toward 0.1, severe, with the share
    /// of the flow the filter sends round its element.
    fn contamination(&self) -> f64 {
        0.6 - 0.5 * self.bypassed
    }

    /// What the instruments read on the stand being watched.
    #[must_use]
    pub fn instruments(&self) -> Instruments {
        match self.stand {
            Stand::Brakes => Instruments::Brakes {
                disc: self.disc - 273.15,
                friction: self.pad.friction_at(Kelvin::new(self.disc).unwrap_or(Kelvin::STANDARD_AMBIENT)),
                worn: self.pad.worn().value() * 1e3,
                wet: self.pad.wetness(),
            },
            Stand::Filter => {
                let hours =
                    |e_c: f64| self.bearing.modified_life(Newtons::new(BEARING.0), 1.0, e_c) / (BEARING.1 * 60.0);
                Instruments::Filter {
                    drop: self.drop / 1e5,
                    bypassed: self.bypassed,
                    dirt: self.filter.dirt().value() * 1e3,
                    life: [hours(self.contamination()), hours(0.6)],
                }
            }
            Stand::Hose => Instruments::Hose {
                age: self.hose.age(),
                burst: self.hose.burst_pressure().value() / 1e5,
                leak: self.hose.leak().value() * 1e6,
            },
            Stand::Winding => {
                let ohms = self.winding.resistance().value();
                Instruments::Winding {
                    consumed: self.winding.consumed(),
                    resistance: ohms / 1e6,
                    leakage: if ohms > 0.0 { TESTER / ohms * 1e6 } else { f64::INFINITY },
                    broken: self.winding.broken_down(),
                }
            }
        }
    }
}
