//! The wear and fault workshop bay (`damage-wear.md` §8.2, bench 4): a vehicle's worn parts on stands, each run at its
//! duty faster than real time until it fails, read by the workshop's own instruments, and put right by a quick service.
//!
//! - **Brake dyno**, at ten times real time: one of DW4's organic pads, or one of three other kinds, held on a 22 mm, 8 kg disc, taking a 2.5 t vehicle's
//!   share of holding 12 m/s down a 10 % grade (`m g s v / 4` = 7.4 kW). The disc heats at that power less its cooling,
//!   `C dT/dt = P − h (T − T_air)` with DW4's `C` = 3680 J/K, less as it wears thin, and `h` = 15 W/K, toward `T_air + P / h` ≈ 510 °C; past
//!   300 °C the pad fades from μ 0.40 toward 0.30 and wears faster. Dunked, it gives half that until its own heat has dried it, and a disc
//!   hot enough cracks. Worn to its backing plate it scores the disc, which is soon too thin. A night in the rain leaves the disc brown,
//!   until the pads have scraped it.
//! - **Three brakes**, at ten times real time: a disc and two kinds of drum holding a car down the same hill ([`super::drums`]).
//! - **Filter and bearing**, at ten minutes a frame: a hydraulic return filter (β 75, 0.1 kg capacity, a bypass
//!   cracking at 3.5 bar) taking 1 L/s of oil carrying 10 mg/L of dirt, feeding a 6208 deep-groove bearing (C 32.5 kN,
//!   fatigue load 1.37 kN) at 3 kN and κ 1. While the element filters, the oil past it is clean (ISO 281's `e_c` 0.6);
//!   as the loaded element sends flow round it, the bearing's oil takes the share bypassed toward severe contamination
//!   (`e_c` 0.1), and its modified life `L₁₀ₘ` falls.
//! - **Hose**, at ten hours a frame: a 275 bar braided nitrile hose in 120 °C oil, past its elastomer's 100 °C limit,
//!   ageing by Arrhenius (its life halving every 10 K) until its crimp weeps; its residual burst pressure falls from
//!   four times its working pressure toward it.
//! - **Loom**, at five times real time: a blower on a wire behind the right fuse, one three times too big or a nail ([`super::loom`]).
//! - **Winding**, at ten hours a frame: a class F motor winding (155 °C) running at a 175 °C hot spot, ageing by IEC
//!   60085's Arrhenius form; a 1 kV insulation tester reads its resistance and leakage, from 500 MΩ new to a breakdown.
//!
//! The quick service renews the pad, the filter's element and the hose; a winding is rewound, not serviced.

use super::drums::{Compared, Drums};
use super::loom::{Fitted, Loom, LoomReading};

use kn_math::DVec3;
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::{
    CubicMeters, CubicMetersPerSecond, Joules, Kelvin, Kilograms, KilogramsPerCubicMeter, Meters, Newtons,
    PascalSeconds, Pascals, Seconds, SquareMeters,
};
use kn_wear::{Bearing, Disc, Filter, Hose, Insulation, Pad};

/// A frame, s.
const FRAME: f64 = 1.0 / 60.0;
/// The air, K.
const AIR: f64 = 293.15;
/// A disc's cooling, W/K (DW4's), its thickness new and least, m, and what its pads sweep of a face, m²: 3,680 J/K, DW4's.
const COOLS: f64 = 15.0;
const DISC: [f64; 3] = [0.022, 0.020, 0.0465];
/// The brake power on one disc, W: a quarter of 2500 kg × 9.81 m/s² × 0.1 × 12 m/s.
const POWER: f64 = 2500.0 * 9.81 * 0.1 * 12.0 / 4.0;
/// How fast the wheel on that disc turns, a 0.35 m tyre at 12 m/s, and the winding's motor at 1,450 rev/min, rad/s.
const BRAKED: f64 = 12.0 / 0.35;
const MOTOR: f64 = 1_450.0 * core::f64::consts::PI / 30.0;
/// How much slower than life the stands' parts are drawn turning: the slowest of them goes round five times a second.
const SLOWED: f64 = 0.1;
/// Each station's time a frame, s.
const PACES: [f64; 6] = [10.0 * FRAME, 10.0 * FRAME, 600.0, 36_000.0, 36_000.0, 5.0 * FRAME];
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
    /// A disc and two drums on one hill.
    Drums,
    /// The filter feeding its bearing.
    Filter,
    /// The hose in hot oil.
    Hose,
    /// The motor winding.
    Winding,
    /// The blower's loom and its fuse.
    Loom,
}

impl Stand {
    /// The stand after this one, back to the first after the last.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Brakes => Self::Drums,
            Self::Drums => Self::Filter,
            Self::Filter => Self::Hose,
            Self::Hose => Self::Winding,
            Self::Winding => Self::Loom,
            Self::Loom => Self::Brakes,
        }
    }

    /// Its place in the bay, the first 0.
    #[must_use]
    pub const fn number(self) -> u8 {
        match self {
            Self::Brakes => 0,
            Self::Drums => 1,
            Self::Filter => 2,
            Self::Hose => 3,
            Self::Winding => 4,
            Self::Loom => 5,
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
        /// Its compound.
        kind: &'static str,
        /// The disc's thickness, mm, how much that varies round it, µm, and its flash rust, µm.
        iron: [f64; 3],
        /// Whether the disc is cracked, and whether it is too thin.
        spent: [bool; 2],
    },
    /// The three brakes.
    Drums(Compared),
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
    /// The loom.
    Loom(LoomReading),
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
    /// Time watched, s.
    watched: f64,
    pad: Pad,
    /// The pads' compound, by its place in [`COMPOUNDS`].
    compound: usize,
    iron: Disc,
    disc: f64,
    drums: Drums,
    filter: Filter,
    drop: f64,
    bypassed: f64,
    bearing: Bearing,
    hose: Hose,
    winding: Insulation,
    loom: Loom,
}

/// How a kind of pad is made, of a face and a lining.
type Compound = fn(SquareMeters, Meters) -> Pad;
/// The pads there are.
const COMPOUNDS: [(&str, Compound); 4] = [
    ("organic", Pad::organic),
    ("ceramic", Pad::ceramic),
    ("semi-metallic", Pad::semi_metallic),
    ("sintered", Pad::sintered),
];

/// A new pad of compound `kind`, disc, element and hose.
fn pad(kind: usize) -> Pad {
    let (area, lining) = (SquareMeters::new(0.004), Meters::new(0.010));
    COMPOUNDS.get(kind).map_or_else(|| Pad::organic(area, lining), |(_, new)| new(area, lining))
}
const fn iron() -> Disc {
    let [new, least, swept] = DISC;
    Disc::new(Meters::new(new), Meters::new(least), SquareMeters::new(swept))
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
            watched: 0.0,
            pad: pad(0),
            compound: 0,
            iron: iron(),
            disc: AIR,
            drums: Drums::new(),
            filter: filter(),
            drop: 0.0,
            bypassed: 0.0,
            bearing: Bearing::ball(Newtons::new(32.5e3), Newtons::new(1.37e3)),
            hose: hose(),
            winding: Insulation::class(155.0),
            loom: Loom::new(Fitted::Right),
        }
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One 60 fps frame of the stand being watched, at its pace.
    pub fn frame(&mut self) {
        let step = PACES.get(usize::from(self.stand.number())).copied().unwrap_or(FRAME);
        self.run += step;
        self.watched += FRAME;
        match self.stand {
            Stand::Brakes => {
                // Ten sub-steps of a real frame each, so the disc's heating stays as finely stepped as DW4's.
                for _ in 0..10 {
                    let work = Joules::new(POWER * FRAME);
                    let depth = self.pad.absorb(work, self.hot());
                    // Two pads, one a face.
                    self.iron.wear(CubicMeters::new(2.0 * depth.value() * self.pad.area.value()), self.pad.scrapes());
                    self.iron.scrape(work);
                    self.disc += (POWER - COOLS * (self.disc - AIR)) * FRAME / self.iron.holds().value().max(100.0);
                }
            }
            Stand::Drums => (0..10).for_each(|_| self.drums.step(FRAME)),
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
            Stand::Loom => self.loom.frame(),
            Stand::Winding => self.winding.age(Seconds::new(step), celsius(HOT.1)),
        }
    }

    /// How far what turns on the stand has turned, rad, and how fast, rad/s, as it is drawn: a tenth of its own speed, so that
    /// an eye can follow it, while it wears at the stand's pace. None where nothing turns, or the winding has burnt out.
    #[must_use]
    pub fn turns(&self) -> Option<[f64; 2]> {
        let rate = match self.stand {
            Stand::Loom => {
                let rate = self.loom.reading.rpm * core::f64::consts::PI / 30.0;
                return Some([self.loom.angle, rate]);
            }
            Stand::Brakes => BRAKED,
            Stand::Drums => super::drums::TURNS,
            Stand::Filter => BEARING.1 * core::f64::consts::PI / 30.0,
            Stand::Hose => return None,
            Stand::Winding if self.winding.broken_down() => return None,
            Stand::Winding => MOTOR,
        };
        let rate = SLOWED * rate;
        Some([(rate * self.watched).rem_euclid(core::f64::consts::TAU), rate])
    }

    /// How hot the disc is.
    fn hot(&self) -> Kelvin {
        Kelvin::new(self.disc).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// Fits new pads of the next compound.
    pub fn next_pads(&mut self) {
        self.compound = (self.compound + 1) % COMPOUNDS.len();
        self.pad = pad(self.compound);
    }

    /// Stops the blower with a rag, or takes it out.
    pub const fn jam(&mut self) {
        self.loom.jam();
    }

    /// Puts the next thing in the blower's fuse holder, with a new loom.
    pub fn next_fuse(&mut self) {
        self.loom.swap();
    }

    /// Leaves the brake a night out in the rain.
    pub fn night_out(&mut self) {
        self.iron.stand_wet(Seconds::new(12.0 * 3600.0));
        self.disc = AIR;
    }

    /// Stands the brake two minutes in water, as a ford or a flooded road does: a disc hot enough cracks and warps.
    pub fn dunk(&mut self) {
        if self.stand == Stand::Drums {
            return self.drums.dunk();
        }
        let _ = self.iron.splash(self.hot());
        self.pad.soak(Seconds::new(120.0));
        self.disc = AIR;
    }

    /// The quick service: a new pad, and a new disc where it is cracked or too thin, a new element and a new hose.
    pub fn service(&mut self) {
        self.pad.renew();
        self.drums.renew();
        if self.iron.is_cracked() || self.iron.is_worn_out() {
            self.iron = iron();
        }
        self.disc = AIR;
        self.filter.renew();
        (self.drop, self.bypassed) = (0.0, 0.0);
        self.hose = hose();
        self.loom = Loom::new(Fitted::Right);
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
                friction: self.pad.friction_at(self.hot()) * self.iron.grabs(),
                worn: self.pad.worn().value() * 1e3,
                wet: self.pad.wetness(),
                kind: COMPOUNDS.get(self.compound).map_or("", |(name, _)| name),
                iron: [
                    self.iron.thickness().value() * 1e3,
                    self.iron.warp().value() * 1e6,
                    self.iron.rust().value() * 1e6,
                ],
                spent: [self.iron.is_cracked(), self.iron.is_worn_out()],
            },
            Stand::Drums => Instruments::Drums(self.drums.reading()),
            Stand::Loom => Instruments::Loom(self.loom.reading),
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

#[cfg(test)]
mod tests {
    use super::*;

    /// Held down the grade the organic pad is through its lining within an hour or so of its ten-fold time, its disc hardly marked;
    /// left on, its backing plate has the disc too thin twenty-five times as fast; and a ceramic one is hardly begun by then.
    #[test]
    fn a_pad_run_to_its_backing_scores_its_disc() {
        let lasts = |bay: &mut Workshop| {
            (1..200_000).find(|_| {
                bay.frame();
                bay.pad.on_backing()
            })
        };
        let mut bay = Workshop::new(Stand::Brakes);
        let organic = lasts(&mut bay).unwrap();
        let left = |bay: &Workshop| bay.iron.new.value() - bay.iron.thickness().value();
        // 6 % of two pads' 80 cm³ over the 465 cm² they sweep.
        let marked = left(&bay);
        assert!((marked / (0.06 * 8e-5 / 0.0465) - 1.0).abs() < 0.01, "{marked}");
        let more = (1..200_000).find(|_| {
            bay.frame();
            bay.iron.is_worn_out()
        });
        println!("organic {organic} frames, its disc {:.3} mm down, spent {more:?} on", marked * 1e3);
        assert!(more.unwrap() < 2 * organic);
        bay.service();
        assert!(!bay.iron.is_worn_out() && !bay.pad.on_backing());
        bay.next_pads();
        // The 510 °C it settles at is 210 past an organic pad's fade and 10 past a ceramic one's.
        (0..organic).for_each(|_| bay.frame());
        println!("ceramic {:.3} mm in that time", bay.pad.worn().value() * 1e3);
        assert!(bay.pad.worn().value() < 0.02 * bay.pad.lining.value());
        // A night in the rain, scraped off within a few stops' work.
        bay.night_out();
        assert!(bay.iron.rust().value() > 9e-6 && bay.iron.grabs() > 1.09);
        (0..60).for_each(|_| bay.frame());
        assert!(bay.iron.rust().value() < 5e-6, "{:?}", bay.iron.rust());
    }
}
