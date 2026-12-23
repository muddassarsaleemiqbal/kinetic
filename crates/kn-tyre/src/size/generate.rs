//! A tyre generated from its designation (`tyres.md` §6.2). What the standards fix is exact: the dimensions the size
//! states, the rated load from the load index (ISO 4000-1, ISO 4209), the speed from the speed symbol. Everything else
//! follows the design's scaling laws with per-class constants, set so the design's representative table falls inside
//! its own ranges (§176):
//!
//! ```text
//! r₀ = D_r / 2 + aspect · W            (overall diameter / 2 for an aircraft three-part size)
//! F_z0 = 0.65 F_max
//! C_α(F_z0) / F_z0 = c_class (0.55 / aspect)^0.45 · construction · void      (1.0 radial, 0.78 bias)
//! C_κ(F_z0) / F_z0 = k_class (0.55 / aspect)^0.30 · void
//! K_z = Rhyne (2005), with the carcass's share f_c
//! ```
//!
//! A class's friction is the peak a test of it reports, braked at 64 km/h (NHTSA's dry asphalt gave a car's tyre about
//! 1.0 there: Snyder et al., DOT HS 809 747, 2005, Table 4.6), and 0.93 of that steered. The rubber's static friction
//! follows from it, the tyre's stiffness and the sliding law ([`crate::brush::static_friction`]).

use kn_units::{Meters, MetersPerSecond, Newtons, Pascals};

use super::index::load_index;
use super::parse::{Designation, Prefix};
use crate::brush::{Axis, Savkoor, static_friction};
use crate::gas::{Bead, VerticalSpring, runflat};
use crate::load::{GILLESPIE_SPEED, LoadLaw, RollingResistance};
use crate::patch::{Construction, Crown};
use crate::season::Season;
use crate::thermal::GripWindow;

/// The speed the classes' peak frictions are measured at: 64 km/h, 40 mph.
const TEST_SPEED: MetersPerSecond = MetersPerSecond::new(64.0 / 3.6);

/// The peak steered over the peak braked (`tyres.md` §2.3 gives 0.90–0.96).
const ACROSS: f64 = 0.93;

const INCH: f64 = 0.0254;
const G: f64 = 9.806_65;

/// A tyre's class.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Class {
    /// Passenger car and performance.
    Passenger,
    /// Light truck (`LT`, `C`).
    LightTruck,
    /// Truck and bus (rims 17.5–24.5 in).
    Truck,
    /// Agricultural.
    Agricultural,
    /// Off-the-road: earthmover, loader, crane.
    EarthMover,
    /// Aircraft.
    Aircraft,
}

/// Earthmover and crane rims, in inches.
const EARTHMOVER_RIMS: [f64; 7] = [25.0, 29.0, 33.0, 35.0, 49.0, 51.0, 57.0];

impl Class {
    /// The class a designation reads as.
    #[must_use]
    pub fn of(d: &Designation) -> Self {
        let whole = libm::fabs(d.rim - libm::round(d.rim)) < 1e-9;
        if d.outer.is_some() || (d.plies.is_some() && d.inch && d.construction == Construction::Bias && d.rim <= 22.0) {
            Self::Aircraft
        } else if d.inch || EARTHMOVER_RIMS.contains(&d.rim) {
            Self::EarthMover
        } else if matches!(d.prefix, Prefix::ImprovedFlexion | Prefix::VeryHighFlexion) {
            Self::Agricultural
        } else if d.prefix == Prefix::LightTruck || d.commercial {
            Self::LightTruck
        } else if !whole {
            Self::Truck
        } else if d.rim >= 24.0 && d.width.value() >= 0.28 {
            Self::Agricultural
        } else {
            Self::Passenger
        }
    }

    /// The bead its tyres have (`tyres.md` §3.2).
    #[must_use]
    pub const fn bead(self) -> Bead {
        match self {
            Self::Truck | Self::EarthMover | Self::Aircraft => Bead::TRUCK,
            Self::Agricultural => Bead::AGRICULTURAL,
            Self::Passenger | Self::LightTruck => Bead::CAR,
        }
    }

    /// The compound its tyres are made of: its grip window and its abradability over the road tyre's (`tyres.md` §4).
    #[must_use]
    pub const fn compound(self) -> (GripWindow, f64) {
        match self {
            Self::Passenger | Self::Aircraft => (GripWindow::SUMMER, 1.0),
            Self::LightTruck => (GripWindow::ALL_SEASON, 1.0),
            Self::Truck => (GripWindow::ALL_SEASON, 0.8),
            Self::Agricultural | Self::EarthMover => (GripWindow::OTR, 0.6),
        }
    }

    /// The season its tyres are commonly made for, whose dry grip its friction is.
    #[must_use]
    pub const fn season(self) -> Season {
        match self {
            Self::Passenger | Self::Aircraft => Season::Summer,
            Self::LightTruck | Self::Truck | Self::Agricultural | Self::EarthMover => Season::AllSeason,
        }
    }

    /// The carcass's radial damping as a share `ζ` of critical on the load it carries, `c_z = 2 ζ √(K_z F_z / g)`.
    ///
    /// Agricultural: 0.07, the mean of the six rows for the 11-36 rear tractor tyre at 83 and 110 kPa and 6.7–9.3 kN
    /// in Wong, *Theory of Ground Vehicles*, 4th ed., Wiley 2008, Table 1.9 (after Matthews and Talamo, *J. Agric.
    /// Eng. Res.* 10(2), 1965): 2.1–3.4 kN·s/m on 379–438 kN/m of non-rolling dynamic stiffness, `ζ` 0.06–0.09. It is
    /// a bias-ply tyre's figure carried to the radials of the class by its ratio, an estimate (`docs/decisions.md`
    /// §388). An earthmover's: the same ratio, its carcass being the same soft, lugged kind, an estimate too: no source gives one, and with none a
    /// loader, which has no springs but its tyres, rocks for ever (§1052). Every other class: 0, no published figure (the suspension's damper
    /// carries the wheel hop).
    #[must_use]
    pub const fn radial_damping_ratio(self) -> f64 {
        match self {
            Self::Agricultural | Self::EarthMover => 0.07,
            Self::Passenger | Self::LightTruck | Self::Truck | Self::Aircraft => 0.0,
        }
    }
}

/// A generated tyre.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Generated {
    /// Its class.
    pub class: Class,
    /// Radial or bias.
    pub construction: Construction,
    /// The free radius `r₀`.
    pub free: Meters,
    /// The section width `W`.
    pub width: Meters,
    /// The rim's diameter.
    pub rim: Meters,
    /// The aspect ratio used.
    pub aspect: f64,
    /// The rated load `F_max`.
    pub rated: Newtons,
    /// Whether the rated load is the standard's (from a load index or the TRA excerpt), or estimated.
    pub rated_exact: bool,
    /// The placard pressure `p₀`.
    pub placard: Pascals,
    /// The vertical spring.
    pub spring: VerticalSpring,
    /// The load and pressure laws.
    pub load: LoadLaw,
    /// The rolling resistance.
    pub rolling: RollingResistance,
    /// The lugs' height `h_g`.
    pub lugs: Meters,
    /// The share of the tread that they stand on.
    pub land: f64,
    /// The new tread's depth.
    pub tread_depth: Meters,
    /// The effective tread width `b_eff`.
    pub tread: Meters,
    /// Whether inserts in its sidewalls carry it without air.
    #[serde(default)]
    pub run_flat: bool,
}

/// The class's constants: `(c_α, k_κ, void, μ, f_rr0, λ_μ, c_α2, lugs mm, land, tread mm, rim N/m, f_tread)`.
#[derive(Clone, Copy)]
struct Constants {
    cornering: f64,
    slip: f64,
    void: f64,
    friction: f64,
    rolling: f64,
    fall: f64,
    peak: f64,
    lugs: f64,
    land: f64,
    tread: f64,
    rim: f64,
    band: f64,
}

fn constants(class: Class, d: &Designation) -> Constants {
    let fast = d.high_speed || d.speed.is_some_and(|v| v.value() >= 270.0 / 3.6 - 1e-9);
    let base = Constants {
        cornering: 15.0,
        slip: 21.7,
        void: 1.0,
        friction: 1.0,
        rolling: 0.011,
        fall: 0.105,
        peak: 2.0,
        lugs: 0.0,
        land: 1.0,
        tread: 8.0,
        rim: 2.5e6,
        band: 0.82,
    };
    match class {
        Class::Passenger if fast => Constants { friction: 1.12, rolling: 0.013, peak: 1.43, ..base },
        Class::Passenger => Constants { peak: 1.43, ..base },
        Class::LightTruck => Constants {
            void: 0.85,
            friction: 0.92,
            rolling: 0.014,
            fall: 0.10,
            lugs: 10.0,
            land: 0.65,
            tread: 12.0,
            rim: 4.0e6,
            ..base
        },
        Class::Truck => Constants {
            cornering: 10.8,
            slip: 15.4,
            friction: 0.82,
            rolling: 0.0065,
            fall: 0.08,
            tread: 16.0,
            rim: 8.0e6,
            ..base
        },
        Class::EarthMover if d.inch => Constants {
            cornering: 10.0,
            slip: 13.9,
            void: 0.72,
            friction: 0.78,
            rolling: 0.019,
            fall: 0.08,
            lugs: 35.0,
            land: 0.45,
            tread: 35.0,
            rim: 12.0e6,
            band: 0.90,
            ..base
        },
        Class::EarthMover => Constants {
            cornering: 10.0,
            slip: 13.9,
            friction: 0.80,
            fall: 0.08,
            lugs: 15.0,
            land: 0.65,
            tread: 20.0,
            rim: 12.0e6,
            band: 0.90,
            ..base
        },
        // The lugs' share of the tread is the net-to-gross ratio of an 18.4R42's (US patent 5,901,765, 1999); other classes' are estimates.
        // The slip stiffness and the friction from four tractors' drawbar tests on concrete (`tests.rs`, §515).
        Class::Agricultural => Constants {
            cornering: 8.7,
            slip: 32.1,
            void: 0.72,
            friction: 0.835,
            rolling: 0.016,
            fall: 0.07,
            lugs: 55.0,
            land: 0.21,
            tread: 55.0,
            rim: 6.0e6,
            band: 0.90,
            ..base
        },
        Class::Aircraft => {
            Constants { cornering: 17.5, slip: 17.1, friction: 0.88, rolling: 0.020, fall: 0.08, rim: 4.0e6, ..base }
        }
    }
}

/// The aspect a size without a series takes.
fn default_aspect(class: Class, d: &Designation) -> f64 {
    match class {
        Class::Aircraft => 0.96,
        Class::EarthMover if d.inch => {
            let inches = d.width.value() / INCH;
            if libm::fabs(inches - libm::round(inches)) < 1e-6 { 0.95 } else { 0.825 }
        }
        _ => 0.82,
    }
}

/// The placard pressure a class takes, bar.
fn placard(class: Class, d: &Designation, fast: bool) -> f64 {
    let flex = match d.prefix {
        Prefix::ImprovedFlexion => 0.8,
        Prefix::VeryHighFlexion => 0.6,
        _ => 1.0,
    };
    let bar = match class {
        Class::Passenger if fast => 2.5,
        Class::Passenger => 2.2,
        Class::LightTruck => 3.5,
        Class::Truck => 9.0,
        Class::Agricultural => 1.6,
        Class::EarthMover if d.inch => 4.5,
        Class::EarthMover => 9.0,
        Class::Aircraft => 2.9 / 6.0 * f64::from(d.plies.unwrap_or(6)),
    };
    bar * flex
}

/// The TRA entries this crate holds, for sizes rated by plies or stars rather than a load index: (width in, rim in,
/// plies, stars, rated kg). The aircraft 6.00-6 6PR is TRA's 1,750 lb; the loader's 23.5R25 ** is the design's
/// 107.0 kN (10,900 kg), not checked against TRA's book (§176).
const TRA: [(f64, f64, u8, u8, f64); 2] = [(6.00, 6.0, 6, 0, 1750.0 * 0.453_592_37), (23.5, 25.0, 0, 2, 10_900.0)];

impl Generated {
    /// Its crown: a radial's belt holds its cross-section at about its width, the middle of `tyres.md` §2.2's 0.5 to 1.5; a
    /// bias tyre's is as round as its cavity, half of it.
    #[must_use]
    pub const fn crown(&self) -> Crown {
        let share = match self.construction {
            Construction::Radial => 1.0,
            Construction::Bias => 0.5,
        };
        Crown { free_radius: self.free, crown_radius: Meters::new(share * self.width.value()), tread_width: self.tread }
    }

    /// The same size with inserts in its sidewalls that carry it without air ([`runflat`]): stiffer, its rim sooner on them.
    #[must_use]
    pub fn run_flat(mut self) -> Self {
        let (per, p0) = (self.spring.per_pascal, self.placard.value());
        self.spring.carcass = runflat::CARCASS / (1.0 - runflat::CARCASS) * per * p0;
        self.spring.rim_travel = Meters::new(runflat::TRAVEL * (self.free.value() - 0.5 * self.rim.value()));
        self.run_flat = true;
        self
    }

    /// The bead it has: its class's, or one that stays on its rim without air.
    #[must_use]
    pub const fn bead(&self) -> Bead {
        if self.run_flat { Bead::RUN_FLAT } else { self.class.bead() }
    }

    /// The tyre a designation describes, as its own class says, or as `class`.
    #[must_use]
    pub fn from(d: &Designation, class: Option<Class>) -> Option<Self> {
        let class = class.unwrap_or_else(|| Class::of(d));
        let c = constants(class, d);
        let fast = d.high_speed || d.speed.is_some_and(|v| v.value() >= 270.0 / 3.6 - 1e-9);
        let w = d.width.value();
        let rim = d.rim * INCH;
        let (free, aspect) = match d.outer {
            Some(od) => (0.5 * od.value(), (0.5 * (od.value() - rim) / w).max(0.0)),
            None => {
                let a = d.aspect.unwrap_or_else(|| default_aspect(class, d));
                (0.5 * rim + a * w, a)
            }
        };
        if !(w > 0.0 && free > 0.5 * rim && aspect > 0.0) {
            return None;
        }
        let p0 = Pascals::from_bar(placard(class, d, fast));
        let (rhyne, share) = if d.construction == Construction::Radial { (2.346, 0.12) } else { (2.10, 0.22) };
        let sidewall = free - 0.5 * rim;
        let spring = VerticalSpring::rhyne(
            (Meters::new(w), Meters::new(free)),
            rhyne,
            (share, p0),
            (Meters::new(0.80 * sidewall), c.rim),
        );
        let table = d.load.first().copied().flatten().and_then(load_index).map(|kg| kg.value() * G);
        let tra = TRA
            .iter()
            .find(|&&(tw, tr, plies, stars, _)| {
                d.inch
                    && libm::fabs(w / INCH - tw) < 1e-6
                    && libm::fabs(d.rim - tr) < 1e-9
                    && d.plies.unwrap_or(0) == plies
                    && d.stars == stars
            })
            .map(|&(.., kg)| kg * G);
        let (rated, rated_exact) = match table.or(tra) {
            Some(f) => (f, true),
            // Estimated: the load at a fifth of the section height's deflection, 0.21 h at the placard.
            None => (spring.stiffness(p0) * 0.21 * sidewall, false),
        };
        let fz0 = 0.65 * rated;
        let shape = 0.55 / aspect;
        let construction = if d.construction == Construction::Radial { 1.0 } else { 0.78 };
        let n_alpha = c.cornering * libm::pow(shape, 0.45) * construction * c.void;
        let n_kappa = c.slip * libm::pow(shape, 0.30) * c.void;
        let c1 = n_alpha / libm::sin(2.0 * libm::atan(1.0 / c.peak));
        let rated_speed = d.speed.unwrap_or(MetersPerSecond::new(if fast { 300.0 / 3.6 } else { 160.0 / 3.6 }));
        let load = LoadLaw {
            nominal_load: Newtons::new(fz0),
            nominal_pressure: p0,
            friction: [
                static_friction(c.friction, n_kappa, &Savkoor::DRY, TEST_SPEED, Axis::Along),
                static_friction(ACROSS * c.friction, n_alpha, &Savkoor::DRY, TEST_SPEED, Axis::Across),
            ],
            friction_fall: c.fall,
            cornering: [c1, c.peak],
            slip: [n_kappa, 0.1],
            pressure: [0.0, 0.0],
        };
        let rolling = RollingResistance {
            coefficient: c.rolling,
            pressure_exponent: -0.4,
            load_exponent: 0.92,
            speed: [GILLESPIE_SPEED, 0.0],
            rated: rated_speed,
            nominal_load: Newtons::new(fz0),
            nominal_pressure: p0,
        };
        Some(Self {
            class,
            construction: d.construction,
            free: Meters::new(free),
            width: Meters::new(w),
            rim: Meters::new(rim),
            aspect,
            rated: Newtons::new(rated),
            rated_exact,
            placard: p0,
            spring,
            load,
            rolling,
            lugs: Meters::new(c.lugs * 1e-3),
            land: c.land,
            tread_depth: Meters::new(c.tread * 1e-3),
            tread: Meters::new(c.band * w),
            run_flat: false,
        })
    }
}
