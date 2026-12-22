//! The three-node network (`tyres.md` §4.1; after Farroni et al., *Meccanica* 49(3), 2014):
//!
//! ```text
//! C_s dT_s/dt = Q_slide − G_sc (T_s − T_c) − G_sr(v) (T_s − T_road) − G_sa(v) (T_s − T_air)
//! C_c dT_c/dt = Q_hyst  + G_sc (T_s − T_c) − G_cg (T_c − T_g) − G_ca(v) (T_c − T_air) + G_cr (T_rim − T_c)
//! C_g dT_g/dt =           G_cg (T_c − T_g) + G_gr (T_rim − T_g)
//! ```
//!
//! with forced convection `h(v) = 8 + 14 |v|^0.8` W/(m²·K), three times that in standing water, and the patch's
//! conduction into the road `G_sr = A_patch e √(|v| / (2a) + 0.5)`. One backward-Euler step is a symmetric 3×3 linear
//! solve (Cramer's rule): unconditionally stable, and run at 60 Hz since every time constant is a second or more.
//!
//! The capacities and conductances come from the tyre's size and rubber's properties (§172); the design gives the
//! network but not its numbers.

use kn_units::{Kelvin, Meters, MetersPerSecond, Seconds, SquareMeters, Watts};

/// Rubber's density, kg/m³.
const RUBBER_DENSITY: f64 = 1150.0;
/// Rubber's specific heat, J/(kg·K).
const RUBBER_HEAT: f64 = 1900.0;
/// Rubber's conductivity, W/(m·K).
const RUBBER_CONDUCTIVITY: f64 = 0.25;
/// Air's specific heat at constant volume, J/(kg·K).
pub const AIR_HEAT: f64 = 718.0;
/// The surface node's depth.
const SURFACE_DEPTH: f64 = 1.5e-3;
/// The carcass and remaining tread's mean thickness.
const CARCASS_DEPTH: f64 = 10e-3;
/// The cavity's inner convection, W/(m²·K).
const INNER_CONVECTION: f64 = 30.0;
/// The width of each bead's seat on the rim.
const BEAD_SEAT: f64 = 0.02;
/// Rubber on asphalt in sliding contact: `2 / √π` times the two effusivities in series, W·s^½/(m²·K).
const ROAD_EFFUSIVITY: f64 = 526.0;

/// The three temperatures.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Temperatures {
    /// The tread surface, `T_s`.
    pub surface: Kelvin,
    /// The carcass and bulk tread, `T_c`.
    pub carcass: Kelvin,
    /// The inflation gas, `T_g`.
    pub gas: Kelvin,
}

impl Temperatures {
    /// All three at `t`.
    #[must_use]
    pub const fn at(t: Kelvin) -> Self {
        Self { surface: t, carcass: t, gas: t }
    }

    /// The temperature the grip window reads, `0.7 T_s + 0.3 T_c`.
    #[must_use]
    pub fn grip(&self) -> Kelvin {
        Kelvin::new(0.7 * self.surface.value() + 0.3 * self.carcass.value()).unwrap_or(self.carcass)
    }
}

/// The heat put in over a step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Heat {
    /// Into the surface: `η_s |F_sl · v_s|`.
    pub slide: Watts,
    /// Into the carcass: `F_rr |v_x| + c_z δ̇²`.
    pub hysteresis: Watts,
}

/// The share of sliding work that stays in the tread (the rest goes into the road).
pub const SLIDE_SHARE: f64 = 0.65;

impl Heat {
    /// The heat of a tread sliding with power `sliding` (`|F_sl · v_s|`) and rolling with power `rolling`
    /// (`F_rr |v_x| + c_z δ̇²`).
    #[must_use]
    pub fn of(sliding: Watts, rolling: Watts) -> Self {
        Self { slide: Watts::new(SLIDE_SHARE * sliding.value().abs()), hysteresis: Watts::new(rolling.value().abs()) }
    }
}

/// What lies around the tyre.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Surroundings {
    /// The air.
    pub air: Kelvin,
    /// The road's surface.
    pub road: Kelvin,
    /// The rim, which the brakes heat.
    pub rim: Kelvin,
    /// The speed over the ground.
    pub speed: MetersPerSecond,
    /// The patch's half-length.
    pub half_length: Meters,
    /// The patch's area; zero when off the ground.
    pub patch: SquareMeters,
    /// Whether standing water cools the tyre.
    pub wet: bool,
}

/// A tyre's thermal network.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ThermalNetwork {
    /// The capacities `[C_s, C_c, C_g]`, J/K.
    pub capacity: [f64; 3],
    /// Surface to carcass `G_sc`, W/K.
    pub surface_carcass: f64,
    /// Carcass to gas `G_cg`, W/K.
    pub carcass_gas: f64,
    /// Carcass to rim `G_cr`, W/K.
    pub carcass_rim: f64,
    /// Gas to rim `G_gr`, W/K.
    pub gas_rim: f64,
    /// The areas the air sweeps, `[tread, sidewalls]`, m².
    pub exposed: [f64; 2],
}

impl ThermalNetwork {
    /// The network of a tyre `width` wide with free radius `free`, rim diameter `rim`, tread `tread` wide and `air`
    /// kilograms of gas.
    #[must_use]
    pub fn of(width: Meters, free: Meters, rim: Meters, tread: Meters, air: f64) -> Self {
        let (r0, rr, w, b) = (free.value(), 0.5 * rim.value(), width.value(), tread.value());
        let pi2 = 2.0 * core::f64::consts::PI;
        let crown = pi2 * r0 * b;
        let sidewalls = pi2 * (r0 * r0 - rr * rr).max(0.0);
        let inner = pi2 * r0 * w + sidewalls;
        let rim_area = pi2 * rr * w;
        let surface = crown * SURFACE_DEPTH * RUBBER_DENSITY * RUBBER_HEAT;
        let carcass = (crown + sidewalls) * CARCASS_DEPTH * RUBBER_DENSITY * RUBBER_HEAT;
        let half = 0.5 * (SURFACE_DEPTH + CARCASS_DEPTH);
        Self {
            capacity: [surface, carcass, air.max(0.0) * AIR_HEAT],
            surface_carcass: RUBBER_CONDUCTIVITY * crown / half,
            carcass_gas: INNER_CONVECTION * inner,
            carcass_rim: RUBBER_CONDUCTIVITY * 2.0 * pi2 * rr * BEAD_SEAT / CARCASS_DEPTH,
            gas_rim: INNER_CONVECTION * rim_area,
            exposed: [crown, sidewalls],
        }
    }

    /// The conductances to the surroundings: `[G_sr, G_sa, G_ca]`.
    #[must_use]
    pub fn outward(&self, around: &Surroundings) -> [f64; 3] {
        let v = around.speed.value().abs();
        let wet = if around.wet { 3.0 } else { 1.0 };
        let h = wet * (8.0 + 14.0 * libm::pow(v, 0.8));
        let a = around.half_length.value();
        let road = if a > 0.0 {
            around.patch.value().max(0.0) * ROAD_EFFUSIVITY * libm::sqrt(v / (2.0 * a) + 0.5)
        } else {
            0.0
        };
        let [crown, sidewalls] = self.exposed;
        [road, h * crown, h * sidewalls]
    }

    /// One backward-Euler step of `step` from `now` with heat `heat`.
    #[must_use]
    pub fn step(&self, now: Temperatures, heat: Heat, around: &Surroundings, step: Seconds) -> Temperatures {
        let h = step.value();
        if h.is_nan() || h <= 0.0 {
            return now;
        }
        let [cs, cc, cg] = self.capacity.map(|c| c.max(1e-9) / h);
        let [sr, sa, ca] = self.outward(around);
        let (sc, cgs, cr, gr) = (self.surface_carcass, self.carcass_gas, self.carcass_rim, self.gas_rim);
        let (air, road, rim) = (around.air.value(), around.road.value(), around.rim.value());
        // (C/h + G) T₁ = C/h T₀ + Q + G_ext T_ext, symmetric.
        let d = [cs + sc + sr + sa, cc + sc + cgs + ca + cr, cg + cgs + gr];
        let r = [
            cs * now.surface.value() + heat.slide.value() + sr * road + sa * air,
            cc * now.carcass.value() + heat.hysteresis.value() + ca * air + cr * rim,
            cg * now.gas.value() + gr * rim,
        ];
        let [ts, tc, tg] = solve(d, [sc, cgs], r);
        Temperatures {
            surface: Kelvin::new(ts).unwrap_or(now.surface),
            carcass: Kelvin::new(tc).unwrap_or(now.carcass),
            gas: Kelvin::new(tg).unwrap_or(now.gas),
        }
    }
}

/// Solves the tridiagonal symmetric system with diagonal `d` and off-diagonals `−o` by Cramer's rule.
fn solve(d: [f64; 3], o: [f64; 2], r: [f64; 3]) -> [f64; 3] {
    let [d0, d1, d2] = d;
    let [a, b] = o;
    let [r0, r1, r2] = r;
    // | d0 −a  0 |
    // | −a d1 −b |
    // | 0  −b d2 |
    let det = d0 * (d1 * d2 - b * b) - a * a * d2;
    let t0 = (r0 * (d1 * d2 - b * b) + a * (r1 * d2 + b * r2)) / det;
    let t1 = (d0 * (r1 * d2 + b * r2) + a * r0 * d2) / det;
    let t2 = (d0 * (d1 * r2 + b * r1) - a * a * r2 + a * b * r0) / det;
    [t0, t1, t2]
}
