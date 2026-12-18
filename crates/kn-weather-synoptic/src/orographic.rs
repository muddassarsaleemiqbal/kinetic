//! Rain forced by hills (`weather-synoptic.md` §3.3), along a line of cells running downwind. Air lifted up a slope
//! condenses at S = C_w U dh/dx with C_w = RH ρ_vs Γ_m / γ (Smith & Barstad 2004, *J. Atmos. Sci.* 61(12), eq. 2, the
//! air taken saturated in the share RH of the column); the condensate turns to falling water and falls out over two
//! delays, τ_c and τ_f, each an upwind relaxation, so rain falls downwind of the lift and some of it is carried over
//! the crest. Descent evaporates by the same law, so the total with the background is cut at zero: P = max(P₀ + P_oro,
//! 0) (their eq. 5). Air that rained out its condensate descends drier and warmer than it rose: the föhn, the latent
//! heat of the share that fell, (Γ_d − Γ_m) times the saturated lift, times the share of the condensate that fell
//! (Wallace & Hobbs 2006, §3.7; Roe 2005, *Annu. Rev. Earth Planet. Sci.* 33).

use kn_units::{DeltaKelvin, Kelvin, KilogramsPerSquareMeterSecond, Meters, MetersPerSecond, Pascals};
use kn_weather_radiation::moist::saturation;

use crate::moisture::{DRY_LAPSE, condensation, moist_lapse};

/// The environment's lapse rate γ, K/m.
const ENVIRONMENT_LAPSE: f64 = 0.006_5;

/// The time to turn cloud into falling water and the time it takes to fall, s.
const CONVERSION: f64 = 600.0;
const FALLOUT: f64 = 600.0;

/// The gas constant of water vapour, J/(kg·K).
const VAPOUR_GAS: f64 = 461.5;

/// The air arriving at the line's upwind end.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Inflow {
    /// Its temperature at the first cell's height.
    pub temperature: Kelvin,
    /// Its relative humidity, 0 to 1.
    pub humidity: f64,
    /// Its pressure.
    pub pressure: Pascals,
    /// Its speed along the line.
    pub wind: MetersPerSecond,
    /// The rate falling from the weather system with no hills, liquid equivalent.
    pub background: KilogramsPerSquareMeterSecond,
}

/// What a cell gets from the hills.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Orographic {
    /// The rate falling there, background included.
    pub rate: KilogramsPerSquareMeterSecond,
    /// How much warmer the air is than the inflow at the same height, past a crest that rained.
    pub foehn: DeltaKelvin,
}

/// The rain and föhn along cells of ground height `heights`, `spacing` apart, in the wind's direction.
#[must_use]
pub fn along(heights: &[Meters], spacing: Meters, inflow: &Inflow) -> Vec<Orographic> {
    let (dx, u) = (spacing.value().max(1.0), inflow.wind.value().max(0.1));
    let t = inflow.temperature;
    let density = inflow.humidity.clamp(0.0, 1.0) * saturation(t).value() / (VAPOUR_GAS * t.value());
    let moist = moist_lapse(t, inflow.pressure);
    let sensitivity = density * moist / ENVIRONMENT_LAPSE;
    let start = heights.first().map_or(0.0, |h| h.value());
    let saturates = start + condensation(t, inflow.humidity).height.value();
    let (dry_step, fall_step) = (dx / (u * CONVERSION), dx / (u * FALLOUT));
    let (mut cloud, mut falling, mut previous, mut crest) = (0.0, 0.0, start, start);
    let (mut condensed, mut fallen) = (0.0, 0.0);
    let mut out = Vec::with_capacity(heights.len());
    for height in heights {
        let h = height.value();
        let source = sensitivity * u * (h - previous) / dx;
        cloud = (cloud + source * dx / u) / (1.0 + dry_step);
        falling = (falling + cloud * dry_step) / (1.0 + fall_step);
        let rain = falling / FALLOUT;
        let total = (inflow.background.value() + rain).max(0.0);
        crest = crest.max(h);
        condensed += source.max(0.0);
        fallen += (total - inflow.background.value()).max(0.0);
        let efficiency = if condensed > 0.0 { (fallen / condensed).min(1.0) } else { 0.0 };
        let warming = (DRY_LAPSE - moist) * (crest - saturates).max(0.0) * efficiency;
        out.push(Orographic {
            rate: KilogramsPerSquareMeterSecond::new(total),
            foehn: DeltaKelvin::new(if h < crest { warming } else { 0.0 }),
        });
        previous = h;
    }
    out
}
