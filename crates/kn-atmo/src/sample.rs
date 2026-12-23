//! One query for the whole air at a point (§6.1): the standard atmosphere under the day's offsets, moist air,
//! Sutherland viscosity and the speed of sound, icing water, and the wind as the sum of the mean wind over the terrain
//! and behind shelter, the discrete gusts and downbursts, the frozen turbulence, rotor downwash and wake vortices, in that fixed order
//! so the sum is the same on any thread. A query reads and allocates nothing; the caller fills the terrain it stands
//! on.

use kn_math::DVec3;
use kn_units::{
    Kelvin, KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds, Pascals, RadiansPerSecond, Seconds,
};

use crate::turbulence::{Drifting, scales, turbulence};
use crate::wake::{DownwashEmitter, VortexSegment};
use crate::wind::{Downburst, GustPacket, Orography, ShelterBox, churned, height_factor, mean_wind, shelter};
use crate::{SurfaceWeather, dynamic_viscosity, moist_air, speed_of_sound, standard};

/// MIL-F-8785C's reference height for the turbulence intensities' wind `W₂₀`, 20 ft, m.
const W20_HEIGHT: f64 = 6.096;
/// Icing water exists only between −40 °C and 0 °C (§2.2), K.
const ICING: (f64, f64) = (233.15, 273.15);

/// A cloud or freezing precipitation's water, from the weather (§2.2).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Cloud {
    /// Liquid water content.
    pub water: KilogramsPerCubicMeter,
    /// Median volumetric droplet diameter.
    pub droplet: Meters,
}

/// A deck of cloud over a region (§2.2): its water between two heights.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CloudDeck {
    /// The heights of its base and its top above the sea.
    pub span: [Meters; 2],
    /// Its water, liquid and ice; the liquid's share of it falls from all at 0 °C to none at −40 °C, where drops freeze of themselves
    /// (14 CFR Part 25, Appendix C's range).
    pub cloud: Cloud,
}

/// A region's air: the weather and everything moving in it, read by every query.
#[derive(Clone, Copy, Debug)]
pub struct Air<'a> {
    /// The day's sea-level offsets.
    pub weather: SurfaceWeather,
    /// Relative humidity, 0 to 1.
    pub humidity: f64,
    /// The 10 m open-terrain wind (horizontal), m/s.
    pub wind10: DVec3,
    /// The surface's roughness length.
    pub roughness: Meters,
    /// The weather's turbulence intensity aloft.
    pub high_sigma: MetersPerSecond,
    /// The water of what falls through the air.
    pub cloud: Cloud,
    /// The decks of cloud over the region.
    pub decks: [CloudDeck; 2],
    /// Walls and buildings that shelter the wind.
    pub shelters: &'a [ShelterBox],
    /// Discrete gusts in flight.
    pub gusts: &'a [GustPacket],
    /// Downbursts blowing.
    pub bursts: &'a [Downburst],
    /// The frozen turbulence as the wind has carried it, if the region has one.
    pub field: Option<Drifting<'a>>,
    /// Rotors blowing down.
    pub emitters: &'a [DownwashEmitter],
    /// Wake vortex segments.
    pub vortices: &'a [VortexSegment],
}

/// A point to sample, with what the caller's coupler read of the terrain under it.
#[derive(Clone, Copy, Debug)]
pub struct AtmoQuery {
    /// World position (y up, mean sea level 0).
    pub pos: DVec3,
    /// Ground elevation under the point.
    pub terrain_y: Meters,
    /// The terrain's shape for the wind there.
    pub orography: Orography,
    /// Span over which the turbulence's rotation is read; zero for none.
    pub char_span: Meters,
    /// A rotor that must not feel its own downwash (its index in `emitters`).
    pub exclude_emitter: Option<usize>,
}

/// The air at a point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AtmoSample {
    /// Static temperature.
    pub temperature: Kelvin,
    /// Static pressure.
    pub pressure: Pascals,
    /// Moist air density.
    pub density: KilogramsPerCubicMeter,
    /// Speed of sound in the moist air.
    pub speed_of_sound: MetersPerSecond,
    /// Sutherland viscosity.
    pub dynamic_viscosity: PascalSeconds,
    /// Relative humidity, 0 to 1.
    pub relative_humidity: f64,
    /// Dew point.
    pub dew_point: Kelvin,
    /// Supercooled liquid water content, zero outside −40 °C to 0 °C.
    pub water: KilogramsPerCubicMeter,
    /// Median volumetric droplet diameter, zero with no water.
    pub droplet: Meters,
    /// Total air velocity, m/s.
    pub wind_vel: DVec3,
    /// Half the turbulence's curl over `char_span`, world axes.
    pub wind_ang_rate: [RadiansPerSecond; 3],
}

/// The air at `query` at time `now`.
#[must_use]
pub fn sample_atmo(air: &Air<'_>, query: &AtmoQuery, now: Seconds) -> AtmoSample {
    let isa = standard(Meters::new(query.pos.y), air.weather);
    let rh = kn_math::det::clamp(air.humidity, 0.0, 1.0);
    let moist = moist_air(isa.temperature, isa.pressure, rh);
    let t = isa.temperature.value();
    let cloud = within(air, query.pos.y, t);
    let icing = (ICING.0..=ICING.1).contains(&t) && cloud.water.value() > 0.0;
    let (wind_vel, wind_ang_rate) = wind(air, query, now);
    AtmoSample {
        temperature: isa.temperature,
        pressure: isa.pressure,
        density: moist.density,
        speed_of_sound: speed_of_sound(isa.temperature, moist.gas_constant),
        dynamic_viscosity: dynamic_viscosity(isa.temperature),
        relative_humidity: rh,
        dew_point: moist.dew_point,
        water: if icing { cloud.water } else { KilogramsPerCubicMeter::ZERO },
        droplet: if icing { cloud.droplet } else { Meters::ZERO },
        wind_vel,
        wind_ang_rate,
    }
}

/// The water in the air at height `y` and `t` kelvin: the wettest of what falls and the decks it stands in.
fn within(air: &Air<'_>, y: f64, t: f64) -> Cloud {
    let liquid = kn_math::det::clamp((t - ICING.0) / (ICING.1 - ICING.0), 0.0, 1.0);
    let stands = |d: &&CloudDeck| (d.span[0].value()..d.span[1].value()).contains(&y);
    air.decks.iter().filter(stands).fold(air.cloud, |most, deck| {
        let water = KilogramsPerCubicMeter::new(deck.cloud.water.value() * liquid);
        if water.value() > most.water.value() { Cloud { water, droplet: deck.cloud.droplet } } else { most }
    })
}

/// The wind at the query and the turbulence's rotation rate.
fn wind(air: &Air<'_>, q: &AtmoQuery, now: Seconds) -> (DVec3, [RadiansPerSecond; 3]) {
    let p = q.pos;
    let z_agl = Meters::new(kn_math::det::max(p.y - q.terrain_y.value(), 0.0));
    let sheltered = shelter(air.shelters, p, z_agl, air.wind10);
    let mut v = mean_wind(air.wind10, z_agl, air.roughness, &q.orography, sheltered);
    for g in air.gusts {
        v += g.at(p, now);
    }
    let mut rate = [RadiansPerSecond::new(0.0); 3];
    for burst in air.bursts {
        v += burst.at(p, z_agl, now);
    }
    if let Some(field) = &air.field {
        let w20 =
            kn_math::det::hypot(air.wind10.x, air.wind10.z) * height_factor(Meters::new(W20_HEIGHT), air.roughness);
        let mut s = scales(z_agl, MetersPerSecond::new(w20), air.high_sigma);
        // The eddies in a lee are their own, so their spread adds to the wind's as squares do.
        let churns = kn_math::det::max(q.orography.churns(z_agl), churned(air.shelters, p, z_agl, air.wind10));
        if churns > 0.0 {
            let lee = churns * kn_math::det::hypot(air.wind10.x, air.wind10.z) * height_factor(z_agl, air.roughness);
            s.sigma = s.sigma.map(|sigma| MetersPerSecond::new(kn_math::det::hypot(sigma.value(), lee)));
        }
        let gust = |at: DVec3| turbulence(field, at, &s);
        v += gust(p);
        rate = curl(gust, p, q.char_span.value());
    }
    for (i, e) in air.emitters.iter().enumerate() {
        if q.exclude_emitter != Some(i) {
            v += e.velocity_at(p, q.terrain_y);
        }
    }
    for segment in air.vortices {
        v += segment.velocity_at(p, now);
    }
    (v, rate)
}

/// Half the curl of `u` at `p` by central differences over `span` (the local rotation rate); zero for no span.
fn curl(u: impl Fn(DVec3) -> DVec3, p: DVec3, span: f64) -> [RadiansPerSecond; 3] {
    if span <= 0.0 {
        return [RadiansPerSecond::new(0.0); 3];
    }
    let h = 0.5 * span;
    let d = |axis: DVec3| (u(p + axis * h) - u(p - axis * h)) / span;
    let (dx, dy, dz) = (d(DVec3::X), d(DVec3::Y), d(DVec3::Z));
    [dy.z - dz.y, dz.x - dx.z, dx.y - dy.x].map(|c| RadiansPerSecond::new(0.5 * c))
}

#[cfg(test)]
mod tests;
