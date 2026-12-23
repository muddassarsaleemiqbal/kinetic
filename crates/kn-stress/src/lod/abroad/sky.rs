//! The weather laid along the far world's routes (`lod-systems.md` §3.1, "the 0.1 Hz synoptic cell lookup"): each route a ring round the middle of the weather's map, its road, rail and sea in the
//! wind at 10 m that the pressure there drives, its airway in the wind aloft, and its sea drifting with the wind.

use kn_couple_lod::ringed;
use kn_lod_systems::StatWorld;
use kn_math::{DVec3, det};
use kn_units::{KilogramsPerCubicMeter, Meters, Seconds};
use kn_weather_synoptic::SynopticDriver;
use kn_weather_synoptic::wind::{Wind, geostrophic, surface};

use super::LANES;

/// The map's latitude, degrees, and the air's density at its ground, kg/m³.
const LATITUDE: f64 = 50.0;
const AIR: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1.225);
/// A route's stretches, each with the wind at its own middle.
const STRETCHES: u32 = 48;
/// The wind at a truck's or a train's middle, 2 m up, over that at 10 m: `(2 / 10)^(1/7)`.
const LOW: f64 = 0.795;
/// How fast the sea's upper metres go before a steady wind, of it: about half the 3 % that its very surface does (J. E. Weber, *J. Physical Oceanography* 13, 1983; the half is an estimate).
const DRIFTS: f64 = 0.015;

/// Lays the wind that `sky` has at `time` along `world`'s routes, and the sea's drift in it.
pub fn weathered(world: &mut StatWorld, sky: &SynopticDriver, time: Seconds) {
    let middle = 0.5 * sky.settings().world.value();
    let latitude = kn_units::Radians::new(LATITUDE.to_radians());
    let aloft = |at: DVec3| {
        let (_, slope) = sky.pressure(time, Meters::new(middle + at.x), Meters::new(middle - at.z));
        geostrophic(slope, AIR, latitude)
    };
    let laid = |w: Wind, share: f64| DVec3::new(w.east.value(), 0.0, -w.north.value()) * share;
    for lane in [0, LANES, LANES + 1, LANES + 2] {
        let length = world.route(lane).ring.length();
        let blows = ringed(length, STRETCHES, |at| {
            let high = aloft(at);
            match lane.checked_sub(LANES) {
                Some(2) => (laid(high, 1.0), DVec3::ZERO),
                Some(1) => {
                    let low = surface(high, 1.0, latitude);
                    // Deflected to the wind's right, north of the equator, by some 15°.
                    let (s, c) = det::sin_cos(core::f64::consts::PI / 12.0);
                    let w = laid(low, DRIFTS);
                    (laid(low, 1.0), DVec3::new(c * w.x - s * w.z, 0.0, s * w.x + c * w.z))
                }
                _ => (laid(surface(high, 0.0, latitude), LOW), DVec3::ZERO),
            }
        });
        world.blow(lane, blows);
    }
}
