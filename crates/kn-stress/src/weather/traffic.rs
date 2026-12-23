//! W1's and W5's hundred vehicles (`weather.md` §5.1): T5's ten crossing the island's rutted roads at 40 m/s under
//! the moving front, and ninety of C1's 4×4 pickups lapping C1's bands of asphalt, gravel, mud and snow at the map's
//! middle, `k` times both at scale `k`. The rain, the drying and the snow reach the ground under all of them; the wind
//! blows on the pickups' panels, each in the air at its own place; rain, snow and hail land on their glass, their lamps, their
//! filters and their roofs (`super::cabs`); a row of barns stands where a tenth lane would, and takes the wind off the lanes behind it; and all have a pickup's electrics, whose driver works its switches.

use kn_atmo::wind::ShelterBox;
use kn_math::DVec3;
use kn_physics::BodyId;
use kn_units::Meters;

use super::scenario::whole;
use super::storm::Grounded;
use crate::terrain::Machine;
use crate::terrain::mud::PER_LANE;
use crate::terrain::roads::joined;
use crate::traction::mixed::{OUTLINE, bands_from, crossings, pickups};

/// The lanes of C1's ten that are driven: with T5's ten vehicles, a hundred.
const LANES: [u32; 9] = [0, 1, 2, 3, 4, 5, 6, 7, 8];
/// The barns on the tenth lane: how far along it each stands, half its length, its half width and its height, m.
const BARNS: [(f64, f64); 3] = [(50.0, 12.0), (100.0, 15.0), (150.0, 12.0)];
const BARN: (f64, f64) = (5.0, 7.0);

/// A macro tile's side, m, a field's rows of macro nodes, and the pickups' first number, clear of T5's vehicles'.
const TILE: f64 = 256.0;
const ROWS: i64 = 100;
const FIRST: u32 = 1_001;

/// The vehicles at scale `k` on a map `width` wide, their rain read at `middle`.
pub(super) fn traffic(k: u32, width: f64, middle: (Meters, Meters)) -> Grounded {
    // The macro tile at the map's middle; the ground runs south from the map's north edge.
    let tile = whole(middle.0.value() / TILE);
    let corner = TILE * f64::from(u32::try_from(tile).unwrap_or(0));
    let tile = i64::try_from(tile).unwrap_or(0);
    let mut bodies: Vec<(BodyId, DVec3)> = Vec::new();
    let site = joined(
        k,
        |ground| bands_from(ground, ROWS * i64::from(k), [tile, tile]),
        |world, terrain| {
            let cars = pickups(world, (k, &LANES, PER_LANE), (FIRST, [corner, corner])).unwrap_or_default();
            crossings(terrain, k, [corner, corner]);
            bodies.extend(cars.iter().map(|(car, _)| (car.chassis(), OUTLINE)));
            let mut machines: Vec<Box<dyn Machine>> = Vec::new();
            for (car, _) in cars {
                machines.push(Box::new(car));
            }
            machines
        },
    );
    let drivers = site.machines();
    let barns = (0..k)
        .flat_map(|field| BARNS.map(|(x, half)| barn(corner + x, corner + 200.0 * f64::from(field) + 190.0, half)));
    Grounded::new(site, (Meters::new(0.0), Meters::new(width)), middle)
        .with_vehicles(&bodies, drivers)
        .built(barns.collect())
}

/// A shut barn at `x` and `z`, `half` as long either way along x.
fn barn(x: f64, z: f64, half: f64) -> ShelterBox {
    let (half_width, height) = BARN;
    ShelterBox {
        base: DVec3::new(x, 0.0, z),
        half_length: Meters::new(half),
        half_width: Meters::new(half_width),
        height: Meters::new(height),
        yaw: 0.0,
        eta: 0.15,
        open: 0.0,
        doors: None,
    }
}

#[cfg(test)]
mod tests {
    use kn_atmo::wind::shelter;
    use kn_math::DVec3;
    use kn_units::Meters;

    use super::{BARNS, barn};

    /// A south wind reaches the ninth lane's near side 9 m behind the barns at under half its strength, between two of them and three lanes on whole.
    #[test]
    fn the_barns_take_the_wind_off_the_lane_behind_them() {
        let row = BARNS.map(|(x, half)| barn(x, 190.0, half));
        let blows =
            |x: f64, z: f64| shelter(&row, DVec3::new(x, 1.0, z), Meters::new(1.0), DVec3::new(0.0, 0.0, -15.0));
        assert!((0.3..0.5).contains(&blows(50.0, 176.0)), "{}", blows(50.0, 176.0));
        assert!(blows(74.0, 176.0) == 1.0 && blows(50.0, 110.0) == 1.0);
    }
}
