//! W1's and W5's hundred vehicles (`weather.md` §5.1): T5's ten crossing the island's rutted roads at 40 m/s under
//! the moving front, and ninety of C1's 4×4 pickups lapping C1's bands of asphalt, gravel, mud and snow at the map's
//! middle, `k` times both at scale `k`. The rain, the drying and the snow reach the ground under all of them; the wind
//! blows on the pickups' panels, each in the air at its own place; rain, snow and hail land on their glass, their lamps, their
//! filters and their roofs (`super::cabs`); and all have a pickup's electrics, whose driver works its switches.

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
    Grounded::new(site, (Meters::new(0.0), Meters::new(width)), middle).with_vehicles(&bodies, drivers)
}
