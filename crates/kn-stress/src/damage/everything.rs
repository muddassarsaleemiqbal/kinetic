//! DW6, everything at once (`damage-wear.md` §5.1): at ×1, a 25,000-part structure collapsing (five of DW1's girder
//! lines), a lane of 25 cars piling up (DW2's lane, its first 16 at full detail), 20 cranes and excavators fatiguing
//! (DW3), 50 working vehicles wearing (DW4) and 4 fires fought under loaded steel (DW5), as crews in one world, each
//! on its own ground far enough from the others that nothing of one reaches another.
//!
//! The design couples the scene to the terrain and the water too. Here each crew keeps the ground its own scene stands
//! on: the terrain's and the water's costs are measured in their own scenes (plan 1.17, 1.21), and DW6 measures the
//! damage and wear crates' time when all their kinds run in one world.

use kn_math::DVec3;

use super::collapse::Structure;
use super::cranes::Cranes;
use super::crew::Scene;
use super::fires::Fires;
use super::fleet::Fleet;
use super::pileup::PileUp;

/// Where each crew stands, m: the structure's ground runs 80 m before its first column and 80 m past its last, the
/// cranes' rows, the fires' grid and the cars' lane (520 m of cars behind their leader) lie along x beyond it, and the
/// fleet's hill, 200 m up, beyond the cranes.
const STRUCTURE: DVec3 = DVec3::ZERO;
const CRANES: DVec3 = DVec3::new(-600.0, 0.0, 0.0);
const FIRES: DVec3 = DVec3::new(600.0, 0.0, 0.0);
const CARS: DVec3 = DVec3::new(2000.0, 0.0, 0.0);
const FLEET: DVec3 = DVec3::new(-2000.0, 0.0, 0.0);

/// DW6 at `scale`: each part of the scene `scale` times over.
#[must_use]
pub fn dw6(scale: u32) -> Scene {
    let n = scale.max(1);
    let mut scene = Scene::new();
    let world = scene.world_mut();
    let structure = Structure::new(world, 5 * n, STRUCTURE);
    let cars = PileUp::new(world, n, CARS);
    let cranes = Cranes::new(world, (10 * n, 0xD6), CRANES);
    let fleet = Fleet::new(world, (50 * n, 0xD6), FLEET);
    let sites = usize::try_from(n).unwrap_or(1);
    let fires = Fires::new(world, (4 * sites, sites), FIRES);
    scene.add(Box::new(structure));
    scene.add(Box::new(cars));
    scene.add(Box::new(cranes));
    scene.add(Box::new(fleet));
    scene.add(Box::new(fires));
    scene
}
