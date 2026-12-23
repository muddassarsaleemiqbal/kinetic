//! Bench 15 (decisions §1051 to §1056): a 16 t wheel loader on a rolled gravel yard, taking a stockpile of gravel away bucket by bucket and
//! tipping it on a heap beside; its driver loads on the Y that loaders work in, or a person has its wheel, its levers and its pedals.

use kn_math::DVec3;
use kn_physics::{Pose, Settings, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::SoilKind;

use super::super::{Machine, Site};
use crate::machines::loader::{Cabs, Loader, Worker, yard};

/// Where its front axle stands at first, m along, and how its arms are held, rad.
const STANDS: f64 = -1.0;
const HELD: f64 = -0.6;

/// From behind the Y's foot, between the pile and the tip: where it is seen from, what is looked at, and how much of the ground is drawn, m across.
pub(super) const LOOKS: ([DVec3; 2], f64) = ([DVec3::new(-13.0, 8.0, 12.0), DVec3::new(0.0, 0.5, -1.5)], 46.0);

/// The bench, and its loader's cab.
pub(crate) fn bench() -> (Site, Cabs) {
    let mut world = World::new(Settings::default());
    let mut terrain = Terrain::new(yard::floor());
    let placed = yard::pile(&mut terrain, SoilKind::Gravel);
    let loader = Loader::new(&mut world, (1, Pose::at(DVec3::X * STANDS)), HELD).map(|l| Worker::new(l, &world));
    let cabs = Cabs::of(&loader);
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    if let Some(l) = loader {
        machines.push(Box::new(l));
    }
    (Site::new(world, terrain, Weather::default(), machines).with_placed(placed), cabs)
}
