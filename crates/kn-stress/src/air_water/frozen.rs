//! The frozen lake (`air-water.md` §8.2, bench 5): three of AW4's 4×4s cross a lake 3 m deep, each on ice of its own
//! (`kn_couple_air_water::IceSheet`), grown at −10 °C over so many nights (`kn_weather_surface::LakeIce`). On two weeks' ice the first drives
//! across. On five nights' the second creeps over it as it cracks. The third starts over the same ice as slowly and then hurries, at the speed of the wave it raises in the
//! water under it, which bends the ice further than its weight does, and it goes through: its edge breaks away under its wheels, its
//! engine draws the lake and it settles on the bottom among the floes.

use kn_couple_air_water::{IceSheet, Medium};
use kn_math::DVec3;
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::{
    Kelvin, KilogramsPerCubicMeter, KilogramsPerSquareMeter, Meters, MetersPerSecond, Newtons, PascalSeconds, Seconds,
    WattsPerSquareMeter,
};
use kn_weather_surface::{LakeIce, Load};

use super::boat::GRAVITY;
use super::fleet::PER_FRAME;
use super::truck::{Truck, Underfoot};
use crate::seen::Roll;

/// The lake's two shores along the trucks' way and its depth, m.
pub const SHORES: [f64; 2] = [8.0, 62.0];
const DEEP: Meters = Meters::new(3.0);
/// The lanes: their middles across it, m, the nights at −10 °C each one's ice has grown, and how fast its truck goes, m/s, over the first
/// of it and from there on: the last at its ice's own wave's speed.
const LANES: [(f64, u32, [Option<f64>; 2]); 3] =
    [(-9.0, 14, [Some(8.0); 2]), (0.0, 5, [Some(2.0); 2]), (9.0, 5, [Some(3.0), None])];
/// Where the last one's driver hurries on, m along the way.
const HURRIES: f64 = 24.0;
/// How far the ice's top lies under the shores, m.
const LOW: f64 = 0.02;
/// How far under the drawn ground the shores' and the bed's bodies lie, m, and how thick they are.
const UNDER: [f64; 2] = [0.06, 4.0];
/// How far past the shore a truck stops, m.
const ASHORE: f64 = 2.0;
/// How wide each lane's ice is, m.
const WIDE: f64 = 8.6;
/// Rubber's friction on cold ice, as a road's under black ice.
const GRIP: f64 = 0.12;
/// A tyre's footprint, m: a radius of as much area.
const FOOT: Meters = Meters::new(0.11);
/// How far over the ice a wheel's mount has to stand to be on it: a truck lying lower is beside it, m.
const OVER: f64 = 0.35;

/// How a truck gets on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crossing {
    /// Its ice's thickness, and how many nights that took.
    pub ice: Meters,
    /// Those nights.
    pub nights: u32,
    /// How far along its way it is and how high its chassis stands, m.
    pub at: [f64; 2],
    /// Its speed ahead, m/s, and the speed of its ice's wave.
    pub speed: f64,
    /// That wave's.
    pub wave: f64,
    /// The share of its strength that is asked of the ice, and how many times it has cracked.
    pub asked: f64,
    /// Those cracks.
    pub cracks: u32,
    /// How many floes are broken out of it.
    pub floes: usize,
    /// Whether its engine runs.
    pub running: bool,
}

/// One lane: its truck and its ice.
struct Lane {
    truck: Truck,
    ice: IceSheet,
    nights: u32,
    hurries: f64,
}

/// The lake.
pub struct Frozen {
    world: World,
    lanes: Vec<Lane>,
    medium: Medium,
}

/// The ice that `nights` at −10 °C grow on open water at its freezing point, no snow on it.
fn grown(nights: u32) -> Meters {
    let (Some(water), Some(air)) = (Kelvin::from_celsius(0.0), Kelvin::from_celsius(-10.0)) else { return DEEP };
    let mut lake = LakeIce::open(DEEP, water);
    let (dark, bare) = (WattsPerSquareMeter::new(0.0), KilogramsPerSquareMeter::new(0.0));
    for _ in 0..nights * 24 {
        lake.step(air, dark, bare, Seconds::new(3_600.0));
    }
    lake.ice
}

/// What a truck finds at `p`: the shores' road, its ice while that is whole and it stands on it, or the lake.
fn under(ice: &IceSheet, p: DVec3) -> Underfoot {
    let ashore = !(SHORES[0]..SHORES[1]).contains(&p.x);
    match ice.top(p.x, p.z) {
        _ if ashore && p.y > OVER => Underfoot::ROAD,
        Some(top) if p.y > top + OVER => Underfoot { bed: top, grip: Some(GRIP), ..Underfoot::ROAD },
        // In the lake, or against its bank.
        _ => Underfoot { level: ice.level, bed: -DEEP.value(), ..Underfoot::ROAD },
    }
}

impl Default for Frozen {
    fn default() -> Self {
        Self::new()
    }
}

impl Frozen {
    /// The trucks on the near shore, rolling.
    #[must_use]
    pub fn new() -> Self {
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        let lanes = LANES.into_iter().zip(1_u32..).filter_map(|((z, nights, speeds), group)| {
            let thick = grown(nights);
            // Its top lies a little under the shores.
            let level = -LOW - 0.083 * thick.value();
            let corner = [SHORES[0], z - 0.5 * WIDE];
            let ice = IceSheet::new((corner, [SHORES[1] - SHORES[0], WIDE]), level, [thick, DEEP]);
            let speeds = speeds.map(|s| s.unwrap_or_else(|| ice.sheet().critical().value()));
            let mut truck = Truck::add(&mut world, DVec3::Z * z, speeds[0], false, group)?;
            truck.cruise = speeds[0];
            Some(Lane { truck, ice, nights, hurries: speeds[1] })
        });
        let lanes = lanes.collect();
        // The shores and the bed, for what lies on its chassis.
        let [near, far] = SHORES;
        for (from, to, top) in [(near - 40.0, near, 0.0), (near, far, -DEEP.value()), (far, far + 40.0, 0.0)] {
            let [under, thick] = UNDER;
            let slab = Shape::cuboid(DVec3::new(to - from, thick, 60.0));
            let at = Pose::at(DVec3::new(0.5 * (from + to), top - under - 0.5 * thick, 0.0));
            let _ = world.add_body(&BodyDesc::fixed(slab, Material::CONCRETE, at));
        }
        let medium = Medium {
            wind: DVec3::ZERO,
            density: KilogramsPerCubicMeter::new(1.342),
            viscosity: PascalSeconds::new(1.67e-5),
            sound: MetersPerSecond::new(325.0),
        };
        Self { world, lanes, medium }
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// The trucks' wheels as they stand and turn.
    #[must_use]
    pub fn wheels(&self) -> Vec<Roll> {
        self.lanes.iter().flat_map(|l| l.truck.seen(&self.world)).collect()
    }

    /// The lake's whole ice, as boxes.
    #[must_use]
    pub fn ice(&self) -> Vec<(DVec3, Pose)> {
        self.lanes.iter().flat_map(|l| l.ice.runs()).collect()
    }

    /// The lake's water's level.
    #[must_use]
    pub fn level(&self) -> f64 {
        self.lanes.iter().map(|l| l.ice.level).fold(0.0, f64::min)
    }

    /// The ground's height at `x` along the trucks' way, to draw: the shores, and the lake's bed from half a metre inside them.
    #[must_use]
    pub fn ground(x: f64) -> f64 {
        if (SHORES[0] + 0.5..SHORES[1] - 0.5).contains(&x) { -DEEP.value() } else { 0.0 }
    }

    /// One 60 fps frame: four steps.
    pub fn frame(&mut self) {
        let dt = self.world.settings().step.value();
        for _ in 0..PER_FRAME {
            for Lane { truck, ice, hurries, .. } in &mut self.lanes {
                let along = self.world.pose(truck.chassis).map_or(0.0, |p| p.position.x);
                if along > SHORES[1] + ASHORE {
                    truck.cruise = 0.0;
                } else if along > HURRIES {
                    truck.cruise = *hurries;
                }
                let speed = self.world.velocity(truck.chassis).map_or(0.0, |(v, _)| v.length());
                let stood = truck.stands.map(|(at, load)| {
                    // A wheel on the lake's bed leans on no ice.
                    let force = Newtons::new(if at.y > ice.level - OVER { load } else { 0.0 });
                    let load = Load { at: [at.x, at.z], force, foot: FOOT };
                    (load, MetersPerSecond::new(speed))
                });
                let _ = ice.step(&mut self.world, &stood);
                let course = |p: DVec3| under(ice, p);
                truck.air(&mut self.world, &self.medium, &course, dt);
                truck.wade(&mut self.world, &course);
                truck.drive(&mut self.world, &course);
            }
            self.world.step();
        }
    }

    /// How each truck gets on.
    #[must_use]
    pub fn crossings(&self) -> Vec<Crossing> {
        let read = |Lane { truck, ice, nights, .. }: &Lane| {
            let pose = self.world.pose(truck.chassis)?;
            let (v, _) = self.world.velocity(truck.chassis)?;
            Some(Crossing {
                ice: ice.thick,
                nights: *nights,
                at: [pose.position.x, pose.position.y],
                speed: v.dot(pose.rotation * DVec3::X),
                wave: ice.sheet().critical().value(),
                asked: ice.asked,
                cracks: ice.cracks,
                floes: ice.floes().count(),
                running: truck.running(),
            })
        };
        self.lanes.iter().filter_map(read).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The first two trucks reach the far shore, the second's ice cracking under it and holding; the third breaks through, at twice the
    /// second's speed and more, and lies on the bed with its engine drowned.
    #[test]
    fn a_slow_truck_crosses_where_a_quick_one_goes_through() {
        let mut lake = Frozen::new();
        let mut over = [None; 2];
        let mut most = [0.0_f64; 3];
        for n in 0..45 * 60 {
            lake.frame();
            let now = lake.crossings();
            for (k, c) in now.iter().enumerate() {
                if c.floes == 0 && (SHORES[0]..SHORES[1]).contains(&c.at[0]) {
                    most[k] = most[k].max(c.asked);
                }
                if n % 120 == 0 {
                    println!("{:.0} s, {k}: {c:.2?}", f64::from(n) / 60.0);
                }
                if k < 2 && c.at[0] > SHORES[1] + 1.0 {
                    over[k] = over[k].or(Some(n));
                }
            }
            if over.iter().all(Option::is_some) {
                break;
            }
        }
        let now = lake.crossings();
        println!("{over:?} {most:.3?} {now:.2?}");
        assert!(now[0].floes == 0 && now[1].floes == 0 && over.iter().all(Option::is_some));
        assert!(most[0] < 0.5 && now[1].cracks > 0 && now[2].speed.abs() < 1.0);
        assert!(now[2].floes > 5 && !now[2].running && now[2].at[1] < -0.5);
    }
}
