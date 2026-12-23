//! A spread footing on its soil: a bridge pier's, a pylon's or a crane base's (`terrain.md` §3.11).
//!
//! The footing's underside is a grid of cells. Each presses on the soil under it as Terzaghi's subgrade does, so many newtons to the cubic metre, up to what the soil bears
//! ([`kn_terrain_soil::capacity`]), past which it sinks for good; and holds on sideways by friction. A cell whose soil has gone, washed or dug away, holds nothing. So a footing that loses
//! its ground at one end leans that way before it goes.

use kn_math::{DVec3, det};
use kn_physics::{BodyId, ExternalKind, ExternalRowId, RowSide, World};
use kn_terrain_soil::{Footing, capacity};
use kn_units::{Meters, Pascals, PascalsPerMeter, Radians};

/// The soil a footing stands on.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bearing {
    /// Its cohesion and friction angle, under water where it is.
    pub cohesion: Pascals,
    /// That friction angle.
    pub friction: Radians,
    /// Its unit weight, its buoyant one under water.
    pub weight: PascalsPerMeter,
    /// Its modulus of subgrade reaction under a footing this wide.
    pub subgrade: PascalsPerMeter,
}

/// The damping of a cell's soil, of critical for the load on it (radiation into the ground: a third to a half, F. E. Richart, J. R. Hall and R. D. Woods, *Vibrations of Soils and Foundations*, 1970).
const DAMPED: f64 = 0.4;
const G: f64 = 9.806_65;

/// A cell of its underside.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Cell {
    /// Its middle, in the body's axes.
    at: DVec3,
    /// Its rows: up, and along the world's `x` and `z`.
    rows: [ExternalRowId; 3],
    /// Where its soil's top lies, and where on it the cell holds on, m (world); none yet.
    rests: Option<DVec3>,
    /// How hard it presses, N.
    presses: f64,
}

/// A footing.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Spread {
    body: BodyId,
    size: [Meters; 2],
    cells: Vec<Cell>,
    /// A cell's area, m².
    area: f64,
    /// Its soil.
    pub soil: Bearing,
}

impl Spread {
    /// The underside of `body`, `size` along its `x` and `z` about the point `under` (its axes), in `count` cells. None where the world refused a row.
    pub fn new(
        world: &mut World,
        body: BodyId,
        (under, size): (DVec3, [Meters; 2]),
        count: [u32; 2],
        soil: Bearing,
    ) -> Option<Self> {
        let [long, wide] = size.map(Meters::value);
        let [along, across] = count.map(|n| f64::from(n.max(1)));
        let area = long * wide / (along * across);
        let stiff = soil.subgrade.value() * area;
        let mut cells = Vec::new();
        for i in 0..count[0].max(1) {
            for j in 0..count[1].max(1) {
                let share = |n: u32, of: f64| (f64::from(n) + 0.5) / of - 0.5;
                let at = under + DVec3::new(share(i, along) * long, 0.0, share(j, across) * wide);
                let mut row = |way: DVec3| {
                    let point = world.pose(body)?.transform_point(at);
                    let side = [RowSide::Body { body, force: way, point, moment: DVec3::ZERO }];
                    let kind = ExternalKind::Compliant {
                        stiffness: stiff,
                        damping: 0.0,
                        position: 0.0,
                        least: 0.0,
                        most: 0.0,
                    };
                    world.add_external_row(&side, kind).ok()
                };
                let rows = [row(DVec3::Y)?, row(DVec3::X)?, row(DVec3::Z)?];
                cells.push(Cell { at, rows, rests: None, presses: 0.0 });
            }
        }
        Some(Self { body, size, cells, area, soil })
    }

    /// What the soil bears under it, with so much cover beside it.
    #[must_use]
    pub fn bears(&self, cover: Meters) -> Pascals {
        let [a, b] = self.size;
        capacity(&Footing::new(a, b), cover, self.soil.cohesion, self.soil.friction, self.soil.weight)
    }

    /// Before a step: the soil's top is `level` at a place, no higher than it was pressed to, and `cover` lies on it beside the footing. False where the world refused a row.
    pub fn prepare(&mut self, world: &mut World, level: &dyn Fn(f64, f64) -> f64, cover: Meters) -> bool {
        let flat = self.bears(cover).value() * self.area;
        let breadth = det::min(self.size[0].value(), self.size[1].value());
        let stiff = self.soil.subgrade.value() * self.area;
        let slides = det::tan(self.soil.friction.value() * 2.0 / 3.0);
        let Some(pose) = world.pose(self.body) else { return false };
        let mut fine = true;
        for cell in &mut self.cells {
            let point = pose.transform_point(cell.at);
            let top = level(point.x, point.z);
            let most = flat * beside_a_fall(top, |x, z| level(point.x + breadth * x, point.z + breadth * z), breadth);
            let mut rests = cell.rests.unwrap_or(DVec3::new(point.x, top, point.z));
            rests.y = det::min(rests.y, top);
            // Pressed past what it bears, it goes down for good.
            rests.y = det::min(rests.y, point.y + most / stiff);
            cell.presses = det::clamp(stiff * (rests.y - point.y), 0.0, most);
            let damping = 2.0 * DAMPED * det::sqrt(stiff * cell.presses / G);
            let holds = slides * cell.presses;
            let reach = holds / stiff;
            rests.x = point.x + det::clamp(rests.x - point.x, -reach, reach);
            rests.z = point.z + det::clamp(rests.z - point.z, -reach, reach);
            cell.rests = Some(rests);
            let off = point - rests;
            for ((row, way), (position, least, most)) in cell.rows.iter().zip([DVec3::Y, DVec3::X, DVec3::Z]).zip([
                (off.y, 0.0, most),
                (off.x, -holds, holds),
                (off.z, -holds, holds),
            ]) {
                let side = [RowSide::Body { body: self.body, force: way, point, moment: DVec3::ZERO }];
                let kind = ExternalKind::Compliant { stiffness: stiff, damping, position, least, most };
                fine &= world.set_external_row_sides(*row, &side) && world.set_external_row(*row, kind);
            }
        }
        fine
    }

    /// The share of its underside that presses on soil, and how hard the hardest pressed of it does.
    #[must_use]
    pub fn stands(&self) -> (f64, Pascals) {
        let pressed = self.cells.iter().filter(|c| c.presses > 0.0).count();
        let hardest = self.cells.iter().map(|c| c.presses).fold(0.0, f64::max);
        let share = |n: usize| f64::from(u32::try_from(n).unwrap_or(0));
        (share(pressed) / share(self.cells.len().max(1)), Pascals::new(hardest / self.area))
    }
}

/// The share of its bearing capacity that soil keeps where the ground falls away: Vesić's `(1 − tan β)²` (in Winterkorn and Fang, *Foundation Engineering Handbook*, 1975, ch. 3), the ground's
/// slope read as its mean fall to the lowest of four places a footing's breadth away (estimate).
fn beside_a_fall(top: f64, level: impl Fn(f64, f64) -> f64, breadth: f64) -> f64 {
    let ways = [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)];
    let low = ways.into_iter().map(|(x, z)| level(x, z)).fold(top, f64::min);
    let keeps = 1.0 - det::min((top - low) / breadth, 1.0);
    keeps * keeps
}

#[cfg(test)]
mod tests {
    use kn_math::DQuat;
    use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
    use kn_units::KilogramsPerCubicMeter;

    use super::*;

    const SAND: Bearing = Bearing {
        cohesion: Pascals::new(0.0),
        friction: Radians::new(0.576),
        weight: PascalsPerMeter::new(10_000.0),
        subgrade: PascalsPerMeter::new(25e6),
    };

    /// A block 2 m by 6 m and 5 m high of concrete on sand.
    fn block(world: &mut World) -> (BodyId, Spread) {
        let size = DVec3::new(2.0, 5.0, 6.0);
        let made = Material { density: KilogramsPerCubicMeter::new(2_400.0), ..Material::CONCRETE };
        let body = world.add_body(&BodyDesc::dynamic(Shape::cuboid(size), made, Pose::at(DVec3::Y * 2.5))).unwrap();
        let under = (DVec3::Y * -2.5, [Meters::new(2.0), Meters::new(6.0)]);
        (body, Spread::new(world, body, under, [4, 6], SAND).unwrap())
    }

    /// 1.41 MN on 12 m² is 118 kPa, which 25 MN/m³ give at 4.7 mm; sand at 33° with nothing beside it bears more.
    #[test]
    fn it_settles_by_hand_and_stands() {
        let mut world = World::new(Settings::default());
        let (body, mut footing) = block(&mut world);
        for _ in 0..960 {
            assert!(footing.prepare(&mut world, &|_, _| 0.0, Meters::new(0.0)));
            world.step();
        }
        let sunk = 2.5 - world.pose(body).unwrap().position.y;
        let (share, hardest) = footing.stands();
        println!(
            "{:.2} mm, {share}, {:.0} kPa of {:.0}",
            sunk * 1e3,
            hardest.value() / 1e3,
            footing.bears(Meters::new(0.0)).value() / 1e3
        );
        assert!((sunk - 2_400.0 * 5.0 * 9.806_65 / 25e6).abs() < 1e-4 && share > 0.99);
        assert!(world.pose(body).unwrap().rotation.angle_between(DQuat::IDENTITY) < 1e-6);
    }

    /// Its ground taken from one end by degrees, the rest at repose, it leans that way and goes over. By hand, all of 305 kPa but `(1 − 0.65 (1 − x/2))²` of it in the first 2 m from the edge:
    /// those bear 299 kN a metre of width, 1.25 m from it on average, and with what balances them about the block's middle they hold up its 706 kN until 0.93 m of its 6 are bare, at −2.07 m.
    #[test]
    fn it_leans_towards_the_end_that_lost_its_ground_and_falls() {
        let mut world = World::new(Settings::default());
        let (body, mut footing) = block(&mut world);
        let mut gone = -3.0;
        let lean = |world: &World| world.pose(body).unwrap().rotation * DVec3::Y;
        // 0.15 m of its length a second, until it leans past 3°.
        while lean(&world).z > -0.05 && gone < 3.0 {
            footing.prepare(&mut world, &|_, z| (0.65 * (z - gone)).min(0.0), Meters::new(0.0));
            world.step();
            gone += 0.15 / 240.0;
        }
        let held = gone;
        for _ in 0..480 {
            footing.prepare(&mut world, &|_, z| (0.65 * (z - gone)).min(0.0), Meters::new(0.0));
            world.step();
        }
        let tip = lean(&world);
        println!("held until {held:.2} m, leans {tip:.2}");
        assert!((held + 2.07).abs() < 0.12 && tip.z < -0.3 && tip.x.abs() < 0.05);
    }
}
