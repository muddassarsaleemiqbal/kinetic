//! A light aluminium workboat dropped off a wave (`air-water-hydro.md` §4.3, item 3): its bottom plates, between frames
//! 0.4 m apart, take the slam its own shape makes. A flat bottom bows between its frames where a V of the same plate half rides it out.

use kn_couple_air_water::HullBody;
use kn_couple_impact::Fascia;
use kn_hydro::{HydroMesh, Slamming};
use kn_impact::{Character, Panel};
use kn_math::{DVec3, det};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Shape, World};
use kn_units::{
    CubicMeters, Joules, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, Pascals,
    Radians, SquareMeters,
};

use super::boat::{GRAVITY, SEA, water};
use super::crew::Scene;
use super::fleet::PER_FRAME;

/// Its length, depth and beam, m, and its mass, kg.
const SIZE: DVec3 = DVec3::new(5.0, 0.8, 2.0);
const MASS: f64 = 2_500.0;
/// Its frames' spacing, m.
const FRAMES: f64 = 0.4;

/// The skiff over the water, then in it.
pub struct Skiff {
    scene: Scene,
    hull: HullBody,
    bottom: Fascia,
    slamming: Slamming,
    /// The hardest its spray's root pressed a panel, Pa.
    pub slam: Pascals,
}

/// Its shell: a prism of `deadrise`, upright sides over its chines, about its box's middle.
fn shell(deadrise: f64) -> HydroMesh {
    let h = 0.5 * SIZE;
    let chine = (0.5 * SIZE.z * det::tan(deadrise)).min(0.9 * SIZE.y) - h.y;
    let ring =
        |x: f64| [(-h.y, 0.0), (chine, h.z), (h.y, h.z), (h.y, -h.z), (chine, -h.z)].map(|(y, z)| DVec3::new(x, y, z));
    let mut triangles = Vec::new();
    for k in 0..5 {
        let n = (k + 1) % 5;
        triangles.extend([[k, k + 5, n + 5], [k, n + 5, n]]);
    }
    for k in 1..4 {
        triangles.extend([[0, k, k + 1], [5, k + 6, k + 5]]);
    }
    HydroMesh::new([ring(-h.x), ring(h.x)].concat(), triangles).unwrap_or_else(|_| HydroMesh::cuboid(SIZE))
}

impl Skiff {
    /// A boat of `deadrise` plated `plate` thick (5083 aluminium: 215 MPa, 300 MPa, 12 % in its welds' reach), let go with
    /// its keel `height` over the water. `None` if it cannot be made.
    #[must_use]
    pub fn dropped(deadrise: Radians, plate: Meters, height: Meters) -> Option<Self> {
        let mut scene = Scene::new(None);
        let world = scene.world_mut();
        let density = KilogramsPerCubicMeter::new(MASS / (SIZE.x * SIZE.y * SIZE.z));
        let place = Pose::at(DVec3::Y * (height.value() + 0.5 * SIZE.y));
        let desc = BodyDesc::dynamic(Shape::cuboid(SIZE), Material { density, ..Material::ALUMINIUM }, place);
        let body = world.add_body(&desc).ok()?;
        let sea = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(GRAVITY));
        let hull = HullBody::estimated(body, shell(deadrise.value()), CubicMeters::new(MASS / SEA), sea)
            .dragged(water().viscosity);
        let panel = Panel {
            thickness: plate,
            yield_strength: Pascals::new(215e6),
            ultimate: Pascals::new(300e6),
            ductility: 0.12,
            crease: 0.0,
            reach: Meters::new(0.5 * FRAMES),
            character: Character::Ductile,
        };
        let law = (panel, Joules::new(0.0));
        let bottom = Fascia::on(world, (body, -DVec3::Y), law, (50, 20), Meters::new(0.5))?;
        Some(Self { scene, hull, bottom, slamming: Slamming::default(), slam: Pascals::new(0.0) })
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        for _ in 0..PER_FRAME {
            self.load();
            let _ = self.scene.step();
        }
    }

    fn load(&mut self) {
        let world = self.scene.world_mut();
        let body = self.hull.body;
        let (Some(pose), Some(motion)) = (world.pose(body), world.velocity(body)) else { return };
        let (sea, still) = (KilogramsPerCubicMeter::new(SEA), |_: DVec3| Meters::new(0.0));
        let placed = (pose.position, pose.rotation);
        let hits = self.slamming.step(&self.hull.shell, placed, motion, (sea, &still), MetersPerSecond::new(0.5));
        for hit in &hits {
            self.slam = self.slam.max(hit.pressure);
            let Some(corners) = self.hull.shell.triangles().nth(hit.triangle) else { continue };
            let work = self.hull.blow(Kilograms::new(MASS), hit);
            let _ = self.bottom.slammed(world, corners.map(|p| pose.transform_point(p)), hit.mean, work);
        }
        let _ = self.hull.load(world, sea, &still);
    }

    /// The world, and its body there.
    #[must_use]
    pub const fn world(&self) -> (&World, BodyId) {
        (self.scene.world(), self.hull.body)
    }

    /// How deep its bottom is bowed at the deepest, and how much of it is torn.
    #[must_use]
    pub fn bottom(&self) -> (Meters, SquareMeters) {
        let deepest = self.bottom.cage.depths().iter().copied().fold(0.0, det::max);
        (Meters::new(deepest), self.bottom.cage.hole())
    }
}

#[cfg(test)]
mod tests {
    use kn_units::{Meters, Radians};

    use super::Skiff;

    /// Dropped 4 m, a flat 3 mm bottom stops with 2.5 t of boat behind it: the slam's work, `½ M A v²/(M + A)` over its 10 m²
    /// at 8.86 m/s, bows its bays `t √(w/(½ p_c t) − ⅓)` deep, `p_c` = 48.4 kPa. A 22° V of the same plate enters softer than
    /// that: Wagner's mean of 490 kPa, by hand, holds it at `½ t p/p_c` = 15.2 mm. Off a ripple the flat one is barely marked.
    #[test]
    fn a_flat_bottom_bows_off_a_wave_twice_as_deep_as_a_v() {
        let drop = |deadrise: f64, height: f64| {
            let (deadrise, plate) = (Radians::from_degrees(deadrise), Meters::new(0.003));
            let mut skiff = Skiff::dropped(deadrise, plate, Meters::new(height)).unwrap();
            for _ in 0..60 * 5 {
                skiff.frame();
            }
            let (world, body) = skiff.world();
            assert!(world.pose(body).unwrap().position.y.abs() < 0.3, "it floats");
            println!("{:.0} kPa at the root, {:.4} m deep", skiff.slam.value() / 1e3, skiff.bottom().0.value());
            (skiff.bottom().0.value(), skiff.hull.added.mass.y_axis.y)
        };
        let (flat, water) = drop(0.0, 4.0);
        let work = 0.5 * 2_500.0 * water / (2_500.0 + water) * 2.0 * 9.806_65 * 4.0 / 10.0;
        let by_hand = 0.003 * (work / (0.5 * 48_375.0 * 0.003) - 1.0 / 3.0).sqrt();
        assert!((flat / by_hand - 1.0).abs() < 0.02, "{flat} against {by_hand}");
        let (vee, _) = drop(22.0, 4.0);
        assert!((vee / 0.0152 - 1.0).abs() < 0.02 && drop(0.0, 0.3).0 < 0.007, "{vee}");
    }
}
