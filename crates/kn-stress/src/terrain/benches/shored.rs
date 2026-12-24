//! Bench 5's trench box (`terrain.md` §4.3, "Supports stop it"; [`Shoring`]): two steel plates 3 m long held 1.5 m apart by four struts, hung by its slings in a trench 2 m deep with sheer sides in
//! dry sand. The sand presses on its plates from both sides, near its pressure at rest, and its struts hold the one side's push against the other's. While it hangs there the faces behind
//! it stand; the trench's open ends cave. Then the crane draws it out, and the faces go with it.

use kn_couple_terrain::{Plate, Shoring};
use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, ExternalKind, ExternalRowId, JointDesc, JointKind, Material, Pose, RowSide, Shape, World,
};
use kn_terrain::Commit;
use kn_terrain_soil::Ledger;
use kn_terrain_world::{Shore, World as Ground};

use super::super::Machine;
use super::stands;
use crate::Hasher;
use crate::save::part;

/// The trench it stands in: its corner cells along x and z, and how many it is wide and long.
pub(super) const TRENCH: [(i64, i64); 2] = [(136, 192), (12, 24)];
/// Its plates' length and height, m, how thick they are, and how far apart their outsides are.
const PLATE: [f64; 3] = [3.0, 2.2, 0.06];
const WIDE: f64 = 1.5;
/// How far its plates stand out over the ground, m, and its struts' width, m.
const OVER: f64 = 0.2;
const STRUT: f64 = 0.12;
/// How long it stands, s, how fast the crane then draws it out, m/s, and how far, m.
const STANDS: f64 = 15.0;
const HOISTS: (f64, f64) = (0.25, 3.0);
/// The most the crane pulls at each end, N.
const PULLS: f64 = 60e3;

/// The box and the crane's two slings on it.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct TrenchBox {
    shoring: Shoring,
    slings: [ExternalRowId; 2],
    /// Where the slings hold it, in its first plate's frame.
    holds: [DVec3; 2],
    time: f64,
    /// The greatest pressure on a plate over the last step, Pa.
    most: f64,
}

impl TrenchBox {
    /// Hung in its trench on the flat ground at 0, before that is dug.
    pub(super) fn new(world: &mut World) -> Option<Self> {
        let [(x, z), (across, along)] = TRENCH.map(|(a, b)| (0.125 * f(a), 0.125 * f(b)));
        let middle = DVec3::new(x + 0.5 * across, OVER - 0.5 * PLATE[1], z + 0.5 * along);
        let [long, high, thick] = PLATE;
        let mut steel = |size: DVec3, at: DVec3| -> Option<BodyId> {
            let desc = BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::at(middle + at));
            world.add_body(&desc).ok()
        };
        let aside = 0.5 * (WIDE - thick);
        let plate = |x: f64| (DVec3::new(thick, high, long), DVec3::X * x);
        let (size, at) = plate(-aside);
        let first = steel(size, at)?;
        let (size, at) = plate(aside);
        let mut rest = vec![(steel(size, at)?, at)];
        for (y, z) in [(0.8, 1.2), (0.8, -1.2), (-0.7, 1.2), (-0.7, -1.2)] {
            let at = DVec3::new(0.0, y, z);
            rest.push((steel(DVec3::new(WIDE - 2.0 * thick, STRUT, STRUT), at)?, at));
        }
        let from = DVec3::X * aside;
        for (body, at) in rest {
            world.add_joint(first, body, &JointDesc::new(JointKind::Fixed, from + at, DVec3::ZERO, DVec3::X)).ok()?;
        }
        let side = |x: f64| Plate {
            top: [-0.5, 0.5].map(|z| from + DVec3::new(x, 0.5 * high, z * long)),
            down: DVec3::NEG_Y * high,
        };
        let shoring = Shoring::new(world, first, vec![side(-0.5 * WIDE), side(0.5 * WIDE)])?;
        let holds = [-0.4, 0.4].map(|z| from + DVec3::new(0.0, 0.5 * high, z * long));
        let slings = holds.map(|at| {
            let point = middle - from + at;
            let side = RowSide::Body { body: first, force: DVec3::Y, point, moment: DVec3::ZERO };
            world.add_external_row(&[side], ExternalKind::Bounded { cap: PULLS, slope: 0.0, rate: 0.0 }).ok()
        });
        let [a, b] = slings;
        Some(Self { shoring, slings: [a?, b?], holds, time: 0.0, most: 0.0 })
    }

    /// How far the crane has drawn it out.
    fn drawn(&self) -> f64 {
        let (rate, far) = HOISTS;
        (rate * (self.time - STANDS)).clamp(0.0, far)
    }
}

/// `n` as an `f64` (exact for the cells here).
fn f(n: i64) -> f64 {
    super::ground::f64_of(n)
}

impl Machine for TrenchBox {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let was = self.drawn();
        let dt = world.settings().step.value();
        self.time += dt;
        let rate = (self.drawn() - was) / dt;
        if let Some(pose) = world.pose(self.shoring.body) {
            for (row, at) in self.slings.iter().zip(self.holds) {
                let point = pose.transform_point(at);
                let side = [RowSide::Body { body: self.shoring.body, force: DVec3::Y, point, moment: DVec3::ZERO }];
                let _ = world.set_external_row_sides(*row, &side)
                    && world.set_external_row(*row, ExternalKind::Bounded { cap: PULLS, slope: 0.0, rate });
            }
        }
        self.most = self.shoring.press(world, ground, &[]).value();
    }

    fn commits(&mut self, _world: &mut World, _ground: &Ground, _out: &mut Vec<Commit>) {}

    fn fill(&mut self, _world: &mut World, _id: u32, _soil: &mut Ledger) -> bool {
        false
    }

    fn carried(&self) -> Ledger {
        Ledger::default()
    }

    fn shores(&self, world: &World) -> Vec<Shore> {
        self.shoring.shores(world)
    }

    fn show(&self, world: &World, out: &mut crate::seen::Moving) {
        if let Some(pose) = world.pose(self.shoring.body) {
            let holds = self.holds.map(|at| pose.transform_point(at));
            let [(x, z), (across, along)] = TRENCH.map(|(a, b)| (0.125 * f(a), 0.125 * f(b)));
            let middle = DVec3::new(x + 0.5 * across, 0.0, z + 0.5 * along);
            stands::hoisting(holds, middle, self.drawn(), out);
        }
    }

    fn describe(&self) -> String {
        let pressed: Vec<f64> = self.shoring.pressed().iter().map(|p| 1e-3 * p.x.abs()).collect();
        let [left, right] = [0, 1].map(|k| pressed.get(k).copied().unwrap_or(0.0));
        let state = match self.drawn() {
            d if d <= 0.0 => "holds the faces up".to_owned(),
            d if d < HOISTS.1 => format!("is drawn out, {d:.1} m so far"),
            _ => "is out, and the faces have come down".to_owned(),
        };
        format!("trench box: {state}; the sand pushes {left:.0} and {right:.0} kN, {:.0} kPa at most", 1e-3 * self.most)
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a trench box")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "a trench box")?;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.time);
        h.f64(self.most);
    }
}

#[cfg(test)]
mod tests {
    use kn_terrain_soil::SoilKind;
    use kn_terrain_world::CellPos;

    use super::super::pick::Wetness;
    use super::super::slopes::bench;
    use super::*;

    /// Two faces of dry sand 2 m deep stand behind the box, each pressing it with its pressure at rest, `(1 − sin φ) ½ γ H²` a metre of its 3 m; the crane draws it out, and both come
    /// down into the trench.
    #[test]
    fn a_trench_stands_while_its_box_is_in_it() {
        let mut site = bench(Wetness::default());
        let [(x, z), (across, along)] = TRENCH;
        let deep = |site: &crate::terrain::Site, x: i64| {
            let ground = site.terrain().world();
            ground.solid_units(CellPos::new(x, z + along / 2))
        };
        for _ in 0..240 * 14 {
            site.step();
        }
        let said: Vec<String> = site.describe();
        let line = said.iter().find(|l| l.starts_with("trench box")).unwrap().clone();
        let p = SoilKind::Sand.params();
        let rest = (1.0 - p.friction.value().sin()) * 0.5 * p.bank_density.value() * 9.806_65 * 4.0 * 3.0;
        println!("{line}; at rest {:.0} kN", 1e-3 * rest);
        assert!(line.contains("holds"));
        for face in [x - 1, x + across] {
            assert_eq!(deep(&site, face), 0, "the face at {face} caved behind the box");
        }
        for _ in 0..240 * 22 {
            site.step();
        }
        println!("{:?}", site.describe());
        for face in [x - 1, x + across] {
            assert!(deep(&site, face) < 0, "the face at {face} stands with no box");
        }
    }
}
