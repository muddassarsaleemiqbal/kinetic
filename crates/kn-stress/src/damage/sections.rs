//! One of the testing machine's stations (`damage-wear.md` §8.2, bench 1): what a beam's section is worth. Six cantilevers of S355,
//! a metre out from a wall and all some 21 kg a metre, a load at each one's end growing 2.5 kN a second, in the world and on their own
//! plastic hinges ([`kn_structure::Section`]).
//!
//! - An IPE 200 on its edge, the same laid flat, a 140 mm box and a solid bar: they bend at `W_pl f_y` over their arm, 74, 15, 48 and
//!   13 kN.
//! - The IPE and the box again, the load out on an arm a quarter of a metre to one side: the box does not mind, and the IPE, open, is
//!   twisted until its flanges tear at the weld, at a twelfth of what bent it.

use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, JointDesc, JointId, JointKind, MassProperties, Material, Member, Pose, Section, Settings, Shape,
    World,
};
use kn_structure::Ductility;
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters};

use super::rams::ram;

/// A frame, s.
const FRAME: f64 = 1.0 / 60.0;
/// How far out they stand, m, how fast the loads grow, N/s, and how far to the side the arm reaches, m.
const LONG: f64 = 1.0;
const GROWS: f64 = 2.5e3;
const ARM: f64 = 0.25;
/// The IPE 200's depth, width, web and flange, its root fillets left out, the box's side and wall, and the bar's side, m.
const IPE: [f64; 4] = [0.200, 0.100, 0.0056, 0.0085];
const BOX: [f64; 2] = [0.140, 0.005];
const BAR: f64 = 0.0522;
/// Between one and the next, m, and how high they stand.
const APART: f64 = 0.45;
const HIGH: f64 = 1.5;
/// How many there are.
pub const COUNT: usize = 6;

/// What the station shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sectioned {
    /// The load at each one's end, N.
    pub load: f64,
    /// The load each bent at, N, once it has.
    pub bent_at: [Option<f64>; COUNT],
    /// The load each tore off at, N, once it has.
    pub off_at: [Option<f64>; COUNT],
}

/// One beam: its body and weld, its section, and how far to the side its load hangs, m.
struct Specimen {
    body: BodyId,
    weld: JointId,
    section: Section,
    aside: f64,
}

/// The six beams in their world.
pub struct Sections {
    world: World,
    beams: Vec<Specimen>,
    shown: Sectioned,
}

impl Sections {
    /// The beams on their wall; `None` if the world refused one.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings::default());
        let floor = Shape::cuboid(DVec3::new(6.0, 0.2, 5.0));
        world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.1))).ok()?;
        let size = DVec3::new(0.4, 2.0, 3.0);
        let wall = BodyDesc::fixed(Shape::cuboid(size), Material::CONCRETE, Pose::at(DVec3::Y));
        let wall = world.add_body(&wall).ok()?;
        let [depth, width, web, flange] = IPE.map(Meters::new);
        let [side, thick] = BOX.map(Meters::new);
        let bar = Meters::new(BAR);
        let edge = Section::I { depth, width, web, flange };
        let hollow = Section::Box { height: side, width: side, wall: thick };
        // Laid flat, it is the same beam turned a quarter round its length: its load comes about its weak axis.
        let all = [
            (edge, 0.0, false),
            (edge, 0.0, true),
            (hollow, 0.0, false),
            (Section::Rectangle { y: bar, z: bar }, 0.0, false),
            (edge, ARM, false),
            (hollow, ARM, false),
        ];
        let mut beams = Vec::new();
        for ((section, aside, flat), z) in all.into_iter().zip([-2.5, -1.5, -0.5, 0.5, 1.5, 2.5]) {
            let root = DVec3::new(0.5 * size.x, HIGH, z * APART);
            let turn = kn_math::DQuat::from_rotation_x(if flat { core::f64::consts::FRAC_PI_2 } else { 0.0 });
            let pose = Pose::new(root + DVec3::X * (0.5 * LONG + 0.01), turn);
            let body = world.add_body(&beam(&section, pose)).ok()?;
            let end = DVec3::X * -(0.5 * LONG + 0.01);
            let material = Material::STEEL;
            let mut weld = JointDesc::new(JointKind::Fixed, root - DVec3::Y, end, DVec3::X);
            // The member's axes are the beam's own.
            weld.frame_parent = turn;
            weld.frame_child = kn_math::DQuat::IDENTITY;
            let weld = world.add_joint(wall, body, &weld.with_member(Member { section, material })).ok()?;
            if !world.set_joint_ductility(weld, Some(Ductility::S355)) {
                return None;
            }
            beams.push(Specimen { body, weld, section, aside });
        }
        Some(Self { world, beams, shown: Sectioned::default() })
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One frame: each load a little more.
    pub fn frame(&mut self) {
        for _ in 0..4 {
            self.shown.load += GROWS * FRAME / 4.0;
            let load = self.shown.load;
            for (b, off) in self.beams.iter().zip(self.shown.off_at) {
                if off.is_none()
                    && let Some(pose) = self.world.pose(b.body)
                {
                    let end = pose.position + pose.rotation * DVec3::new(0.5 * LONG, 0.0, b.aside);
                    self.world.apply_force(b.body, DVec3::NEG_Y * load, end);
                }
            }
            self.world.step();
            for ((b, bent), off) in self.beams.iter().zip(&mut self.shown.bent_at).zip(&mut self.shown.off_at) {
                if off.is_none() && self.world.is_broken(b.weld) {
                    *off = Some(load);
                }
                let Some(pose) = self.world.pose(b.body) else { continue };
                if off.is_none() && bent.is_none() && -(pose.rotation * DVec3::X).y > 1e-3 {
                    *bent = Some(load);
                }
            }
        }
    }

    /// The rams on their ends: foot and eye.
    #[must_use]
    pub fn rams(&self) -> Vec<[DVec3; 2]> {
        let beams = self.beams.iter().zip(self.shown.off_at).zip([-2.5, -1.5, -0.5, 0.5, 1.5, 2.5]);
        beams
            .map(|((b, off), z)| {
                let half = match b.section {
                    _ if b.aside > 0.0 => 0.025,
                    Section::I { width, .. } if (z + 1.5_f64).abs() < 0.1 => 0.5 * width.value(),
                    Section::I { depth, .. } => 0.5 * depth.value(),
                    Section::Box { height, .. } => 0.5 * height.value(),
                    _ => 0.5 * BAR,
                };
                // The one that lies flat has its own y along the wall.
                let up = |p: Pose| {
                    p.position + p.rotation * DVec3::new(0.5 * LONG - 0.03, 0.0, b.aside) + DVec3::Y * (half + 0.02)
                };
                let eye = self.world.pose(b.body).filter(|_| off.is_none()).map(up);
                ram(DVec3::new(0.18 + LONG, HIGH + 1.0, z * APART + b.aside), eye, DVec3::NEG_Y)
            })
            .collect()
    }

    /// What they show.
    #[must_use]
    pub const fn standing(&self) -> Sectioned {
        self.shown
    }

    /// What no body shows, as boxes: the I-beams' flanges (their bodies are their webs), and the arms.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let mut out = Vec::new();
        for b in &self.beams {
            let Some(pose) = self.world.pose(b.body) else { continue };
            let mut part =
                |size: DVec3, at: DVec3| out.push((size, Pose::new(pose.transform_point(at), pose.rotation)));
            if let Section::I { .. } = b.section {
                let [depth, width, _, flange] = IPE;
                for side in [-0.5, 0.5] {
                    part(DVec3::new(LONG, flange, width), DVec3::Y * (side * (depth - flange)));
                }
            }
            if b.aside > 0.0 {
                part(DVec3::new(0.05, 0.05, b.aside), DVec3::new(0.5 * LONG - 0.025, 0.0, 0.5 * b.aside));
            }
        }
        out
    }
}

/// A steel beam of `section` at `pose`: its body an I's web, or the whole of any other, weighing what its section does.
fn beam(section: &Section, pose: Pose) -> BodyDesc {
    let across = match *section {
        // The web ends inside its flanges, so that no face of theirs lies in one plane.
        Section::I { depth, web, flange, .. } => [depth.value() - flange.value(), web.value()],
        Section::Box { height, width, .. } => [height.value(), width.value()],
        _ => [BAR; 2],
    };
    let [y, z] = across;
    // Its end stands 2 mm behind its flanges' and its arm's, for the same reason.
    let shape = Shape::cuboid(DVec3::new(LONG - 0.004, y, z));
    let area = section.area().value();
    let line = Material::STEEL.density.value() * LONG;
    let [iy, iz] = section.second_moments().map(|i| i.value());
    let across = line * area * LONG * LONG / 12.0;
    // About its length its two second moments together; across, a rod's.
    let inertia = [line * (iy + iz), across + line * iy, across + line * iz].map(KilogramMetersSquared::new);
    let volume = CubicMeters::new(LONG * y * z);
    BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(MassProperties {
        mass: Kilograms::new(line * area),
        inertia,
        volume,
    })
}

#[cfg(test)]
mod tests {
    use super::{BAR, IPE, LONG, Material, Sections};

    /// Each bends at its plastic moment over its arm, by hand from its plates; the open one with its load to a side is torn off at less
    /// than a fifth of what bent it, and the box with the same bends as it did without.
    #[test]
    fn a_beams_shape_is_worth_more_than_its_weight() {
        let mut s = Sections::new().unwrap();
        for _ in 0..60 * 34 {
            s.frame();
        }
        let shown = s.standing();
        println!("{shown:.0?}");
        let [h, b, tw, tf] = IPE;
        let clear = h - 2.0 * tf;
        let strong = b * tf * (h - tf) + tw * clear * clear / 4.0;
        let weak = b * b * tf / 2.0 + clear * tw * tw / 4.0;
        let bar = BAR.powi(3) / 4.0;
        for (at, modulus) in [(0, strong), (1, weak), (3, bar)] {
            let hand = modulus * Material::STEEL.yield_strength.value() / LONG;
            let bent = shown.bent_at[at].unwrap();
            assert!((bent / hand - 1.0).abs() < 0.03, "{at}: {bent} N against {hand}");
        }
        let (plain, aside) = (shown.bent_at[2].unwrap(), shown.bent_at[5].unwrap());
        assert!((aside / plain - 1.0).abs() < 0.03, "the box: {plain} and {aside}");
        let torn = shown.off_at[4].unwrap();
        assert!(torn < 0.2 * shown.bent_at[0].unwrap(), "{torn}");
        assert!(shown.off_at[5].is_none_or(|at| at > 1.5 * torn));
    }
}
