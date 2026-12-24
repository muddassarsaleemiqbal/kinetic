//! One of the testing machine's stations (`damage-wear.md` §8.2, bench 1): long beams with nothing beside them (`damage-wear-structure.md` §2.1, §3.2 item 2). Seven cantilevers of S355, three metres out
//! from a wall, a load at each one's end growing half a kilonewton a second, in the world and on their own plastic hinges.
//!
//! - An IPE 200 held all along, and the same with nothing to hold it: the second rolls over and goes aside at what [`kn_structure::Unbraced`] gives it, well under what the first bends at.
//! - A flat bar on its edge, an angle and a hat, each loaded in line with its shear centre: the bar goes first.
//! - A channel, loaded in line with its shear centre, behind its web, and one loaded at its own middle, whose weld that twists as well: it tears off a little sooner.

use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, JointDesc, JointId, JointKind, MassProperties, Material, Member, Pose, Section, Settings, Shape,
    Unheld, World,
};
use kn_structure::Ductility;
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters};

use super::rams::ram;

/// A frame, s.
const FRAME: f64 = 1.0 / 60.0;
/// How far out they stand, m, and how fast the loads grow, N/s.
const LONG: f64 = 3.0;
const GROWS: f64 = 5e2;
/// Between one and the next, m, and how high they stand.
const APART: f64 = 0.8;
const HIGH: f64 = 1.8;
/// How many there are.
pub const COUNT: usize = 7;
/// The gap at the weld, m, and how much longer than its body a beam's plates are drawn.
const GAP: f64 = 0.01;
pub(super) const PROUD: f64 = 0.006;

/// What the station shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Toppled {
    /// The load at each one's end, N.
    pub load: f64,
    /// The load each gave at, N, once it has.
    pub gave_at: [Option<f64>; COUNT],
    /// How far each has rolled over, rad: nothing for one that only bent.
    pub rolled: [f64; COUNT],
    /// The load each tore off at, N, once it has.
    pub off_at: [Option<f64>; COUNT],
}

/// One beam: its body and weld, its section, and where its load hangs from its own middle, along `y` and `z`, m.
struct Specimen {
    body: BodyId,
    weld: JointId,
    section: Section,
    hung: [f64; 2],
}

/// The seven beams in their world.
pub struct LongBeams {
    world: World,
    beams: Vec<Specimen>,
    shown: Toppled,
}

/// The seven sections, and whether each is held all along and loaded at its middle.
fn all() -> [(Section, bool, bool); COUNT] {
    let m = Meters::new;
    let ipe = Section::I { depth: m(0.2), width: m(0.1), web: m(0.0056), flange: m(0.0085) };
    let channel = Section::Channel { depth: m(0.2), width: m(0.075), web: m(0.0085), flange: m(0.0115) };
    [
        (ipe, true, true),
        (ipe, false, true),
        (Section::Rectangle { y: m(0.12), z: m(0.012) }, false, true),
        (Section::Angle { high: m(0.12), wide: m(0.08), wall: m(0.01) }, false, false),
        (Section::Hat { depth: m(0.12), crown: m(0.06), lip: m(0.03), wall: m(0.004) }, false, false),
        (channel, false, false),
        (channel, false, true),
    ]
}

impl LongBeams {
    /// The beams on their wall; `None` if the world refused one.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings::default());
        let floor = Shape::cuboid(DVec3::new(9.0, 0.2, 7.0));
        world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.1))).ok()?;
        let size = DVec3::new(0.4, 2.4, 6.0);
        let wall = BodyDesc::fixed(Shape::cuboid(size), Material::CONCRETE, Pose::at(DVec3::Y * 1.2));
        let wall = world.add_body(&wall).ok()?;
        let mut beams = Vec::new();
        for ((section, held, middle), z) in all().into_iter().zip([-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0]) {
            let root = DVec3::new(0.5 * size.x, HIGH, z * APART);
            let body = world.add_body(&beam(&section, LONG, Pose::at(root + DVec3::X * (0.5 * LONG + GAP)))).ok()?;
            let end = DVec3::X * -(0.5 * LONG + GAP);
            let weld = JointDesc::new(JointKind::Fixed, root - DVec3::Y * 1.2, end, DVec3::X);
            let material = Material::STEEL;
            let weld = world.add_joint(wall, body, &weld.with_member(Member { section, material })).ok()?;
            let free = (!held).then(|| Unheld::cantilever(Meters::new(LONG)));
            if !(world.set_joint_ductility(weld, Some(Ductility::S355)) && world.set_joint_unheld(weld, free)) {
                return None;
            }
            let hung = if middle { [0.0; 2] } else { section.shear_centre().map(Meters::value) };
            beams.push(Specimen { body, weld, section, hung });
        }
        Some(Self { world, beams, shown: Toppled::default() })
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
                    let [y, z] = b.hung;
                    let end = pose.transform_point(DVec3::new(0.5 * LONG, y, z));
                    self.world.apply_force(b.body, DVec3::NEG_Y * load, end);
                }
            }
            self.world.step();
            let shown = &mut self.shown;
            let seen = shown.gave_at.iter_mut().zip(&mut shown.rolled).zip(&mut shown.off_at);
            for (b, ((gave, rolled), off)) in self.beams.iter().zip(seen) {
                if off.is_none() && self.world.is_broken(b.weld) {
                    *off = Some(load);
                }
                let Some(bent) = self.world.joint_bend(b.weld) else { continue };
                if gave.is_none() && self.world.is_yielding(b.weld) {
                    *gave = Some(load);
                }
                *rolled = bent.roll;
            }
        }
    }

    /// The rams on their ends: foot and eye.
    #[must_use]
    pub fn rams(&self) -> Vec<[DVec3; 2]> {
        let shown = self.shown.off_at.iter().zip(self.shown.rolled);
        let beams = self.beams.iter().zip(shown).zip([-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0]);
        beams
            .map(|((b, (off, roll)), z)| {
                let [_, side] = b.hung;
                // On the bracket it hangs from, or on the beam's own top.
                let top = plates(&b.section).iter().map(|(size, at)| at[0] + 0.5 * size[0]).fold(0.0, f64::max);
                let (up, turn) = if side.abs() > 0.005 { (0.01, 0.0) } else { (top, roll) };
                let at = DVec3::X * (0.5 * LONG - 0.02);
                let over = kn_math::DQuat::from_rotation_x(turn) * (DVec3::Y * (up + 0.02));
                let eye = self.world.pose(b.body).filter(|_| off.is_none());
                let eye = eye.map(|p| p.transform_point(at + over + DVec3::Z * side));
                ram(DVec3::new(0.2 + LONG, HIGH + 1.0, z * APART + side), eye, DVec3::NEG_Y)
            })
            .collect()
    }

    /// What they show.
    #[must_use]
    pub const fn standing(&self) -> Toppled {
        self.shown
    }

    /// The beams' bodies, which [`Self::parts`] show whole.
    #[must_use]
    pub fn clad(&self) -> Vec<BodyId> {
        self.beams.iter().map(|b| b.body).collect()
    }

    /// Each beam as the boxes it is of, rolled as it has rolled, and the bracket its load hangs from.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let mut out = Vec::new();
        for (b, roll) in self.beams.iter().zip(self.shown.rolled) {
            let Some(pose) = self.world.pose(b.body) else { continue };
            // Its two ends stand upright on the wall and at the load; between, it is seen over.
            let turned = pose.compose(&Pose::new(DVec3::ZERO, kn_math::DQuat::from_rotation_x(roll)));
            for (size, at) in plates(&b.section) {
                let [y, z] = size;
                let part = Pose::new(turned.transform_point(DVec3::new(0.0, at[0], at[1])), turned.rotation);
                // A few millimetres over the body in it, so that their ends do not lie in one plane.
                out.push((DVec3::new(LONG + PROUD, y, z), part));
            }
            let [_, z] = b.hung;
            if z.abs() > 0.005 {
                let at = pose.transform_point(DVec3::new(0.5 * LONG - 0.02, 0.0, 0.5 * z));
                out.push((DVec3::new(0.04, 0.02, z.abs()), Pose::new(at, pose.rotation)));
            }
        }
        out
    }
}

/// The plates of `section`, each its size along `y` and `z` and its place from the centroid, m.
pub(super) fn plates(section: &Section) -> Vec<([f64; 2], [f64; 2])> {
    let mut at = match *section {
        Section::I { depth, width, web, flange } => {
            let [h, b, tw, tf] = [depth, width, web, flange].map(Meters::value);
            let half = 0.5 * (h - tf);
            vec![([h, tw], [0.0; 2]), ([tf, b], [half, 0.0]), ([tf, b], [-half, 0.0])]
        }
        Section::Rectangle { y, z } => vec![([y.value(), z.value()], [0.0; 2])],
        Section::Channel { depth, width, web, flange } => {
            let [h, b, tw, tf] = [depth, width, web, flange].map(Meters::value);
            let half = 0.5 * (h - tf);
            vec![([h, tw], [0.0, 0.5 * tw]), ([tf, b], [half, 0.5 * b]), ([tf, b], [-half, 0.5 * b])]
        }
        Section::Angle { high, wide, wall } => {
            let [a, b, t] = [high, wide, wall].map(Meters::value);
            vec![([a, t], [0.5 * a, 0.5 * t]), ([t, b], [0.5 * t, 0.5 * b])]
        }
        Section::Hat { depth, crown, lip, wall } => {
            let [h, c, l, t] = [depth, crown, lip, wall].map(Meters::value);
            let (half, side) = (0.5 * (h - t), 0.5 * (c - t));
            let lips = 0.5 * (c + l);
            vec![
                ([t, c], [half, 0.0]),
                ([h, t], [0.0, side]),
                ([h, t], [0.0, -side]),
                ([t, l], [-half, lips]),
                ([t, l], [-half, -lips]),
            ]
        }
        _ => Vec::new(),
    };
    // From their own middle.
    let area: f64 = at.iter().map(|([y, z], _)| y * z).sum();
    for n in [true, false] {
        let of = |p: &[f64; 2]| if n { p[0] } else { p[1] };
        let middle = at.iter().map(|(s, p)| s[0] * s[1] * of(p)).sum::<f64>() / area.max(f64::MIN_POSITIVE);
        for (_, p) in &mut at {
            *if n { &mut p[0] } else { &mut p[1] } -= middle;
        }
    }
    at
}

/// A steel beam of `section`, `long` m of it, at `pose`: its body a thin plate in it, two and a half times as dense, weighing what its section does.
pub(super) fn beam(section: &Section, long: f64, pose: Pose) -> BodyDesc {
    let area = section.area().value();
    let rod = DVec3::new(long, 0.11, area / 2.5 / 0.11);
    let line = Material::STEEL.density.value() * long;
    let [iy, iz] = section.second_moments().map(|i| i.value());
    let across = line * area * long * long / 12.0;
    let inertia = [line * (iy + iz), across + line * iy, across + line * iz].map(KilogramMetersSquared::new);
    BodyDesc::dynamic(Shape::cuboid(rod), Material::STEEL, pose).with_mass(MassProperties {
        mass: Kilograms::new(line * area),
        inertia,
        volume: CubicMeters::new(line * area / Material::STEEL.density.value()),
    })
}

#[cfg(test)]
mod tests;
