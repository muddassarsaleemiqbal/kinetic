//! A welded lattice of steel tubes: four chords, a batten across each face at each bay's end and a diagonal across
//! each face (Warren bracing, the diagonals alternating bay by bay), as a lattice crane jib or mast is built (EN 13001-3-1
//! treats such members as tubes welded at their nodes). Every member is a body; every weld is a fixed joint at the
//! node. The chords' welds join each member to the one before it, so the lattice is one rigid part of its machine's
//! tree, and the welds that close its loops hold identically (`kn-constraint`, `rows.rs`, `rigidly_joined`).
//!
//! A member's mass and inertia are its tube's, not its collision box's: a jib of solid bars would weigh four times as
//! much and no crane could hold it.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, MassProperties, Material, Pose, Shape};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms};

use crate::rig::Rig;

/// A round steel tube: its outside diameter and wall, m.
#[derive(Clone, Copy, Debug)]
pub struct Tube {
    /// Outside diameter.
    pub outside: f64,
    /// Wall thickness.
    pub wall: f64,
}

/// A 76.1 × 5 mm chord and a 42.4 × 3.2 mm brace (EN 10210-2 sizes), 8.8 and 3.1 kg/m.
pub const CHORD: Tube = Tube { outside: 0.0761, wall: 0.005 };
/// See [`CHORD`].
pub const BRACE: Tube = Tube { outside: 0.0424, wall: 0.0032 };

/// A lattice: its bays, each bay's length, its square section's width between chord centres, and its tubes.
#[derive(Clone, Copy, Debug)]
pub struct Lattice {
    /// Bays.
    pub bays: u32,
    /// A bay's length, m.
    pub bay: f64,
    /// The width between chord centres, m.
    pub width: f64,
    /// The chords' tube.
    pub chord: Tube,
    /// The battens' and diagonals' tube.
    pub brace: Tube,
    /// Whether each face of each bay is crossed: a second diagonal across the first, welded to it where they cross
    /// (the crossed lacing of a laced member, EN 1993-1-1, section 6.4.2, beside the single lacing of a Warren face).
    pub crossed: bool,
}

/// What a lattice was built of.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Built {
    /// Members (bodies).
    pub members: usize,
    /// Welds (joints).
    pub welds: usize,
}

/// A tube's mass and inertia along its local x, from `a` to `b`, in steel.
fn tube(t: Tube, length: f64) -> MassProperties {
    let (ro, ri) = (t.outside / 2.0, kn_math::det::max(t.outside / 2.0 - t.wall, 0.0));
    let area = core::f64::consts::PI * (ro * ro - ri * ri);
    let m = area * length * Material::STEEL.density.value();
    let axial = m * (ro * ro + ri * ri) / 2.0;
    let across = m * (3.0 * (ro * ro + ri * ri) + length * length) / 12.0;
    MassProperties {
        mass: Kilograms::new(m),
        inertia: [axial, across, across].map(KilogramMetersSquared::new),
        volume: CubicMeters::new(area * length),
    }
}

impl Lattice {
    /// Builds the lattice from `root` (welded to its first chord members at their feet), its feet's centre at `start`,
    /// running along `dir` with its section's first side along `up`. None if the core refuses a part.
    pub fn build(&self, rig: &mut Rig<'_>, root: BodyId, start: DVec3, (dir, up): (DVec3, DVec3)) -> Option<Built> {
        let (dir, up) = (dir.normalize_or(DVec3::X), up.normalize_or(DVec3::Y));
        let side = dir.cross(up).normalize_or(DVec3::Z);
        let half = self.width / 2.0;
        let corners = [(-half, -half), (half, -half), (half, half), (-half, half)];
        let node = |i: u32, c: usize| {
            let (u, s) = corners.get(c).copied().unwrap_or((0.0, 0.0));
            start + dir * (self.bay * f64::from(i)) + up * u + side * s
        };
        let mut built = Built::default();
        let mut member = |rig: &mut Rig<'_>, a: DVec3, b: DVec3, t: Tube| -> Option<BodyId> {
            let d = b - a;
            let shape = Shape::cuboid(DVec3::new(d.length(), t.outside, t.outside));
            let turn = DQuat::from_rotation_arc(DVec3::X, d.normalize_or(DVec3::X));
            let desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::new((a + b) * 0.5, turn));
            let body = rig.world.add_body(&desc.with_mass(tube(t, d.length()))).ok()?;
            rig.world.set_group(body, rig.group);
            built.members += 1;
            Some(body)
        };
        let weld = |rig: &mut Rig<'_>, a: BodyId, b: BodyId, at: DVec3| -> Option<()> {
            let (pa, pb) = (rig.world.pose(a)?, rig.world.pose(b)?);
            let mut d = JointDesc::new(JointKind::Fixed, DVec3::ZERO, DVec3::ZERO, DVec3::X);
            d.anchor_parent = pa.inverse().transform_point(at);
            d.frame_parent = pa.rotation.inverse();
            d.anchor_child = pb.inverse().transform_point(at);
            d.frame_child = pb.rotation.inverse();
            rig.add(a, b, &d).map(|_| ())
        };
        let mut welds = 0;
        // Each corner's chord members, bay by bay, each welded to the one before it (the first to the root).
        let mut chords: [Vec<BodyId>; 4] = Default::default();
        for (c, chord) in chords.iter_mut().enumerate() {
            let mut before = root;
            for i in 0..self.bays {
                let m = member(rig, node(i, c), node(i + 1, c), self.chord)?;
                weld(rig, before, m, node(i, c))?;
                welds += 1;
                chord.push(m);
                before = m;
            }
        }
        // Each bay's braces, welded at their ends to the chord members whose ends meet there.
        for (i, k) in (0..self.bays).zip(0_usize..) {
            for c in 0..4 {
                let c2 = (c + 1) % 4;
                let (here, there) = (chords.get(c)?.get(k).copied()?, chords.get(c2)?.get(k).copied()?);
                let batten = member(rig, node(i + 1, c), node(i + 1, c2), self.brace)?;
                weld(rig, here, batten, node(i + 1, c))?;
                weld(rig, there, batten, node(i + 1, c2))?;
                let (from, to) = if i % 2 == 0 { (node(i, c), node(i + 1, c2)) } else { (node(i, c2), node(i + 1, c)) };
                let (at_from, at_to) = if i % 2 == 0 { (here, there) } else { (there, here) };
                let diagonal = member(rig, from, to, self.brace)?;
                weld(rig, at_from, diagonal, from)?;
                weld(rig, at_to, diagonal, to)?;
                welds += 4;
                if self.crossed {
                    // The other diagonal of the face, and the weld where the two cross, at the face's middle.
                    let (from, to) =
                        if i % 2 == 0 { (node(i, c2), node(i + 1, c)) } else { (node(i, c), node(i + 1, c2)) };
                    let (at_from, at_to) = if i % 2 == 0 { (there, here) } else { (here, there) };
                    let cross = member(rig, from, to, self.brace)?;
                    weld(rig, at_from, cross, from)?;
                    weld(rig, at_to, cross, to)?;
                    weld(rig, diagonal, cross, (from + to) * 0.5)?;
                    welds += 3;
                }
            }
        }
        built.welds = welds;
        Some(built)
    }
}

#[cfg(test)]
mod tests {
    use super::{CHORD, tube};

    /// A 76.1 × 5 mm tube is 1,117 mm² of steel, 8.77 kg a metre (EN 10210-2 lists 8.77 kg/m).
    #[test]
    fn a_chord_tube_weighs_its_listed_mass() {
        let m = tube(CHORD, 1.0).mass.value();
        assert!((m - 8.77).abs() < 0.01, "{m} kg");
    }
}
