//! A lattice jib: a square box of four chords in equal bays, a ring of posts at each station and one diagonal a bay on
//! each face, turned about from bay to bay (a Warren lacing with posts), every member a tube welded at its nodes and a
//! strut that can buckle between them (`damage-wear-structure.md` STR-10).

use kn_body::Material;
use kn_math::DVec3;
use kn_sparse::SolveError;
use kn_units::{KilogramMetersSquared, Kilograms, Meters, Newtons};

use crate::{Beam, Column, Curve, Frame, Load, Member, Node, Profile, Section, Strut, Struts};

/// The corners' places across the box, as shares of its width: `(y, z)`, round from the bottom.
const CORNERS: [(f64, f64); 4] = [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)];

/// A tube: its outside diameter and wall.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tube {
    /// Outside diameter.
    pub diameter: Meters,
    /// Wall thickness.
    pub wall: Meters,
}

/// A jib's shape. Its root is the ring at the origin, its length runs along x, and corner `c` of ring `i` is node
/// `4 i + c`, the corners round from the bottom: `(y, z)` as −−, +−, ++, −+.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lattice {
    /// How many bays.
    pub bays: usize,
    /// A bay's length and the box's width, m.
    pub bay: Meters,
    /// The box's width and depth.
    pub width: Meters,
    /// The chords' tube.
    pub chord: Tube,
    /// The posts' and diagonals' tube.
    pub lace: Tube,
    /// The steel.
    pub material: Material,
    /// The curve its tubes buckle on.
    pub curve: Curve,
}

impl Tube {
    /// The pin-ended column `length` of it makes.
    #[must_use]
    pub fn column(&self, length: Meters, material: &Material) -> Column {
        Column {
            section: Profile::Tube { diameter: self.diameter, wall: self.wall }.properties(),
            modulus: material.youngs_modulus,
            yield_strength: material.yield_strength,
            length,
        }
    }
}

/// `n` as a float.
fn count(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap_or(u32::MAX))
}

impl Lattice {
    /// Its length from root to head.
    #[must_use]
    pub fn length(&self) -> Meters {
        Meters::new(count(self.bays) * self.bay.value())
    }

    /// Its welded frame, weightless, and its struts, one a beam in the beams' order: ring by ring, for each corner
    /// the post to the next corner, then, but at the head, the chord and the face's diagonal.
    ///
    /// # Errors
    /// The frame's own, for a jib with no bays or no size.
    pub fn build(&self) -> Result<(Frame, Struts), SolveError> {
        let (bay, width) = (self.bay.value(), self.width.value());
        let ring = |i: usize| {
            CORNERS.map(|(y, z)| Node {
                at: DVec3::new(bay * count(i), width * y, width * z),
                mass: Kilograms::new(0.0),
                inertia: [KilogramMetersSquared::new(0.0); 3],
            })
        };
        let nodes: Vec<Node> = (0..=self.bays).flat_map(ring).collect();
        let (mut beams, mut struts) = (Vec::new(), Vec::new());
        let mut add = |a: usize, b: usize, tube: Tube| {
            let at = |n: usize| nodes.get(n).map_or(DVec3::ZERO, |n: &Node| n.at);
            let length = Meters::new((at(a) - at(b)).length());
            let section = Section::Tube { outer_diameter: tube.diameter, wall: tube.wall };
            let column = tube.column(length, &self.material);
            struts.push(Strut { beam: beams.len(), column, curve: self.curve });
            beams.push(Beam { a, b, member: Member { section, material: self.material } });
        };
        for i in 0..=self.bays {
            for c in 0..4 {
                let beside = (c + 1) % 4;
                add(4 * i + c, 4 * i + beside, self.lace);
                if i < self.bays {
                    add(4 * i + c, 4 * (i + 1) + c, self.chord);
                    let (from, to) = if i % 2 == 0 { (c, beside) } else { (beside, c) };
                    add(4 * i + from, 4 * (i + 1) + to, self.lace);
                }
            }
        }
        Ok((Frame::new(nodes, &beams)?, Struts::new(struts)))
    }

    /// Its head pressed by `press` along it and `side` down across it, its root held at its four corners as pins would:
    /// a quarter of the push and of the shear each, and the bending as a couple in the chords. The loads balance.
    #[must_use]
    pub fn pressed(&self, press: Newtons, side: Newtons) -> Vec<Load> {
        let (press, side) = (press.value(), side.value());
        let couple = side * self.length().value() / (2.0 * self.width.value());
        let still = DVec3::ZERO;
        let corners = CORNERS.iter().enumerate();
        corners
            .flat_map(|(c, &(y, _))| {
                let head = DVec3::new(-press / 4.0, -side / 4.0, 0.0);
                // The head pushed down stretches the top chords: the root holds them back.
                let root = DVec3::new(press / 4.0 - 2.0 * y * couple, side / 4.0, 0.0);
                [
                    Load { node: 4 * self.bays + c, force: head, moment: still },
                    Load { node: c, force: root, moment: still },
                ]
            })
            .collect()
    }
}
