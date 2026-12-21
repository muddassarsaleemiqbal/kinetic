//! One girder line's statics as a space frame (`kn_structure::Frame`): the world solves the line as rigid welded
//! bodies, and a weld that closes a loop to the ground carries nothing there, so the loads each splice, cap and base
//! plate carry come from the line's own frame instead, as `damage-wear-structure.md` §7 means: each column's base plate
//! a metre-long beam to its own ground anchor, the anchors joined by beams far stiffer than the line and so massive
//! that its inertia relief is nil, the first anchor held; and each part's weight a load at its nodes. The frame is
//! solved again only when something in the line has given way.

use kn_math::{DVec3, UnionFind};
use kn_physics::{Material, Member, Section};
use kn_structure::{Beam, Frame, Load, Node, Scratch};
use kn_units::{KilogramMetersSquared, Kilograms, Meters};

use super::{COLUMN_HEIGHT, COLUMN_MASS, PITCH, SPAN, SPAN_MASS};
use crate::damage::crew::GRAVITY;

/// A ground anchor's mass, kg: so great that the frame's inertia relief is nil; it bears no load of its own.
const GROUND: f64 = 1e15;

/// What a beam of the line's frame stands for in the world.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Role {
    /// The k-th column's base plate.
    Base(usize),
    /// The k-th column itself.
    Column(usize),
    /// The k-th column's cap.
    Cap(usize),
    /// A span's half, which never breaks here.
    Span,
    /// The splice after the k-th span.
    Splice(usize),
}

/// A solid square member of side `side`, m.
fn square(side: f64) -> Member {
    Member { section: Section::Rectangle { y: Meters::new(side), z: Meters::new(side) }, material: Material::STEEL }
}

/// A frame node at `at` of `mass`, kg.
fn node(at: DVec3, mass: f64) -> Node {
    Node { at, mass: Kilograms::new(mass), inertia: [KilogramMetersSquared::new(0.0); 3] }
}

/// A line's frame: its nodes, its beams and what each stands for, which still stand.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Line {
    nodes: Vec<Node>,
    beams: Vec<(Beam, Role)>,
    standing: Vec<bool>,
}

impl Line {
    /// The frame of a line of `spans` spans, each balanced on its column, with its members.
    #[must_use]
    pub fn new(spans: usize, (base, cap, splice): (Member, Member, Member)) -> Self {
        let mut nodes = Vec::new();
        let mut beams = Vec::new();
        // The ground: an anchor a metre under each base, the anchors joined by beams far stiffer than anything above
        // them, the first anchor the frame's held node 0.
        let ground = Member {
            section: Section::Rectangle { y: Meters::new(20.0), z: Meters::new(20.0) },
            material: Material::STEEL,
        };
        for c in 0..spans {
            let x = PITCH * f64::from(u32::try_from(c).unwrap_or(0));
            nodes.push(node(DVec3::new(x, -1.0, 0.0), GROUND));
            if c > 0 {
                beams.push((Beam { a: c - 1, b: c, member: ground }, Role::Span));
            }
        }
        let deck = COLUMN_HEIGHT + SPAN.y / 2.0;
        let half = SPAN.x / 2.0 - 0.5;
        let mut last_right = None;
        for c in 0..spans {
            let x = PITCH * f64::from(u32::try_from(c).unwrap_or(0));
            let first = nodes.len();
            nodes.push(node(DVec3::new(x, 0.0, 0.0), COLUMN_MASS / 2.0));
            nodes.push(node(DVec3::new(x, COLUMN_HEIGHT, 0.0), COLUMN_MASS / 2.0));
            nodes.push(node(DVec3::new(x, deck, 0.0), SPAN_MASS / 2.0));
            nodes.push(node(DVec3::new(x - half, deck, 0.0), SPAN_MASS / 4.0));
            nodes.push(node(DVec3::new(x + half, deck, 0.0), SPAN_MASS / 4.0));
            let (b, t, m, l, r) = (first, first + 1, first + 2, first + 3, first + 4);
            let girder = Member {
                section: Section::Rectangle { y: Meters::new(SPAN.y), z: Meters::new(SPAN.z) },
                material: Material::STEEL,
            };
            beams.push((Beam { a: c, b, member: base }, Role::Base(c)));
            beams.push((Beam { a: b, b: t, member: square(0.25) }, Role::Column(c)));
            beams.push((Beam { a: t, b: m, member: cap }, Role::Cap(c)));
            beams.push((Beam { a: m, b: l, member: girder }, Role::Span));
            beams.push((Beam { a: m, b: r, member: girder }, Role::Span));
            if let Some(prev) = last_right {
                beams.push((Beam { a: prev, b: l, member: splice }, Role::Splice(c - 1)));
            }
            last_right = Some(r);
        }
        let standing = vec![true; beams.len()];
        Self { nodes, beams, standing }
    }

    /// Takes the beam standing for `role` out.
    pub fn remove(&mut self, role: Role) {
        for ((_, r), s) in self.beams.iter().zip(&mut self.standing) {
            if *r == role {
                *s = false;
            }
        }
    }

    /// Solves what still stands joined to the ground under its own weight; gives each standing beam's role, its
    /// member and its load.
    #[must_use]
    pub fn solve(&self) -> Vec<(Role, Member, kn_structure::JointLoad)> {
        let mut sets = UnionFind::new(self.nodes.len());
        for ((b, _), &s) in self.beams.iter().zip(&self.standing) {
            if s {
                sets.join(b.a, b.b);
            }
        }
        let ground = sets.find(0);
        // The nodes still held, renumbered from the ground's 0.
        let mut index = vec![None; self.nodes.len()];
        let mut nodes = Vec::new();
        for (i, n) in self.nodes.iter().enumerate() {
            if sets.find(i) == ground {
                if let Some(slot) = index.get_mut(i) {
                    *slot = Some(nodes.len());
                }
                nodes.push(*n);
            }
        }
        let mut beams = Vec::new();
        let mut roles = Vec::new();
        for ((b, role), &s) in self.beams.iter().zip(&self.standing) {
            let (Some(Some(a)), Some(Some(e))) = (index.get(b.a), index.get(b.b)) else { continue };
            if s {
                beams.push(Beam { a: *a, b: *e, member: b.member });
                roles.push((*role, b.member));
            }
        }
        let loads: Vec<Load> = nodes
            .iter()
            .enumerate()
            .filter(|(_, n)| n.mass.value() < GROUND)
            .map(|(i, n)| Load { node: i, force: DVec3::Y * (-n.mass.value() * GRAVITY), moment: DVec3::ZERO })
            .collect();
        let Ok(frame) = Frame::new(nodes, &beams) else { return Vec::new() };
        let (members, _) = frame.member_loads(&loads, (DVec3::ZERO, DVec3::ZERO), &mut Scratch::default());
        roles.into_iter().zip(members).map(|((r, m), l)| (r, m, l)).collect()
    }
}
