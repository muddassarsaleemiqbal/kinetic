//! A hull as the water sees it (§3.1): a closed shell of triangles wound outward, in body axes.
//!
//! The builder compiles a hull's watertight envelope into one of these (decimated to 64–512 triangles, §3.1); a box is
//! built here for floats, pontoons and the validation cases. Its enclosed volume is the divergence theorem's
//! `V = Σ (1/6) v₀ · (v₁ × v₂)` (positive for an outward winding), which the checks use.

use std::collections::BTreeMap;
use std::sync::{Arc, OnceLock};

use kn_math::{DVec3, det};
use kn_units::CubicMeters;

use crate::drag::Face;

/// Why a shell was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MeshError {
    /// A triangle names a vertex the shell does not have.
    Index,
    /// The shell encloses no volume, or is wound inward.
    Volume,
}

/// A closed triangle shell, wound counter-clockwise seen from outside, in body axes.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HydroMesh {
    vertices: Vec<DVec3>,
    triangles: Vec<[usize; 3]>,
    /// What follows from them, worked out as the shell is built and shared by its copies.
    #[serde(skip)]
    known: Known,
}

/// What follows from a shell's vertices and triangles: one that has it is the same as one that has not.
#[derive(Clone, Debug, Default)]
struct Known(OnceLock<Arc<Shape>>);

/// A shell's triangles as their drag needs them, the furthest it reaches from its origin and the volume it encloses, m and m³.
#[derive(Debug)]
struct Shape {
    faces: Vec<Face>,
    reach: f64,
    volume: f64,
}

impl PartialEq for Known {
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

impl HydroMesh {
    /// Those triangles on those vertices.
    fn of(vertices: Vec<DVec3>, triangles: Vec<[usize; 3]>) -> Self {
        let mesh = Self { vertices, triangles, known: Known::default() };
        mesh.shape();
        mesh
    }

    fn shape(&self) -> &Shape {
        self.known.0.get_or_init(|| {
            let faces = self.triangles().map(Face::new).collect();
            let reach = det::sqrt(self.vertices.iter().map(|v| v.length_squared()).fold(0.0, det::max));
            Arc::new(Shape { faces, reach, volume: self.triangles().map(|[a, b, c]| a.dot(b.cross(c)) / 6.0).sum() })
        })
    }

    /// Each triangle as its drag needs it.
    pub(crate) fn faces(&self) -> &[Face] {
        &self.shape().faces
    }

    /// The furthest it reaches from its origin, m.
    pub(crate) fn reach(&self) -> f64 {
        self.shape().reach
    }

    /// A shell from its vertices and triangles.
    ///
    /// # Errors
    /// [`MeshError::Index`] if a triangle names a missing vertex, [`MeshError::Volume`] if the shell's enclosed volume
    /// is not positive (inward or open).
    pub fn new(vertices: Vec<DVec3>, triangles: Vec<[usize; 3]>) -> Result<Self, MeshError> {
        if triangles.iter().flatten().any(|&i| i >= vertices.len()) {
            return Err(MeshError::Index);
        }
        let mesh = Self::shared(&vertices, &triangles);
        if mesh.volume().value() > 0.0 { Ok(mesh) } else { Err(MeshError::Volume) }
    }

    /// Those triangles with every vertex once, however many faces built it for themselves: what is asked at the vertices (the sea's height) is
    /// asked once.
    fn shared(vertices: &[DVec3], triangles: &[[usize; 3]]) -> Self {
        let mut places = BTreeMap::new();
        let mut kept = Vec::with_capacity(vertices.len());
        let to: Vec<usize> = vertices
            .iter()
            .map(|v| {
                *places.entry((*v + DVec3::ZERO).to_array().map(f64::to_bits)).or_insert_with(|| {
                    kept.push(*v);
                    kept.len() - 1
                })
            })
            .collect();
        let of = |i: usize| to.get(i).copied().unwrap_or(0);
        Self::of(kept, triangles.iter().map(|t| t.map(of)).collect())
    }

    /// A box of `size` centred on the origin: 8 corners, 12 triangles.
    #[must_use]
    pub fn cuboid(size: DVec3) -> Self {
        let h = size / 2.0;
        let corner = |i: usize| {
            let pick = |bit: usize, half: f64| if i & bit == 0 { -half } else { half };
            DVec3::new(pick(1, h.x), pick(2, h.y), pick(4, h.z))
        };
        let vertices = (0..8).map(corner).collect();
        // Each face's four corners, counter-clockwise from outside, split along one diagonal.
        let faces = [[0, 4, 6, 2], [1, 3, 7, 5], [0, 1, 5, 4], [2, 6, 7, 3], [0, 2, 3, 1], [4, 5, 7, 6]];
        let triangles = faces.iter().flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]]).collect();
        Self::of(vertices, triangles)
    }

    /// A box from corner `min` to corner `max`: a compartment between bulkheads, or a float off the centre line.
    #[must_use]
    pub fn block(min: DVec3, max: DVec3) -> Self {
        let Self { mut vertices, triangles, .. } = Self::cuboid(max - min);
        let centre = (min + max) / 2.0;
        for v in &mut vertices {
            *v += centre;
        }
        Self::of(vertices, triangles)
    }

    /// The vertices, body axes.
    #[must_use]
    pub fn vertices(&self) -> &[DVec3] {
        &self.vertices
    }

    /// Every triangle as the places of its corners in [`HydroMesh::vertices`].
    #[must_use]
    pub fn corners(&self) -> &[[usize; 3]] {
        &self.triangles
    }

    /// Each triangle's three vertices, body axes.
    pub fn triangles(&self) -> impl Iterator<Item = [DVec3; 3]> + '_ {
        let of = |i: usize| self.vertices.get(i).copied();
        self.triangles.iter().filter_map(move |&[a, b, c]| Some([of(a)?, of(b)?, of(c)?]))
    }

    /// The volume it encloses.
    #[must_use]
    pub fn volume(&self) -> CubicMeters {
        CubicMeters::new(self.shape().volume)
    }
}

#[cfg(test)]
mod tests;
