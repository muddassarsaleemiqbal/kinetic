//! A hull as the water sees it (§3.1): a closed shell of triangles wound outward, in body axes.
//!
//! The builder compiles a hull's watertight envelope into one of these (decimated to 64–512 triangles, §3.1); a box is
//! built here for floats, pontoons and the validation cases. Its enclosed volume is the divergence theorem's
//! `V = Σ (1/6) v₀ · (v₁ × v₂)` (positive for an outward winding), which the checks use.

use kn_math::DVec3;
use kn_units::CubicMeters;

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
}

impl HydroMesh {
    /// A shell from its vertices and triangles.
    ///
    /// # Errors
    /// [`MeshError::Index`] if a triangle names a missing vertex, [`MeshError::Volume`] if the shell's enclosed volume
    /// is not positive (inward or open).
    pub fn new(vertices: Vec<DVec3>, triangles: Vec<[usize; 3]>) -> Result<Self, MeshError> {
        if triangles.iter().flatten().any(|&i| i >= vertices.len()) {
            return Err(MeshError::Index);
        }
        let mesh = Self { vertices, triangles };
        if mesh.volume().value() > 0.0 { Ok(mesh) } else { Err(MeshError::Volume) }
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
        Self { vertices, triangles }
    }

    /// A box from corner `min` to corner `max`: a compartment between bulkheads, or a float off the centre line.
    #[must_use]
    pub fn block(min: DVec3, max: DVec3) -> Self {
        let mut cube = Self::cuboid(max - min);
        let centre = (min + max) / 2.0;
        for v in &mut cube.vertices {
            *v += centre;
        }
        cube
    }

    /// The vertices, body axes.
    #[must_use]
    pub fn vertices(&self) -> &[DVec3] {
        &self.vertices
    }

    /// Each triangle's three vertices, body axes.
    pub fn triangles(&self) -> impl Iterator<Item = [DVec3; 3]> + '_ {
        self.triangles.iter().filter_map(|t| {
            let [a, b, c] = t.map(|i| self.vertices.get(i).copied());
            Some([a?, b?, c?])
        })
    }

    /// The volume it encloses.
    #[must_use]
    pub fn volume(&self) -> CubicMeters {
        CubicMeters::new(self.triangles().map(|[a, b, c]| a.dot(b.cross(c)) / 6.0).sum())
    }
}

#[cfg(test)]
mod tests;
