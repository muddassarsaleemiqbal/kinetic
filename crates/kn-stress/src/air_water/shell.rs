//! A box hull's shell cut into a finer mesh, and its watertight compartments.
//!
//! The builder decimates a hull's envelope to 64–512 triangles (`air-water-hydro.md` §3.1). A stress scene has no
//! builder hull, so it cuts a box's six faces into a grid of triangles, the count the design's boats carry, so that
//! clipping each shell at the surface costs what a built hull's would. Its last seventh forward narrows in plan to a
//! tenth of the beam at the stem: a box's prismatic coefficient of one has no finite form factor in Holtrop and
//! Mennen's regression (`(1 − C_P)^−0.6042`), so its resistance would be unbounded. The compartments are the box
//! split by transverse bulkheads.

use kn_hydro::HydroMesh;
use kn_math::DVec3;

/// Cells along the length, the height and the beam: 7 × 2 × 2 gives the design's 128 triangles.
const CUTS: [u32; 3] = [7, 2, 2];
/// How much of the beam the bow gives up at the stem.
const STEM: f64 = 0.9;

/// A box of `size` (length along x, height along y, beam along z) centred on the origin, its faces cut into
/// [`CUTS`] cells of two triangles each, wound outward.
#[must_use]
pub fn shell(size: DVec3) -> HydroMesh {
    let h = size / 2.0;
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    // Each face: the axis it faces along, the side, and the two axes across it.
    for (axis, across) in [(0_usize, [1_usize, 2]), (1, [0, 2]), (2, [0, 1])] {
        for side in [-1.0, 1.0] {
            face(h, (axis, side, across), &mut vertices, &mut triangles);
        }
    }
    let length = 2.0 * h.x;
    let shoulder = h.x - length / f64::from(CUTS[0].max(1));
    for v in &mut vertices {
        let forward = kn_math::det::clamp((v.x - shoulder) / (h.x - shoulder), 0.0, 1.0);
        v.z *= 1.0 - STEM * forward;
    }
    HydroMesh::new(vertices, triangles).unwrap_or_else(|_| HydroMesh::cuboid(size))
}

/// One face of the box of half size `h`: the grid of points on it, and two triangles a cell turned to face out.
fn face(
    h: DVec3,
    (axis, side, [u, v]): (usize, f64, [usize; 2]),
    vertices: &mut Vec<DVec3>,
    triangles: &mut Vec<[usize; 3]>,
) {
    let half = h.to_array();
    let cuts = CUTS.map(|c| c.max(1));
    let (nu, nv) = (cuts.get(u).copied().unwrap_or(1), cuts.get(v).copied().unwrap_or(1));
    let (hu, hv, ha) = (half.get(u).copied().unwrap_or(0.0), half.get(v).copied().unwrap_or(0.0), half.get(axis));
    let at = |i: u32, j: u32| {
        let mut p = [0.0; 3];
        if let Some(a) = p.get_mut(axis) {
            *a = side * ha.copied().unwrap_or(0.0);
        }
        if let Some(a) = p.get_mut(u) {
            *a = -hu + 2.0 * hu * f64::from(i) / f64::from(nu);
        }
        if let Some(a) = p.get_mut(v) {
            *a = -hv + 2.0 * hv * f64::from(j) / f64::from(nv);
        }
        DVec3::from_array(p)
    };
    let mut outward = DVec3::ZERO.to_array();
    if let Some(a) = outward.get_mut(axis) {
        *a = side;
    }
    let outward = DVec3::from_array(outward);
    let start = vertices.len();
    for j in 0..=nv {
        for i in 0..=nu {
            vertices.push(at(i, j));
        }
    }
    let row = usize::try_from(nu).unwrap_or(1) + 1;
    let index = |i: u32, j: u32| start + usize::try_from(j).unwrap_or(0) * row + usize::try_from(i).unwrap_or(0);
    for j in 0..nv {
        for i in 0..nu {
            let [a, b, c, d] = [index(i, j), index(i + 1, j), index(i + 1, j + 1), index(i, j + 1)];
            for t in [[a, b, c], [a, c, d]] {
                let [p, q, r] = t.map(|k| vertices.get(k).copied().unwrap_or(DVec3::ZERO));
                let [x, y, z] = t;
                triangles.push(if (q - p).cross(r - p).dot(outward) >= 0.0 { t } else { [x, z, y] });
            }
        }
    }
}

/// The box of `size` split by `count` transverse bulkheads into `count` equal watertight compartments, aft first.
#[must_use]
pub fn compartments(size: DVec3, count: u32) -> Vec<HydroMesh> {
    let n = count.max(1);
    let (h, step) = (size / 2.0, size.x / f64::from(n));
    (0..n)
        .map(|i| {
            let aft = -h.x + step * f64::from(i);
            HydroMesh::block(DVec3::new(aft, -h.y, -h.z), DVec3::new(aft + step, h.y, h.z))
        })
        .collect()
}
