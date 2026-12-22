//! A box hull's shell cut into a finer mesh, a planing hull's, and watertight compartments.
//!
//! The builder decimates a hull's envelope to 64–512 triangles (`air-water-hydro.md` §3.1). A stress scene has no
//! builder hull, so it cuts a box's six faces into a grid of triangles, the count the design's boats carry, so that
//! clipping each shell at the surface costs what a built hull's would (128 for a boat, 512 for AW2's ship). Its last
//! seventh forward narrows in plan to a tenth of the beam at the stem: a box's prismatic coefficient of one has no
//! finite form factor in Holtrop and Mennen's regression (`(1 − C_P)^−0.6042`), so its resistance would be unbounded.
//! The compartments are the box split by transverse bulkheads.

use kn_geom::{Part, Parts};
use kn_hydro::HydroMesh;
use kn_math::{DMat3, DVec3, det};
use kn_physics::{Assembly, Shape};
use kn_units::{KilogramMetersSquared, Kilograms};

/// Cells along the length, the height and the beam: 7 × 2 × 2 gives the design's 128 triangles.
const CUTS: [u32; 3] = [7, 2, 2];
/// The share of the length, forward, over which the bow narrows.
const BOW: f64 = 1.0 / 7.0;
/// How much of the beam the bow gives up at the stem.
const STEM: f64 = 0.9;

/// A box of `size` (length along x, height along y, beam along z) centred on the origin, its faces cut into
/// [`CUTS`] cells of two triangles each, wound outward.
#[must_use]
pub fn shell(size: DVec3) -> HydroMesh {
    shell_cut(size, CUTS, DVec3::ZERO)
}

/// [`shell`] cut into `cuts` cells along the length, the height and the beam, and moved by `offset`: the shell in
/// the axes of a body whose centre of mass is not the box's centre.
#[must_use]
pub fn shell_cut(size: DVec3, cuts: [u32; 3], offset: DVec3) -> HydroMesh {
    let h = size / 2.0;
    let cuts = cuts.map(|c| c.max(1));
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    // Each face: the axis it faces along, the side, and the two axes across it.
    for (axis, across) in [(0_usize, [1_usize, 2]), (1, [0, 2]), (2, [0, 1])] {
        for side in [-1.0, 1.0] {
            face(h, cuts, (axis, side, across), &mut vertices, &mut triangles);
        }
    }
    let shoulder = h.x - 2.0 * h.x * BOW;
    for v in &mut vertices {
        let forward = det::clamp((v.x - shoulder) / (h.x - shoulder), 0.0, 1.0);
        v.z *= 1.0 - STEM * forward;
        *v += offset;
    }
    HydroMesh::new(vertices, triangles).unwrap_or_else(|_| HydroMesh::cuboid(size))
}

/// A planing hull's shell in its body's axes, its centre of mass `centre` from the foot of its transom: a prism of `size` whose
/// bottom rises to its chines at `deadrise` rad, with vertical sides, its forward third narrowing to the stem, cut into `stations` so that
/// each strip of bottom slams by itself: `10 stations + 6` triangles.
#[must_use]
pub fn vee(size: DVec3, deadrise: f64, stations: u32, centre: DVec3) -> HydroMesh {
    let count = stations.max(1);
    let rise = 0.5 * size.z * det::tan(deadrise);
    let mut vertices = Vec::new();
    for i in 0..=count {
        let along = f64::from(i) / f64::from(count);
        let fine = det::clamp((along - 0.65) / 0.35, 0.0, 1.0);
        let half = 0.5 * size.z * (1.0 - 0.95 * fine * fine);
        // The forefoot lifts as the bow narrows.
        let keel = -centre.y + 0.5 * size.y * fine * fine;
        let chine = (keel + rise).min(size.y - centre.y - 0.1);
        let x = size.x * along - centre.x;
        let deck = size.y - centre.y;
        vertices.extend([
            DVec3::new(x, keel, 0.0),
            DVec3::new(x, chine, half),
            DVec3::new(x, deck, half),
            DVec3::new(x, deck, -half),
            DVec3::new(x, chine, -half),
        ]);
    }
    let last = 5 * usize::try_from(count).unwrap_or(0);
    let mut triangles = Vec::new();
    for a in (0..last).step_by(5) {
        let b = a + 5;
        for k in 0..5 {
            let n = (k + 1) % 5;
            // Each side cut the other's mirror image: the bow's cells are twisted, and cut alike they would float it with a heel.
            triangles.extend(if k < 3 {
                [[a + k, b + k, b + n], [a + k, b + n, a + n]]
            } else {
                [[a + k, b + k, a + n], [b + k, b + n, a + n]]
            });
        }
    }
    for k in 1..4 {
        triangles.extend([[0, k, k + 1], [last, last + k + 1, last + k]]);
    }
    HydroMesh::new(vertices, triangles).unwrap_or_else(|_| HydroMesh::cuboid(size))
}

/// A box of `size` centred at `at` in a body's axes, weighing `mass` about `centre` with moments of inertia `inertia` along the axes.
#[must_use]
pub fn weighed(
    (size, at): (DVec3, DVec3),
    mass: Kilograms,
    centre: DVec3,
    inertia: [KilogramMetersSquared; 3],
) -> Option<Assembly> {
    let inertia = DMat3::from_diagonal(DVec3::from_array(inertia.map(KilogramMetersSquared::value)));
    Some(Assembly { parts: Parts::new(vec![Part::new(Shape::cuboid(size), at)])?, mass, centre, inertia })
}

/// One face of the box of half size `h`: the grid of points on it, and two triangles a cell turned to face out.
fn face(
    h: DVec3,
    cuts: [u32; 3],
    (axis, side, [u, v]): (usize, f64, [usize; 2]),
    vertices: &mut Vec<DVec3>,
    triangles: &mut Vec<[usize; 3]>,
) {
    let half = h.to_array();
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
    compartments_at(size, count, DVec3::ZERO)
}

/// [`compartments`] moved by `offset`.
#[must_use]
pub fn compartments_at(size: DVec3, count: u32, offset: DVec3) -> Vec<HydroMesh> {
    let n = count.max(1);
    let (h, step) = (size / 2.0, size.x / f64::from(n));
    (0..n)
        .map(|i| {
            let aft = -h.x + step * f64::from(i);
            HydroMesh::block(DVec3::new(aft, -h.y, -h.z) + offset, DVec3::new(aft + step, h.y, h.z) + offset)
        })
        .collect()
}
