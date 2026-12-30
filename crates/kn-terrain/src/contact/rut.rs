//! The rut a contact leaves (`terrain.md` §3.3, §5.2): every cell whose centre lies under the patch is pressed to the
//! patch's floor, its centre's height rounded up to a whole 40 µm unit (under a rigid wheel, the rim's height over the
//! cell), and what stood above goes into the berms just outside the patch's width, split by the commit's lateral bias.
//! Each cell is one [`Edit::Press`], so ruts go through the terrain step in the same sorted order as every other change
//! and land the same whichever order they arrive in.

use kn_math::DVec3;
use kn_terrain_contact::PatchCommit;
use kn_terrain_world::{CELL, CellPos, UNIT};
use kn_units::{Meters, floor_i64, floor_u64};

use crate::Edit;

/// The edits of `commit`'s rut, in cell order: its floor level ([`plane_rut_edits`] under a level plane).
#[must_use]
pub fn rut_edits(commit: &PatchCommit) -> Vec<Edit> {
    plane_rut_edits(commit, [0.0, 1.0, 0.0])
}

/// The edits of the rut a flat contact leaves lying on a plane through `commit`'s centre whose unit normal is
/// `normal`, in cell order: each cell pressed to the plane's height over its centre, rounded up to a whole unit. A
/// track's shoes on a hillside lie along the hill, and so does the floor they press; cut level at the patch centre's
/// height, a rut on a 30° slope was a terrace, cut a cell's rise deep at its upper end and left standing at its lower
/// (decisions §358).
#[must_use]
pub fn plane_rut_edits(commit: &PatchCommit, normal: [f64; 3]) -> Vec<Edit> {
    let centre = DVec3::new(commit.centre[0].value(), commit.centre[1].value(), commit.centre[2].value());
    let n = DVec3::from_array(normal);
    edits(commit, |c| floor_units(centre.y + rise(n, c - centre)))
}

/// The height over `at` (its `x` and `z`) of the plane through `plane`'s point whose unit normal is its second.
#[must_use]
pub fn plane_height((point, normal): (DVec3, [f64; 3]), at: DVec3) -> Meters {
    Meters::new(point.y + rise(DVec3::from_array(normal), at - point))
}

/// How far a plane of unit normal `n` rises over the level offset `d` (its `x` and `z`): `−(n_x d_x + n_z d_z) / n_y`,
/// nothing for a plane standing on edge.
pub(super) fn rise(n: DVec3, d: DVec3) -> f64 {
    if n.y > 1e-6 { -(n.x * d.x + n.z * d.z) / n.y } else { 0.0 }
}

/// The edits of the rut a rigid wheel of `radius` leaves under `commit`'s patch, its lowest point at `lowest`: each
/// cell is pressed to the wheel's rim over its centre, `lowest.y + r − √(r² − x²)` at `x` along the patch's forward
/// axis from the lowest point, not to the lowest point's own height. The soil under a rigid wheel's front arc is
/// pressed to the arc (Bekker 1969; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §4.1, fig. 4.1: the soil meets
/// the rim from the entry angle down to the bottom dead centre), so a cell the arc has only begun to press is cut no
/// deeper than the rim stands over it. Cut flat to the lowest point, the cells ahead of a wheel climbing out of a
/// deeper rut were cut as deep as the wheel then stood, and it fell back into them at each one (issue #127).
#[must_use]
pub fn rim_rut_edits(commit: &PatchCommit, (lowest, radius): (DVec3, Meters)) -> Vec<Edit> {
    let r = radius.value().max(0.0);
    let forward = DVec3::new(commit.forward[0], 0.0, commit.forward[2]).normalize_or_zero();
    edits(commit, |c| {
        let x = libm::fabs((c - lowest).dot(forward)).min(r);
        floor_units(lowest.y + r - libm::sqrt((r * r - x * x).max(0.0)))
    })
}

/// The height of a rut floor of `units` whole 40 µm units, as an [`Edit::Press`] carries it.
#[must_use]
pub fn rut_height(units: i64) -> Meters {
    Meters::new(f64_of(units) * UNIT.value())
}

/// Where a rut's soil goes: the offset from a point of the rut's line to the middles of its two berms, half the
/// patch's width and a cell out either way, and the right berm's share of the soil, of 65,535.
fn berms_of(commit: &PatchCommit) -> (DVec3, u16) {
    let right = DVec3::new(commit.right[0], 0.0, commit.right[2]).normalize_or_zero();
    let share = ((commit.lateral_berm_bias.clamp(-1.0, 1.0) + 1.0) * 0.5 * 65_535.0).clamp(0.0, 65_535.0);
    let right_share = floor_u64(share).and_then(|n| u16::try_from(n).ok()).unwrap_or(u16::MAX);
    (right * (0.5 * (commit.width.value() + CELL.value())), right_share)
}

/// The one edit of the simple track a contact leaves where nobody is near enough to look at it
/// (`docs/decisions.md` §1652): the cell under its lowest point `lowest`, pressed to that point, with the same two
/// berms and the same remembered pressure a full rut's cells would carry. A dozen cells' work in one.
#[must_use]
pub fn one_rut_edit(commit: &PatchCommit, lowest: DVec3) -> Vec<Edit> {
    let (side, right_share) = berms_of(commit);
    let berm = |p: DVec3| CellPos::under(Meters::new(p.x), Meters::new(p.z));
    vec![Edit::Press {
        cell: berm(lowest),
        floor: floor_units(lowest.y),
        pressure: commit.peak_pressure,
        berms: [berm(lowest - side), berm(lowest + side)],
        right: right_share,
    }]
}

/// The edits of `commit`'s rut, each cell pressed to `floor_at` its centre (at the patch centre's height), in cell
/// order.
fn edits(commit: &PatchCommit, floor_at: impl Fn(DVec3) -> i64) -> Vec<Edit> {
    let berm = |p: DVec3| CellPos::under(Meters::new(p.x), Meters::new(p.z));
    let (side, right_share) = berms_of(commit);
    cells_under((commit.centre, commit.forward, commit.right), (commit.length, commit.width))
        .into_iter()
        .map(|u| Edit::Press {
            cell: u.cell,
            floor: floor_at(u.middle),
            pressure: commit.peak_pressure,
            berms: [berm(u.on_line - side), berm(u.on_line + side)],
            right: right_share,
        })
        .collect()
}

/// A cell whose middle lies under a patch.
pub(super) struct Under {
    /// The cell.
    pub cell: CellPos,
    /// Its middle, at the patch's height.
    pub middle: DVec3,
    /// The point of the patch's own line abreast of it.
    pub on_line: DVec3,
    /// How far along that line from the patch's middle.
    pub along: f64,
}

/// Room for the cells under a patch, as many as a truck's wheel has under it.
const ROOM: usize = 32;

/// The cells whose middles lie under a patch at `centre`, `length` along `forward` and `width` along `right`, in cell
/// order.
pub(super) fn cells_under(
    (centre, forward, right): ([Meters; 3], [f64; 3], [f64; 3]),
    (length, width): (Meters, Meters),
) -> Vec<Under> {
    let centre = DVec3::from_array(centre.map(Meters::value));
    let forward = DVec3::new(forward[0], 0.0, forward[2]).normalize_or_zero();
    let right = DVec3::new(right[0], 0.0, right[2]).normalize_or_zero();
    let (half_l, half_w) = (0.5 * length.value(), 0.5 * width.value());
    let reach = kn_math::det::hypot(half_l, half_w);
    let under = |p: DVec3| CellPos::under(Meters::new(p.x), Meters::new(p.z));
    // No cell of the patch lies further out east or south than its corners, with a micrometre for the roundings: the two axes are a tilted body's, seen
    // from above, and need not stand quite square.
    let square = (forward.x * right.z - forward.z * right.x).abs();
    let out = |f: f64, r: f64| ((r.abs() * half_l + f.abs() * half_w) / square + 1e-6).min(reach);
    let far = DVec3::new(out(forward.z, right.z), 0.0, out(forward.x, right.x));
    let (lo, hi) = (under(centre - far), under(centre + far));
    let mut out = Vec::with_capacity(ROOM);
    for z in lo.z..=hi.z {
        let south = (f64_of(z) + 0.5) * CELL.value();
        let (along_z, across_z) = ((south - centre.z) * forward.z, (south - centre.z) * right.z);
        for x in lo.x..=hi.x {
            let east = (f64_of(x) + 0.5) * CELL.value();
            let along = (east - centre.x) * forward.x + along_z;
            let across = (east - centre.x) * right.x + across_z;
            if along.abs() > half_l || across.abs() > half_w {
                continue;
            }
            let (cell, middle) = (CellPos::new(x, z), DVec3::new(east, centre.y, south));
            out.push(Under { cell, middle, on_line: centre + forward * along, along });
        }
    }
    out
}

/// The height a rut pressed by a contact at `height` is cut to: `height` rounded up to a whole 40 µm unit. Rounded
/// up, because a floor a fraction of a unit under the contact would leave it a gap to fall through each step; a
/// contact that measures how deep it has pressed measures to this floor, not to itself, or the fraction is counted
/// again every step.
#[must_use]
pub fn rut_floor(height: Meters) -> Meters {
    rut_height(floor_units(height.value()))
}

/// [`rut_floor`] in whole units, as an [`Edit::Press`] carries it.
#[must_use]
pub fn floor_units(height: f64) -> i64 {
    whole(libm::ceil(height / UNIT.value()))
}

/// The floor of `v` as a whole number, saturating near ±2³¹ (±86 km of 40 µm units, past any ground).
fn whole(v: f64) -> i64 {
    floor_i64(v.clamp(-2_147_483_647.0, 2_147_483_647.0)).unwrap_or(0)
}

/// `n` as an `f64` (exact for any cell index here).
pub(super) fn f64_of(n: i64) -> f64 {
    i32::try_from(n).map_or(0.0, f64::from)
}
