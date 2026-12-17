//! The rut a contact leaves (`terrain.md` §3.3, §5.2): every cell whose centre lies under the patch is pressed to the
//! patch's floor, its centre's height rounded up to a whole 40 µm unit, and what stood above goes into the berms just outside the patch's width,
//! split by the commit's lateral bias. Each cell is one [`Edit::Press`], so ruts go through the terrain step in the
//! same sorted order as every other change and land the same whichever order they arrive in.

use kn_math::DVec3;
use kn_terrain_contact::PatchCommit;
use kn_terrain_world::{CELL, CellPos, UNIT};
use kn_units::Meters;

use crate::Edit;

/// The edits of `commit`'s rut, in cell order.
#[must_use]
pub fn rut_edits(commit: &PatchCommit) -> Vec<Edit> {
    let centre = DVec3::new(commit.centre[0].value(), commit.centre[1].value(), commit.centre[2].value());
    let forward = DVec3::new(commit.forward[0], 0.0, commit.forward[2]).normalize_or_zero();
    let right = DVec3::new(commit.right[0], 0.0, commit.right[2]).normalize_or_zero();
    let (half_l, half_w) = (0.5 * commit.length.value(), 0.5 * commit.width.value());
    let reach = half_l.hypot(half_w);
    let under = |p: DVec3| CellPos::under(Meters::new(p.x), Meters::new(p.z));
    let (lo, hi) = (under(centre - DVec3::new(reach, 0.0, reach)), under(centre + DVec3::new(reach, 0.0, reach)));
    let floor = floor_units(centre.y);
    let share = ((commit.lateral_berm_bias.clamp(-1.0, 1.0) + 1.0) * 0.5 * 65_535.0).clamp(0.0, 65_535.0);
    let right_share = (0u16..=u16::MAX).find(|&k| f64::from(k) >= libm::floor(share)).unwrap_or(u16::MAX);
    let side = half_w + 0.5 * CELL.value();
    let mut out = Vec::new();
    for z in lo.z..=hi.z {
        for x in lo.x..=hi.x {
            let cell = CellPos::new(x, z);
            let c = DVec3::new((f64_of(x) + 0.5) * CELL.value(), centre.y, (f64_of(z) + 0.5) * CELL.value());
            let (along, across) = ((c - centre).dot(forward), (c - centre).dot(right));
            if along.abs() > half_l || across.abs() > half_w {
                continue;
            }
            let at = centre + forward * along;
            out.push(Edit::Press {
                cell,
                floor,
                pressure: commit.peak_pressure,
                berms: [under(at - right * side), under(at + right * side)],
                right: right_share,
            });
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
    Meters::new(f64_of(floor_units(height.value())) * UNIT.value())
}

/// [`rut_floor`] in whole units.
fn floor_units(height: f64) -> i64 {
    whole(libm::ceil(height / UNIT.value()))
}

/// The floor of `v` as a whole number, saturating near ±2³¹ (±86 km of 40 µm units, past any ground).
fn whole(v: f64) -> i64 {
    let f = libm::floor(v.clamp(-2_147_483_647.0, 2_147_483_647.0));
    let (neg, mut left) = (f < 0.0, libm::fabs(f));
    let mut out: i64 = 0;
    for bit in (0..31).rev() {
        let w = libm::ldexp(1.0, bit);
        if left >= w {
            left -= w;
            out |= 1 << bit;
        }
    }
    if neg { -out } else { out }
}

/// `n` as an `f64` (exact for any cell index here).
fn f64_of(n: i64) -> f64 {
    i32::try_from(n).map_or(0.0, f64::from)
}
