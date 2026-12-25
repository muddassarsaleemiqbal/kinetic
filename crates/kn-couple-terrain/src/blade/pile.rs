//! The loose soil a blade meets: the pile within its reach, what of it stands above the edge, and the ground's cells its
//! foot sweeps.

use std::collections::BTreeMap;

use kn_math::DVec3;
use kn_terrain_soil::{SoilKind, TICK};
use kn_terrain_tool::Pile;
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_units::{Kilograms, Meters, Pascals, Radians, SquareMeters};

use crate::cutter::{centre, f64_of, forward};

/// A layer under the edge no thicker than this, m, goes with what is above it: about a clod's size, which the edge
/// catches and drags along.
const FILM: f64 = 0.005;
/// The farthest that soil goes over a pile in a step, cells: 8 m.
const FARTHEST: u32 = 64;

/// How much higher cells stand, by their `z` and `x`, m.
pub(super) type Laid = BTreeMap<(i64, i64), f64>;

/// How far the edge at `ends` passes over the ground (its bank) at `cell`, m; negative where it is under it.
pub(super) fn over(ground: &Ground, ends: [DVec3; 2], cell: CellPos) -> f64 {
    over_bank(ends, cell, ground.solid_units(cell))
}

/// [`over`] where the bank at `cell` stands `solid` units high.
fn over_bank([a, b]: [DVec3; 2], cell: CellPos, solid: i64) -> f64 {
    let along = b - a;
    let t = ((centre(cell) - a).with_y(0.0).dot(along) / along.length_squared().max(f64::MIN_POSITIVE)).clamp(0.0, 1.0);
    a.y + t * along.y - f64_of(solid) * UNIT.value()
}

/// How deep a layer of the loose soil on `cell`, which lies on the snow cover there, an edge at `ends` passes over, m: none of
/// it where that is no more than a [`FILM`].
pub(super) fn left(ground: &Ground, ends: [DVec3; 2], cell: CellPos) -> f64 {
    left_on(ends, cell, (ground.solid_units(cell), ground.snow(cell).depth().value()))
}

/// [`left`] where the bank at `cell` stands `solid` units high and the snow cover `snow` deep on it, m.
fn left_on(ends: [DVec3; 2], cell: CellPos, (solid, snow): (i64, f64)) -> f64 {
    let leave = over_bank(ends, cell, solid) - snow;
    if leave > FILM { leave } else { 0.0 }
}

/// The loose soil on `cell`, ticks per kind, and the share of it that an edge at `ends` pushes: what stands above it.
pub(super) fn pushed(ground: &Ground, ends: [DVec3; 2], cell: CellPos) -> ([u32; 8], f64) {
    let loose = ground.loose_ticks(cell);
    if loose.iter().all(|&n| n == 0) {
        return (loose, 0.0);
    }
    let spot = ground.spot(cell);
    let on = (spot.solid_units(), spot.snow().depth().value());
    (loose, share(ends, cell, on, spot.surface()))
}

/// The share of the loose soil on `cell`, up to `surface`, m, over a bank and a snow cover as [`left_on`] has them, that an edge at `ends` pushes.
fn share(ends: [DVec3; 2], cell: CellPos, on: (i64, f64), surface: f64) -> f64 {
    let depth = surface - f64_of(on.0) * UNIT.value();
    (1.0 - left_on(ends, cell, on) / depth.max(f64::MIN_POSITIVE)).max(0.0)
}

/// The friction of `loose` soil on the face, `tan δ`, by its kinds' shares: snow's where there is none.
pub(super) fn drag(loose: [u32; 8]) -> f64 {
    let all: f64 = loose.iter().map(|&n| f64::from(n)).sum();
    let tan = |kind: SoilKind| libm::tan(kind.params().steel_friction.value());
    if all > 0.0 {
        SoilKind::ALL.into_iter().zip(loose).map(|(kind, n)| tan(kind) * f64::from(n) / all).sum()
    } else {
        tan(SoilKind::Snow)
    }
}

/// The steepest that the `loose` soil on `cell` lies, as a tangent, by its kinds' shares.
fn lies(ground: &Ground, cell: CellPos, loose: [u32; 8]) -> f64 {
    let deep = ground.loose_deep(cell);
    let (sum, all) =
        SoilKind::ALL.into_iter().zip(loose).filter(|(_, n)| *n > 0).fold((0.0, 0.0), |(sum, all), (kind, n)| {
            (sum + f64::from(n) * libm::tan(ground.lies(cell, kind, deep).value()), all + f64::from(n))
        });
    if all > 0.0 { sum / all } else { 0.0 }
}

/// Where soil shoved up on `cell` ahead of a mouldboard comes to rest, whose top is `top` high: over what stands as high as that, since nothing
/// holds it there, and down the pile's far side while that is steeper than it lies.
/// `laid` is how much higher each cell stands by what this step has shoved there already, m, and `deep` how much more comes with this.
pub(super) fn rolls(ground: &Ground, cell: CellPos, (ahead, top): (DVec3, f64), laid: &mut Laid, deep: f64) -> CellPos {
    let size = CELL.value();
    let next = |c: CellPos| {
        let p = centre(c) + ahead * size;
        CellPos::under(Meters::new(p.x), Meters::new(p.z))
    };
    let height = |c: CellPos| ground.surface(c) + laid.get(&(c.z, c.x)).copied().unwrap_or(0.0);
    let (mut at, mut high) = (cell, height(cell));
    for _ in 0..FARTHEST {
        let on = next(at);
        let there = height(on);
        // What it rolls over is the pile: on bank that falls away it stays where it was shoved, for the relaxation to take down.
        let loose = ground.loose_ticks(at);
        let steep = high - there > size * lies(ground, at, loose) && loose.iter().any(|&n| n > 0);
        if high < top && !steep {
            break;
        }
        (at, high) = (on, there);
    }
    *laid.entry((at.z, at.x)).or_insert(0.0) += deep;
    at
}

/// The loose soil within `reach` ahead of an edge from `a` to `b` and above it, along its width: its mass, base, and repose angle
/// as its friction (mass-weighted on the tangent), with no cohesion; and its friction on the face, `tan δ`, weighted so too.
pub(super) fn pile(ground: &Ground, [a, b]: [DVec3; 2], reach: f64) -> (Pile, f64) {
    let ahead = forward([a, b]);
    let along = (b - a).normalize_or_zero();
    let width = (b - a).length();
    let mid = (a + b) * 0.5;
    let corners = [a, b, b + ahead * reach, a + ahead * reach];
    let (lo, hi) = corners
        .iter()
        .fold((DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)), |(l, h), p| (l.min(*p), h.max(*p)));
    let (x0, z0) = (
        CellPos::under(Meters::new(lo.x), Meters::new(lo.z)).x,
        CellPos::under(Meters::new(lo.x), Meters::new(lo.z)).z,
    );
    let hi_cell = CellPos::under(Meters::new(hi.x), Meters::new(hi.z));
    let faces = SoilKind::ALL.map(|kind| libm::tan(kind.params().steel_friction.value()));
    let (mut ticks, mut cells, mut tan_sum, mut face_sum) = (0.0, 0u32, 0.0, 0.0);
    let read = ground.heights(CellPos::new(x0, z0), [hi_cell.x - x0 + 1, hi_cell.z - z0 + 1]);
    let mut read = read.into_iter();
    let (mut lying, mut walk) = (ground.lying(), ground.walk());
    for z in z0..=hi_cell.z {
        for x in x0..=hi_cell.x {
            let cell = CellPos::new(x, z);
            let Some((solid, high)) = read.next() else { continue };
            let p = centre(cell) - mid;
            let (s, t) = (p.dot(ahead), p.dot(along));
            if s <= 0.0 || s > reach || t.abs() > 0.5 * width {
                continue;
            }
            cells += 1;
            if high <= 0.0 {
                continue;
            }
            let (loose, snow) = (walk.loose_ticks(cell), walk.spot(cell).snow().depth().value());
            let share = share([a, b], cell, (solid, snow), (f64_of(solid) + high) * UNIT.value());
            let deep = Meters::new(high * UNIT.value());
            for ((&n, &kind), &face) in loose.iter().zip(&SoilKind::ALL).zip(&faces) {
                if n > 0 {
                    let pushed = f64::from(n) * share;
                    ticks += pushed;
                    tan_sum += pushed * lying.tangent(cell, kind, deep);
                    face_sum += pushed * face;
                }
            }
        }
    }
    let mass = TICK.value() * ticks;
    let [tan, face] = [tan_sum, face_sum].map(|sum| if ticks > 0.0 { sum / ticks } else { 0.0 });
    let pile = Pile {
        mass: Kilograms::new(mass),
        base: SquareMeters::new(f64::from(cells) * CELL.value() * CELL.value()),
        friction: Radians::new(libm::atan(tan)),
        cohesion: Pascals::new(0.0),
    };
    (pile, face)
}

/// The cells whose centres lie in the quad an edge swept from `from` to `to`, in cell order.
pub(super) fn swept(from: [DVec3; 2], to: [DVec3; 2]) -> Vec<CellPos> {
    let quad = [from[0], from[1], to[1], to[0]].map(|p| [p.x, p.z]);
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in &quad {
        lo = [lo[0].min(p[0]), lo[1].min(p[1])];
        hi = [hi[0].max(p[0]), hi[1].max(p[1])];
    }
    let (a, b) = (
        CellPos::under(Meters::new(lo[0]), Meters::new(lo[1])),
        CellPos::under(Meters::new(hi[0]), Meters::new(hi[1])),
    );
    let mut out = Vec::new();
    for z in a.z..=b.z {
        for x in a.x..=b.x {
            let cell = CellPos::new(x, z);
            let c = centre(cell);
            if inside(&quad, [c.x, c.z]) {
                out.push(cell);
            }
        }
    }
    out
}

/// The cells whose centres lie within `depth` behind an edge at `ends` and along its width, in cell order.
pub(super) fn behind(ends: [DVec3; 2], depth: f64) -> Vec<CellPos> {
    let back = -forward(ends) * depth;
    swept([ends[0] + back, ends[1] + back], ends)
}

/// Whether `p` is inside the convex quad `q` (either winding), its edges counted in.
fn inside(q: &[[f64; 2]; 4], p: [f64; 2]) -> bool {
    let mut sign = 0.0;
    for i in 0..4 {
        let (Some(a), Some(b)) = (q.get(i), q.get((i + 1) % 4)) else { return false };
        let cross = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
        if cross != 0.0 {
            if sign != 0.0 && cross.signum() != sign {
                return false;
            }
            sign = cross.signum();
        }
    }
    sign != 0.0
}
