//! What a contact does to loose soil and fill under it as it passes (`terrain.md` §3.7): it stands on the soil lying
//! loose where it comes, which is ground from then on, and kneads the soil laid under it denser.

use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CELL, World};
use kn_units::{Meters, Newtons, Pascals};

use super::rut::cells_under;
use super::sample::soil_left;
use crate::Edit;

/// How far before and behind its patch a contact's loose soil is made ground, in cells: what it looks at of the ground
/// ahead of it ([`super::ground_ahead`]), and a cell for its next step.
const AHEAD: f64 = 2.0;

/// How far over loose soil a contact comes to be on it by its next step: what it falls at 12 m/s.
const NEAR: f64 = 0.05;

/// Loose soil so thin on rock or paving is a film on it, m: a tread presses it aside into the texture and stands on the road under it.
const FILM: f64 = 0.01;

/// The edits of a contact on the soil lying loose or laid in its way, in cell order; none on ground with neither. Its
/// patch is at `centre`, its lowest point's height, `length` along `forward` and `width` along `right`, and presses
/// `load` straight down.
///
/// It comes onto the loose soil it is over or meets ahead no steeper than one in one ([`Edit::TreadIn`]): steeper than
/// that, as soil tipped round a wheel that stands, or a wheel already deep in a heap, it is in the soil and not on it,
/// and pushes it aside. Under [`FILM`] of it on rock it is on the rock.
#[must_use]
pub fn rolled_edits(
    ground: &World,
    axes: ([Meters; 3], [f64; 3], [f64; 3]),
    (length, width): (Meters, Meters),
    load: Newtons,
) -> Vec<Edit> {
    let ([east, low, south], ..) = axes;
    let breadth = Meters::new(width.value().min(length.value()));
    let reach = Meters::new(length.value() + 2.0 * AHEAD * CELL.value());
    if ground.is_bare([east, south], Meters::new(0.5 * libm::hypot(reach.value(), width.value()))) {
        return Vec::new();
    }
    let half = 0.5 * length.value();
    let mut out = Vec::new();
    let near = cells_under(axes, (reach, width));
    let mut walk = ground.walk();
    for under in &near {
        let cell = under.cell;
        let ticks = walk.loose_ticks(cell);
        if ticks == [0; 8] {
            continue;
        }
        let snow = ticks.get(SoilKind::Snow.index()).copied().unwrap_or(0) > 0;
        if !snow && soil_left(ground, cell).value() <= 0.0 && ground.loose_deep(cell).value() < FILM {
            continue;
        }
        let over = walk.spot(cell).surface() - low.value();
        if over > -NEAR && over <= under.along.abs().max(half) {
            out.push(Edit::TreadIn { cell, breadth });
        }
    }
    let area = length.value() * width.value();
    if load.value() > 0.0 && area > 0.0 {
        let pressure = Pascals::new(load.value() / area);
        // Those of them under the patch itself.
        let on = near.iter().filter(|u| u.along.abs() <= half);
        let laid = on.filter(|u| !walk.spot(u.cell).fill().is_empty());
        out.extend(laid.map(|u| Edit::Knead { cell: u.cell, pressure, sides: [length, width] }));
    }
    out
}
