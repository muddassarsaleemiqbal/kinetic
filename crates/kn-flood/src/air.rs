//! Air shut in over a compartment's water (§6.2, item 2).
//!
//! A room with no vent keeps its air as the water comes in, and the air holds the water back: squeezed slowly it stays at
//! the water's temperature, so its pressure times its volume does not change, and water stops coming in once the air
//! presses as hard as the sea does at the hole (Ruponen, *Progressive Flooding of a Damaged Passenger Ship*, 2007). That
//! is how a holed hull with its hatches battened floats on, and why opening one sinks it.
//!
//! - **Squeezed fast it warms**, and presses harder: what the water does on it stays in it, `d(pV) = −(γ − 1) p dV`, and goes into the walls and the water over a
//!   minute or so. So a flood that comes in a few seconds meets air at `p V^1.4`, one that takes minutes air at `p V`.
//! - **Rooms share their air** through any opening whose top stands above the water on both sides, and share the
//!   atmosphere's through one to the sea or to a vented room.
//! - **Air bubbles out** of an opening that the water inside does not cover, once it presses harder than the water
//!   outside at the opening's top. So a hole in a side lets water in and air out past each other until the water inside
//!   covers it, and only then does the air left hold. Air bubbles in the same way: a holed room lifted out of the sea, its hatches still shut, lets its water go as air comes in
//!   past it at the hole's top (a hole of some centimetres; under that water's skin holds, which is left out).

use kn_math::{DQuat, DVec3, det};
use kn_units::{Joules, KilogramsPerCubicMeter, Meters, MetersPerSecondSquared, Pascals, Seconds};

use crate::opening::{Opening, Placed, Room};
use crate::sounding::Compartment;
use crate::transfer::Pocket;

/// Air's ratio of specific heats.
const SQUEEZED: f64 = 1.4;
/// The heat a cubic metre of it holds for each kelvin at the pressure of one atmosphere, J/(m³ K), and what each square metre round it takes for each, W/(m² K): still air
/// against walls and water (an estimate).
const HOLDS: f64 = 880.0;
const TAKES: f64 = 6.0;

/// Warms the shut-in air of a room by what its water has squeezed it since the last step, `dt` ago, and lets it cool into what stands round it.
fn warm(room: &mut Compartment, dt: Seconds) {
    let Some(air) = room.air else { return };
    let (warmth, before) = room.warmth;
    let now = room.space();
    let (was, is) = (before.value(), now.value().max(1e-9));
    // By the exact law for no heat lost, `p V^γ` the same.
    let whole = air.value() + warmth.value();
    let gained = if was > 0.0 { whole * (det::pow(was / is, SQUEEZED - 1.0) - 1.0) } else { 0.0 };
    // A room's walls and water are about those of a cube of its air.
    let cools = det::exp(-dt.value() * TAKES * 6.0 / (HOLDS * det::pow(is, 1.0 / 3.0)));
    room.warmth = (Joules::new((warmth.value() + gained) * cools), now);
}

/// The pressures the rooms' air stands at.
pub(crate) struct Outside {
    /// The air's pressure on the sea.
    pub atmosphere: Pascals,
    /// The water's weight, N/m³.
    pub weight: f64,
    /// The sea's surface.
    pub sea: f64,
}

impl Outside {
    pub fn new(
        atmosphere: Pascals,
        density: KilogramsPerCubicMeter,
        gravity: MetersPerSecondSquared,
        sea: Meters,
    ) -> Self {
        Self { atmosphere, weight: (density.value() * gravity.value()).max(1e-9), sea: sea.value() }
    }
}

/// Lets the rooms' air share, escape and settle through `openings` with the hull at `pose`, and gives each room's.
pub(crate) fn pockets(
    compartments: &mut [Compartment],
    openings: &[Opening],
    pose: (DVec3, DQuat),
    outside: &Outside,
    dt: Seconds,
) -> Vec<Pocket> {
    if compartments.iter().all(|c| c.air.is_none()) {
        return compartments.iter().map(|_| Pocket::default()).collect();
    }
    let atmosphere = outside.atmosphere.value();
    compartments.iter_mut().for_each(|c| warm(c, dt));
    let levels: Vec<f64> = compartments.iter().map(|c| c.sound(pose).level.value()).collect();
    let vented: Vec<bool> = compartments.iter().map(|c| c.air.is_none()).collect();
    let mut airs = groups(&levels, &vented, openings, pose, outside.sea);
    for air in &mut airs {
        let (mut held, mut volume) = (0.0, 0.0);
        for room in air.rooms.iter().filter_map(|&r| compartments.get(r)) {
            held += room.air.map_or(0.0, |air| air.value() + room.warmth.0.value());
            volume += room.space().value();
        }
        air.volume = volume.max(1e-9);
        air.pressure = if air.open { atmosphere } else { held / air.volume };
    }
    for opening in openings {
        bubbles(&mut airs, opening, &opening.place(pose), &levels, outside);
    }
    let mut out: Vec<Pocket> = compartments.iter().map(|_| Pocket::default()).collect();
    for air in &airs {
        for &r in &air.rooms {
            let Some(room) = compartments.get_mut(r) else { continue };
            if room.air.is_some() {
                room.air = Some(Joules::new(air.pressure * room.space().value() - room.warmth.0.value()));
            }
            if let Some(pocket) = out.get_mut(r).filter(|_| !air.open) {
                *pocket = Pocket {
                    head: Meters::new((air.pressure - atmosphere) / outside.weight),
                    stiffness: SQUEEZED * air.pressure / (outside.weight * air.volume),
                };
            }
        }
    }
    out
}

/// Lets air through `opening` from the side whose water leaves its top bare into water that presses less there than the air does: out to the sea, in from over it, or
/// from room to room, where what one loses the other gains.
fn bubbles(airs: &mut [Shared], opening: &Opening, placed: &Placed, levels: &[f64], outside: &Outside) {
    let [a, b] = opening.between;
    if placed.area <= 0.0 {
        return;
    }
    for (from, to) in [(a, b), (b, a)] {
        let side = |room: Room| match room {
            Room::Sea => Some((None, outside.sea)),
            Room::Compartment(i) => Some((Some(airs.iter().position(|x| x.rooms.contains(&i))?), *levels.get(i)?)),
        };
        let (Some((mine, bare)), Some((theirs, level))) = (side(from), side(to)) else { continue };
        let air = |of: Option<usize>| {
            let shut = of.and_then(|n| airs.get(n)).filter(|air| !air.open);
            shut.map_or((outside.atmosphere.value(), None), |air| (air.pressure, Some(air.volume)))
        };
        let ((presses, room), (over, takes)) = (air(mine), air(theirs));
        let depth = outside.weight * (level - placed.top).max(0.0);
        if mine == theirs || bare >= placed.top || presses <= over + depth {
            continue;
        }
        let gives = match (room, takes) {
            (Some(v), Some(w)) => (presses * v + (over + depth) * w) / (v + w),
            (Some(_), None) => over + depth,
            (None, _) => presses,
        };
        for (of, pressure) in [(mine, gives), (theirs, gives - depth)] {
            if let Some(air) = of.and_then(|n| airs.get_mut(n)).filter(|air| !air.open) {
                air.pressure = pressure;
            }
        }
    }
}

/// One body of air: the rooms that share it, and whether it is the atmosphere's.
struct Shared {
    rooms: Vec<usize>,
    open: bool,
    volume: f64,
    pressure: f64,
}

/// The rooms whose air is one, by the openings that stand clear of the water on both sides.
fn groups(levels: &[f64], vented: &[bool], openings: &[Opening], pose: (DVec3, DQuat), sea: f64) -> Vec<Shared> {
    let mut airs: Vec<Shared> = vented
        .iter()
        .enumerate()
        .map(|(i, &open)| Shared { rooms: vec![i], open, volume: 0.0, pressure: 0.0 })
        .collect();
    let level = |room: Room| match room {
        Room::Sea => Some(sea),
        Room::Compartment(i) => levels.get(i).copied(),
    };
    for opening in openings {
        let [a, b] = opening.between;
        let (Some(la), Some(lb)) = (level(a), level(b)) else { continue };
        if opening.area.value() <= 0.0 || opening.place(pose).top <= la.max(lb) {
            continue;
        }
        let of = |airs: &[Shared], room: Room| match room {
            Room::Sea => None,
            Room::Compartment(i) => airs.iter().position(|x| x.rooms.contains(&i)),
        };
        match (of(&airs, a), of(&airs, b)) {
            (Some(i), Some(j)) if i != j => {
                let taken = airs.swap_remove(i.max(j));
                if let Some(kept) = airs.get_mut(i.min(j)) {
                    kept.rooms.extend(taken.rooms);
                    kept.open |= taken.open;
                }
            }
            (Some(i), None) | (None, Some(i)) => {
                if let Some(air) = airs.get_mut(i) {
                    air.open = true;
                }
            }
            _ => {}
        }
    }
    airs
}

#[cfg(test)]
mod tests;
