//! What bench 6's weather reaches, marked on the map far larger than life: a pickup on an island drawn a thousandth its size is a dot no one
//! would find. Each mark goes where the vehicle does.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::{Cast, Dress, Leap, Placed};
use kn_stress::weather::Reached;

use crate::map::{ground, place};
use crate::sim::Lab;

/// One mark, by what it is and its number among those.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) struct Mark(Reached, usize);

/// A mark's size, map units, and its colour.
const fn look(what: Reached) -> (f32, Color) {
    match what {
        Reached::Site => (1.2, Color::srgb(0.95, 0.55, 0.15)),
        Reached::Driven => (0.9, Color::srgb(0.98, 0.85, 0.2)),
        Reached::Parked => (0.6, Color::srgb(0.95, 0.95, 0.95)),
        Reached::Housed => (0.6, Color::srgb(0.5, 0.45, 0.42)),
        Reached::Craft => (1.2, Color::srgb(0.45, 0.8, 0.95)),
    }
}

/// What a mark is, in words.
const fn name(what: Reached) -> &'static str {
    match what {
        Reached::Site => "orange the site and its machines",
        Reached::Driven => "yellow what drives",
        Reached::Parked => "white what is parked in the open",
        Reached::Housed => "brown what is parked in a shed",
        Reached::Craft => "blue the boats and helicopters",
    }
}

/// Draws the marks where the storm has them.
pub(crate) fn show(lab: Res<Lab>, mut cast: Cast<Mark>) {
    let marks: Vec<_> = lab
        .storm
        .reaches()
        .into_iter()
        .map(|(n, what, (east, north))| {
            let (east, north) = (east.value(), north.value());
            let foot = place(&lab, east, north, ground(&lab, east, north));
            (Mark(what, n), Placed::at(foot + DVec3::Y * 0.5 * f64::from(look(what).0)), what)
        })
        .collect();
    cast.show(marks, |what, wardrobe| {
        let (size, colour) = look(what);
        let paint = StandardMaterial { base_color: colour, perceptual_roughness: 0.9, ..default() };
        let mesh = wardrobe.meshes.add(Cuboid::from_length(size));
        Some(Dress { mesh, paint: wardrobe.materials.add(paint), mark: None, leap: Leap::default() })
    });
}

/// The marks on the map and what each colour is, if there are any.
pub(crate) fn told(all: &[Reached]) -> Option<String> {
    let kinds = [Reached::Site, Reached::Driven, Reached::Parked, Reached::Housed, Reached::Craft];
    let there: Vec<&str> = kinds.into_iter().filter(|k| all.contains(k)).map(name).collect();
    (!there.is_empty()).then(|| format!("on the map, larger than life: {}", there.join(", ")))
}
