//! The downbursts blowing on the map, on every bench: each a ring of white dots where its outward wind is strongest, spreading
//! as it does and moving with its storm.

use bevy::prelude::*;
use kn_atmo::wind::Downburst;
use kn_math::DVec3;
use kn_shell::{Cast, Dress, Leap, Placed};
use kn_units::Seconds;
use kn_weather::Burst;

use crate::map::{ground, place};
use crate::sim::Lab;

/// Dots round a ring, the most rings drawn, a dot's size and how far over the relief it lies, map units.
const DOTS: u32 = 28;
const RINGS: usize = 12;
const DOT: f32 = 0.14;
const RAISE: f64 = 0.6;

/// A dot goes a small part of this in a beat, map units; one that goes further has taken the place of a ring that is over.
const LEAP: Leap = Leap(0.5);

/// One dot: its ring's place in the list and its own in the ring.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) struct Dot(usize, u32);

/// Draws the rings where the storms have them.
pub(crate) fn show(lab: Res<Lab>, mut cast: Cast<Dot>) {
    let now = lab.storm.now();
    let lab = &*lab;
    let ring = |(n, burst): (usize, &Burst)| {
        let age = now.value() - burst.born.value();
        let (east, north) =
            (burst.east.value() + burst.moves.0.value() * age, burst.north.value() + burst.moves.1.value() * age);
        let far = Downburst::ring(Seconds::new(age)).value();
        (0..DOTS).map(move |k| {
            let turn = core::f64::consts::TAU * f64::from(k) / f64::from(DOTS);
            let (e, n_) = (east + far * kn_math::det::cos(turn), north + far * kn_math::det::sin(turn));
            (Dot(n, k), Placed::at(place(lab, e, n_, ground(lab, e, n_)) + DVec3::Y * RAISE), ())
        })
    };
    let dots: Vec<_> = lab.storm.weather().bursts().iter().take(RINGS).enumerate().flat_map(ring).collect();
    cast.show(dots, |(), wardrobe| {
        let material = StandardMaterial { base_color: Color::srgb(0.96, 0.97, 1.0), unlit: true, ..default() };
        let mesh = wardrobe.meshes.add(Cuboid::from_length(DOT));
        Some(Dress { mesh, paint: wardrobe.materials.add(material), mark: None, leap: LEAP })
    });
}
