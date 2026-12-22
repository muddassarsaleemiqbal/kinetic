//! A strike as the rest of the world hears of it (`weather-precip.md` §5): where it came from, where it landed, what
//! it hit, how hard, and the seed of its branched channel, which drawing and sound both grow the same way
//! (`consistency.md` §2). Which AC bus an insulator flashed over onto is the coupling's to add (plan 1.32).

use kn_math::noise;
use kn_units::{AmpsSquaredSeconds, Coulombs, Meters};

use crate::attach::{Attachment, Target, TargetKind, attach};
use crate::storm::Stroke;

/// The noise channel of a strike's channel seed.
const CHANNEL: u64 = 5;
/// And of its flash's charge.
const CHARGE: u64 = 6;

/// A point in the world.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    /// East of the map's origin.
    pub east: Meters,
    /// North of the map's origin.
    pub north: Meters,
    /// Height above the sea.
    pub height: Meters,
}

/// One strike.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LightningStrikeEvent {
    /// The step it struck on.
    pub step: u64,
    /// The storm cell it came from.
    pub cell: u64,
    /// The flash's number within the cell and step.
    pub flash: u64,
    /// The leader's start at the cloud's base.
    pub origin: Point,
    /// Where it landed.
    pub landed: Point,
    /// Its first return stroke.
    pub stroke: Stroke,
    /// Its specific energy.
    pub specific_energy: AmpsSquaredSeconds,
    /// The whole flash's charge, which melts what it lands on.
    pub charge: Coulombs,
    /// What it hit, if not the open ground: its kind and number.
    pub target: Option<(TargetKind, u32)>,
    /// The seed of its branched channel.
    pub channel_seed: u64,
}

/// Where a cell's flashes come from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Source {
    /// The world's seed.
    pub seed: u64,
    /// The step.
    pub step: u64,
    /// The cell's number.
    pub cell: u64,
    /// The cell's centre, at its cloud base.
    pub centre: Point,
    /// How far from the centre its strokes come down.
    pub radius: Meters,
}

/// Flash `flash` of `source`, landing on `targets` or on the ground, whose height `ground` gives at a point.
#[must_use]
pub fn strike(
    source: &Source,
    flash: u64,
    targets: &[Target],
    ground: impl Fn(Meters, Meters) -> Meters,
) -> LightningStrikeEvent {
    let key = (source.seed, source.step, source.cell);
    let (stroke, east, north) = Stroke::draw(key, flash, source.radius);
    let east = source.centre.east + east;
    let north = source.centre.north + north;
    let floor = ground(east, north);
    let landing = attach(stroke.striking_distance(), east, north, floor, targets);
    let (landed, target) = match landing {
        Attachment::Target(index) => match targets.get(index) {
            Some(hit) => (Point { east: hit.east, north: hit.north, height: hit.top }, Some((hit.kind, hit.id))),
            None => (Point { east, north, height: floor }, None),
        },
        Attachment::Ground => (Point { east, north, height: floor }, None),
    };
    let body = source.cell.wrapping_mul(1 << 16).wrapping_add(flash);
    LightningStrikeEvent {
        step: source.step,
        cell: source.cell,
        flash,
        origin: Point { east, north, height: source.centre.height },
        landed,
        stroke,
        specific_energy: stroke.specific_energy(),
        charge: stroke.flash_charge(noise::gaussian(source.seed, body, source.step, CHARGE)),
        target,
        channel_seed: noise::uniform(source.seed, body, source.step, CHANNEL).to_bits(),
    }
}

#[cfg(test)]
mod tests;
