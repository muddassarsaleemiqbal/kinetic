//! Where a stroke lands (`weather-precip.md` §3.2): the rolling sphere of IEC 62305-3. A sphere of the striking
//! distance's radius comes straight down over the leader's foot, and the stroke goes to the first thing it touches, a
//! target's top or the ground. A target at a horizontal distance d < r_s is touched when the sphere's centre is
//! √(r_s² − d²) above its top, and the ground when it is r_s above the ground; the highest such centre is touched
//! first, ties going to the lowest target number so every replay agrees.

use kn_math::det;
use kn_units::Meters;

/// What a target is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TargetKind {
    /// A pole, mast or tower.
    Mast,
    /// An overhead line's conductor, at its mid-span.
    Line,
    /// An air terminal on an earthed down conductor.
    Rod,
    /// A building's roof.
    Building,
    /// A machine: a crane's boom, a vehicle, a vessel's mast.
    Machine,
    /// A tree.
    Tree,
    /// A high point of the ground.
    Ridge,
}

/// Something tall a stroke may go to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Target {
    /// Its number, unique in the world.
    pub id: u32,
    /// What it is.
    pub kind: TargetKind,
    /// Its top, east of the map's origin.
    pub east: Meters,
    /// Its top, north of the map's origin.
    pub north: Meters,
    /// Its top's height.
    pub top: Meters,
}

/// Where the stroke went.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Attachment {
    /// The open ground under the leader.
    Ground,
    /// A target, by its place in the list given.
    Target(usize),
}

/// The point the rolling sphere of `radius`, coming down over (`east`, `north`) where the ground is at `ground`,
/// touches first among `targets`.
#[must_use]
pub fn attach(radius: Meters, east: Meters, north: Meters, ground: Meters, targets: &[Target]) -> Attachment {
    let r = radius.value();
    let mut best = (ground.value() + r, None::<(u32, usize)>);
    for (index, target) in targets.iter().enumerate() {
        let d = det::hypot(target.east.value() - east.value(), target.north.value() - north.value());
        if d >= r {
            continue;
        }
        let centre = target.top.value() + det::sqrt(r * r - d * d);
        let wins = match best.1 {
            _ if centre > best.0 => true,
            Some((id, _)) if centre == best.0 => target.id < id,
            None if centre == best.0 => true,
            _ => false,
        };
        if wins {
            best = (centre, Some((target.id, index)));
        }
    }
    best.1.map_or(Attachment::Ground, |(_, index)| Attachment::Target(index))
}

#[cfg(test)]
mod tests;
