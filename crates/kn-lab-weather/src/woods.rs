//! Bench 4's wood in a gale: a pickup that leaves its road, a sawn pine and four spruces that the wind tries. Drawn south of the
//! map's centre at half a map unit a metre: the clearing and the road through it, each tree's stem and crown as its body
//! has them, stumps, a line on two poles with its wires as they hang, bent under a tree or parted, and the pickup with its
//! wheels turning. The pointer on a tree reads it.

use bevy::prelude::*;
use kn_couple_tree::{How, Look, Wire};
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::tip::hit_shape;
use kn_shell::{Cast, Dress, Paint, Placed};
use kn_stress::weather::logs::{Bit as Cut, Kind};
use kn_stress::weather::woods::{Part, Rig, Stands, Woods};
use kn_tree::Species;

use crate::bridge::{SCALE, scaled};
use crate::map::{ground, place, real};
use crate::sim::Lab;

/// How far south of the map's centre the wood lies, and how far over the relief, lab units.
const SOUTH: f64 = 56.0;
const RAISE: f64 = 3.0;
/// How thick its ground is drawn, m.
const THICK: f64 = 1.0;

/// What is drawn of the wood.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Drawn {
    /// Its ground, and the road over it.
    Ground,
    Road,
    /// A part of a tree: which tree, whether it is a stump, and which part.
    Tree(usize, Bit, usize),
    /// A part of the pickup.
    Rig(usize),
    /// A part of the logs, their trestles and the saws in them.
    Log(Kind, usize),
    /// A pole of the line, or a piece of one of its wires.
    Pole(usize),
    Wire(usize, u32),
}

/// What a part of a tree is drawn as.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Bit {
    Stem,
    Crown,
    Stump,
}

/// The pieces a wire is drawn in, how thick, m, so that it can be seen from over the wood, and how steeply a parted one hangs from its poles.
const PIECES: u32 = 14;
const WIDE: f64 = 0.07;
const STEEP: f64 = 3.0;

/// The point `share` of the way along `wire`, m, its middle `sag` down where it hangs free.
fn hangs(wire: &Wire, sag: f64, share: f64) -> DVec3 {
    let [from, to] = wire.ends;
    let on = from + (to - from) * share;
    let drop = if wire.parted {
        STEEP * share.min(1.0 - share) * (to - from).length()
    } else if let Some((at, deep)) = wire.bent {
        deep * (share / at).min((1.0 - share) / (1.0 - at))
    } else {
        4.0 * sag * share * (1.0 - share)
    };
    DVec3::new(on.x, (on.y - drop).max(WIDE), on.z)
}

/// The line's poles and the pieces of its wires.
fn line(lab: &Lab, woods: &Woods) -> Vec<(Drawn, Placed, (Shape, Paint))> {
    let mut out = Vec::new();
    let unit = |size: DVec3, rgb| (Shape::cuboid(size), paint(rgb));
    for (n, wire) in woods.wires().iter().enumerate() {
        for k in 0..PIECES {
            let end = |k: u32| at(lab, hangs(wire, woods.sag().value(), f64::from(k) / f64::from(PIECES)));
            let (from, to) = (end(k), end(k + 1));
            let turn = DQuat::from_rotation_arc(DVec3::X, (to - from).normalize_or(DVec3::X));
            let place = Placed { rotation: turn, ..Placed::at((from + to) * 0.5) };
            let size = DVec3::new((to - from).length(), 1.0, 1.0).as_vec3();
            out.push((Drawn::Wire(n, k), place.scaled(size), unit(DVec3::new(1.0, WIDE, WIDE), [30, 30, 34])));
        }
    }
    let [_, middle, _] = woods.wires();
    for (n, top) in middle.ends.into_iter().enumerate() {
        let size = DVec3::new(0.3, top.y + 0.2, 0.3) * SCALE;
        let foot = DVec3::new(top.x, 0.5 * (top.y + 0.2), top.z);
        out.push((Drawn::Pole(2 * n), Placed::at(at(lab, foot)), unit(size, [107, 77, 51])));
        let arm = DVec3::new(0.18, 0.18, 2.0) * SCALE;
        let head = DVec3::new(top.x, top.y - 0.12, top.z);
        out.push((Drawn::Pole(2 * n + 1), Placed::at(at(lab, head)), unit(arm, [96, 70, 48])));
    }
    out
}

/// Where the point `p` of the wood, m, is drawn.
fn at(lab: &Lab, p: DVec3) -> DVec3 {
    let grid = lab.storm.weather().grid();
    let half = 0.5 * real(grid.size()) * grid.spacing().value();
    let foot = place(lab, half, half, ground(lab, half, half));
    foot + DVec3::new((p.x - 0.5 * Woods::SIZE[0]) * SCALE, RAISE + p.y * SCALE, SOUTH + p.z * SCALE)
}

/// A flat paint.
const fn paint(rgb: [u8; 3]) -> Paint {
    Paint { rgb, metal: false }
}

/// What a part of a tree is, and its paint.
const fn dressed(species: Species, look: Look) -> (Bit, Paint) {
    match (look, species) {
        (Look::Stem, Species::Birch) => (Bit::Stem, paint([222, 220, 210])),
        (Look::Stem, Species::Pine) => (Bit::Stem, paint([164, 104, 66])),
        (Look::Stem, _) => (Bit::Stem, paint([104, 82, 62])),
        (Look::Crown, Species::Spruce) => (Bit::Crown, paint([30, 72, 44])),
        (Look::Crown, Species::Pine) => (Bit::Crown, paint([52, 96, 66])),
        (Look::Crown, Species::Birch) => (Bit::Crown, paint([128, 164, 62])),
        (Look::Crown, Species::Oak) => (Bit::Crown, paint([76, 118, 46])),
        (Look::Stump, _) => (Bit::Stump, paint([206, 172, 122])),
    }
}

/// Draws the wood.
pub(crate) fn show(lab: Res<Lab>, mut cast: Cast<Drawn>) {
    let mut bodies = Vec::new();
    if let Some(woods) = &lab.woods {
        let [long, wide] = Woods::SIZE;
        let [near, far] = Woods::ROAD;
        let slab = |z: [f64; 2], y: [f64; 2]| {
            let middle = DVec3::new(0.5 * long, 0.5 * (y[0] + y[1]), 0.5 * (z[0] + z[1]));
            (Placed::at(at(&lab, middle)), Shape::cuboid(DVec3::new(long, y[1] - y[0], z[1] - z[0]) * SCALE))
        };
        let (grass, road) = (slab([0.0, wide], [-THICK, 0.0]), slab([near, far], [0.0, 0.04]));
        bodies.push((Drawn::Ground, grass.0, (grass.1, paint([96, 124, 70]))));
        bodies.push((Drawn::Road, road.0, (road.1, paint([88, 88, 92]))));
        for (n, stands) in woods.trees().iter().enumerate() {
            let species = stands.tree.planted.stem.species;
            for (k, (look, shape, pose)) in woods.seen(n).into_iter().enumerate() {
                let (bit, paint) = dressed(species, look);
                let placed = Placed { rotation: pose.rotation, ..Placed::at(at(&lab, pose.position)) };
                bodies.push((Drawn::Tree(n, bit, k), placed, (scaled(shape), paint)));
            }
        }
        bodies.extend(line(&lab, woods));
        for Cut { kind, number, shape, size, pose } in woods.cut() {
            let paint = match kind {
                Kind::Log => paint([104, 82, 62]),
                Kind::Holds => paint([206, 172, 122]),
                Kind::Trestle => paint([160, 126, 84]),
                Kind::Engine => paint([232, 104, 24]),
                Kind::Bar => paint([176, 178, 182]),
                Kind::Cutter => paint([44, 44, 48]),
                Kind::Notch => paint([206, 172, 122]),
                Kind::Wedge => paint([240, 200, 30]),
            };
            let placed = Placed { rotation: pose.rotation, ..Placed::at(at(&lab, pose.position)) };
            bodies.push((Drawn::Log(kind, number), placed.scaled(size.as_vec3()), (scaled(shape), paint)));
        }
        for (k, (rig, shape, pose)) in woods.rig().into_iter().enumerate() {
            let paint = match rig {
                Rig::Body => paint([196, 34, 24]),
                Rig::Cab => paint([70, 84, 100]),
                Rig::Wheel => paint([30, 30, 32]),
            };
            let placed = Placed { rotation: pose.rotation, ..Placed::at(at(&lab, pose.position)) };
            bodies.push((Drawn::Rig(k), placed, (scaled(shape), paint)));
        }
    }
    cast.show(bodies, |(shape, paint), wardrobe| -> Option<Dress> { Some(wardrobe.plain(shape, paint)) });
}

/// How a tree gets on, in words.
fn told(woods: &Woods, n: usize, stands: &Stands) -> String {
    let how = match stands.went {
        Some((How::Snapped(up), t)) if up.value() < 0.1 => format!("snapped at the foot after {t:.0} s"),
        Some((How::Snapped(up), t)) => format!("snapped {:.1} m up after {t:.0} s", up.value()),
        Some((How::Uprooted, t)) => format!("turned out with its roots after {t:.0} s"),
        Some((How::Sawn(up), t)) => format!("sawn {:.1} m up after {t:.0} s", up.value()),
        Some((How::Split(up, far), t)) => {
            format!(
                "sawn {:.1} m up, split {:.1} m up its grain and kicked back after {t:.0} s",
                up.value(),
                far.value()
            )
        }
        None if woods.felled(n).is_some() => woods.felled(n).unwrap_or_default(),
        None => {
            let turned = 100.0 * stands.tree.anchorage.roots.turned();
            let leans = woods.lean(n).to_degrees();
            format!("leans {leans:.1}°, its roots {turned:.0} % of the way to letting go")
        }
    };
    format!("{}: {how}", stands.name())
}

/// The wood's lines on the panel.
pub(crate) fn words(woods: &Woods) -> Vec<String> {
    let wind = woods.wind().value();
    let mut out = vec![format!("the wood after {:.0} s, {wind:.0} m/s of wind 10 m up, gusts over it", woods.clock())];
    let down = woods.wires().iter().filter(|w| w.parted).count();
    let most = woods.wires().iter().map(|w| w.tension.value()).fold(0.0, f64::max) / 1e3;
    out.push(match down {
        3 => "the 11 kV line: a tree has taken all three wires down".to_owned(),
        0 => format!("the 11 kV line: wires at {most:.1} kN at most"),
        n => format!("the 11 kV line: {n} of 3 wires down, the others at {most:.1} kN at most"),
    });
    let told = |(n, s): (usize, &Stands)| {
        (matches!(s.part, Part::Blown | Part::Notched | Part::Struck) || s.went.is_some()).then(|| told(woods, n, s))
    };
    out.extend(woods.trees().iter().enumerate().filter_map(told));
    for (read, dry) in woods.struck().into_iter().zip(["dry-barked", "wet with rain"]) {
        if let Some(read) = read {
            out.push(format!(
                "the flash in the {dry} spruce: {:.1} kg of its sap boiled, {:.1} MPa of steam, {}",
                read.boiled.value(),
                read.pressure.value() * 1e-6,
                if read.split.value() > 0.0 {
                    format!("split {:.0} m down its trunk, {:.0} m² of bark off", read.split.value(), read.bark.value())
                } else {
                    "scarred and standing".to_owned()
                }
            ));
        }
    }
    out.extend(woods.logs());
    out
}

/// The reading of the tree under `ray`, on bench 4.
pub(crate) fn said(lab: &Lab, ray: (DVec3, DVec3)) -> Option<String> {
    let woods = lab.woods.as_ref()?;
    let hit = |n: usize| {
        let parts = woods.seen(n).into_iter();
        parts
            .filter_map(|(_, shape, p)| hit_shape(ray, scaled(shape), at(lab, p.position), p.rotation))
            .min_by(f64::total_cmp)
    };
    let nearest = woods.trees().iter().enumerate().filter_map(|(n, s)| Some((hit(n)?, n, s)));
    nearest.min_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, n, s)| told(woods, n, s))
}
