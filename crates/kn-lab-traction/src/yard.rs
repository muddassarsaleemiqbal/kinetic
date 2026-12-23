//! Bench 4's tractors, round baler and sprayer (`PLAN.md` §14.2), drawn as [`kn_shell::works::farm`] has them, the last two on a strip of field that goes by under them; and bench 8's
//! tipper ([`lorry`]). What the
//! tractors have on their linkage and what lies on the field are drawn as the bodies they are (`look`).

use bevy::prelude::*;
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, Pose, Shape, World};
use kn_shell::draw::f32_of;
use kn_shell::works::farm::RoundBaler;
use kn_shell::works::{Bit, Held, IRON, Works, rod};
use kn_shell::{Cast, Dress, Leap, Paint, Placed};
use kn_stress::machines::baler::Baler;
use kn_stress::machines::sprayer::Sprayer;
use kn_stress::traction::plough::Scene;

use crate::look::{self, matt};
use crate::sim::{Farm, Lab, Monster, Rig};

mod lorry;

/// A piece of them, by its place in the list.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) struct Piece(usize);

/// What goes further than this in a beat, m, was laid anew ahead.
const LEAP: Leap = Leap(1.0);
/// The field drawn round a machine, m along and across, and how far under the ground's own height its top is: what stands on that height ends in it.
const FIELD: [f64; 2] = [90.0, 44.0];
const UNDER: f64 = 0.012;
/// How far apart the rows of stubble or crop are that show it going by, m, and how many are drawn.
const APART: f64 = 1.5;
const ROWS: i32 = 40;
/// How high they stand, m.
const HIGH: f64 = 0.09;
const SOIL: Paint = matt([134, 108, 74]);
const STUBBLE: Paint = matt([196, 170, 104]);
const CROP: Paint = matt([92, 142, 66]);
const RED: Paint = matt([186, 52, 40]);
const HAY: [u8; 3] = [206, 184, 104];
const SPRAY: Paint = matt([208, 226, 236]);
/// How far down a nozzle's fan is seen, m, and how wide it is there: half a metre apart as they are, they meet in one sheet, a
/// centimetre into one another. Narrower, they stood behind the boom's lattice as a fence that flickered from afar.
const FAN: [f64; 2] = [0.62, 0.52];
/// The least a truss of the boom is high, m: its tips are a tube.
const TRUSS: f64 = 0.2;

/// The most tractors of bench 6's fleet that are drawn so.
const FEW: usize = 8;

/// A wheel's body with its tyre's radius and width, m.
type Wheel = (BodyId, [f64; 2]);

/// The ploughing tractors on the bench, where they are few enough to be drawn so.
fn fleet(rig: &Rig) -> Option<&Scene> {
    match rig {
        Rig::Farm(Farm::Plough(p)) => Some(p),
        Rig::Monster(m) => match &**m {
            Monster::Plough(p) if p.tractors().len() <= FEW => Some(p),
            _ => None,
        },
        _ => None,
    }
}

/// The tractors of `p` and their wheels.
fn ploughing(p: &Scene) -> Vec<BodyId> {
    let one = |(frame, all): (BodyId, Vec<Wheel>)| core::iter::once(frame).chain(all.into_iter().map(|w| w.0));
    p.tractors().into_iter().flat_map(one).collect()
}

fn ploughs(p: &Scene, works: &mut Works) -> Option<()> {
    p.tractors().iter().try_for_each(|(frame, all)| tractor(works, &p.site.world, *frame, all))
}

/// The bodies drawn here and not by their shapes.
pub(crate) fn own(rig: &Rig) -> Vec<BodyId> {
    let wheels = |all: Vec<Wheel>| all.into_iter().map(|w| w.0);
    match rig {
        Rig::Farm(Farm::Drawbar(d)) => core::iter::once(d.frame()).chain(wheels(d.wheels())).collect(),
        Rig::Tipper(t) => lorry::own(t),
        _ if fleet(rig).is_some() => fleet(rig).map(ploughing).unwrap_or_default(),
        Rig::Farm(Farm::Baler(b)) => {
            let w = b.seen();
            [w.tractor, w.chassis, w.door].into_iter().chain(wheels(b.wheels())).collect()
        }
        Rig::Farm(Farm::Sprayer(s)) => {
            let trusses = s.boom().filter(|b| truss(&s.world, *b).is_some());
            core::iter::once(s.pulled().0).chain(trusses).chain(wheels(s.wheels())).collect()
        }
        _ => Vec::new(),
    }
}

fn held(world: &World, body: BodyId) -> Option<Held> {
    Some(Held { pose: world.pose(body)?, whirl: world.velocity(body)?.1 })
}

/// What of bench 4 is painted otherwise than as its material: hay and bales on the field, the sprayer's chassis and its tank.
pub(crate) fn painted(rig: &Rig) -> Vec<(BodyId, [u8; 3])> {
    match rig {
        Rig::Farm(Farm::Baler(b)) => b.world.bodies().map(|b| (b, HAY)).collect(),
        Rig::Farm(Farm::Sprayer(s)) => {
            let own = [(s.towed().0, RED.rgb), (s.vessel(), [226, 226, 218])];
            // The boards its wheels go over are the ground.
            let boards = s.world.bodies().filter(|b| s.world.moving_mass(*b).is_none());
            own.into_iter().chain(boards.map(|b| (b, SOIL.rgb))).collect()
        }
        _ => Vec::new(),
    }
}

/// The size of `body` where it is a truss.
fn truss(world: &World, body: BodyId) -> Option<DVec3> {
    match world.shape(body)? {
        Shape::Box { half_extents: h } if 2.0 * h.y > TRUSS => Some(2.0 * h),
        _ => None,
    }
}

/// Two wheels on their bodies' own axles, their rims in `paint`, and an axle between them.
fn axle(works: &mut Works, world: &World, wheels: &[Wheel], paint: Paint) -> Option<()> {
    let (first, last) = (held(world, wheels.first()?.0)?, held(world, wheels.last()?.0)?);
    let way = (last.pose.position - first.pose.position).normalize_or(DVec3::Z);
    let turn = DQuat::from_rotation_arc(DVec3::X, way);
    let middle = Pose::new(0.5 * (first.pose.position + last.pose.position), turn);
    let long = libm::round((last.pose.position - first.pose.position).length() * 20.0) / 20.0;
    works.put(rod(long, 0.06), IRON, Held { pose: middle, ..first }.along(0.0, 0.0, 0.0));
    for (body, size) in wheels {
        let on = held(world, *body)?;
        let pose = on.pose.compose(&Pose::new(DVec3::ZERO, look::axle(&world.shape(*body)?)));
        works.lugged(&Held { pose, ..on }, *size, paint);
    }
    Some(())
}

fn tractor(works: &mut Works, world: &World, frame: BodyId, wheels: &[Wheel]) -> Option<()> {
    let wheels: Vec<_> = wheels.iter().filter_map(|(b, size)| Some((held(world, *b)?, *size))).collect();
    works.tractor_on(&held(world, frame)?, &wheels);
    Some(())
}

/// The strip of field round `along` up a hill of `slope`, its rows of `paint` where the land across is not in `clear`.
fn field(works: &mut Works, (along, slope): (f64, f64), clear: f64, paint: Paint) {
    let hill = DQuat::from_rotation_z(slope);
    let on = |p: DVec3| Placed::at(hill * p).turned(hill);
    let [long, wide] = FIELD;
    // It goes on by whole rows, so that it stands still in between.
    let first = libm::floor(along / APART);
    let ground = Shape::cuboid(DVec3::new(long, 0.2, wide));
    works.put(ground, SOIL, on(DVec3::new(first * APART, -0.1 - UNDER, 0.0)));
    let behind = ROWS / 2;
    for k in 0..ROWS {
        // Each row keeps its place in the list for as long as it is in view.
        let count = f64::from(ROWS);
        let least = first - f64::from(behind);
        let row = least + (f64::from(k) - least).rem_euclid(count);
        for side in [-1.0, 1.0] {
            for n in 0..4 {
                let (from, each) = (clear, 2.4);
                let z = side * (from + each * (f64::from(n) + 0.5));
                // Every second strip half a row on.
                let x = (row + if n % 2 == 0 { 0.0 } else { 0.5 }) * APART;
                let size = DVec3::new(0.09, HIGH + 0.03, each - 0.3);
                works.put(Shape::cuboid(size), paint, on(DVec3::new(x, 0.5 * HIGH - 0.015 - UNDER, z)));
            }
        }
    }
}

fn baler(b: &Baler, works: &mut Works) -> Option<()> {
    let (w, world) = (b.seen(), &b.world);
    field(works, (w.along, b.slope()), 1.7, STUBBLE);
    works.tractor(&held(world, w.tractor)?, w.stands, w.pin, [w.along, w.goes]);
    works.baler(&RoundBaler {
        on: [held(world, w.chassis)?, held(world, w.door)?],
        axis: [w.axis, w.behind],
        chamber: w.chamber,
        picks: w.picks,
        gearbox: w.gearbox,
        rolled: [w.rolled, w.rolls],
        tines: w.tines,
        nets: w.nets,
    });
    axle(works, world, &b.wheels(), RED)?;
    Some(())
}

fn sprayer(s: &Sprayer, works: &mut Works) -> Option<()> {
    let world = &s.world;
    let (tractor, stands, pin, goes) = s.pulled();
    let [along, _] = goes;
    field(works, (along, 0.0), 1.7, CROP);
    works.tractor(&held(world, tractor)?, stands, pin, goes);
    axle(works, world, &s.wheels(), RED)?;
    // Its drawbar, from under its chassis to the pin.
    let (chassis, pin) = s.towed();
    let bar = DVec3::new(1.6, -0.12, 0.0);
    let turn = DQuat::from_rotation_arc(DVec3::X, (pin - bar).normalize_or(DVec3::X));
    let size = DVec3::new((pin - bar).length() + 0.1, 0.12, 0.14);
    works.put(Shape::cuboid(size), RED, held(world, chassis)?.at(0.5 * (bar + pin), turn));
    for piece in s.boom() {
        if let Some(size) = truss(world, piece) {
            works.truss(&held(world, piece)?, size);
        }
    }
    let open = if s.set()[1] { 1.0 } else { 0.0 };
    let [far, wide] = FAN;
    for (k, at) in s.nozzles().into_iter().enumerate() {
        let place = Placed::at(at - DVec3::Y * (0.5 * far)).scaled(Vec3::splat(f32_of(open)));
        // Every second one is thicker and longer, so that no two have a face in one plane where they meet.
        let more = if k % 2 == 0 { 0.0 } else { 0.006 };
        works.put(Shape::cuboid(DVec3::new(0.012 + more, far + more, wide)), SPRAY, place);
    }
    Some(())
}

/// What of `rig` is drawn here.
fn bits(rig: &Rig, speed: f64) -> Vec<Bit> {
    let mut works = Works::new(speed);
    let done = match rig {
        Rig::Farm(Farm::Baler(b)) => baler(b, &mut works),
        Rig::Farm(Farm::Sprayer(s)) => sprayer(s, &mut works),
        Rig::Farm(Farm::Drawbar(d)) => tractor(&mut works, d.world(), d.frame(), &d.wheels()),
        Rig::Tipper(t) => lorry::draw(t, &mut works),
        _ => fleet(rig).and_then(|p| ploughs(p, &mut works)),
    };
    done.map(|()| works.bits).unwrap_or_default()
}

/// Draws the bench's farm machine.
pub(crate) fn show(lab: Res<Lab>, clock: Res<Time<Virtual>>, mut cast: Cast<Piece>) {
    let bits = if lab.drawn { bits(&lab.rig, clock.relative_speed_f64()) } else { Vec::new() };
    let parts = bits.into_iter().enumerate().map(|(k, b)| (Piece(k), b.at, (b.shape, b.paint)));
    cast.show(parts, |(shape, paint), wardrobe| {
        let mesh = wardrobe.shape(shape);
        Some(Dress { mesh, paint: wardrobe.paint(paint), mark: None, leap: LEAP })
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::{Act, Work};

    /// The bench at `work` after a second and a half of it, and half a second later.
    fn twice(work: Work) -> [Vec<Bit>; 2] {
        let mut lab = Lab::new();
        assert!(lab.act(Act::Bench(4)));
        lab.yard.work = work;
        lab.build();
        let mut after = |frames: u32| {
            (0..frames).for_each(|_| lab.frame());
            bits(&lab.rig, 1.0)
        };
        [after(90), after(30)]
    }

    /// Whatever they do, their pieces are the same ones in the same order, and those that turn or go by have moved.
    #[test]
    fn a_farm_machine_keeps_its_pieces_and_they_move() {
        for (work, most) in [(Work::Bale, 1_000), (Work::Spray, 1_000)] {
            let [a, b] = twice(work);
            assert!(a.len() > 200 && a.len() < most, "{}", a.len());
            assert_eq!(a.len(), b.len());
            assert!(a.iter().zip(&b).all(|(a, b)| a.shape == b.shape && a.paint == b.paint));
        }
        let [a, b] = twice(Work::Bale);
        let turned = |a: &Bit, b: &Bit| a.at.rotation.dot(b.at.rotation).abs() < 0.999;
        let steel = a.iter().zip(&b).filter(|(a, _)| a.paint == kn_shell::works::STEEL);
        // Its rollers and the reel's tines: they turn while the baler goes straight on.
        assert!(steel.filter(|(a, b)| turned(a, b)).count() > 40);
    }

    /// The row of the field a place in the list stands for goes on lying where it lies until it is out of sight behind.
    #[test]
    fn the_field_lies_still_as_a_machine_goes_over_it() {
        let rows = |along: f64| {
            let mut works = Works::new(1.0);
            field(&mut works, (along, 0.0), 1.7, CROP);
            works.bits.iter().map(|b| b.at.position.x).collect::<Vec<_>>()
        };
        let (a, b) = (rows(20.2), rows(20.9));
        assert_eq!(a, b);
        // One row further on, one row has gone from behind to the front.
        let c = rows(21.1);
        let moved = a.iter().zip(&c).filter(|(a, c)| a != c).count();
        assert_eq!(moved, 1 + 8, "the soil and one row of eight");
    }
}
