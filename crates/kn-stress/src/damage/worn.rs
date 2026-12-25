//! The worn yard (bench 7 of the damage lab): four pairs side by side, a sound part and a worn one doing the same
//! work, in one world.
//!
//! - **Two rams** hold two tonnes each on 100/56 mm cylinders, their rod ends open to tank. The worn one's piston seal
//!   is 20 µm past its squeeze ([`WornSeals`]): its load sinks at 37 mm/s while the other hangs still.
//! - **Two flywheels** of 200 kg run down from 1500 rpm on ball bearings a tenth the size they need. The worn one starts
//!   with half a per cent of its life left, spalled and dragging three times as hard, and seizes a quarter of a minute on ([`WornBearing`]).
//! - **Two bars** 20 mm square carry 57 kg a metre out on the coast (C5), one painted and one bare: at nine tenths of
//!   their strength new. The bare one breaks in its fifth year ([`RustedMember`]); years go by when skipped.
//! - **Two jacks** lift two tonnes each on the oil of one bottle. Somebody has put a 28 mm rod in the second, where the
//!   first has the 56 it was built with: at a metre out it folds ([`jacks`]).

use kn_corrosion::{Class, Finish, Metal, Segment, Surface};
use kn_couple_damage::{RustedMember, WornBearing, WornSeals};
use kn_math::DVec3;
use kn_net::fluid::{Cylinder, HYDRAULIC_OIL, Orifice};
use kn_net::{Domain, Handle, Network, Node};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, Material, Member, Pose, Section, Settings, Shape, World};
use kn_units::{Meters, NewtonMeters, Newtons, Pascals, Seconds, SquareMeters};
use kn_wear::{Bearing, BearingStage, Seal};

use self::jacks::Jacks;
use super::cranes::YEAR;
use super::crew::{GRAVITY, PER_FRAME};
use crate::{Coupled, DT_COUPLED, Stage};

mod jacks;

/// The rams' bore, rod and stroke, m, how far out they start, and what each holds up, kg.
const RAM: [f64; 3] = [0.1, 0.056, 1.0];
const OUT: f64 = 0.9;
const LOAD: f64 = 2_000.0;
/// The gap the worn piston's seal leaves, m.
const GAP: f64 = 20e-6;
/// The flywheels' radius and width, m, and their speed, rad/s.
const WHEEL: [f64; 2] = [0.3, 0.09];
const SPIN: f64 = 157.0;
/// The bars' side and length, m, and what each carries, kg.
const BAR: [f64; 2] = [0.02, 1.0];
const CARRIED: f64 = 57.5;

/// A ram, its load and its seals.
struct Ram {
    load: BodyId,
    cylinder: Handle<Cylinder>,
    seals: WornSeals,
    /// Where its foot stands.
    foot: DVec3,
}

/// A flywheel on its bearing.
struct Wheel {
    body: BodyId,
    bearing: WornBearing,
}

/// A bar and what it carries.
struct Bar {
    load: BodyId,
    rust: RustedMember,
}

/// What the yard's gauges read, the sound one first.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Worn {
    /// How far out each ram stands, mm, and its cap end's pressure, bar.
    pub rams: [(f64, f64); 2],
    /// Each flywheel's speed, rpm, the share of its bearing's life spent, and whether it has seized.
    pub wheels: [(f64, f64, bool); 2],
    /// Each bar's side, mm, the share of its strength in use, and whether it has broken.
    pub bars: [(f64, f64, bool); 2],
    /// How far out each jack stands, mm, and whether its rod has folded.
    pub jacks: [(f64, bool); 2],
    /// Years skipped.
    pub years: u32,
}

/// The worn yard.
pub struct WornYard {
    stage: Stage,
    rams: [Ram; 2],
    wheels: [Wheel; 2],
    bars: [Bar; 2],
    jacks: Jacks,
    years: u32,
    worn: bool,
}

/// A fixed steel box of `size` at `at`.
fn fixed(world: &mut World, size: DVec3, at: DVec3) -> Option<BodyId> {
    world.add_body(&BodyDesc::fixed(Shape::cuboid(size), Material::STEEL, Pose::at(at))).ok()
}

/// The side of a steel cube of `mass` kg, m.
fn cube(mass: f64) -> f64 {
    kn_math::det::pow(mass / Material::STEEL.density.value(), 1.0 / 3.0)
}

/// A ram standing at `x`, its piston's seal worn through or as new.
fn ram(world: &mut World, c: &mut Coupled<f64>, x: f64, worn: bool) -> Option<Ram> {
    let base = fixed(world, DVec3::new(0.5, 0.2, 0.5), DVec3::new(x, 0.1, 0.0))?;
    let foot = DVec3::new(x, 0.2, 0.0);
    let [bore, rod, stroke] = RAM;
    let side = cube(LOAD);
    // The load sits on the rod's end, a stroke and what it is out above its foot.
    let above = stroke + 0.5 * side;
    let at = foot + DVec3::Y * (above + OUT);
    let load =
        world.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side)), Material::STEEL, Pose::at(at))).ok()?;
    let limits = Some([Meters::new(0.0), Meters::new(stroke)]);
    let slider = JointDesc::new(JointKind::Slider { limits }, DVec3::Y * 0.1, DVec3::Y * -above, DVec3::Y);
    let slider = world.add_joint(base, load, &slider).ok()?;
    let ends = [(); 2].map(|()| c.net.node(Domain::Hydraulic));
    let [cap, annulus] = ends;
    let size = [bore, rod, stroke].map(Meters::new);
    let [b, r, s] = size;
    let cylinder = c.net.add(Cylinder::new(cap, annulus, b, r, s, HYDRAULIC_OIL));
    c.link(slider, cylinder);
    c.net.add(Orifice::new(annulus, Node::REFERENCE, SquareMeters::new(2e-4), HYDRAULIC_OIL));
    // Polyurethane on a clean rod.
    let (wear, preload, squeeze) = (1e-15, Pascals::new(2e6), 3e-4);
    let seal = |on: Meters| Seal::new(on, Meters::new(squeeze), preload, wear);
    let mut piston = seal(b);
    if worn {
        piston.slide(Pascals::new(0.0), Meters::new((squeeze + GAP) / (wear * preload.value())));
    }
    let seals = WornSeals::new(&mut c.net, (cylinder, ends), piston, seal(r), HYDRAULIC_OIL);
    Some(Ram { load, cylinder, seals, foot })
}

/// A flywheel spinning on a post at `x`, its bearing near its end or as new.
fn wheel(world: &mut World, x: f64, worn: bool) -> Option<Wheel> {
    let post = fixed(world, DVec3::new(0.2, 1.0, 0.2), DVec3::new(x, 0.5, 0.0))?;
    let [radius, width] = WHEEL;
    let at = DVec3::new(x + 0.2, 0.8, 0.0);
    let shape = Shape::Cylinder { half_length: Meters::new(0.5 * width), radius: Meters::new(radius) };
    let spun =
        BodyDesc { angular_velocity: DVec3::X * SPIN, ..BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at)) };
    let body = world.add_body(&spun).ok()?;
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::new(0.2, 0.3, 0.0), DVec3::ZERO, DVec3::X);
    let hinge = world.add_joint(post, body, &hinge).ok()?;
    let mut ball = Bearing::ball(Newtons::new(1.0e3), Newtons::new(40.0));
    if worn {
        let load = Newtons::new(2.0e3);
        ball.turn(0.9945 * ball.modified_life(load, 1.0, 0.6), load, 1.0, 0.6);
    }
    let bearing = WornBearing::new(hinge, ball, Meters::new(0.02), NewtonMeters::new(400.0));
    Some(Wheel { body, bearing })
}

/// A bar out from a post at `x`, painted or bare.
fn bar(world: &mut World, x: f64, bare: bool) -> Option<Bar> {
    let post = fixed(world, DVec3::new(0.3, 1.6, 0.2), DVec3::new(x, 0.8, 0.0))?;
    let [side, length] = BAR;
    let root = DVec3::new(x, 1.5, 0.1);
    let shape = Shape::cuboid(DVec3::splat(cube(CARRIED)));
    let load = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(root + DVec3::Z * length))).ok()?;
    let section = Section::Rectangle { y: Meters::new(side), z: Meters::new(side) };
    let member = Member { section, material: Material::STEEL };
    let mut weld = JointDesc::new(JointKind::Fixed, DVec3::new(0.0, 0.7, 0.1), DVec3::Z * -length, DVec3::Z);
    weld.member = Some(member);
    let weld = world.add_joint(post, load, &weld).ok()?;
    let finish = if bare { Finish::Bare } else { Finish::Painted };
    Some(Bar { load, rust: RustedMember::new(weld, member, Surface::new(Metal::CarbonSteel, finish)) })
}

impl WornYard {
    /// The yard; the second of each pair worn, or all as new where `serviced`. `None` only if the world would not take
    /// its parts.
    #[must_use]
    pub fn new(serviced: bool) -> Option<Self> {
        let step = Seconds::new(DT_COUPLED);
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, step, substeps: 1, ..Settings::default() });
        let floor =
            BodyDesc::fixed(Shape::cuboid(DVec3::new(18.0, 0.4, 6.0)), Material::CONCRETE, Pose::at(DVec3::Y * -0.2));
        world.add_body(&floor).ok()?;
        let mut c = Coupled::new(Network::<f64>::default());
        let worn = !serviced;
        let rams = [ram(&mut world, &mut c, -4.5, false)?, ram(&mut world, &mut c, -3.0, worn)?];
        let wheels = [wheel(&mut world, -1.0, false)?, wheel(&mut world, 0.5, worn)?];
        let bars = [bar(&mut world, 2.5, false)?, bar(&mut world, 4.0, worn)?];
        let jacks = Jacks::new(&mut world, &mut c, 5.4, worn)?;
        let mut stage = Stage::new(world);
        stage.nets.push(c);
        Some(Self { stage, rams, wheels, bars, jacks, years: 0, worn })
    }

    /// Whether the second of each pair was worn when it was set up.
    #[must_use]
    pub const fn worn(&self) -> bool {
        self.worn
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.stage.world
    }

    /// What the world holds no body for, as boxes: each ram's and jack's barrel and rod, and each bar.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let world = &self.stage.world;
        let [bore, rod, stroke] = RAM;
        let mut out = Vec::new();
        for r in &self.rams {
            let Some(load) = world.pose(r.load) else { continue };
            let top = load.position.y - 0.5 * cube(LOAD);
            out.push((DVec3::new(1.2 * bore, stroke, 1.2 * bore), Pose::at(r.foot + DVec3::Y * 0.5 * stroke)));
            let from = r.foot.y + 0.05;
            let middle = DVec3::new(r.foot.x, 0.5 * (from + top), 0.0);
            out.push((DVec3::new(rod, top - from, rod), Pose::at(middle)));
        }
        let [_, length] = BAR;
        for b in &self.bars {
            let Some(load) = world.pose(b.load) else { continue };
            // Broken at its root, it goes with what it carried.
            let side = 2.0 * (0.5 * BAR[0] - b.rust.surface.loss().value());
            let at = load.transform_point(DVec3::Z * -0.5 * length);
            out.push((DVec3::new(side, side, length), Pose::new(at, load.rotation)));
        }
        out.extend(self.jacks.parts(world));
        out
    }

    /// One 60 fps frame: four steps of the world with its oil, its seals and bearings worn by each.
    pub fn frame(&mut self) {
        for _ in 0..PER_FRAME {
            self.stage.step();
            if let Some(c) = self.stage.nets.first_mut() {
                for r in &mut self.rams {
                    r.seals.sample(&mut c.net);
                }
                self.jacks.step(&mut c.net, &mut self.stage.world);
            }
            for w in &mut self.wheels {
                w.bearing.step(&mut self.stage.world);
            }
        }
    }

    /// Skips a year on the coast.
    pub fn skip_year(&mut self) {
        let year = [Segment { duration: Seconds::new(YEAR), class: Class::C5 }];
        for b in &mut self.bars {
            b.rust.advance_calendar(&mut self.stage.world, Seconds::new(YEAR), &year);
        }
        self.years += 1;
    }

    /// The bodies each gauge is on, the sound one first: what each ram bears, the flywheels, and what each bar bears.
    #[must_use]
    pub const fn on(&self) -> [[BodyId; 2]; 3] {
        let ([a, b], [c, d], [e, f]) = (&self.rams, &self.wheels, &self.bars);
        [[a.load, b.load], [c.body, d.body], [e.load, f.load]]
    }

    /// What the gauges read.
    #[must_use]
    pub fn reading(&self) -> Worn {
        let (world, net) = (&self.stage.world, self.stage.nets.first().map(|c| &c.net));
        let ram = |r: &Ram| {
            let c = net.and_then(|n| n.get(r.cylinder));
            c.map_or((0.0, 0.0), |c| (c.travel().value() * 1e3, c.pressures()[0].value() / 1e5))
        };
        let wheel = |w: &Wheel| {
            let spin = world.velocity(w.body).map_or(0.0, |(_, w)| w.x);
            let b = &w.bearing.bearing;
            (spin * 30.0 / core::f64::consts::PI, b.consumed().min(1.0), b.stage() == BearingStage::Seized)
        };
        let bar = |b: &Bar| {
            let used = world.joint_stress(b.rust.joint).map_or(0.0, |s| s.utilisation);
            let side = BAR[0] - 2.0 * b.rust.surface.loss().value();
            (side * 1e3, used, world.is_broken(b.rust.joint))
        };
        Worn {
            rams: self.rams.each_ref().map(ram),
            wheels: self.wheels.each_ref().map(wheel),
            bars: self.bars.each_ref().map(bar),
            jacks: self.jacks.reading(world),
            years: self.years,
        }
    }
}

#[cfg(test)]
mod tests;
