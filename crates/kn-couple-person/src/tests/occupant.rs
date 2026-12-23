//! Whoever sits in a cab, one block while it is calm and whole in a hard stop (§3.1, step 6).

use kn_math::{DQuat, DVec3};
use kn_person_body::{Build, Layout, Segment};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, Material, Pose, Settings, Shape, World};
use kn_units::{KilogramsPerCubicMeter, Radians};

use crate::occupant::{Occupant, Seat};

const G: f64 = 9.806_65;
/// The cushion's top over the cab's floor under the hips, m, and how far the whole seat leans back, rad (8°).
const TOP: f64 = 0.37;
const LEANS: f64 = 0.14;

/// A 3 t cab driving at 10 m/s on ice, its floor, seat, backrest and dash part of it, and its driver.
struct Ride {
    world: World,
    cab: BodyId,
    dash: BodyId,
    driver: Occupant,
}

impl Ride {
    fn new(belted: bool) -> Self {
        let mut world = World::new(Settings::default());
        let slick = Material { friction: 0.0, ..Material::STEEL };
        let trim = Material { friction: 0.6, ..Material::RUBBER };
        let road = Shape::cuboid(DVec3::new(400.0, 1.0, 4.0));
        world.add_body(&BodyDesc::fixed(road, slick, Pose::at(DVec3::new(190.0, -0.5, 0.0)))).unwrap();
        let mut add = |size: DVec3, at: Pose, mass: f64, material: Material| {
            let material = Material { density: KilogramsPerCubicMeter::new(mass / size.element_product()), ..material };
            let mut desc = BodyDesc::dynamic(Shape::cuboid(size), material, at);
            desc.velocity = DVec3::X * 10.0;
            world.add_body(&desc).unwrap()
        };
        let floor = 0.3;
        let cab = add(DVec3::new(2.4, floor, 1.4), Pose::at(DVec3::Y * (0.5 * floor)), 2_900.0, trim);
        // The hips over the origin.
        let hips = Pose { position: DVec3::Y * (floor + TOP), rotation: DQuat::from_rotation_z(LEANS) };
        let on = |x: f64, y: f64| hips.compose(&Pose::at(DVec3::new(x, y, 0.0)));
        let parts = [
            (DVec3::new(0.45, 0.1, 0.5), on(0.225 - Seat::BEHIND, -0.05)),
            (DVec3::new(0.06, 0.7, 0.5), on(-Seat::BEHIND - 0.03, 0.36)),
            (DVec3::new(0.1, 0.4, 0.8), Pose::at(DVec3::new(0.75, floor + TOP + 0.45, 0.0))),
        ];
        let welded = parts.map(|(size, at)| (add(size, at, 30.0, trim), at));
        for (body, at) in welded {
            let mut weld = JointDesc::new(JointKind::Fixed, DVec3::ZERO, DVec3::ZERO, DVec3::X);
            weld.anchor_parent = at.position - DVec3::Y * (0.5 * floor);
            (weld.frame_parent, weld.frame_child) = (at.rotation, DQuat::IDENTITY);
            world.add_joint(cab, body, &weld).unwrap();
            world.ignore_contacts(cab, body);
        }
        let hips = Pose { position: hips.position - DVec3::Y * (0.5 * floor), ..hips };
        let seat = Seat { cab, hips, recline: Radians::new(0.0), belted };
        let driver = Occupant::new(&mut world, seat, Layout::standing(Build::REFERENCE), 1).unwrap();
        Self { world, cab, dash: welded[2].0, driver }
    }

    /// A step with the cab slowed at `g`.
    fn step(&mut self, g: f64) {
        self.driver.prepare(&mut self.world).unwrap();
        self.drive(g);
    }

    fn drive(&mut self, g: f64) {
        let _ = self.driver.sit(&mut self.world, [None; 2]);
        let at = self.world.pose(self.cab).unwrap().position;
        self.world.apply_force(self.cab, -DVec3::X * (g * G * (2_990.0 + 80.0)), at);
        self.world.step();
    }

    /// Their centre of mass and momentum.
    fn body(&self) -> (DVec3, DVec3) {
        match (self.driver.whole(), self.driver.block()) {
            (Some(p), _) => {
                let (c, v) = p.centre_of_mass(&self.world);
                (c, 80.0 * v)
            }
            (_, Some(b)) => (self.world.pose(b).unwrap().position, 80.0 * self.world.velocity(b).unwrap().0),
            _ => panic!(),
        }
    }
}

/// Driving gently, 0.3 g, they stay a block. In an emergency stop, 0.8 g, the belt locks and they are whole within three
/// hundredths of a second, their centre of mass where the block's was and its momentum with it; the belt keeps them in their
/// seat, and two calm seconds later they are a block again.
#[test]
fn a_hard_stop_makes_the_driver_whole_and_a_calm_ride_a_block() {
    let mut r = Ride::new(true);
    for _ in 0..240 {
        r.step(0.0);
    }
    for _ in 0..60 {
        r.step(0.3);
    }
    assert!(r.driver.block().is_some());
    let mut k = 0;
    let mut before = r.body();
    while r.driver.block().is_some() {
        before = r.body();
        r.driver.prepare(&mut r.world).unwrap();
        if r.driver.block().is_some() {
            r.drive(0.8);
        }
        k += 1;
        assert!(k < 12);
    }
    let after = r.body();
    eprintln!(
        "whole after {k} steps: centre off {:.2e} m, momentum {:.2e} of {:.0} N s",
        (after.0 - before.0).length(),
        (after.1 - before.1).length(),
        before.1.length()
    );
    assert!((after.0 - before.0).length() < 1e-3 && (after.1 - before.1).length() < 0.05, "{before:?} {after:?}");
    let (mut out, mut pull) = (0.0_f64, 0.0_f64);
    for _ in 0..200 {
        r.step(0.8);
        out = out.max(r.driver.off(&r.world).unwrap().0.x);
        pull = pull.max(-r.driver.belt().unwrap().forces(&r.world).iter().sum::<f64>());
    }
    eprintln!("{:.0} mm out of the seat, belt {pull:.0} N", 1e3 * out);
    assert!(out < 0.1 && pull > 100.0, "{out} {pull}");
    let mut k = 0;
    while r.driver.whole().is_some() {
        before = r.body();
        r.step(0.0);
        k += 1;
        assert!(k < 240 * 6, "{:?}", r.driver.off(&r.world));
    }
    let after = r.body();
    eprintln!(
        "a block again after {:.1} s: {:.1} mm, {:.2} N s",
        f64::from(k) / 240.0,
        1e3 * (after.0 - before.0).length(),
        (after.1 - before.1).length()
    );
    let seam = after.0 - before.0;
    assert!(seam.with_y(0.0).length() < 0.05 && seam.y.abs() < 0.02 && (after.1 - before.1).length() < 5.0, "{seam}");
    assert_eq!(r.driver.changes(), 1);
}

/// With no belt on, a crash at 15 g throws them out of the seat into the dash, all fifteen segments of them.
#[test]
fn a_crash_throws_a_driver_without_a_belt_into_the_dash() {
    let mut r = Ride::new(false);
    for _ in 0..240 {
        r.step(0.0);
    }
    let (mut struck, mut touches) = (false, Vec::new());
    for k in 0..240 {
        r.step(if k < 16 { 15.0 } else { 0.0 });
        let Some(p) = r.driver.whole() else { continue };
        for s in Segment::ALL {
            r.world.touches(p.body(s).unwrap(), &mut touches);
            struck |= touches.iter().any(|t| t.other == r.dash);
            touches.clear();
        }
        assert!(p.centre_of_mass(&r.world).0.is_finite());
    }
    let out = r.driver.off(&r.world).unwrap();
    eprintln!("out by {out:?}, struck {struck}");
    assert!(struck && r.driver.whole().is_some());
}
