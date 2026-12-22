//! Rust eats a member's section and a pipe's wall, and they fail under what they carried new.

use kn_corrosion::{Class, Finish, Metal, Segment, Surface};
use kn_math::DVec3;
use kn_net_core::{Domain, Network, Settings};
use kn_net_fluid::HYDRAULIC_OIL;
use kn_physics::{BodyDesc, JointDesc, JointKind, Material, Pose, Shape, World};
use kn_structure::{Member, Section};
use kn_units::{Meters, Pascals, Seconds};

use super::{Source, close};
use crate::{RustedMember, RustedPipe, thinned};

/// A Julian year.
const YEAR: f64 = 31_557_600.0;

fn bare() -> Surface {
    Surface::new(Metal::CarbonSteel, Finish::Bare)
}

/// `years` in one air.
fn air(years: f64, class: Class) -> [Segment; 1] {
    [Segment { duration: Seconds::new(years * YEAR), class }]
}

/// A bar 20 mm square, welded to a wall, carries 57.5 kg a metre out: `6 M / a³` is 0.9 of its strength, and all of it
/// once 0.345 mm is off each face, `(0.345 / 0.150)^(1 / 0.523)` = 4.9 years bare in sea air (ISO 9224, C5): it holds
/// after four and has broken after six. Paint lets a fiftieth of that through, and it holds.
#[test]
fn a_rusted_bar_breaks_under_the_load_it_carried_new() {
    for (finish, breaks) in [(Finish::Bare, true), (Finish::Painted, false)] {
        let mut w = World::default();
        let wall = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::IDENTITY);
        let wall = w.add_body(&wall).unwrap();
        let shape = Shape::cuboid(DVec3::splat((57.5_f64 / 7850.0).cbrt()));
        let load = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::X))).unwrap();
        let side = Meters::new(0.02);
        let member = Member { section: Section::Rectangle { y: side, z: side }, material: Material::STEEL };
        let mut weld = JointDesc::new(JointKind::Fixed, DVec3::ZERO, DVec3::NEG_X, DVec3::X);
        weld.member = Some(member);
        let weld = w.add_joint(wall, load, &weld).unwrap();
        let mut rust = RustedMember::new(weld, member, Surface::new(Metal::CarbonSteel, finish));
        let used = |w: &World| w.joint_stress(weld).map_or(0.0, |s| s.utilisation);
        for years in [0.0, 4.0, 2.0] {
            assert!(!w.is_broken(weld), "broken before its {years} years");
            rust.advance_calendar(&mut w, Seconds::new(years * YEAR), &air(years, Class::C5));
            w.step();
            w.step();
            let left = 1.0 - rust.surface.loss().value() / 0.01;
            assert!(w.is_broken(weld) || close(used(&w), 0.9 / (left * left * left), 1e-2), "{}", used(&w));
        }
        assert_eq!(w.is_broken(weld), breaks, "{finish:?}");
    }
}

/// A tube rusting within as well as without loses its wall twice as fast; eaten through, there is nothing left of it.
#[test]
fn a_tube_open_to_the_wet_loses_both_faces() {
    let tube = Section::Tube { outer_diameter: Meters::new(0.05), wall: Meters::new(0.002) };
    let loss = Meters::new(0.0009);
    let area = |s: Option<Section>| s.map_or(0.0, |s| s.area().value());
    let ring = |outer: f64, inner: f64| core::f64::consts::FRAC_PI_4 * (outer * outer - inner * inner);
    assert!(close(area(thinned(&tube, loss, false)), ring(0.0482, 0.046), 1e-12));
    assert!(close(area(thinned(&tube, loss, true)), ring(0.0482, 0.0478), 1e-12));
    assert_eq!(thinned(&tube, Meters::new(0.001), true), None);
}

/// A bare 4.75 × 0.7 mm steel brake pipe (290 MPa) under road salt (CX, 350 µm the first year) holds a 150 bar stop
/// until `2 σ t / (D − t)` falls to it: at 0.089 mm of wall, after `(611 / 350)^(1 / 0.523)` = 2.90 years. Then it opens
/// half its bore and the line falls away.
#[test]
fn a_salted_brake_pipe_bursts_on_its_third_winter() {
    let mut net = Network::<f64>::new(Settings::default());
    let line = net.node(Domain::Hydraulic);
    net.add(Source::held(line, 150e5, 1e-12));
    let size = (Meters::new(4.75e-3), Meters::new(0.7e-3));
    let mut pipe = RustedPipe::new(&mut net, size, Pascals::new(290e6), bare(), (line, HYDRAULIC_OIL));
    let mut months = 0;
    let stop = |net: &mut Network<f64>, pipe: &mut RustedPipe| {
        net.step(Seconds::new(1.0 / 240.0)).unwrap();
        pipe.sample(net)
    };
    while !stop(&mut net, &mut pipe) && months < 60 {
        months += 1;
        pipe.surface.advance_calendar(Seconds::new(YEAR / 12.0), &air(1.0 / 12.0, Class::CX));
    }
    assert_eq!(months, 35, "burst after {months} months at {:?}", pipe.wall_now());
    assert!(!stop(&mut net, &mut pipe) && pipe.burst() && net.potential(line) < 1e5);
}
