//! Wings on one body in each other's wash.

use kn_aero_surface::{Section, Shape as Skin, Strip, Wing};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds};

use crate::{AeroBody, Medium, Mounted};

const SPEED: f64 = 50.0;

fn wing(span: f64, chord: f64, count: u32) -> Wing {
    let section = Section { lift_max: 1.5, lift_min: -1.5, ..Section::thin(0.008) };
    Wing::rectangular(Meters::new(span), Meters::new(chord), count, section)
}

fn mounted(wing: Wing, origin: DVec3) -> Mounted {
    Mounted { wing, origin, turn: DQuat::IDENTITY }
}

/// `wings` on one body in a wind along +x that rises at `alpha`: the body once loaded.
fn flown(wings: Vec<Mounted>, alpha: f64) -> AeroBody {
    let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let desc = BodyDesc::dynamic(Shape::cuboid(DVec3::ONE), Material::STEEL, Pose::default());
    let mut body = AeroBody::new(world.add_body(&desc).unwrap(), Skin::default(), wings);
    let (sin, cos) = det::sin_cos(alpha);
    let medium = Medium {
        wind: DVec3::new(cos, 0.0, sin) * SPEED,
        density: KilogramsPerCubicMeter::new(1.225),
        viscosity: PascalSeconds::new(1.789e-5),
        sound: MetersPerSecond::new(340.3),
    };
    assert!(body.load(&mut world, &medium));
    body
}

/// What wing `k` lifts, N.
fn lift(body: &AeroBody, k: usize) -> f64 {
    body.wings.get(k).map_or(0.0, |m| m.wing.strip_forces().iter().map(|f| f.z).sum())
}

/// A wing built as two halves on one body lifts what it does built whole, to 0.2 % (each half's wake on the other
/// trails with the air and its own with its chord); two halves that never felt each
/// other would each be a wing of half the aspect ratio.
#[test]
fn two_half_wings_are_one_wing() {
    let whole = wing(11.0, 1.5, 12);
    let (port, starboard): (Vec<Strip>, Vec<Strip>) = whole.strips().iter().partition(|s| s.end.y < 0.1);
    let halves = [port, starboard].map(|s| {
        assert_eq!(s.len(), 6);
        mounted(Wing::new(s, DVec3::X), DVec3::ZERO)
    });
    let [port, _] = halves.clone();
    let one = lift(&flown(vec![mounted(whole, DVec3::ZERO)], 0.08), 0);
    let body = flown(halves.to_vec(), 0.08);
    let two = lift(&body, 0) + lift(&body, 1);
    let apart = 2.0 * lift(&flown(vec![port], 0.08), 0);
    assert!((two / one - 1.0).abs() < 2e-3, "{two} against {one}");
    assert!(apart < 0.9 * one, "{apart} against {one}");
}

/// A light single's tailplane, 4.35 m behind its wing and 0.6 m over it, meets the air less steeply by the wing's
/// downwash and lifts that much less: the share `1 − dε/dα` of what it lifts alone, with `dε/dα` between the wing's
/// own `C_Lα / (π AR)` at its line and twice that far behind. The tail hardly changes its wing. And past the wing's
/// stall the downwash falls away while the angle grows, so the tail lifts more than its share and puts the nose down.
#[test]
fn tailplane_flies_in_its_wings_downwash() {
    let tail_at = DVec3::new(4.35, 0.0, 0.6);
    let pair = |alpha: f64| {
        let body = flown(vec![mounted(wing(11.0, 1.5, 12), DVec3::ZERO), mounted(wing(3.6, 0.9, 6), tail_at)], alpha);
        (lift(&body, 0), lift(&body, 1))
    };
    let alone = |alpha: f64| lift(&flown(vec![mounted(wing(3.6, 0.9, 6), tail_at)], alpha), 0);
    let alpha = 0.05;
    let (main, tail) = pair(alpha);
    let share = tail / alone(alpha);
    let coefficient = main / (0.5 * 1.225 * SPEED * SPEED * 11.0 * 1.5);
    let own = coefficient / (core::f64::consts::PI * 11.0 / 1.5) / alpha;
    eprintln!("dε/dα {:.3}, the wing's own {own:.3}", 1.0 - share);
    assert!(1.0 - share > own && 1.0 - share < 2.0 * own, "share {share}, own {own}");
    let by_itself = lift(&flown(vec![mounted(wing(11.0, 1.5, 12), DVec3::ZERO)], alpha), 0);
    assert!((main / by_itself - 1.0).abs() < 0.03, "{main} against {by_itself}");
    let stalled = 0.35;
    let deep = pair(stalled).1 / alone(stalled);
    eprintln!("the tail's share {share:.3} attached, {deep:.3} with the wing stalled");
    assert!(deep > share + 0.05, "{deep} against {share}");
}
