use kn_math::{DQuat, DVec3};
use kn_person_body::{Build, Layout, Segment};

use super::*;

fn layout() -> Layout {
    Layout::standing(Build::REFERENCE)
}

/// An upright cylinder is a slab; a level one follows the disc's segment; tilted ones lie between, and the share
/// rises with the level.
#[test]
fn submerged_share() {
    let up = Piece::round(DVec3::ZERO, DVec3::new(0.0, 1.0, 0.0), 0.1, 1.0);
    assert!((up.submerged(0.25) - 0.25).abs() < 1e-12);
    let flat = Piece::round(DVec3::new(-0.5, 0.0, 0.0), DVec3::new(0.5, 0.0, 0.0), 0.1, 1.0);
    assert!((flat.submerged(0.0) - 0.5).abs() < 1e-12);
    assert_eq!((flat.submerged(-0.1), flat.submerged(0.1)), (0.0, 1.0));
    // A chord halfway up the radius: (2π/3 + √3/4·2) / (2π)… the disc's share below y = r/2.
    let half = 1.0 - (core::f64::consts::FRAC_PI_3 - 0.5 * (0.75_f64).sqrt()) / core::f64::consts::PI;
    assert!((flat.submerged(0.05) - half).abs() < 1e-12);
    let tilt = Piece::round(DVec3::new(-0.3, -0.4, 0.0), DVec3::new(0.3, 0.4, 0.0), 0.1, 1.0);
    assert!((tilt.submerged(0.0) - 0.5).abs() < 1e-12);
    let mut last = 0.0;
    let mut level = -0.6;
    while level < 0.6 {
        let f = tilt.submerged(level);
        assert!(f >= last - 1e-15 && (0.0..=1.0).contains(&f));
        last = f;
        level += 0.01;
    }
    assert_eq!(last, 1.0);
}

/// PER-07 (a): 80 kg at 1,010 kg/m³ fully under water: 776.0 N fresh, 796.2 N sea (±1 %), from the pieces as from
/// the whole.
#[test]
fn per07a_buoyancy() {
    let l = layout();
    for (rho, want) in [(FRESH_WATER, 776.0), (SEA_WATER, 796.2)] {
        let whole = full_buoyancy(&l, rho);
        assert!((whole - want).abs() / want < 0.001, "{whole}");
        let w = Wading::standing(&l, 3.0, 0.0, rho);
        assert!((w.buoyancy - whole).abs() < 1e-9, "{w:?}");
    }
    // A piece turned anyhow holds the same volume.
    let torso = l.segment(Segment::Torso).copied();
    let p = torso.map(|t| Piece::of(&t, DVec3::ZERO, DQuat::from_rotation_x(0.7), BODY_DENSITY));
    assert!(p.is_some_and(|p| p.submerged(5.0) == 1.0 && p.submerged(-5.0) == 0.0));
}

/// PER-07 (b): 1.0 m of river at 1.5 m/s (h v = 1.5 m²/s) sweeps a wader off their feet; the onset lies in Abt et
/// al.'s (1989) band, h v of 0.7–1.2 m²/s, at thigh to waist depth; slow or shallow water does not.
#[test]
fn per07b_sweep() {
    let l = layout();
    assert!(Wading::standing(&l, 1.0, 1.5, FRESH_WATER).swept);
    assert!(!Wading::standing(&l, 0.5, 1.0, FRESH_WATER).swept);
    assert!(!Wading::standing(&l, 1.0, 0.5, FRESH_WATER).swept);
    for depth in [0.6, 0.8, 1.0] {
        let onset = critical_speed(&l, depth) * depth;
        assert!((0.7..=1.2).contains(&onset), "{depth}: {onset}");
    }
}

fn critical_speed(l: &Layout, depth: f64) -> f64 {
    let (mut lo, mut hi) = (0.0, 10.0);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if Wading::standing(l, depth, mid, FRESH_WATER).swept { hi = mid } else { lo = mid }
    }
    lo
}

/// The regimes by depth, with the chest band holding.
#[test]
fn regimes() {
    let h = 1.755;
    assert_eq!(regime(0.05, h, Regime::Dry, false), Regime::Dry);
    assert_eq!(regime(0.3, h, Regime::Dry, false), Regime::Shallow);
    assert_eq!(regime(1.0, h, Regime::Dry, false), Regime::Wading);
    assert_eq!(regime(1.0, h, Regime::Wading, true), Regime::Swimming);
    assert_eq!(regime(1.3, h, Regime::Wading, false), Regime::Wading);
    assert_eq!(regime(1.3, h, Regime::Swimming, false), Regime::Swimming);
    assert_eq!(regime(1.4, h, Regime::Wading, false), Regime::Swimming);
}

/// PER-07 (c): with a 150 N jacket the head floats clear of the water at no effort, in fresh water and the sea;
/// without one the body sinks in fresh water and floats head-under in the sea.
#[test]
fn per07c_life_jacket() {
    let l = layout();
    let head = l.segment(Segment::HeadNeck).map_or(0.0, |s| s.centre.y);
    for rho in [FRESH_WATER, SEA_WATER] {
        let level = float_level(&l, rho, LIFE_JACKET);
        assert!(level.is_some_and(|y| y < head), "{level:?} {head}");
    }
    assert_eq!(float_level(&l, FRESH_WATER, 0.0), None);
    assert!(float_level(&l, SEA_WATER, 0.0).is_some_and(|y| y > head));
}

/// The drag on a limb by the cross-flow principle: whole square to it, the same for a slanted one per the flow square to
/// its axis, a small push end on, and none out of the water (§637).
#[test]
fn a_limb_is_dragged_square_to_its_axis() {
    let limb = |axis: DVec3| {
        let half = axis.normalize() * 0.2;
        Piece::round(-half, half, 0.05, 0.003)
    };
    let flow = DVec3::X * 2.0;
    let square = limb(DVec3::Y).drag(1.0, flow, FRESH_WATER);
    let whole = 0.5 * FRESH_WATER * DRAG_COEFFICIENT * 0.1 * 0.4 * 4.0;
    assert!((square - DVec3::X * whole).length() < 1e-9, "{square}");
    // At 45° the flow square to it is cos 45° of the whole, so its push is half, along the square.
    let slant = limb(DVec3::new(1.0, 1.0, 0.0)).drag(1.0, flow, FRESH_WATER);
    let axis = DVec3::new(1.0, 1.0, 0.0).normalize();
    assert!(((slant - axis * slant.dot(axis)).length() - 0.5 * whole).abs() < 1e-9, "{slant}");
    let end = limb(DVec3::X).drag(1.0, flow, FRESH_WATER);
    assert!(end.x > 0.0 && end.x < 0.2 * whole, "{end}");
    assert_eq!(limb(DVec3::Y).drag(-1.0, flow, FRESH_WATER), DVec3::ZERO);
}

/// A hand drags by its palm well over twice what it does by its edge, and hardly along the fingers.
#[test]
fn a_palm_holds_the_water() {
    let l = layout();
    let hand = l.segment(Segment::HandLeft).copied().expect("hand");
    let p = Piece::of(&hand, DVec3::ZERO, DQuat::IDENTITY, BODY_DENSITY);
    let [along, a, b] = [DVec3::X, DVec3::Y, DVec3::Z].map(|v| p.drag(9.0, v, FRESH_WATER).length());
    let (edge, palm) = (a.min(b), a.max(b));
    eprintln!("palm {palm:.2} N, edge {edge:.2} N, fingers first {along:.2} N at 1 m/s");
    // 1.1 · 0.085 m · 0.175 m · ½ρ.
    assert!((7.0..9.0).contains(&palm) && palm > 2.4 * edge && along < 0.2 * palm);
}

/// A straight body goes through the water along its length at a swimmer's passive drag, some 20 to 40 N at 1 m/s (recalled, not
/// looked up: issue #113), and at far less than its segments each on their own; the feet, which it points, are left out here.
#[test]
fn a_straight_body_slips_through() {
    let l = layout();
    let mut pieces = l.segments.map(|s| Some(Piece::standing(&s, BODY_DENSITY)));
    let drag = |pieces: &[Option<Piece>; 15]| -> f64 {
        let shanks_down = pieces
            .iter()
            .zip(&l.segments)
            .filter(|(_, s)| !matches!(s.segment, Segment::FootLeft | Segment::FootRight));
        shanks_down.filter_map(|(p, _)| *p).map(|p| p.drag(9.0, DVec3::NEG_Y, FRESH_WATER).length()).sum()
    };
    let apart = drag(&pieces);
    Piece::join(&mut pieces);
    let joined = drag(&pieces);
    eprintln!("each on its own {apart:.1} N, joined {joined:.1} N at 1 m/s");
    assert!((20.0..50.0).contains(&joined) && apart > 2.0 * joined);
}
