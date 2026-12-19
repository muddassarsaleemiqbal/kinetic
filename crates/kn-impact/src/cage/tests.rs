//! The deform cage, against the dent law it carries and its own geometry by hand.

use kn_math::DVec3;
use kn_units::{Joules, Meters, Newtons, Pascals};

use super::{Cage, SYNC};
use crate::dent::{Character, Panel, Punch};

/// A DC04-like steel skin 0.7 mm thick (f_y 210 MPa, f_u 330 MPa, ε_f 0.25, no crease), `reach` m to its stiffeners.
fn skin(reach: f64) -> Panel {
    Panel {
        thickness: Meters::new(0.0007),
        yield_strength: Pascals::new(210e6),
        ultimate: Pascals::new(330e6),
        ductility: 0.25,
        crease: 0.0,
        reach: Meters::new(reach),
        character: Character::Ductile,
    }
}

/// A 1.2 × 1.0 m door skin in 0.1 m cells, `clearance` m to what stands behind it.
fn door(clearance: f64) -> Cage {
    Cage::flat(1.2, 1.0, 12, 10, clearance)
}

/// The vertex at the panel's `(x, y)`.
fn vertex(cage: &Cage, x: f64, y: f64) -> usize {
    let at = DVec3::new(x, y, 0.0);
    let rest = cage.rest.iter().enumerate().min_by(|a, b| a.1.distance(at).total_cmp(&b.1.distance(at)));
    rest.map_or(0, |(i, _)| i)
}

/// 100 J at the middle of the skin (reach 0.3 m): the vertex there sinks the panel law's own 25.0 mm (IMP-03), one
/// 0.1 m off by the bell's (1 − 1/9)² = 0.7901 of it, one 0.3 m off not at all, the pinned edge not at all; a second
/// blow beside it leaves the first dent no shallower.
#[test]
fn a_blow_lays_its_dent_onto_the_cage_as_a_bell() {
    let mut cage = door(0.1);
    let panel = skin(0.3);
    let w = cage.strike(&panel, DVec3::ZERO, Joules::new(100.0));
    let law = panel.strike(Meters::new(0.0), Joules::new(100.0)).depth.value();
    assert!((w - law).abs() < 1e-12 && (w / 0.025 - 1.0).abs() < 0.01, "{w} against {law}");
    let depth = |c: &Cage, x: f64, y: f64| c.depths().get(vertex(c, x, y)).copied().unwrap_or(f64::NAN);
    assert!((depth(&cage, 0.0, 0.0) - w).abs() < 1e-12);
    assert!((depth(&cage, 0.1, 0.0) / (w * 0.790_123_456_8) - 1.0).abs() < 1e-9, "{}", depth(&cage, 0.1, 0.0));
    assert!(depth(&cage, 0.3, 0.0).abs() < 1e-12 && depth(&cage, 0.6, 0.0).abs() < 1e-12);
    let middle = depth(&cage, 0.0, 0.0);
    cage.strike(&panel, DVec3::new(0.3, 0.2, 0.0), Joules::new(20.0));
    assert!(depth(&cage, 0.0, 0.0) >= middle);
    assert!(cage.hole().value() == 0.0);
}

/// With only 10 mm behind it the skin stops at 10 mm, however hard the blow.
#[test]
fn a_dent_stops_at_what_stands_behind_it() {
    let mut cage = door(0.010);
    cage.strike(&skin(0.3), DVec3::ZERO, Joules::new(100.0));
    let deepest = cage.depths().iter().copied().fold(0.0, f64::max);
    assert!((deepest - 0.010).abs() < 1e-12, "{deepest}");
}

/// 400 J into a skin held 50 mm round (reach 0.05 m) stretches it past ½ (w/R)² = 0.25: the triangles round the middle
/// tear and the hole is their area, while the triangles 0.3 m away stay whole.
#[test]
fn a_dent_too_deep_for_its_reach_tears_the_skin() {
    let mut cage = door(0.2);
    let w = cage.strike(&skin(0.05), DVec3::ZERO, Joules::new(400.0));
    assert!(0.5 * (w / 0.05) * (w / 0.05) > 0.25, "{w}");
    let hole = cage.hole().value();
    let torn: Vec<_> = cage.triangles().filter(|(_, torn)| *torn).collect();
    assert!(!torn.is_empty() && (hole - 0.005 * f64::from(u32::try_from(torn.len()).unwrap_or(0))).abs() < 1e-12);
    let far = cage.triangles().zip(0..).find(|((t, _), _)| cage.centre(*t).x > 0.3).map(|((_, torn), _)| torn);
    assert_eq!(far, Some(false));
}

/// IMP-04 on the cage: a 20 mm spike on 4 mm 5083 (f_u 310 MPa) shears its plug past π d t f_u / √3 = 45.0 kN. At
/// 20 kN nothing tears; at 80 kN the one 0.005 m² triangle under it does, and the hole is that triangle.
#[test]
fn a_spike_tears_the_triangle_under_it() {
    let plate = Panel {
        thickness: Meters::new(0.004),
        yield_strength: Pascals::new(215e6),
        ultimate: Pascals::new(310e6),
        ductility: 0.14,
        crease: 0.0,
        reach: Meters::new(0.3),
        character: Character::Ductile,
    };
    let spike = Punch { diameter: Meters::new(0.02) };
    let mut cage = door(0.2);
    let at = DVec3::new(0.03, 0.02, 0.0);
    assert!(cage.punch(&plate, at, spike, Newtons::new(20e3)) == 0.0 && cage.hole().value() == 0.0);
    let plug = cage.punch(&plate, at, spike, Newtons::new(80e3));
    assert!((plug - core::f64::consts::PI * 1e-4).abs() < 1e-12, "{plug}");
    assert!((cage.hole().value() - 0.005).abs() < 1e-12, "{:?}", cage.hole());
}

/// A render point 1 mm off the skin hangs on the triangle under it with weights adding to 1, stands where it was
/// while nothing is dented, and after the blow stands its weights' share of the dent lower (within 10 µm).
#[test]
fn the_render_mesh_follows_the_cage() {
    let mut cage = door(0.1);
    let point = DVec3::new(0.03, 0.02, 0.001);
    let binding = cage.bind(point).unwrap_or_else(|| unreachable!());
    assert!((binding.weights.iter().sum::<f64>() - 1.0).abs() < 1e-12);
    assert!(binding.weights.iter().all(|&w| (0.0..=1.0).contains(&w)));
    assert!(cage.place(binding).distance(point) < 1e-12);
    cage.strike(&skin(0.3), DVec3::ZERO, Joules::new(100.0));
    let t = cage.triangles.get(binding.triangle).copied().unwrap_or([0; 3]);
    let sunk: f64 = t.iter().zip(binding.weights).map(|(&v, w)| w * cage.depths().get(v).copied().unwrap_or(0.0)).sum();
    let now = cage.place(binding);
    // Within 10 µm: the 1 mm offset rides the dented triangle's tilted normal.
    assert!((point.z - now.z - sunk).abs() < 1e-5, "sank {} against {sunk}", point.z - now.z);
}

/// The collider takes the cage again only once a vertex has moved 2 mm: not at rest, yes after a 25 mm dent, no once
/// synced, and no for a later blow that adds less than 2 mm anywhere.
#[test]
fn the_collider_takes_the_cage_after_two_millimetres() {
    let mut cage = door(0.1);
    let panel = skin(0.3);
    assert!(!cage.moved());
    cage.strike(&panel, DVec3::ZERO, Joules::new(100.0));
    assert!(cage.moved());
    let _ = cage.sync();
    assert!(!cage.moved());
    let before = cage.depths().to_vec();
    cage.strike(&panel, DVec3::ZERO, Joules::new(1.0));
    let most = cage.depths().iter().zip(&before).map(|(a, b)| a - b).fold(0.0, f64::max);
    assert!(most < SYNC && !cage.moved(), "{most}");
}
