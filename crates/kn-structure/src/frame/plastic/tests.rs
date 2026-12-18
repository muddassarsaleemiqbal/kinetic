//! STR-12: a plastic hinge at a propped cantilever's root.

use kn_body::Material;
use kn_math::DVec3;
use kn_units::{KilogramMetersSquared, Kilograms, Meters, NewtonMeters, NewtonMetersPerRadian};

use super::End;
use crate::{Beam, Frame, Hinge, Load, Member, Node, Section};

/// A massless node at `(x, y)`.
fn node(x: f64, y: f64) -> Node {
    Node { at: DVec3::new(x, y, 0.0), mass: Kilograms::new(0.0), inertia: [KilogramMetersSquared::new(0.0); 3] }
}

/// A steel beam from node `a` to node `b`, its section `y` by `z`, m.
fn beam(a: usize, b: usize, (y, z): (f64, f64)) -> Beam {
    let section = Section::Rectangle { y: Meters::new(y), z: Meters::new(z) };
    Beam { a, b, member: Member { section, material: Material::STEEL } }
}

/// STR-12: a 1 m steel beam 50 mm square, its root (node 0) held, propped at its tip by a short plate stiff along
/// its length and limp across it (5.25e8 N/m against the beam's 3EI/L³ of 3.3e5 N/m), loaded at mid-span to 1.4
/// times its first hinge, `P = 1.4 × 16 M_p / 3L`. The root's elastic moment is `3PL/16 = 1.4 M_p`; with the hinge's
/// hardening `H` (E_t/E = 0.02 on `k_e = EI/L`) its plastic turn is `(3PL/16 − M_p) / (3EI/L + H)` and it then
/// carries `M_p + H θ_p`; within 1 %. Two back-solves on the frame's own factors.
#[test]
fn str_12_a_hinge_at_a_propped_cantilevers_root() {
    let side = 0.05;
    let (e, fy) = (Material::STEEL.youngs_modulus.value(), Material::STEEL.yield_strength.value());
    let i = side * side * side * side / 12.0;
    let mp = fy * side * side * side / 4.0;
    let nodes = vec![node(0.0, 0.0), node(0.5, 0.0), node(1.0, 0.0), node(1.0, -0.2), node(0.0, -0.2)];
    let beams = [
        beam(0, 1, (side, side)),
        beam(1, 2, (side, side)),
        beam(2, 3, (0.001, 0.5)),
        beam(0, 4, (1.0, 1.0)),
        beam(4, 3, (1.0, 1.0)),
    ];
    let frame = Frame::new(nodes, &beams).unwrap();
    let p = 1.4 * 16.0 * mp / 3.0;
    let loads = [Load { node: 1, force: DVec3::Y * -p, moment: DVec3::ZERO }];
    let ke = e * i / 1.0;
    let hinge = Hinge::new(NewtonMetersPerRadian::new(ke), NewtonMeters::new(mp), 0.02);
    let got = frame.yield_hinge(&loads, (0, End::A, DVec3::Z), &hinge).unwrap();
    let h = ke * 0.02 / 0.98;
    let expected = 0.4 * mp / (3.0 * e * i + h);
    assert!((got.elastic.abs() / (1.4 * mp) - 1.0).abs() < 0.01, "elastic {} against {}", got.elastic, 1.4 * mp);
    assert!((got.stiffness / (3.0 * e * i) - 1.0).abs() < 0.01, "S {} against {}", got.stiffness, 3.0 * e * i);
    assert!((got.turn.abs() / expected - 1.0).abs() < 0.01, "θ_p {} against {expected}", got.turn);
    assert!((got.moment.abs() / (mp + h * expected) - 1.0).abs() < 0.01, "moment {}", got.moment);
}
