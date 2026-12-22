//! A free pair of blocks whose slider a soft row holds on its stop (#156): nothing outside pushes on them, so nothing may
//! set them moving.

use kn_math::DVec3;
use kn_units::Meters;

use crate::{BodyDesc, ExternalKind, JointDesc, JointKind, Material, Pose, RowSide, Settings, Shape, World};

/// Two 120 kg steel blocks a metre apart on a slider, pressed on its stop by 1 MN/m squeezed 0.1 m: 100 kN on the stop, 100
/// kN in the spring, no net push on either. With the stop's push held through the free motion and the spring's left out of
/// it, the joint was thrown a fifth of a metre off its stop within each substep and fetched back, and the pair drifted off
/// at 3.5 m/s, turning at 0.35 rad/s; with the row on the bodies, not the joint, at 5.5 m/s and 9.5 rad/s.
#[test]
fn a_free_pair_pressed_on_its_stop_stands_still() {
    for on_bodies in [false, true] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let cube = Shape::cuboid(DVec3::splat(0.248));
        let mut block = |at| w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(at))).unwrap();
        let (a, b) = (block(DVec3::Y), block(DVec3::ZERO));
        let slider = JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(0.1)]) };
        let joint = w.add_joint(a, b, &JointDesc::new(slider, DVec3::NEG_Y, DVec3::ZERO, DVec3::X)).unwrap();
        let side = |body, force| RowSide::Body { body, force, point: DVec3::ZERO, moment: DVec3::ZERO };
        let sides = if on_bodies {
            vec![side(b, DVec3::X), side(a, DVec3::NEG_X)]
        } else {
            vec![RowSide::Joint { joint, j: DVec3::X }]
        };
        let (least, most) = (f64::NEG_INFINITY, f64::INFINITY);
        let spring = ExternalKind::Compliant { stiffness: 1e6, damping: 0.0, position: 0.1, least, most };
        w.add_external_row(&sides, spring).unwrap();
        for _ in 0..960 {
            w.wake(b);
            w.step();
        }
        for body in [a, b] {
            let (v, spin) = w.velocity(body).unwrap();
            println!("on bodies {on_bodies}: {:.1e} m/s, {:.1e} rad/s", v.length(), spin.length());
            assert!(v.length() < 1e-6 && spin.length() < 1e-6, "on bodies {on_bodies}: {v:?} {spin:?}");
        }
    }
}
