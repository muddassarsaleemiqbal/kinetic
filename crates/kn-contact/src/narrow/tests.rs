use kn_body::{BodyEntry, Material, Place, Pose};
use kn_geom::{Shape, collider};
use kn_math::{DQuat, DVec3};

use crate::{ContactSet, Now, narrow_phase};

fn body(shape: Shape) -> BodyEntry {
    BodyEntry { collider: collider(&shape), shape, material: Material::STEEL, place: Place::Removed, rider: None }
}

fn now(pose: Pose, shape: &Shape) -> Now {
    Now { pose: Some(pose), reach: shape.local_half_extents().length(), tree: Some(0), awake: true, ..Now::default() }
}

/// The world friction impulse of each point: its two kept impulses along the solvers' tangents.
fn friction(set: &ContactSet) -> Vec<DVec3> {
    set.points().iter().map(crate::ContactPoint::friction).collect()
}

/// A kept point's friction impulse keeps its direction in the world when its normal crosses the tangent basis's
/// seam. The tangents are a function of the normal (Duff et al., "Building an orthonormal basis, revisited", 2017,
/// as glam's `any_orthonormal_vector`), which jumps where the normal's z changes sign: a normal tilted 30° in the
/// x-y plane, as on a member of scene G's arms bent down about z, turns its tangents 60° there. Kept as two numbers
/// along the old tangents, the impulse warm-started the next step 60° off, a kick to a body at rest.
#[test]
fn a_kept_points_friction_keeps_its_direction_across_the_tangent_seam() {
    let slab = Shape::cuboid(DVec3::new(2.0, 0.2, 2.0));
    let block = Shape::cuboid(DVec3::splat(0.2));
    let bodies = [body(slab), body(block)];
    let tilt = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_6);
    // The whole rig, turned by `e` about x: the block rests on the slab's top face.
    let poses = |e: f64| {
        let turn = DQuat::from_rotation_x(e) * tilt;
        let up = turn * DVec3::Y;
        [Pose::new(DVec3::ZERO, turn), Pose::new(up * 0.1999, turn)]
    };
    let (mut contacts, mut spare) = (ContactSet::default(), ContactSet::default());
    let step = |contacts: &mut ContactSet, spare: &mut ContactSet, e: f64| {
        let [pa, pb] = poses(e);
        let now = [now(pa, &slab), now(pb, &block)];
        narrow_phase(contacts, spare, &[(0, 1)], &now, &bodies, 1.0 / 60.0);
    };
    step(&mut contacts, &mut spare, 1e-9);
    assert!(contacts.points().len() >= 3, "{:?}", contacts.points());
    assert!(contacts.points().iter().all(|p| p.normal.z > 0.0));
    for (k, p) in contacts.points_mut().iter_mut().enumerate() {
        p.lambda_n = 1.0;
        p.lambda_t = [0.3, 0.1 * f64::from(u32::try_from(k).unwrap())];
    }
    let before = friction(&contacts);
    step(&mut contacts, &mut spare, -1e-9);
    assert!(contacts.points().iter().all(|p| p.normal.z < 0.0));
    let after = friction(&contacts);
    assert_eq!(before.len(), after.len());
    for (b, a) in before.iter().zip(&after) {
        assert!((*a - *b).length() < 1e-6, "friction {b} became {a}");
    }
}
