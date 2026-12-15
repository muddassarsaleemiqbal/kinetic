use kn_math::{DQuat, DVec3};

use super::{KEEP_SLACK, Kept};

/// A kept pair (bodies 3 and 7, the second at 1 m along x in the first's axes) with one patch of two points.
fn one() -> Kept {
    let mut k = Kept::default();
    k.begin(3, 7, (DVec3::X, DQuat::IDENTITY));
    k.patch(DVec3::Y, 0.5, [(DVec3::ZERO, DVec3::X), (DVec3::Z, DVec3::X + DVec3::Z)].into_iter());
    k.end();
    k
}

/// Moved 1.9 mm (inside the 2 mm slack) the pair is carried with its manifold and its pose at the search; moved
/// 2.1 mm it is not, and must be collided again.
#[test]
fn a_pair_is_kept_while_it_moves_less_than_the_slack() {
    let old = one();
    let mut new = Kept::default();
    let near = (DVec3::X + DVec3::Y * (KEEP_SLACK * 0.95), DQuat::IDENTITY);
    assert!(old.carry((3, 7), near, 0.0, &mut new));
    let patches: Vec<_> = new.last().collect();
    assert_eq!(patches.len(), 1);
    let (p, points) = patches[0];
    assert_eq!((p.n, p.friction, points.len()), (DVec3::Y, 0.5, 2));
    // Carried again from the new store, it is measured from the pose at the search, not from the last step's.
    let mut again = Kept::default();
    assert!(new.carry((3, 7), near, 0.0, &mut again));
    let far = (DVec3::X + DVec3::Y * (KEEP_SLACK * 1.05), DQuat::IDENTITY);
    assert!(!old.carry((3, 7), far, 0.0, &mut Kept::default()));
    // A pair not kept is not carried.
    assert!(!old.carry((3, 8), near, 0.0, &mut Kept::default()));
}

/// A turn counts at the second body's reach: 0.5 mrad about its origin moves a point 0.5 m out by `π sin(θ/2) r` =
/// 0.39 mm, inside the slack; at 5 m out, 3.9 mm, past it.
#[test]
fn a_turn_counts_at_the_second_bodys_reach() {
    let old = one();
    let turned = (DVec3::X, DQuat::from_rotation_y(5e-4));
    assert!(old.carry((3, 7), turned, 0.5, &mut Kept::default()));
    assert!(!old.carry((3, 7), turned, 5.0, &mut Kept::default()));
}
