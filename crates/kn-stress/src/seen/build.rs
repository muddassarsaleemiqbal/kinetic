//! What a machine is put together from in a drawing where its solver has only a box, or nothing: blocks in its frame, beams from one point to
//! another, and rams that come out of their barrels.

use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::Pose;

use super::{Moving, Piece};

/// A part in its machine's frame: what it is, its size and its middle, m.
pub(crate) type Block = (Piece, [f64; 3], [f64; 3]);
/// The barrel's share of a ram's length when it is shut; its rod is as long, less a finger.
const BARREL: f64 = 0.94;
/// A rod's thickness, of its barrel's.
const ROD: f64 = 0.6;

impl Moving {
    /// Adds `blocks` as they stand in the frame `on`.
    pub(crate) fn blocks(&mut self, on: &Pose, blocks: &[Block]) {
        self.pieces.extend(
            blocks
                .iter()
                .map(|&(what, size, at)| (what, DVec3::from_array(size), on.compose(&Pose::at(DVec3::from_array(at))))),
        );
    }

    /// Adds one block of `size` at `at` in the frame `on`, turned `turned` there.
    pub(crate) fn block(&mut self, on: &Pose, (what, size): (Piece, [f64; 3]), at: DVec3, turned: DQuat) {
        self.pieces.push((what, DVec3::from_array(size), on.compose(&Pose::new(at, turned))));
    }

    /// Adds a round one, `long` and `wide` across, its middle at `at` in the frame `on` and its axis `along` there.
    pub(crate) fn round(&mut self, on: &Pose, what: Piece, [long, wide]: [f64; 2], (at, along): (DVec3, DVec3)) {
        let turn = DQuat::from_rotation_arc(DVec3::X, along);
        self.pieces.push((what, DVec3::new(long, wide, wide), on.compose(&Pose::new(at, turn))));
    }

    /// Adds a beam from `a` to `b` in the frame `on`, `deep` and `wide`, its width along `side` as near as that goes.
    pub(crate) fn beam(&mut self, on: &Pose, what: Piece, ([a, b], side): ([DVec3; 2], DVec3), [deep, wide]: [f64; 2]) {
        let x = (b - a).normalize_or(DVec3::X);
        let z = (side - x * side.dot(x)).normalize_or(x.any_orthonormal_vector());
        let turn = DQuat::from_mat3(&DMat3::from_cols(x, z.cross(x), z));
        self.pieces.push((what, DVec3::new((b - a).length(), deep, wide), on.compose(&Pose::new(0.5 * (a + b), turn))));
    }

    /// Adds a ram from its foot to its eye, world axes, `shut` long when it is all the way in and `wide` across its barrel. It reaches
    /// [`reach`] at most.
    pub(crate) fn ram(&mut self, [foot, eye]: [DVec3; 2], [shut, wide]: [f64; 2]) {
        let way = (eye - foot).normalize_or(DVec3::Y);
        let turn = DQuat::from_rotation_arc(DVec3::X, way);
        let (barrel, rod, thin) = (BARREL * shut, BARREL * shut - 0.01, ROD * wide);
        self.pieces.push((Piece::Barrel, DVec3::new(barrel, wide, wide), Pose::new(foot + way * (0.5 * barrel), turn)));
        self.pieces.push((Piece::Plunger, DVec3::new(rod, thin, thin), Pose::new(eye - way * (0.5 * rod), turn)));
    }
}

/// How far a ram `shut` long can come out with its rod still in its barrel, m.
#[cfg(test)]
pub(crate) fn reach(shut: f64) -> f64 {
    2.0 * BARREL * shut - 0.03
}
