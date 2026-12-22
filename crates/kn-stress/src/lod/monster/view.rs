//! The road train as somebody watching it sees it, for the level of detail lab (`kn-lab-lod`): every body of it at every
//! tier, on its road, and where the player is.

use kn_math::DVec3;
use kn_physics::{Pose, Shape};

use super::RoadTrain;
use super::vehicle::Vehicle;
use super::visit::BESIDE;
use crate::scenes::vehicle::train::Drawn;

/// What a body of the train is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PartKind {
    /// A wagon's chassis.
    Chassis,
    /// A wheel.
    Wheel,
    /// A piece that came away and lies by the train.
    Piece,
    /// A piece it has left behind.
    Left,
}

/// A body of a train: along its road x, up y, across z, m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrainPart {
    /// Which it is: its train, its place there, and how many parts are welded in it, which changes when it breaks.
    pub key: (usize, PartKind, usize, usize),
    /// Its box or cylinder.
    pub shape: Shape,
    /// Where.
    pub pose: Pose,
    /// Its worst weld at its last check, a share of steel's ultimate strength.
    pub worst: f64,
}

impl RoadTrain {
    /// Every body of every train. Far away, where a train has none, its wagons as they were when it was put away, about
    /// where its cab is now.
    #[must_use]
    pub fn parts(&self) -> Vec<TrainPart> {
        let of = |(k, v): (usize, &Vehicle)| {
            let at = v.place(self.now).0;
            let mut out: Vec<TrainPart> = match v.near().and_then(|n| n.train().train().map(|t| (n.train(), t))) {
                Some((island, train)) => {
                    let on = at - island.solver().body_pose(train.lead()).0.x;
                    train.drawn(island.solver()).into_iter().map(|d| part(k, d, on)).collect()
                }
                None => v.parked().map(|p| p.drawn().into_iter().map(|d| part(k, d, at)).collect()).unwrap_or_default(),
            };
            out.extend(v.left().iter().enumerate().map(|(i, l)| TrainPart {
                key: (k, PartKind::Left, i, 0),
                shape: l.shape,
                pose: Pose::new(l.state.at, l.state.turn),
                worst: 0.0,
            }));
            out
        };
        self.vehicles.iter().enumerate().flat_map(of).collect()
    }

    /// Where the player is: beside the road, as far ahead of the first train's cab as they are.
    #[must_use]
    pub fn watcher(&self) -> DVec3 {
        let cab = self.vehicles.first().map_or(0.0, |v| v.place(self.now).0);
        DVec3::new(cab + self.player.gap, 0.0, BESIDE)
    }

    /// Where the first train's cab is.
    #[must_use]
    pub fn cab(&self) -> DVec3 {
        DVec3::X * self.vehicles.first().map_or(0.0, |v| v.place(self.now).0)
    }
}

/// `d` of train `k`, `on` metres on along the road.
fn part(k: usize, d: Drawn, on: f64) -> TrainPart {
    let kind = match (d.piece, d.wheel) {
        (true, _) => PartKind::Piece,
        (false, true) => PartKind::Wheel,
        (false, false) => PartKind::Chassis,
    };
    let pose = Pose::new(d.pose.position + DVec3::X * on, d.pose.rotation);
    TrainPart { key: (k, kind, d.k, d.parts), shape: d.shape, pose, worst: d.worst }
}
