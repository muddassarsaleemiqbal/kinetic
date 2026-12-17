//! The spans' tensions under drive (`tracks.md` §3.2; Wong, *Terramechanics and Off-Road Vehicle Engineering*, 2nd
//! ed., 2010, ch. 9).
//!
//! With a rear sprocket and a front idler, the sprocket draws the chain out of one run and pays it into the other.
//! Driving forward it pulls the ground run, whose tension rises by the thrust `F` towards the sprocket, and the top run
//! stays at the static tension: the idler carries `2T`. Driving in reverse it pulls the top run over the idler, so
//! `T_top = T + |F|` and the idler carries `2T + |F|`, which compresses its recoil spring: why heavy reverse pushing
//! wears pins and bushes. The thrust is what the ground gives the track, gathered along the ground run.

use kn_units::Newtons;

/// The tensions in a track's runs and the load on its idler.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Spans {
    /// The top run's tension.
    pub top: Newtons,
    /// The ground run's tension where it leaves the ground for the sprocket.
    pub ground: Newtons,
    /// The load the two runs put on the idler.
    pub idler: Newtons,
}

/// The spans at static tension `tension` under thrust `thrust` (positive forward).
#[must_use]
pub fn spans(tension: Newtons, thrust: Newtons) -> Spans {
    let f = thrust.value();
    let t = tension.value();
    if f >= 0.0 {
        Spans { top: tension, ground: Newtons::new(t + f), idler: Newtons::new(2.0 * t) }
    } else {
        Spans { top: Newtons::new(t - f), ground: tension, idler: Newtons::new(2.0 * t - f) }
    }
}
