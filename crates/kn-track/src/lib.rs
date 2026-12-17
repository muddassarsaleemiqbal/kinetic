//! Crawler tracks (`docs/design/tracks.md`; plan 1.12): what a track's running gear and its shoes give a machine,
//! from the chain, the sprocket, the idler on its grease cylinder and recoil spring, the rollers and the ground.
//!
//! The crate is the track's physics alone: no world, no bodies and no solver (`traction` group, rank 12), as
//! `kn-tyre` is the tyre's. It gives the analytic belt of the LOD tier (`tracks.md` §2) and the closed forms the
//! full-detail link chain must reproduce. Building the rows on a machine's bodies, and the link chain itself, is
//! `kn-couple-traction`'s (plan 1.14; `docs/decisions.md` §229).
//!
//! Every model cites its published source in its module's doc comment; nothing is taken from any game. The §8
//! validation cases are tests beside the models they check.

pub mod detrack;
pub mod pressure;
pub mod rubber;
pub mod running;
pub mod shoe;
pub mod steer;
