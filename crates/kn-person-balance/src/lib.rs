//! The person's balance (`docs/design/person-body-balance.md` §2–§4; plan 1.33): what a standing, stepping, wading
//! or falling person should do, as laws on plain numbers.
//!
//! - [`lipm`]: the linear inverted pendulum (Kajita et al. 2001), its capture point (Pratt et al. 2006; Koolen et al.
//!   2012) and ZMP (Vukobratović & Borovac 2004), the support polygon, the ankle and hip strategies, the capture step,
//!   and the reduced models that check push recovery and lean-and-release (PER-02).
//! - [`platform`]: effective gravity on a moving support (§2.2), the feed-forward's persistence gate, the boots'
//!   friction, and the reduced model that rides a truck bed and a swaying deck (PER-03).
//!
//! - [`fall`]: the loss-of-balance triggers, the braced fall, lying still and getting up in stages (§4).
//! - [`water`]: segments' submerged shares, buoyancy, a current's drag and sweep (Abt et al. 1989), the depth
//!   regimes, and floating with a life jacket (PER-07).
//! - [`sole`]: the boot's sole and its four terrain points, and the pressure it carries (§2.4).
//!
//! The crate is the person's controller alone, on the foundation and the body (`person` group, rank 11): no world and
//! no solver. `kn-couple-person` reads the bodies' state into it and applies what it asks for.

pub mod fall;
pub mod lipm;
pub mod platform;
pub mod sole;
pub mod water;
