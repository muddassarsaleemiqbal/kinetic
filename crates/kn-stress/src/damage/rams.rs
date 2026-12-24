//! The testing machine's rams as they are seen: each a barrel on its foot and a rod whose eye follows what it works on, drawn in once that is off
//! it (`PLAN.md` §14.2). They push and pull nothing themselves: a station applies its ram's force at the eye.

use kn_math::DVec3;

/// How long a ram is with its rod in, from foot to eye, m.
pub const SHUT: f64 = 0.55;

/// A ram on `foot`: its eye at what it works on, or drawn in along `way` where it holds nothing.
pub(super) fn ram(foot: DVec3, eye: Option<DVec3>, way: DVec3) -> [DVec3; 2] {
    [foot, eye.unwrap_or(foot + way * SHUT)]
}
