//! The forces on one plough body.
//!
//! The share cuts the furrow slice by Reece's equation with Swick and Perumpral's speed term ([`crate::cut`]). The
//! mouldboard then turns the slice, a stream of mass flux `ṁ = ρ v w d`, through `ψ` at constant speed, as a jet on
//! a curved vane (the momentum equation for a control volume; White, *Fluid Mechanics*, §3.4), and soil–steel
//! Coulomb friction `μ = tan δ` acts along the face wherever the stream presses on it. On a face that turns the
//! stream at an even rate, the pressing force sums to `ṁ v ψ` and the friction along the local tangents sums to
//! `μ ṁ v sin ψ` against travel and `μ ṁ v (1 − cos ψ)` toward the thrown side. The landside carries the lateral
//! force against the furrow wall, with friction `μ` times it:
//!
//! ```text
//! H_turn = ṁ v (1 − cos ψ),   L_turn = ṁ v sin ψ
//! H_face = μ ṁ v sin ψ,       L_face = μ ṁ v (1 − cos ψ)
//! L = L_turn + L_face,        H = H_share + H_turn + H_face + μ L
//! ```
//!
//! The slowing of the stream by its own friction (the capstan factor `e^(−μψ)`) and the work of lifting the slice
//! over are left out; `docs/decisions.md` §131 records both and the check against ASABE D497 this leaves open.

use kn_units::{Newtons, Radians};

use crate::cutting::{Tool, cut};

/// One plough body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PloughBody {
    /// The share cutting the furrow slice; its `tool_friction` is the mouldboard's and the landside's too.
    pub share: Tool,
    /// The mouldboard's turning angle `ψ`.
    pub turn: Radians,
}

/// The soil's forces on one plough body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PloughForce {
    /// The draft, against the direction of travel.
    pub draft: Newtons,
    /// The vertical force: positive down into the soil.
    pub vertical: Newtons,
    /// The lateral force toward the unploughed land, which the landside carries.
    pub lateral: Newtons,
}

/// The forces on `body`; `None` where the share's cut is not defined.
#[must_use]
pub fn plough(body: &PloughBody) -> Option<PloughForce> {
    let share = &body.share;
    let share_cut = cut(share)?;
    let v = share.speed.value();
    let flux = share.density.value() * v * share.width.value() * share.depth.value();
    let psi = body.turn.value();
    let mu = libm::tan(share.tool_friction.value());
    let (sin_p, cos_p) = (libm::sin(psi), libm::cos(psi));
    let lateral = flux * v * (sin_p + mu * (1.0 - cos_p));
    let draft = share_cut.draft.value() + flux * v * ((1.0 - cos_p) + mu * sin_p) + mu * lateral;
    Some(PloughForce { draft: Newtons::new(draft), vertical: share_cut.vertical, lateral: Newtons::new(lateral) })
}
