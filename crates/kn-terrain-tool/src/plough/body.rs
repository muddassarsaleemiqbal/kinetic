//! The forces on one plough body.
//!
//! The share cuts the furrow slice by Reece's equation with Swick and Perumpral's speed term ([`crate::cut`]). Its face curves up into
//! the board's, so the slice bears on it at a mean angle ([`face`], `docs/decisions.md` §908). The
//! mouldboard then turns the slice, a stream of mass flux `ṁ = ρ v w d`, through `ψ` at constant speed, as a jet on
//! a curved vane (the momentum equation for a control volume; White, *Fluid Mechanics*, §3.4), and soil–steel
//! Coulomb friction `μ = tan δ` acts along the face wherever the stream presses on it. On a face that turns the
//! stream at an even rate, the pressing force sums to `ṁ v ψ` and the friction along the local tangents sums to
//! `μ ṁ v sin ψ` against travel and `μ ṁ v (1 − cos ψ)` toward the thrown side. The landside carries the lateral
//! force against the furrow wall, with friction `μ` times it. Along the board's length `ℓ` the slice, `w` wide, also holds by
//! the soil's adhesion `c_a`, whatever presses it:
//!
//! ```text
//! H_turn = ṁ v (1 − cos ψ),                        L_turn = ṁ v sin ψ
//! H_face = (μ_f ṁ v + τ_f w ℓ / ψ) sin ψ,          L_face = (μ_f ṁ v + τ_f w ℓ / ψ) (1 − cos ψ)
//! L = L_turn + L_face,                             H = H_share + H_turn + H_face + H_lift + H_lies + μ L
//! ```
//!
//! **The slice's weight** (`docs/decisions.md` §1268). The board tips the slice over its lower far corner, which lies on the furrow's floor, until its middle stands over that corner, `θ = atan(w / d)` round;
//! from there it falls by itself. That raises its middle by `(√(w² + d²) − d) / 2`, and the plough pays for it in draft, metre by metre. Pushing at the middle of the slice's underside, the board carries
//! `cos θ − (d / w) sin θ` of its weight on the way, `(sin θ − (d / w)(1 − cos θ)) / θ` on the mean, which rubs on it, and half of the weight bears down on the plough:
//!
//! ```text
//! H_lift = γ w d (√(w² + d²) − d) / 2,   H_lies = μ_f γ w d ℓ (sin θ − (d / w)(1 − cos θ)) / θ,   V_lies = γ w d ℓ / 2
//! ```
//!
//! R. Saunders, R. J. Godwin and M. J. O'Dogherty's model of 2000 has the lift among its seven parts of a plough's draft (as Godwin showed it at the ISTVS in 2003).
//!
//! **A board that does not scour** (`docs/decisions.md` §902). Over the share `s` of the board that soil sticks to, or rust
//! roughens, the slice shears over soil: `μ_f = μ + s (tan φ − μ)` and `τ_f = c_a + s (c − c_a)`. And the share of the slice
//! that a clogged board holds is not turned but pushed along at the plough's own speed: `H_turn` is `ṁ v` for it, and `L_turn`
//! nothing.
//!
//! The slowing of the stream by its own friction (the capstan factor `e^(−μψ)`) is left out (`docs/decisions.md` §131).

use kn_units::{Meters, Newtons, Radians};

use crate::cutting::{Tool, cut};

/// One plough body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PloughBody {
    /// The share cutting the furrow slice; its `tool_friction` is the mouldboard's and the landside's too.
    pub share: Tool,
    /// The mouldboard's turning angle `ψ`.
    pub turn: Radians,
    /// The mouldboard's length `ℓ` along the slice's way over it.
    pub board: Meters,
    /// The share of the mouldboard that is rough with rust.
    pub rust: f64,
    /// The share of it that soil sticks to.
    pub clogged: f64,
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

/// `share` with the rake its slice bears on over its whole depth: a circle's chord, from the share's own rake at its edge to upright as high
/// as the body is wide, which is as high as a slice turned over stands on its edge.
#[must_use]
pub fn face(share: &Tool) -> Tool {
    let (edge, d) = (share.rake.value(), share.depth.value());
    let radius = share.width.value() / libm::cos(edge);
    let top = libm::acos((libm::cos(edge) - d / radius).max(0.0));
    let run = radius * (libm::sin(top) - libm::sin(edge));
    let rake = if run > 0.0 && d > 0.0 { libm::atan2(d, run) } else { edge };
    Tool { rake: Radians::new(rake), ..*share }
}

/// The forces on `body`; `None` where the share's cut is not defined.
#[must_use]
pub fn plough(body: &PloughBody) -> Option<PloughForce> {
    let share = &body.share;
    let share_cut = cut(&face(share))?;
    let v = share.speed.value();
    let flux = share.density.value() * v * share.width.value() * share.depth.value();
    let psi = body.turn.value();
    let mu = libm::tan(share.tool_friction.value());
    let (sin_p, cos_p) = (libm::sin(psi), libm::cos(psi));
    let [rust, clogged] = [body.rust, body.clogged].map(|s| if s.is_finite() { s.clamp(0.0, 1.0) } else { 0.0 });
    let rough = 1.0 - (1.0 - rust) * (1.0 - clogged);
    let rubs = mu + rough * (libm::tan(share.friction.value()) - mu);
    let (sticks, holds) = (share.adhesion.value(), share.cohesion.value());
    let area = share.width.value() * body.board.value().max(0.0);
    let bend = if psi > 0.0 { psi } else { 1.0 };
    let face = rubs * flux * v + (sticks + rough * (holds - sticks)) * area / bend;
    let turned = 1.0 - clogged;
    let lateral = flux * v * turned * sin_p + face * (1.0 - cos_p);
    let [lift, lies, down] = weighs(share, body.board).map(|f| turned * f.value());
    let draft =
        share_cut.draft.value() + flux * v * (1.0 - turned * cos_p) + face * sin_p + lift + rubs * lies + mu * lateral;
    Some(PloughForce {
        draft: Newtons::new(draft),
        vertical: Newtons::new(share_cut.vertical.value() + down),
        lateral: Newtons::new(lateral),
    })
}

/// What the weight of the slice `share` cuts does on a `board` that tips it over its corner: the draft that lifts it, what presses the board for its friction, and what bears down.
fn weighs(share: &Tool, board: Meters) -> [Newtons; 3] {
    let (w, d) = (share.width.value(), share.depth.value());
    let along = share.unit_weight.value() * w * d;
    let lift = along * 0.5 * (libm::hypot(w, d) - d);
    let (tips, on) = (libm::atan2(w, d), along * board.value().max(0.0));
    let (sin, cos) = libm::sincos(tips);
    let presses = if tips > 0.0 && w > 0.0 { (sin - d / w * (1.0 - cos)) / tips } else { 0.0 };
    [lift, on * presses, 0.5 * on].map(Newtons::new)
}
