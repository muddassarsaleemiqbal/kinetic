//! A frame's members' loads from an influence table: the same answers as [`crate::Frame::member_loads`] to
//! rounding, found without a solve when the loads act at fixed places.
//!
//! **Why it is exact.** With the frame's geometry, masses and stiffness fixed, a member's load is linear in the
//! loads applied at the nodes and quadratic in the turning rate `ω` (the inertia relief's `ω × I ω` and each part's
//! `ω × (ω × r)`; gravity cancels against the rigid acceleration it gives, McGuire, Gallagher & Ziemian, *Matrix
//! Structural Analysis*, 2nd ed., 2000, and MSC Nastran's inertia relief, *Linear Static Analysis User's Guide*,
//! section 7.3). Where the loads act at a few fixed places, the ports, [`crate::Frame::spread`] shares each over the
//! same nodes every time, linearly. So the frame is solved once for a unit of each port's six wrench components
//! and for the six products `ωᵢ ωⱼ` (the mixed ones by polarisation, `Q(eᵢ + eⱼ) − Q(eᵢ) − Q(eⱼ)`), and any
//! case is the sum of those columns weighted by its coefficients. A load near a port is taken to act at it, with
//! the moment its force makes about the port, in the table and in the direct solve alike ([`Influence::at_ports`];
//! `ports.rs`).
//!
//! **Why the screen misses nothing.** A member's utilisation `U` (its von Mises stress over its ultimate strength,
//! [`crate::Section::stress`]) is absolutely homogeneous and subadditive in its load: its axial, bending, torsion and
//! shear terms are absolute values or Euclidean norms of linear functions of the load, the fibre term a Euclidean
//! norm of two of them and the web term a positive sum, and a maximum of subadditive functions is subadditive. So
//! `U(Σ cⱼ Rⱼ) ≤ Σ |cⱼ| U(Rⱼ)`, and a tile of rows is bounded by its rows' largest `U(Rⱼ)` for each mode. A row or
//! tile whose bound is below the largest utilisation found so far (and below 1) cannot hold the largest, nor pass
//! ultimate, and is skipped (`screen.rs`). Utilisations within [`GUARD`] of 1, and two largest overloads within
//! twice it, are left to the direct solve ([`Verdict::Ambiguous`]): there the table and the direct solve, each exact
//! to rounding, may disagree on the decision.
//!
//! **Breaks.** A weld that breaks without parting the frame is removed by a rank-six update of the table, its six
//! middle-load components released as equal and opposite end wrenches (the Sherman-Morrison-Woodbury identity,
//! Golub & Van Loan, *Matrix Computations*, 4th ed., 2013, section 2.1.4), solved on the frame's own factors
//! (`cut.rs`). A break that parts the frame, or an update too ill-conditioned to keep the agreement, is refused:
//! the caller rebuilds the frame.

mod cut;
mod ports;
mod screen;
mod table;
mod vibrate;

pub use cut::CutError;
pub use ports::{Common, PointLoad};
pub use screen::{Check, GUARD, Verdict};
pub use table::{Coefficients, Influence, InfluenceError};

#[cfg(test)]
mod tests;
