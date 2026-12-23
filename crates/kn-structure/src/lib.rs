//! Structural members (plan, section 19.2: solvers, physics): a member's [`Section`] and material ([`Member`]),
//! the load a joint transmits ([`JointLoad`]) and the [`Stress`]es it causes, from which a member yields and breaks
//! at its material's real strengths, and a rigid group's welds as a [`Frame`] whose members' loads are solved
//! together, checked on a [`Schedule`], and by an [`Influence`] table where its loads act at fixed places. The world
//! decides when a stressed joint breaks (`kn-physics`).
//!
//! The strength of steel members and their joints (plan 1.25): rolled and hollow [`Profile`]s and their
//! [`Properties`]; a [`Column`]'s buckling (Euler, Johnson, EN 1993-1-1), an [`Unbraced`] beam's sideways, and thin walls' rippling; a [`Twisted`] member's warping torsion;
//! a frame's [`Struts`] that buckle and shed their load, and the [`Lattice`] jib made of them;
//! a plastic [`Hinge`] that keeps its bend, and a tough member's own ([`Bent`]); [`Bolt`]s to VDI 2230, and [`Fillet`] welds and all-round [`Seam`]s to EN 1993-1-8.
//!
//! A thin round [`Shell`] that more pressure outside than in folds.
//!
//! It depends only on `kn-units`, `kn-math`, `kn-body` (for materials) and `kn-sparse` (the frame's solve). No Bevy.

mod buckling;
mod check;
mod fastening;
mod flex;
mod frame;
mod hinge;
mod influence;
mod lattice;
mod member;
mod plastic;
mod profile;
mod shell;
mod thin;
mod warping;

pub use buckling::{Column, Curve, Held, Stepped, Unbraced, effective_width};
pub use check::{SIXTY_HERTZ, Schedule, Watch};
pub use fastening::{
    Across, Along, Bearing, Blow, Bolt, Bolted, Bond, Clamp, Fillet, Flange, ImpactDrive, Lug, LugStrength, Nut,
    Outline, Pulls, Rivet, Seam, SpotWeld, Tempered, Throat,
};
pub use flex::{Bow, Gives, Pull};
pub use frame::{
    Beam, DAMPING, End, EndLoad, Frame, Impact, Load, Mode, Node, Relief, Response, Scratch, StressHistory, Strut,
    Struts, Toe, Yielded, held_end_loads,
};
pub use hinge::Hinge;
pub use influence::{Check, Coefficients, Common, CutError, GUARD, Influence, InfluenceError, PointLoad, Verdict};
pub use lattice::{Lattice, Tube};
pub use member::{JointLoad, Member, Section, Stress};
pub use plastic::{Bends, Bent, Ductility, Unheld};
pub use profile::{Bending, Profile, Properties};
pub use shell::{Folded, Shell};
pub use warping::Twisted;
