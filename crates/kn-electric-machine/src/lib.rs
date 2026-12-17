//! Electric machines and drives as pure physics (`docs/design/machines-electric.md`; plan 1.16): what a machine's
//! windings, rotor, field and controllers do, with no network, no bodies and no solver (`machines` group, rank 12).
//!
//! Linear machines whose stamp is fixed over a step, the induction motor among them, are elements of `kn-net-ac`
//! itself (`machines.md` §9.2, question 2). This crate holds the machines and controllers that carry state between
//! steps and hand the grid an equivalent each step: the synchronous generator and its controls, the PMSM and its
//! drive, and a machine's heat and insulation ageing. Coupling them to the grid and the shafts is
//! `kn-couple-machines`'s (plan 1.19).
//!
//! Every model cites its published source in its module's doc comment; nothing is taken from any game.

pub mod drive;
pub mod pmsm;
pub mod synchronous;
pub mod thermal;
