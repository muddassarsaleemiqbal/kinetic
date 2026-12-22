//! Protective devices' time-current laws, shared by fuses and breakers.
//!
//! Each thermal element is an inverse-time law, `dθ/dt = ((I/In)^a − θ)/τ`, operating when `θ ≥ k^a`: a body heated
//! by `I^a` and cooled in proportion to its rise (Wright & Newbery, *Electric Fuses*, 3rd ed., ch. 3). From cold at
//! a constant multiple `m` it operates after `t = τ ln(m^a / (m^a − k^a))`, and never at or below `m = k`.
//!
//! - [`BLADE_FUSE`]: automotive blade fuses (ISO 8820-3, the type C/F blade bands as manufacturers publish them:
//!   at 110 % no opening in 100 h; 135 % within 0.75 s to 600 s; 200 % within 0.15 s to 5 s; 350 % within 0.06 s
//!   to 0.5 s; 600 % within 0.02 s to 0.1 s). With `a = 2.5`, `k = 1.2` and `τ = 3 s` this law opens at 135 % in
//!   4.1 s, at 200 % in 0.98 s, at 350 % in 0.21 s and at 600 % in 0.054 s, inside every band.
//! - [`GG_FUSE`]: industrial cartridge fuses of class gG (IEC 60269-1): at 1.25 In no melting within the conventional
//!   time (1 h to 63 A, 2 h to 160 A), at 1.6 In melting within it (Table 2), and Table 3's gates, for 32 A: at 75 A not
//!   within 10 s, at 150 A within 5 s, at 200 A not within 0.1 s, at 350 A within 0.1 s. With `a = 4.5`, `k = 1.45`
//!   and `τ = 330 s` one law passes every gate from 16 A to 100 A; its exponent is above the blade fuse's because the
//!   gates fall faster than the square of the current.
//! - [`MCB_THERMAL`]: a miniature breaker's bimetal (IEC 60898-1, Table 7): `k = 1.35`, `τ = 60 s` holds 1.13 In
//!   indefinitely, trips at 1.45 In in about two minutes (the standard: within an hour) and at 2.55 In in 20 s
//!   (1 to 60 s).
//! - [`MCCB_THERMAL`]: a moulded-case breaker's long-time release (IEC 60947-2, 7.2.1.2.4 and Table 6, over
//!   63 A): `k = 1.17` holds 1.05 In and trips at 1.30 In in about five minutes (within two hours), at 2 In in 84 s
//!   and at 6 In in 8 s, inside a thermal-magnetic frame's published long-time band.
//! - Magnetic releases trip at once above a multiple of In in their curve's band (IEC 60898-1, Table 7: B 3-5,
//!   C 5-10, D 10-20 In), here the band's middle ([`Curve::magnetic`]).
//! - [`Residual`]: a residual-current device's operating band and break times (IEC 61008-1, Table 1), general type
//!   and type S.
//! - [`Enclosure`]: the water an electrical box lets in past its IP rating (IEC 60529), in rain or standing in a flood, and
//!   the current it leaks from its live parts to earth.
//!
//! - [`Relay`]: an overcurrent relay with a dependent time (IEC 60255-151) and a second-harmonic restraint.
//!
//! The time-current laws and constants are carried over from the first game's validated protection models.
//!
//! Part of the networks layer (plan, section 19.2). It depends only on `kn-units`, `kn-math` and `libm`; the DC
//! fuse (`kn-net-dc`) and the AC breaker and residual-current device (`kn-net-ac`) use it. No Bevy.

mod ingress;
mod law;
mod relay;
mod residual;

pub use ingress::{Enclosure, Live, Proof, RAIN, RIVER, SEA, Wet};
pub use law::{BLADE_FUSE, Curve, GG_FUSE, InverseTime, MCB_THERMAL, MCCB_THERMAL};
pub use relay::{Dependence, Relay};
pub use residual::{Delay, PICKUP, Residual};
