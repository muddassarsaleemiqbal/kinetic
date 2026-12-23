//! Lightning that strikes and does harm (`docs/design/weather-precip.md` §3; plan 1.31).
//!
//! - [`storm`]: a cell's flash rates (Price & Rind) and each stroke's CIGRE current, from counter noise.
//! - [`attach`]: the rolling sphere (IEC 62305-3) and what it touches first.
//! - [`surge`]: a struck line against its insulation and arresters (IEEE Std 1243, IEC 60099-4), its earthed wire's back-flashover, and a struck mast's
//!   ground potential rise.
//! - [`earth`]: an earth rod's resistance, and what a stroke's current leaves of it.
//! - [`harm`]: what a flash burns through, and what a stroke near by does to a person on the ground.
//! - [`craft`]: what it does to what carries it: a strap, a boat, a composite blade, a bearing.
//! - [`event`]: the strike event the world hears of, with its channel's seed.
//! - [`timber`]: what it does to a tree or a wooden pole: the steam that splits it and the charge that leaves it burning.
//! - [`thunder`]: the speed of sound and the thunder's delay.

pub mod attach;
pub mod craft;
pub mod earth;
pub mod event;
pub mod harm;
pub mod loom;
pub mod storm;
pub mod surge;
pub mod thunder;
pub mod timber;

pub use attach::{Attachment, Target, TargetKind, attach};
pub use craft::{Boat, Earthed, Laminate, Strap, Strip, Water, cratered};
pub use earth::{Earth, Rod};
pub use event::{LightningStrikeEvent, Point, Source, strike};
pub use harm::{Harm, Metal, Shock};
pub use loom::{Driven, Loom, Suppressor};
pub use storm::{Cell, Stroke};
pub use surge::{Arrester, GroundRise, Line, LineStrike, Shield, ground_rise, strike_line, surge};
pub use thunder::{sound_speed, thunder_delay};
pub use timber::{Struck, Timber};
