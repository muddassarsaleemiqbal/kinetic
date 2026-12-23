//! What a gearbox's solenoid valve does to the pressure its controller asks for (`machines-drivetrain.md` §2.3, "a jammed solenoid reduces `τ_cap` and burns
//! clutch packs"): one that has jammed shut or open, and a cylinder whose seals let its oil by.
//!
//! A leaking cylinder is fed through its valve's own orifice and emptied through its leak: with the one flow through both, each by the root of its pressure
//! drop (an orifice's law), it stands at `p = p_asked / (1 + r²)`, `r` the leak's area over the feed's.

/// A solenoid valve and the cylinder it feeds.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Solenoid {
    /// Sound: it gives what it is asked for.
    #[default]
    Sound,
    /// Jammed shut, or its wire broken: nothing gets by.
    Shut,
    /// Jammed open: all the pump has, whatever is asked.
    Open,
    /// Sound, but its cylinder's seals let oil by a gap this many times its feed's.
    Leaks(f64),
}

impl Solenoid {
    /// The pressure, or force, in its cylinder when `asked` is asked of it and the pump has `most`.
    #[must_use]
    pub const fn gives(self, asked: f64, most: f64) -> f64 {
        match self {
            Self::Sound => asked,
            Self::Shut => 0.0,
            Self::Open => most,
            Self::Leaks(r) => asked / (1.0 + r * r),
        }
    }
}
