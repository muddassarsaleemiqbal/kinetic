//! The climb up the flange and the derailed state.
//!
//! Past Nadal's limit the link slides sideways over the flange as the end of the run slides sideways, rising
//! `tan δ` for each unit across, so it clears a flange `h` high once it has slid `h / tan δ` past the point of contact.
//! Below the limit the tension draws it back down the flange the same way. The climb is therefore measured in the
//! run end's own sideways slide, and a brief sideways knock that slides the end less than the flange's reach puts the
//! link back; a sustained one takes it over. Over the top, the track is off: the sprocket no longer drives it, and it
//! stays off until someone puts it back (`tracks.md` §6.1).

use kn_units::{Meters, MetersPerSecond, Newtons, Radians, Seconds};

/// A wheel's flange as the link sees it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Guide {
    /// The flange's angle `δ` to the horizontal.
    pub angle: Radians,
    /// Its height `h` over the tread.
    pub height: Meters,
    /// The friction `μ` between the link and the flange.
    pub friction: f64,
}

impl Guide {
    /// How far the link slides across before it clears the flange: `h / tan δ`.
    #[must_use]
    pub fn reach(&self) -> Meters {
        let t = libm::tan(self.angle.value());
        if t.is_nan() || t <= 0.0 { Meters::new(0.0) } else { self.height / t }
    }
}

/// One end's climb.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Climb {
    /// On the wheel, slid `0` up to the flange's reach across it.
    On(Meters),
    /// Off the wheel.
    #[default]
    Off,
}

impl Climb {
    /// A track seated on its wheel.
    #[must_use]
    pub fn seated() -> Self {
        Climb::On(Meters::new(0.0))
    }

    /// Whether the track is off.
    #[must_use]
    pub fn derailed(self) -> bool {
        self == Climb::Off
    }

    /// One step `h`: the end carries sideways load `load` and slides across the wheel at `slide`; it is held on up to
    /// `held` (Nadal's limit at its present tension).
    #[must_use]
    pub fn step(self, guide: &Guide, (load, held): (Newtons, Newtons), slide: MetersPerSecond, h: Seconds) -> Self {
        let Climb::On(up) = self else { return Climb::Off };
        let moved = slide.value().abs() * h.value().max(0.0);
        let next = if load.value().abs() > held.value() { up.value() + moved } else { (up.value() - moved).max(0.0) };
        if next >= guide.reach().value() { Climb::Off } else { Climb::On(Meters::new(next)) }
    }
}
