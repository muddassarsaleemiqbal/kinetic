//! The lorry's wheel nut that the site's wrench works on, and the rust in its threads ([`RustedBolt`]).

use kn_corrosion::{Class, Finish, Metal, Segment, Surface};
use kn_couple_damage::{RustedBolt, Undoing};
use kn_structure::{Bolt, Nut};
use kn_units::{Meters, NewtonMeters, NewtonsPerMeter, Pascals, Seconds, SquareMeters};

/// What it is done up to at first, N·m.
const DONE: f64 = 300.0;
/// Its thread in the nut, m.
const ENGAGED: f64 = 24e-3;
/// Ten years on salted roads, s.
const YEARS: f64 = 10.0 * 3.156e7;

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct NutReading {
    /// Its preload, kN, and the torque that turns it on and that undoes it, N·m.
    pub clamps: f64,
    /// See above.
    pub holds: [f64; 2],
    /// Whether its stud has parted.
    pub parted: bool,
    /// The share of its threads' play that rust fills, and whether oil has soaked into it.
    pub rust: f64,
    /// See above.
    pub oiled: bool,
}

/// The nut.
pub(super) struct WheelNut {
    nut: Nut,
    rusted: Option<RustedBolt>,
    snapped: bool,
}

impl WheelNut {
    /// M22 × 1.5 of class 10.9 with 90 mm of stud in it, as a lorry's ten are.
    pub(super) fn new() -> Self {
        let bolt = Bolt {
            pitch: Meters::new(1.5e-3),
            pitch_diameter: Meters::new(21.03e-3),
            stress_area: SquareMeters::new(333e-6),
            head_radius: Meters::new(14e-3),
            thread_friction: 0.12,
            head_friction: 0.12,
            ultimate: Pascals::new(1_040e6),
            shear_factor: 0.5,
        };
        let nut = Nut::tightened(bolt, NewtonMeters::new(DONE), NewtonsPerMeter::new(4e8), Meters::new(ENGAGED));
        Self { nut, rusted: None, snapped: false }
    }

    /// Ten years on salted roads as it now stands; or, where it has rusted, a new stud and nut. Says whether it is rusted now.
    pub(super) fn rust(&mut self) -> bool {
        if self.rusted.is_some() || self.parted() {
            *self = Self::new();
            return false;
        }
        let bare = Surface::new(Metal::CarbonSteel, Finish::Bare);
        let mut bolt = RustedBolt::new(self.nut.bolt, self.nut.preload(), self.nut.engaged, bare);
        let years = Seconds::new(YEARS);
        bolt.advance_calendar(years, &[Segment { duration: years, class: Class::C5 }]);
        self.rusted = Some(bolt);
        self.bind();
        true
    }

    /// Penetrating oil left to soak into it. False where there is no rust to soak.
    pub(super) fn soak(&mut self) -> bool {
        let Some(r) = &mut self.rusted else { return false };
        r.oiled = true;
        self.bind();
        true
    }

    /// Its rust's hold on its threads is the nut's own lock.
    fn bind(&mut self) {
        self.nut.locked = self.rusted.map_or(NewtonMeters::new(0.0), |r| r.bond());
    }

    /// What the wrench turns; nothing once the stud has twisted off.
    pub(super) const fn turns(&mut self) -> Option<&mut Nut> {
        if self.snapped { None } else { Some(&mut self.nut) }
    }

    /// After a blow of `torque` that undoes it: the rust lets go, or the stud does.
    pub(super) fn struck(&mut self, torque: NewtonMeters) {
        let Some(r) = &mut self.rusted else { return };
        r.preload = self.nut.preload();
        match r.undo(torque) {
            Undoing::Holds => return,
            Undoing::Turns => {}
            Undoing::Snaps => self.snapped = true,
        }
        self.rusted = None;
        self.bind();
    }

    pub(super) fn parted(&self) -> bool {
        self.snapped || self.nut.parted()
    }

    pub(super) fn reading(&self) -> NutReading {
        NutReading {
            clamps: if self.snapped { 0.0 } else { 1e-3 * self.nut.preload().value() },
            holds: [true, false].map(|on| self.nut.resists(on).value()),
            parted: self.parted(),
            rust: self.rusted.map_or(0.0, |r| r.filled()),
            oiled: self.rusted.is_some_and(|r| r.oiled),
        }
    }
}
