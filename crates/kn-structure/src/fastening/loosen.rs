//! A nut that works loose (`damage-wear-structure.md` §4.1 item 4).
//!
//! **Why it turns.** A thread is a slope, and the bolt's pull is always trying to slide the nut down it with the torque
//! `F P / 2π`; friction holds it several times over. Friction points against the slip, though, and once the joint slips
//! sideways under the nut it is spent on that slip and has little left against the turning: the nut creeps back a little
//! with every stroke (Junker, *New criteria for self-loosening of fasteners under vibration*, SAE 690055, 1969). A joint
//! that never slips never lets its nut go, whatever shakes it, which is why the cure is preload.
//!
//! **The law.** Slipping `s` sideways turns the nut back by `θ = k s / r_km`, `r_km` its friction radius. `k` is fitted:
//! an M10 at 25 kN on 30 mm of steel loses its preload in some hundreds of strokes of ±0.3 mm on Junker's machine (DIN
//! 65151; the published curves run from about 200 to 1,000), which is `k ≈ 0.005`. Each turn of the nut lets the bolt
//! shorten by the pitch, so the preload falls by `P θ / (2π δ)`, `δ` the bolt's and the plates' give together (VDI 2230's
//! `δ_S + δ_P`), and is gone after some tens of degrees. A nut with nothing left to clamp rattles on, ten times as readily
//! (an estimate), until it has walked off its thread.
//!
//! **What holds it.** A locking nut resists turning by its own torque whatever it clamps, so it stops where the thread's
//! `F P / 2π` has fallen to that: it keeps part of its preload and never comes off. A split pin or a cured thread locker
//! holds for good.
//!
//! **Turned by a wrench** ([`Nut::turn`]) it gains or loses preload by the same `P θ / (2π δ)`. Past nine tenths of nine tenths of its
//! strength (VDI 2230's use of the yield while it is still twisted) the bolt draws out and clamps no harder, and after a
//! twelfth of its length it parts (EN ISO 898-1 asks 9 % of a class 10.9 bolt).
//!
//! **Galled.** Stainless steel, aluminium and titanium have a hard skin over a soft metal. Pressed hard enough and slid, the skins tear and the two
//! metals weld at their high spots, tear out and pile up in front of themselves (ASTM G98's galling stress: some 50 MPa for two stainless
//! steels of one kind, over 100 for two different ones). A nut run on dry then takes more and more torque that clamps nothing, will come neither on
//! nor off, and at last its bolt twists off under the wrench. Grease or a paste keeps the skins apart ([`Nut::that_galls`]).

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{Meters, NewtonMeters, Newtons, NewtonsPerMeter, Pascals, Radians};

use super::Bolt;

/// The nut's turn over the slip's, `k`, while it clamps, and once it does not.
const CREEP: f64 = 0.005;
const RATTLE: f64 = 0.05;
/// The share of its strength at which it draws while it is being tightened, and the share of its stretching length, taken as three
/// of its diameters, by which it draws before it parts (estimates).
const DRAWS: f64 = 0.81;
const PARTS: f64 = 0.25;

/// How far a galling thread slides over one and a half times what it galls at before it is as good as welded, m; how far it slides with nothing on
/// it, dragging what has torn out along, for that to pile up 2.7 times as high, m (**estimates**, for a dry stainless nut that will not come off
/// again by its second or third time on); and what share of the bolt's own twist strength it then holds with.
const GALLS: f64 = 0.004;
const PILES: f64 = 0.010;
const WELDED: f64 = 1.3;
/// The depth of thread that bears, as a share of its pitch (ISO 68-1).
const BEARS: f64 = 0.541;

/// A nut on its bolt: how it was tightened and how far it has turned back since.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Nut {
    /// The bolt it is on.
    pub bolt: Bolt,
    /// The preload it was tightened to.
    pub tightened: Newtons,
    /// The bolt's and the plates' stiffness in series, `1 / (δ_S + δ_P)`.
    pub stiffness: NewtonsPerMeter,
    /// The length of thread it holds by.
    pub engaged: Meters,
    /// The torque its own lock resists turning with: none on a plain nut, without end under a split pin.
    pub locked: NewtonMeters,
    /// How far it has turned back.
    turned: f64,
    /// How far its bolt has been drawn out for good, m.
    #[serde(default)]
    drawn: f64,
    /// The pressure between its threads past which they gall as they slide: none for greased ones, or for plated steel. Two of one
    /// stainless steel, run dry, take some 50 MPa.
    #[serde(default)]
    pub galls: Option<Pascals>,
    /// How far its threads have galled together, 0 free to 1 welded.
    #[serde(default)]
    seized: f64,
}

impl Nut {
    /// A plain nut on `bolt`, tightened with `torque`, on a joint of `stiffness`, with `engaged` of thread in it.
    #[must_use]
    pub fn tightened(bolt: Bolt, torque: NewtonMeters, stiffness: NewtonsPerMeter, engaged: Meters) -> Self {
        let unit = bolt.torque(Newtons::new(1.0)).value();
        let tightened = Newtons::new(if unit > 0.0 { torque.value().max(0.0) / unit } else { 0.0 });
        Self {
            bolt,
            tightened,
            stiffness,
            engaged,
            locked: NewtonMeters::new(0.0),
            turned: 0.0,
            drawn: 0.0,
            galls: None,
            seized: 0.0,
        }
    }

    /// The same nut with a lock that resists turning by `torque`.
    #[must_use]
    pub const fn with_lock(mut self, torque: NewtonMeters) -> Self {
        self.locked = torque;
        self
    }

    /// The same nut with threads that gall past `pressure`.
    #[must_use]
    pub const fn that_galls(mut self, pressure: Pascals) -> Self {
        self.galls = Some(pressure);
        self
    }

    /// How far its threads have galled together, 0 free to 1 welded.
    #[must_use]
    pub const fn seized(&self) -> f64 {
        self.seized
    }

    /// The pressure between its threads: its pull over the flanks that bear, `π d₂ H₁ m / P`.
    #[must_use]
    pub fn bears(&self) -> Pascals {
        let flanks = PI * self.bolt.pitch_diameter.value() * BEARS * self.engaged.value();
        Pascals::new(if flanks > 0.0 { self.preload().value() / flanks } else { 0.0 })
    }

    /// The torque that twists its bolt off: the whole of its core at its shear strength, `τ π d³ / 12`.
    #[must_use]
    pub fn twists_off(&self) -> NewtonMeters {
        let d = det::sqrt(4.0 * self.bolt.stress_area.value() / PI);
        NewtonMeters::new(self.bolt.ultimate.value() / det::sqrt(3.0) * PI * d * d * d / 12.0)
    }

    /// Twists its bolt off, as a wrench does that is given more than [`Nut::twists_off`].
    pub fn snap(&mut self) {
        self.drawn = 1.0;
        (self.tightened, self.turned) = (Newtons::ZERO, 0.0);
    }

    /// How far it has turned back since it was tightened.
    #[must_use]
    pub const fn turned(&self) -> Radians {
        Radians::new(self.turned)
    }

    /// The torque that turns it on, or undoes it: friction both ways, the thread's slope against the hand one way and with it the other,
    /// and its lock's own.
    #[must_use]
    pub fn resists(&self, tightening: bool) -> NewtonMeters {
        let pull = self.preload();
        let on = self.bolt.torque(pull).value();
        let slope = pull.value() * self.bolt.pitch.value() / PI;
        let welded = WELDED * self.seized * self.twists_off().value();
        NewtonMeters::new(self.locked.value() + welded + if tightening { on } else { (on - slope).max(0.0) })
    }

    /// How fast the torque that turns it on rises with its turn, N·m/rad.
    #[must_use]
    pub fn stiffens(&self) -> f64 {
        if self.gap() > Meters::ZERO || self.preload() >= self.draws() {
            return 0.0;
        }
        self.bolt.torque(Newtons::new(self.stiffness.value() * self.bolt.pitch.value() / (2.0 * PI))).value()
    }

    /// The pull at which its bolt draws out as it is tightened.
    #[must_use]
    pub fn draws(&self) -> Newtons {
        Newtons::new(DRAWS * self.bolt.ultimate.value() * self.bolt.stress_area.value())
    }

    /// Whether its bolt has been drawn until it parted.
    #[must_use]
    pub fn parted(&self) -> bool {
        self.drawn > PARTS * self.bolt.pitch_diameter.value()
    }

    /// Turns it on by `by`, or back below nothing.
    pub fn turn(&mut self, by: Radians) {
        let by = by.value();
        if !by.is_finite() || self.off() || self.parted() {
            return;
        }
        if let Some(galls) = self.galls {
            let over = self.bears().value() / galls.value().max(1.0) - 1.0;
            let slides = 0.5 * self.bolt.pitch_diameter.value() * by.abs();
            self.seized = (self.seized * (1.0 + slides / PILES) + 2.0 * over.max(0.0) * slides / GALLS).min(1.0);
        }
        self.turned -= by;
        let over = self.preload().value() - self.draws().value();
        if by > 0.0 && over > 0.0 {
            // It draws by what it would have stretched past there: its pull stays, and what it was tightened to is that.
            self.drawn += self.stretch(over);
            self.tightened = self.draws();
            self.turned = 0.0;
            if self.parted() {
                self.tightened = Newtons::ZERO;
            }
        }
    }

    /// How far it has come back along its thread.
    fn back(&self) -> f64 {
        self.bolt.pitch.value() * self.turned / (2.0 * PI)
    }

    /// How far a pull stretches the bolt and squeezes the plates.
    fn stretch(&self, pull: f64) -> f64 {
        let k = self.stiffness.value();
        if k > 0.0 { pull / k } else { 0.0 }
    }

    /// What it clamps with now.
    #[must_use]
    pub fn preload(&self) -> Newtons {
        Newtons::new((self.tightened.value() - self.back() * self.stiffness.value()).max(0.0))
    }

    /// The gap it has left between itself and what it clamped.
    #[must_use]
    pub fn gap(&self) -> Meters {
        Meters::new((self.back() - self.stretch(self.tightened.value())).max(0.0))
    }

    /// Whether it has walked off its thread.
    #[must_use]
    pub fn off(&self) -> bool {
        self.gap() >= self.engaged
    }

    /// Lets the joint under it slip `slip` sideways, back and forth added up. Its own lock stops it where the thread's
    /// pull no longer beats it.
    pub fn slip(&mut self, slip: Meters) {
        let (s, r) = (slip.value().max(0.0), self.bolt.head_radius.value());
        if !s.is_finite() || r <= 0.0 || self.off() {
            return;
        }
        let lead = self.bolt.pitch.value() / (2.0 * PI);
        let pull = self.preload().value();
        let held = self.locked.value();
        if held > 0.0 && pull * lead <= held {
            return;
        }
        // Where it stops: at the preload its lock holds, or a plain one's end of clamping, from where it only rattles.
        let least = if held > 0.0 { held / lead } else { 0.0 };
        let clamped = (self.stretch((self.tightened.value() - least).max(0.0)) / lead - self.turned).max(0.0);
        let creep = CREEP * s / r;
        self.turned += if creep <= clamped || held > 0.0 {
            creep.min(clamped)
        } else {
            clamped + (creep - clamped) * RATTLE / CREEP
        };
    }
}
