//! How strong couplings are, from the rules they are made to.
//!
//! A drawbar coupling is rated by its `D` value, the force between two machines whose engines and brakes work against
//! each other: `D = g T R / (T + R)` for a towing mass `T` and a towed mass `R` (UN Regulation 55, 2.11). What the
//! rules test fixes the locks' strengths here; no rule gives the force at which the steel round the lock breaks, only the
//! ±0.6 `D` it must bear two million times over (Annex 6), so [`OVER_D`] is an estimate.

use kn_units::{Kilograms, Newtons, NewtonsPerMeter};

/// Standard gravity, m/s².
const G: f64 = 9.806_65;
/// The static strength of a coupling's steel over its `D` value. An estimate: the 2-inch kingpin of a
/// fifth wheel of class G50, `D` = 150 kN (UN Regulation 55, Annex 5), shears through its 50.8 mm neck, 2,027 mm² of steel at 700 MPa in tension and 0.6 of that in
/// shear, at 851 kN, 5.7 `D`; bent by the plate's height above it, it goes at some two thirds of that.
const OVER_D: f64 = 3.5;
/// The share of its `D` a clevis's or pintle's pin lock bears in the opening direction (UN Regulation 55, Annex 6).
const PIN_LOCK: f64 = 0.25;
/// The least a grade 8 lifting hook bears over its working load limit before it breaks (EN 1677-1 and EN 1677-2).
const HOOK: f64 = 4.0;

/// What a coupling bears.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Grade {
    /// The pull toward the mouth its lock holds.
    pub lock: Newtons,
    /// The load any way its body holds: the neck, the pin, the hook's bowl.
    pub body: Newtons,
    /// The pull toward the mouth its release still works under, the lock's friction beyond a hand.
    pub release: Newtons,
    /// The working load limit of a hook, whose throat opens as it is loaded past its proof ([`crate::gear::hook_opens`]); none for a coupling that breaks
    /// before it bends.
    pub limit: Option<Newtons>,
    /// How stiff it and what it is mounted on are: what a knock on it comes to (`coupling.rs`).
    pub stiffness: NewtonsPerMeter,
}

/// The `D` value of a machine of mass `towing` drawing one of mass `towed`.
#[must_use]
pub fn d_value(towing: Kilograms, towed: Kilograms) -> Newtons {
    let (t, r) = (towing.value(), towed.value());
    Newtons::new(G * t * r / (t + r))
}

impl Grade {
    /// A coupling head on a 50 mm ball for a trailer of mass `towed` that leans `nose` on it, behind a car: the head
    /// stays on its ball under `g (C + S)` straight off it (UN Regulation 55, Annex 6: `g (C + S / 1000)` kN, `C`
    /// in tonnes and `S` in kilograms).
    #[must_use]
    pub fn ball(towing: Kilograms, towed: Kilograms, nose: Kilograms) -> Self {
        Self {
            lock: Newtons::new(G * (towed.value() + nose.value())),
            body: d_value(towing, towed) * OVER_D,
            release: Newtons::new(500.0),
            limit: None,
            // A tow bar and an A-frame, bent (an estimate: 10 kN bends the pair some 2 mm).
            stiffness: NewtonsPerMeter::new(5e6),
        }
    }

    /// A fifth wheel rated `d`: its jaws close right round the pin, as strong toward the mouth as any other way.
    #[must_use]
    pub fn fifth_wheel(d: Newtons) -> Self {
        let body = d * OVER_D;
        // Two frames bending and the plate's rubber bushes (an estimate).
        Self { lock: body, body, release: Newtons::new(5e3), limit: None, stiffness: NewtonsPerMeter::new(2e7) }
    }

    /// A clevis or pintle rated `d`, whose pin or beak keeps the drawbar's ring in.
    #[must_use]
    pub fn pintle(d: Newtons) -> Self {
        Self {
            lock: d * PIN_LOCK,
            body: d * OVER_D,
            release: Newtons::new(1e3),
            limit: None,
            stiffness: NewtonsPerMeter::new(1e7),
        }
    }

    /// A lifting hook of working load limit `wll`: its bowl bears four times it, and its spring latch only keeps a slack
    /// ring from falling out (EN 1677-2 has it hold the ring in, not the load; the twentieth here is an estimate).
    #[must_use]
    pub fn hook(wll: Kilograms) -> Self {
        let limit = Newtons::new(G * wll.value());
        // A sling's wire gives far more than the hook does (an estimate for a short one).
        Self {
            lock: limit * 0.05,
            body: limit * HOOK,
            release: limit * 0.01,
            limit: Some(limit),
            stiffness: NewtonsPerMeter::new(5e6),
        }
    }
}
