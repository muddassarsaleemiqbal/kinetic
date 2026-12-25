//! The seat belt on a seated occupant (`person-motion-interaction.md` §3.1, steps 4 and 6; UN ECE R16; PER-06 (b)).
//!
//! A seated person is one rigid body with the occupant's mass (§3.1, step 6: the reduced seated body), resting on the
//! seat and backrest by contact. Buckled, the belt is two one-sided webbing rows from the occupant to the cab's
//! anchors, a lap belt across the pelvis and a diagonal across the torso, each along the cab's forward axis: they pull
//! the occupant back, never push, with the webbing's stretch (about 10 % of its length at the load limiter's force,
//! the middle of §3.1's 8–12 %) and no more than the load limiter's force (4 kN, the middle of §3.1's 2–6 kN). What
//! runs out at that force stays out: a limiter is a bar that twists, and gives nothing back as they come away.
//!
//! **The reel.** Since §1322 the webbing runs off a retractor, as it does in a real belt. Unlocked it pays out as the
//! occupant leans forward and winds back in behind them, so the belt holds nothing; it locks when the vehicle slows at
//! 0.45 g or more, or when the webbing itself is snatched out at 2 g, which are UN ECE R16's own marks, and no more than
//! the 25 mm the regulation allows pays out after that. A pyrotechnic pretensioner, where one is wired to the airbag
//! module, pulls 100 mm of webbing in within 12 ms at 2.5 kN, which takes the slack out before the load limiter is
//! reached: the stroke, the time and the force are the middles of what the published tear-down and sled-test figures give
//! for belt pretensioners.

use kn_math::{DVec3, det};
use kn_physics::{BodyId, ExternalKind, ExternalRowId, RowSide, World};
use kn_units::{Meters, Newtons, Seconds};

use crate::rig::SpawnError;

/// The load limiter's force, each webbing: the middle of §3.1's 2–6 kN.
pub const LIMITER: Newtons = Newtons::new(4_000.0);
/// The webbing's stretch at the limiter's force, of its length: the middle of §3.1's 8–12 %.
pub const STRETCH: f64 = 0.10;
/// The webbing's free length from anchor to occupant, each (estimate, `docs/decisions.md` §421).
pub const WEBBING: Meters = Meters::new(1.2);
/// The webbing's damping, N·s/m (estimate, §421).
const DAMPING: f64 = 1.0e3;
/// The vehicle's own slowing that locks the reel, m/s² (UN ECE R16's 0.45 g).
pub const LOCKS: f64 = 0.45 * 9.80665;
/// The webbing's own pull-out acceleration that locks it, m/s² (the same regulation's 2.0 g).
pub const SNATCHED: f64 = 2.0 * 9.80665;
/// The webbing that may still pay out once it has locked, m (the same regulation).
pub const SLIP: Meters = Meters::new(0.025);
/// The slack a comfort reel leaves at the chest, m, and how fast it winds in, m/s: estimates.
const COMFORT: f64 = 0.01;
const WINDS: f64 = 0.2;
/// A pretensioner's stroke, m.
pub const PULLS: Meters = Meters::new(0.1);
/// How long it takes to pull it, s.
pub const FIRES: f64 = 0.012;
/// What it pulls with, N.
pub const PRETENSION: Newtons = Newtons::new(2_500.0);

/// A buckled belt: the lap row and the diagonal's.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Belt {
    /// The lap belt's and the diagonal's rows.
    pub rows: [ExternalRowId; 2],
    /// Whether the reel has locked.
    pub locked: bool,
    /// The webbing that has paid out since it locked, m.
    pub slipped: f64,
    /// The webbing the pretensioner has pulled in, m.
    pub pulled: f64,
    /// Whether the pretensioner has fired.
    pub fired: bool,
    /// The rate each row ran at last step, m/s, to see the webbing snatched.
    rates: [f64; 2],
}

/// Buckles `occupant` into `cab`: webbing rows through the world points `lap` and `chest` on the occupant, pulling
/// it back along `forward` (the cab's forward axis, world) against the cab.
///
/// # Errors
///
/// A body the world does not have.
pub fn buckle(
    world: &mut World,
    occupant: BodyId,
    cab: BodyId,
    (lap, chest): (DVec3, DVec3),
    forward: DVec3,
) -> Result<Belt, SpawnError> {
    pass(world, cab, [(occupant, lap), (occupant, chest)], forward, [0.0; 2])
}

/// Passes a belt round whoever sits in `cab`: the lap belt's body and point on it and the diagonal's, `forward` as
/// [`buckle`]'s, each webbing already drawn out by `drawn` m.
///
/// # Errors
///
/// A body the world does not have.
pub fn pass(
    world: &mut World,
    cab: BodyId,
    across: [(BodyId, DVec3); 2],
    forward: DVec3,
    drawn: [f64; 2],
) -> Result<Belt, SpawnError> {
    let forward = forward.normalize_or(DVec3::X);
    let stiffness = LIMITER.value() / (STRETCH * WEBBING.value());
    let mut rows = Vec::with_capacity(2);
    for ((occupant, at), position) in across.into_iter().zip(drawn) {
        let sides = [
            RowSide::Body { body: occupant, force: forward, point: at, moment: DVec3::ZERO },
            RowSide::Body { body: cab, force: -forward, point: at, moment: DVec3::ZERO },
        ];
        // Pulling back only: the force within [−limiter, 0] along the forward axis.
        let kind =
            ExternalKind::Compliant { stiffness, damping: DAMPING, position, least: -LIMITER.value(), most: 0.0 };
        rows.push(world.add_external_row(&sides, kind).map_err(|_| SpawnError::Joint)?);
    }
    let rows: [ExternalRowId; 2] = rows.try_into().map_err(|_| SpawnError::Joint)?;
    Ok(Belt { rows, locked: false, slipped: 0.0, pulled: 0.0, fired: false, rates: [0.0; 2] })
}

impl Belt {
    /// How far each webbing is drawn out from where it was buckled, m.
    #[must_use]
    pub fn drawn(&self, world: &World) -> [f64; 2] {
        self.rows.map(|r| world.external_row_position(r).unwrap_or(0.0))
    }

    /// Takes it off.
    pub fn unbuckle(&self, world: &mut World) {
        for r in self.rows {
            world.remove_external_row(r);
        }
    }

    /// The same belt round other bodies (`across`, `forward` as [`pass`]'s), its webbing, its reel and its pretensioner as
    /// they are.
    ///
    /// # Errors
    ///
    /// A body the world does not have.
    pub fn over(
        self,
        world: &mut World,
        cab: BodyId,
        across: [(BodyId, DVec3); 2],
        forward: DVec3,
    ) -> Result<Self, SpawnError> {
        let Self { rows, .. } = pass(world, cab, across, forward, self.drawn(world))?;
        self.unbuckle(world);
        Ok(Self { rows, ..self })
    }

    /// The webbing's forces, lap then diagonal, N (negative pulling back).
    #[must_use]
    pub fn forces(&self, world: &World) -> [f64; 2] {
        self.rows.map(|r| world.external_row_force(r).unwrap_or(0.0))
    }

    /// How much slack each webbing has now, m: nothing once it is tight.
    #[must_use]
    pub fn slack(&self, world: &World) -> [f64; 2] {
        self.rows.map(|r| det::max(-world.external_row_position(r).unwrap_or(0.0), 0.0))
    }

    /// Fires the pretensioner, where one is wired to the airbag module. It pulls once.
    pub const fn fire(&mut self) {
        self.fired = true;
    }

    /// A step of `dt` with the vehicle slowing at `braking` m/s² (positive braking), called before the world's own
    /// step, so that a free reel has paid out before the solve rather than after it: the reel pays out or winds in
    /// while it is free, locks at the regulation's marks, lets the 25 mm it allows pay out after that, and pulls the
    /// pretensioner's stroke in once it has fired.
    pub fn step(&mut self, world: &mut World, braking: f64, dt: Seconds) {
        let h = det::max(dt.value(), 0.0);
        let stiffness = LIMITER.value() / (STRETCH * WEBBING.value());
        let snatched = self.rows.iter().zip(self.rates).any(|(row, was)| {
            let rate = world.external_row_rate(*row).unwrap_or(0.0);
            h > 0.0 && (rate - was) / h >= SNATCHED
        });
        self.locked |= braking >= LOCKS || snatched || self.fired;
        self.rates = self.rows.map(|row| world.external_row_rate(row).unwrap_or(0.0));
        let pulling = self.fired && self.pulled < PULLS.value();
        let stroke = if pulling { det::min(PULLS.value() / FIRES * h, PULLS.value() - self.pulled) } else { 0.0 };
        let mut pulled = self.pulled;
        let mut slipped = self.slipped;
        for row in self.rows {
            let Some(at) = world.external_row_position(row) else { continue };
            // Past the limiter's force its bar turns and lets the rest out for good: they come back on what the webbing
            // itself had stretched, not on all that was let out.
            let at = det::min(at, STRETCH * WEBBING.value());
            let mut position = at;
            // Webbing with slack in it neither pulls nor damps: the damper is the tight belt's own.
            let mut damping = if at > 0.0 { DAMPING } else { 0.0 };
            if pulling && world.compliant_row_force_now(row).unwrap_or(0.0) > -PRETENSION.value() {
                // The pawl is in and the stroke takes webbing off the reel, slack first.
                position += stroke;
                pulled = self.pulled + stroke;
            } else if self.locked {
                // Locked, the regulation allows 25 mm more to pay out and no more.
                let lets = det::min(det::max(at, 0.0), det::max(SLIP.value() - self.slipped, 0.0));
                position = at - lets;
                slipped = det::max(slipped, self.slipped + lets);
            } else {
                // Free: it pays out as they lean into it and winds in behind them, leaving its own comfort slack.
                position = if at > -COMFORT { -COMFORT } else { det::min(-COMFORT, at + WINDS * h) };
                damping = 0.0;
            }
            let kind = ExternalKind::Compliant { stiffness, damping, position, least: -LIMITER.value(), most: 0.0 };
            let _ = world.set_external_row(row, kind);
        }
        self.pulled = det::min(pulled, PULLS.value());
        self.slipped = slipped;
    }
}
