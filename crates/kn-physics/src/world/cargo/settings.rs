//! Cargo merging's settings, counts and kept state.

use kn_units::{MetersPerSecond, RadiansPerSecond, Seconds};

use crate::World;

/// How loose bodies merge into the machines they rest on ([`World::set_cargo`]).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cargo {
    /// Steps between looks for bodies to merge (splits are checked every step).
    pub every: u32,
    /// How long a body must sit still on its support before it merges.
    pub settle: Seconds,
    /// The fastest its centre may move against its support's motion there and count as still.
    pub slide: MetersPerSecond,
    /// The fastest it may turn against its support and count as still; its farthest point must also move within
    /// `slide`, so a bigger body is held to less.
    pub spin: RadiansPerSecond,
    /// The share of the shear its contact can hold (`μ` times its push) that a weld may carry, averaged over `react`.
    /// Past it the weld is cut.
    pub margin: f64,
    /// How long the shear's share is averaged over: a shaking bed's peaks pass, a load that grows does not.
    pub react: Seconds,
    /// The share of the shear past which a weld is cut at once, whatever the average: a blow the contact would not
    /// have held.
    pub blow: f64,
}

impl Default for Cargo {
    fn default() -> Self {
        Self {
            every: 8,
            settle: Seconds::new(0.25),
            slide: MetersPerSecond::new(0.03),
            spin: RadiansPerSecond::new(0.15),
            margin: 0.8,
            react: Seconds::new(0.02),
            blow: 1.5,
        }
    }
}

/// What cargo merging has done ([`World::cargo_counts`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CargoCounts {
    /// Bodies merged now.
    pub merged: usize,
    /// Merges made.
    pub merges: u64,
    /// Merges cut.
    pub splits: u64,
}

/// A merged body's weld: the joint, the body and what it rests on, the contact's friction and the half-width of its
/// patch, and the step it was made in (its load is read from the next step's end on).
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Weld {
    pub(crate) joint: usize,
    pub(crate) body: usize,
    pub(crate) support: usize,
    pub(crate) mu: f64,
    pub(crate) reach: f64,
    pub(crate) made: u64,
    /// The share of the shear its contact could hold that the weld carried, averaged over the last `react` or so.
    pub(crate) share: f64,
    /// The tipping and twisting impulse past what its patch could hold, as a force at the patch's edge, since the
    /// weld last held both, N s.
    pub(crate) rock: f64,
}

/// Cargo merging's state: its settings, each body's time sitting still on a support, the welds, and the counts.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct CargoState {
    pub(crate) settings: Cargo,
    pub(crate) still: Vec<f64>,
    pub(crate) welds: Vec<Weld>,
    pub(crate) since: u32,
    pub(crate) merges: u64,
    pub(crate) splits: u64,
}

impl CargoState {
    /// Fresh cargo-merging state with `settings`.
    pub(crate) fn new(settings: Cargo) -> Self {
        Self { settings, still: Vec::new(), welds: Vec::new(), since: 0, merges: 0, splits: 0 }
    }

    /// This state with `other`'s taken in, `other`'s bodies at `map` here and its joints after `joints` (`absorb.rs`).
    pub(crate) fn absorb(&mut self, other: &Self, map: &[usize], bodies: usize, joints: usize) {
        let body = |b: usize| map.get(b).copied().unwrap_or(usize::MAX);
        self.still.resize(bodies, 0.0);
        for (b, &t) in other.still.iter().enumerate() {
            let at = body(b);
            // A static body is this world's own: it keeps this world's time (none sits still on itself).
            if at < bodies || at == usize::MAX {
                continue;
            }
            if at >= self.still.len() {
                self.still.resize(at + 1, 0.0);
            }
            if let Some(slot) = self.still.get_mut(at) {
                *slot = t;
            }
        }
        self.welds.extend(other.welds.iter().map(|w| Weld {
            joint: w.joint + joints,
            body: body(w.body),
            support: body(w.support),
            ..*w
        }));
        self.merges += other.merges;
        self.splits += other.splits;
    }

    /// Forgets body `b`, gone from the world.
    pub(crate) fn forget_body(&mut self, b: usize) {
        if let Some(t) = self.still.get_mut(b) {
            *t = 0.0;
        }
        self.welds.retain(|w| w.body != b && w.support != b);
    }

    /// Forgets joint `j`, gone from the world.
    pub(crate) fn forget_joint(&mut self, j: usize) {
        self.welds.retain(|w| w.joint != j);
    }
}

impl World {
    /// Turns cargo merging on with `cargo`'s settings (`Some(Cargo::default())` is the default), or off (`None`),
    /// which cuts every weld it made.
    pub fn set_cargo(&mut self, cargo: Option<Cargo>) {
        match (cargo, self.cargo.as_mut()) {
            (Some(settings), Some(state)) => state.settings = settings,
            (Some(settings), None) => {
                self.cargo = Some(CargoState::new(settings));
            }
            (None, _) => {
                if let Some(state) = self.cargo.take() {
                    for w in state.welds {
                        self.break_joint(w.joint);
                    }
                }
            }
        }
    }

    /// What cargo merging has done; all zero while it is off.
    #[must_use]
    pub fn cargo_counts(&self) -> CargoCounts {
        self.cargo.as_ref().map_or_else(CargoCounts::default, |c| CargoCounts {
            merged: c.welds.len(),
            merges: c.merges,
            splits: c.splits,
        })
    }

    /// Cargo merging's work at a step's end, after the loads are read: every weld checked, and every `every` steps a
    /// look for bodies to merge.
    pub(crate) fn cargo_step(&mut self) {
        let Some(mut state) = self.cargo.take() else { return };
        self.cut_overloaded(&mut state);
        state.since += 1;
        if state.since >= state.settings.every.max(1) {
            let span = self.settings.step.value() * f64::from(state.since);
            state.since = 0;
            self.merge_settled(&mut state, span);
        }
        self.cargo = Some(state);
    }
}
