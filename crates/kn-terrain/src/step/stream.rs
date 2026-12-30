//! Streaming (`terrain.md` §2.5): the regions far from every machine are put away as their deltas, the ones a machine
//! comes near are brought back before it gets there, and a region brought back first runs the weather ticks it
//! missed, so where the ground is kept never changes what it does.
//!
//! The rings are whole 1,024 m regions, the unit a delta is saved in: a region is brought back once a machine is
//! within [`BRING`] of it and put away once every machine is beyond [`STOW`], the gap between them keeping a machine
//! on a region's edge from bringing it back and putting it away over and over. A region is brought back in the call
//! that finds it near, before the step that could reach it, so no step ever waits for it or reads the macro ground in
//! its place; the decision depends only on where the machines are, never on how long a load takes.
//!
//! A region that has been away for long has missed much weather, and ten regions can come near in the same step. A machine takes some
//! ten seconds to reach what is brought back, so a working site brings back and puts away one region a step ([`Terrain::stream_on`]) and
//! runs what each missed over the next five seconds; what a machine or a change comes to sooner is brought up at once (`docs/decisions.md` §1275).

use kn_terrain_world::{PatchKey, REGION_PATCHES, RegionKey, SaveError};
use kn_units::Meters;

use super::run::{Commit, Spell, Terrain, turn_of};
use crate::weather::weather_over;

/// How near a machine brings a region back: 512 m, the design's prefetch ring (§2.5), past 12 s at 40 m/s.
pub const BRING: Meters = Meters::new(512.0);

/// How far every machine must be for a region to be put away.
pub const STOW: Meters = Meters::new(768.0);

/// How near a machine has everything back and up to date at once: 256 m, 6 s at 40 m/s.
const AT_ONCE: Meters = Meters::new(256.0);

/// The steps a region's missed weather is spread over: five seconds'.
const STEPS: usize = 1_200;
const STEPS_A_SECOND: usize = 240;

/// A region brought back that still misses weather.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Behind {
    /// The region.
    region: RegionKey,
    /// Its patches as it came back, in order: one made since has missed none.
    keys: Vec<PatchKey>,
    /// The weather ticks it has had, as [`Terrain::ticks`] counts them.
    next: u64,
    /// How many patches' ticks it runs a step.
    pace: usize,
}

/// What one streaming call did.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Streamed {
    /// Regions brought back.
    pub brought: usize,
    /// Regions put away.
    pub stowed: usize,
}

impl Terrain {
    /// Keeps the ground near the machines at `near` (east, south) made, and puts the rest away.
    ///
    /// # Errors
    /// Where a region's delta cannot be written or read; the regions done before it stay done.
    pub fn stream(&mut self, near: &[(Meters, Meters)]) -> Result<Streamed, SaveError> {
        let mut done = Streamed::default();
        for region in self.world.stowed_regions() {
            if within(region, near, BRING.value()) && self.bring(region)? {
                done.brought += 1;
            }
        }
        for region in self.world.regions() {
            if !within(region, near, STOW.value()) && self.put_away(region)? {
                done.stowed += 1;
            }
        }
        self.forget();
        Ok(done)
    }

    /// [`Self::stream`] for a site at work, called every step: one region a call is brought back, and one put away, and the weather the
    /// one missed is run over the steps to come. What a machine is within 256 m of is brought back and up to date at once.
    ///
    /// # Errors
    /// As [`Self::stream`].
    pub fn stream_on(&mut self, near: &[(Meters, Meters)]) -> Result<Streamed, SaveError> {
        let mut done = Streamed::default();
        for region in self.world.stowed_regions() {
            if within(region, near, AT_ONCE.value()) {
                done.brought += usize::from(self.bring(region)?);
            } else if done.brought == 0
                && within(region, near, BRING.value())
                && let Some(since) = self.world.unstow(region)?
            {
                done.brought += 1;
                let keys = self.patches_of(region);
                let missed = self.missed(since);
                // Each second's turns take every patch once, and the seconds that go by while it catches up are owed too.
                let owed: usize = missed.iter().map(|&(.., turn)| due(&keys, turn).count()).sum();
                let owed = owed + STEPS / STEPS_A_SECOND * keys.len();
                self.behind.push(Behind { region, keys, next: since, pace: owed.div_ceil(STEPS).max(1) });
            }
        }
        self.catch_up_where(|b| within(b.region, near, AT_ONCE.value()));
        for region in self.world.regions() {
            if !within(region, near, STOW.value()) && self.put_away(region)? {
                done.stowed += 1;
                break;
            }
        }
        self.forget();
        Ok(done)
    }

    /// Puts `region` away; false where it cannot go or was away.
    fn put_away(&mut self, region: RegionKey) -> Result<bool, SaveError> {
        self.catch_up_where(|b| b.region == region);
        self.world.stow(region, self.ticks)
    }

    /// The patches made in `region`, in order.
    fn patches_of(&self, region: RegionKey) -> Vec<PatchKey> {
        self.world.patch_keys().into_iter().filter(|k| RegionKey::of_patch(*k) == region).collect()
    }

    /// The weather since the tick `since`, oldest first.
    fn missed(&self, since: u64) -> &[Spell] {
        let first = self.ticks - u64::try_from(self.history.len()).unwrap_or(0);
        let skip = usize::try_from(since.saturating_sub(first)).unwrap_or(usize::MAX);
        self.history.get(skip..).unwrap_or(&[])
    }

    /// Whether the patch `key` still misses weather.
    pub(super) fn is_behind(&self, key: PatchKey) -> bool {
        self.behind.iter().any(|b| b.keys.binary_search(&key).is_ok())
    }

    /// Runs a step's share of what each region behind has missed.
    pub(super) fn catch_on(&mut self) {
        let mut behind = core::mem::take(&mut self.behind);
        behind.retain_mut(|b| {
            let mut run = 0;
            while run < b.pace && b.next < self.ticks {
                let Some(&spell) = self.missed(b.next).first() else { break };
                b.next += 1;
                run += self.rain_on(&b.keys, spell);
            }
            let there = b.next >= self.ticks || run < b.pace;
            if there {
                self.world.bake_each(&b.keys);
            }
            !there
        });
        self.behind = behind;
    }

    /// Runs all that the regions behind that `which` picks have missed.
    fn catch_up_where(&mut self, which: impl Fn(&Behind) -> bool) {
        if self.behind.is_empty() {
            return;
        }
        let (now, later): (Vec<Behind>, Vec<Behind>) = core::mem::take(&mut self.behind).into_iter().partition(which);
        self.behind = later;
        for b in now {
            self.catch_up(&b.keys, b.next);
        }
    }

    /// Runs all that every region behind has missed: before something that is done to all the ground.
    pub(super) fn come_abreast(&mut self) {
        self.catch_up_where(|_| true);
    }

    /// Runs all that `key`'s region has missed, before the ground there is changed.
    pub(super) fn reach(&mut self, key: PatchKey) {
        self.catch_up_where(|b| b.region == RegionKey::of_patch(key));
    }

    /// Brings up to date what the step's `commits`, or soil on the move, come to.
    pub(super) fn meet(&mut self, told: &[Vec<Commit>]) {
        if self.behind.is_empty() {
            return;
        }
        let met: Vec<bool> = self
            .behind
            .iter()
            .map(|b| self.world.stirs(b.region) || told.iter().flatten().any(|c| b.region.touches(c.edit.cell())))
            .collect();
        let regions: Vec<RegionKey> =
            self.behind.iter().zip(met).filter_map(|(b, met)| met.then_some(b.region)).collect();
        self.catch_up_where(|b| regions.contains(&b.region));
    }

    /// Brings `region` back and runs the weather ticks it missed; false where it was not away.
    fn bring(&mut self, region: RegionKey) -> Result<bool, SaveError> {
        let Some(since) = self.world.unstow(region)? else { return Ok(false) };
        self.catch_up(&self.patches_of(region), since);
        Ok(true)
    }

    /// Runs on the patches `keys`, in order, the weather ticks from `since` to now.
    fn catch_up(&mut self, keys: &[PatchKey], since: u64) {
        for spell in self.missed(since).to_vec() {
            self.rain_on(keys, spell);
        }
        self.world.bake_each(keys);
    }

    /// Runs a tick of weather on those of the patches `keys` whose turn it was: how many they were.
    fn rain_on(&mut self, keys: &[PatchKey], (weather, dt, turn): Spell) -> usize {
        let due: Vec<PatchKey> = due(keys, turn).collect();
        if due.is_empty() {
            return 0;
        }
        // A region catching up on missed weather marks nothing still: its patches were stirred when it came back.
        let slumped = weather_over(&mut self.world, &weather, dt, &due, &mut Vec::new());
        self.slump(&slumped);
        due.len()
    }

    /// Runs the missed weather on every region a change brought back during the step.
    pub(super) fn catch_up_strays(&mut self) {
        for (region, since) in self.world.take_strays() {
            self.catch_up(&self.patches_of(region), since);
        }
    }

    /// Counts a weather tick, keeping its weather while a region away has missed it.
    pub(super) fn remember(&mut self, spell: Spell) {
        self.ticks += 1;
        self.history.push(spell);
        self.forget();
    }

    /// Forgets the weather that no region still misses.
    pub(super) fn forget(&mut self) {
        let away = self.world.stowed_regions();
        let away = away.iter().filter_map(|&r| self.world.stowed_since(r));
        let Some(oldest) = away.chain(self.behind.iter().map(|b| b.next)).min() else {
            self.history.clear();
            return;
        };
        let first = self.ticks - u64::try_from(self.history.len()).unwrap_or(0);
        let drop = usize::try_from(oldest.saturating_sub(first)).unwrap_or(0).min(self.history.len());
        let _ = self.history.drain(..drop);
    }
}

/// Those of the patches `keys` that take weather in `turn`, every one in a wait's.
fn due(keys: &[PatchKey], turn: Option<u64>) -> impl Iterator<Item = PatchKey> {
    keys.iter().copied().filter(move |&key| turn.is_none_or(|t| turn_of(key) == t))
}

/// Whether `region` lies within `reach` metres of any point of `near`.
fn within(region: RegionKey, near: &[(Meters, Meters)], reach: f64) -> bool {
    // A patch is 4 m across.
    let side = 4.0 * whole(REGION_PATCHES);
    let (x0, z0) = (whole(region.x) * side, whole(region.z) * side);
    near.iter().any(|(x, z)| {
        let dx = (x0 - x.value()).max(x.value() - (x0 + side)).max(0.0);
        let dz = (z0 - z.value()).max(z.value() - (z0 + side)).max(0.0);
        dx * dx + dz * dz <= reach * reach
    })
}

/// A region or patch count as a float: exact below 2³¹, which every count here is.
fn whole(n: i64) -> f64 {
    f64::from(i32::try_from(n).unwrap_or(if n < 0 { i32::MIN } else { i32::MAX }))
}
