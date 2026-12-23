//! A track's running gear as it wears (`tracks.md` §3.1, §3.3; `kn_track::running`'s laws).

use kn_track::running::{Flank, Flat, Joint, Seal, WORN_OUT, hooked, seized_roller};
use kn_units::{Meters, Newtons};

use super::Guides;
use crate::Track;

/// The stretch the adjuster is set anew for: a thousandth of a chain's life.
const STRETCHED: f64 = 1e-3 * WORN_OUT;
/// The spells that long running is counted in.
const SPELLS: u32 = 100;

/// What of a track's running gear wears and seizes ([`Guides::wearing`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wearing {
    /// The chain's joints.
    pub joint: Joint,
    /// What keeps the grit out of them.
    pub seal: Seal,
    /// The bottom rollers' shaft and tread diameters.
    pub roller: [Meters; 2],
    /// How many there are.
    pub rollers: usize,
    /// The width of the rails on them, and of the sprocket's teeth.
    pub rails: Meters,
}

/// A track's wear.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Worn {
    gear: Wearing,
    /// The chain's length when new.
    new: Meters,
    /// How much longer it is for its length, and how much of that the adjuster has been set for.
    stretch: f64,
    set: f64,
    /// Which rollers' bearings have run dry, front first.
    seized: Vec<bool>,
    /// The flat on each, and how deep the sprocket's teeth are hollowed.
    flats: Vec<Flat>,
    hook: Meters,
}

impl Guides {
    /// The same guides on running gear that wears: its chain lengthens in its joints as it runs, and hangs slacker until
    /// grease is pumped in ([`Guides::bleed`] of less than nothing).
    #[must_use]
    pub fn wearing(mut self, gear: Wearing) -> Self {
        let (seized, flats) = (vec![false; gear.rollers], vec![Flat::default(); gear.rollers]);
        self.worn =
            Some(Worn { gear, new: self.gear.chain, stretch: 0.0, set: 0.0, seized, flats, hook: Meters::ZERO });
        self
    }

    /// How much longer its chain is than new, as a share: worn out at [`WORN_OUT`].
    #[must_use]
    pub fn stretch(&self) -> f64 {
        self.worn.as_ref().map_or(0.0, |w| w.stretch)
    }

    /// Wears its chain to `stretch` and its joints' seals to `seal`: a used machine.
    pub fn wear_to(&mut self, stretch: f64, seal: Seal) {
        if let Some(worn) = &mut self.worn {
            worn.gear.seal = seal;
            worn.stretch = stretch.max(0.0);
        }
        self.lengthen();
    }

    /// The bearing of bottom roller `roller`, front first, runs dry. False where there is no such roller.
    pub fn seize(&mut self, roller: usize) -> bool {
        let found = self.worn.as_mut().and_then(|w| w.seized.get_mut(roller));
        if let Some(seized) = found {
            *seized = true;
            return true;
        }
        false
    }

    /// Gives the running gear the length its chain has worn to.
    fn lengthen(&mut self) {
        if let Some(worn) = &mut self.worn {
            worn.set = worn.stretch;
            self.gear.chain = worn.new * (1.0 + worn.stretch);
            let _ = self.resettle();
        }
    }

    /// The chain wears in its joints, the sprocket's teeth under its bushes and the stuck rollers under their loads, as `travel` metres of it run with `track` as it now stands.
    pub(super) fn wear(&mut self, track: &Track, travel: f64) {
        let run = self.runs();
        let tension = Newtons::new(0.5 * (run.top.value() + run.ground.value()));
        let on = (tension, Meters::new(travel));
        let Some(worn) = &mut self.worn else { return };
        let (gear, joint) = (worn.gear, worn.gear.joint);
        let wheels = [self.gear.sprocket, self.gear.idler];
        worn.stretch += joint.stretch((worn.new, wheels), on, gear.seal);
        if let Some(s) = self.teeth {
            let flank = Flank { pitch: joint.pitch, bush: Meters::new(s.bush), round: s.round(), width: gear.rails };
            worn.hook += flank.cuts(on, worn.stretch, gear.seal);
        }
        let each = worn.each(track);
        for (flat, _) in worn.flats.iter_mut().zip(&worn.seized).filter(|(_, s)| **s) {
            flat.drag(each, Meters::new(travel));
        }
        if worn.stretch - worn.set > STRETCHED {
            self.lengthen();
        }
    }

    /// It runs `travel` metres more as `track` now works it, for its wear alone.
    pub fn run_on(&mut self, track: &Track, travel: Meters) {
        // In spells, since a chain worn longer cuts its teeth faster.
        for _ in 0..SPELLS {
            self.wear(track, travel.value() / f64::from(SPELLS));
        }
    }

    /// How deep its sprocket's teeth are hollowed.
    #[must_use]
    pub fn hook(&self) -> Meters {
        self.worn.as_ref().map_or(Meters::ZERO, |w| w.hook)
    }

    /// The longest flat on its rollers, and its depth.
    #[must_use]
    pub fn flat(&self) -> [Meters; 2] {
        let Some(w) = &self.worn else { return [Meters::ZERO; 2] };
        let [_, tread] = w.gear.roller;
        let sizes = w.flats.iter().map(|f| f.size(tread * 0.5, w.gear.rails));
        sizes.fold([Meters::ZERO; 2], |most, s| if s[0] > most[0] { s } else { most })
    }

    /// What `track`'s dry joints, stuck rollers and hooked teeth drag on its chain, over what Bekker's law gives a sound one: for
    /// [`Track::set_drag`].
    #[must_use]
    pub fn drag(&self, track: &Track) -> Newtons {
        let Some(worn) = &self.worn else { return Newtons::new(0.0) };
        let run = self.runs();
        let mean = Newtons::new(0.5 * (run.top.value() + run.ground.value()));
        let joint = worn.gear.joint;
        let joints = joint.drag([self.gear.sprocket, self.gear.idler], mean, worn.gear.seal);
        // A bush leaves the teeth to the run they do not pull.
        let leaves = Newtons::new(run.top.value().min(run.ground.value()));
        let [shaft, tread] = worn.gear.roller;
        let each = worn.each(track);
        let gear = joints + hooked(leaves, worn.hook, joint.pitch);
        worn.seized.iter().filter(|s| **s).fold(gear, |sum, _| sum + seized_roller(each, shaft, tread))
    }
}

impl Worn {
    /// What each roller bears of `track`'s stations' loads.
    fn each(&self, track: &Track) -> Newtons {
        let load: f64 = track.loads().iter().map(|n| n.value()).sum();
        let count = u32::try_from(self.seized.len()).map_or(1.0, f64::from);
        Newtons::new(load / count.max(1.0))
    }
}
