//! A full powershift (`gearbox_powershift`, `machines-drivetrain.md` §4.4): a tractor's 18F/6R box with no converter
//! (Renius, *Fundamentals of Tractor Design*, 2020, ch. 6): a forward and a reverse shuttle pack from the engine to the
//! input shaft, six group packs from it to the intermediate shaft, three range packs from that to the output, every
//! one a geared wet clutch (`docs/decisions.md` §208). Six groups in three ranges give 18 forward speeds; reverse runs
//! in the first range only, 6 reverse.
//!
//! A group step is shifted under load clutch-to-clutch, as DT-03's planetary shift is (§208): the oncoming pack's
//! capacity rises to the input torque the controller knows over the torque phase, then on to `margin` times it over
//! the inertia phase; the offgoing pack holds `margin` times the remainder until the oncoming pack's capacity reaches
//! `release` times the input torque, then lets go; once the oncoming pack locks it gets full pressure. A range or a
//! shuttle change swaps its packs at once (a synchronised range is shifted stopped or clutched, not under load).
//!
//! The shuttle pack is the machine's launch clutch, for nothing else slips between the engine and the wheels: its
//! capacity comes up over `engage` as it is taken up from neutral or from the other way, and an inching pedal holds it
//! at a share of that, so that a tractor creeps while its engine turns fast for its pumps (§1129).

use kn_units::{NewtonMeters, PascalSeconds, Pascals, Seconds};

use super::mesh::MeshLoss;
use crate::clutch::{WetClutch, WetSpec};
use crate::line::{Driveline, Motion, Part, Plan, Shaft, Solved};

/// A powershift's make.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PowershiftSpec {
    /// The shuttle's forward and reverse ratios (reverse negative).
    pub shuttle: [f64; 2],
    /// The groups' ratios, input shaft over intermediate.
    pub group: Vec<f64>,
    /// The ranges' ratios, intermediate over output.
    pub range: Vec<f64>,
    /// Every pack's make.
    pub pack: WetSpec,
    /// Every pack's full capacity on its input side.
    pub capacity: NewtonMeters,
    /// The torque phase's time.
    pub torque_phase: Seconds,
    /// The inertia phase's ramp time.
    pub inertia_phase: Seconds,
    /// The oncoming pack's capacity over the input torque in the inertia phase, and the offgoing pack's over what it
    /// must hold in the torque phase.
    pub margin: f64,
    /// The share of the input torque the oncoming pack holds when the offgoing lets go: 1 for a right overlap.
    pub release: f64,
    /// The efficiency of the gear mesh behind each of the three packs that carry (`machines-drivetrain.md` §4: 98.5 to 99.2 %).
    pub mesh: f64,
    /// How long a shuttle pack takes to its full capacity as it is taken up: 0 for at once.
    pub engage: Seconds,
}

/// A group step under way.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Step {
    from: usize,
    since: f64,
    locked: bool,
}

/// A powershift.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Powershift {
    spec: PowershiftSpec,
    shuttle: Vec<WetClutch>,
    groups: Vec<WetClutch>,
    ranges: Vec<WetClutch>,
    /// What the meshes rub away, on the shafts behind the shuttle, the groups and the ranges.
    meshes: [MeshLoss; 3],
    after: [Shaft; 3],
    gear: [usize; 3],
    step: Option<Step>,
    input_torque: f64,
    /// The most its oil can press its packs with, Pa.
    supply: f64,
    /// Whether both shuttle packs are let go.
    neutral: bool,
    /// The share of its capacity that the inching pedal leaves the shuttle pack, and the share it has now.
    inching: f64,
    taken: f64,
}

impl Powershift {
    /// A box from `engine` through `input` and `middle` to `output`, in forward, first group, first range.
    pub fn new(line: &mut Driveline, [engine, input, middle, output]: [Shaft; 4], spec: PowershiftSpec) -> Self {
        let make = |line: &mut Driveline, a: Shaft, b: Shaft, ratios: &[f64]| -> Vec<WetClutch> {
            ratios.iter().map(|&i| WetClutch::geared(line, a, Some((b, i)), spec.pack)).collect()
        };
        let shuttle = make(line, engine, input, &spec.shuttle);
        let groups = make(line, input, middle, &spec.group);
        let ranges = make(line, middle, output, &spec.range);
        let meshes = [input, middle, output].map(|s| MeshLoss::new(line, s, spec.mesh));
        let after = [input, middle, output];
        Self {
            spec,
            shuttle,
            groups,
            ranges,
            meshes,
            after,
            gear: [0, 0, 0],
            step: None,
            input_torque: 0.0,
            supply: f64::MAX,
            neutral: false,
            inching: 1.0,
            taken: 1.0,
        }
    }

    /// The oil its packs live on: the most pressure it can give them and its viscosity now. Without this they get what they
    /// ask for in the oil of their make.
    pub fn set_oil(&mut self, supply: Pascals, viscosity: PascalSeconds) {
        self.supply = supply.value().max(0.0);
        for p in self.shuttle.iter_mut().chain(&mut self.groups).chain(&mut self.ranges) {
            p.set_oil(viscosity);
        }
    }

    /// The engine's torque as the controller knows it.
    pub fn set_input_torque(&mut self, torque: NewtonMeters) {
        self.input_torque = torque.value().abs();
    }

    /// Steps to group `group` under load.
    pub fn shift_group(&mut self, group: usize) {
        if group < self.groups.len() && group != self.gear[1] {
            self.step = Some(Step { from: self.gear[1], since: 0.0, locked: false });
            self.gear[1] = group;
        }
    }

    /// Changes range at once; reverse holds the first range.
    pub fn set_range(&mut self, range: usize) {
        if range < self.ranges.len() && (self.gear[0] == 0 || range == 0) {
            self.gear[2] = range;
        }
    }

    /// Forward (`false`) or reverse (`true`); reverse drops to the first range.
    pub fn set_reverse(&mut self, reverse: bool) {
        if self.gear[0] != usize::from(reverse) {
            self.taken = 0.0;
        }
        self.gear[0] = usize::from(reverse);
        if reverse {
            self.gear[2] = 0;
        }
    }

    /// Lets go both shuttle packs (`true`), so that nothing drives the output however fast its engine turns, or takes the one of its way up again.
    pub const fn set_neutral(&mut self, neutral: bool) {
        self.neutral = neutral;
    }

    /// Leaves the shuttle pack this share of its capacity, 0 to 1: an inching pedal pressed all the way, or let up.
    pub const fn set_inching(&mut self, share: f64) {
        if share.is_finite() {
            self.inching = share.clamp(0.0, 1.0);
        }
    }

    /// The share of its capacity that the shuttle pack has now.
    #[must_use]
    pub const fn taken(&self) -> f64 {
        self.taken
    }

    /// The shuttle, group and range engaged (the group being shifted to, during a step).
    #[must_use]
    pub const fn gear(&self) -> [usize; 3] {
        self.gear
    }

    /// The overall ratio, engine over output.
    #[must_use]
    pub fn ratio(&self) -> f64 {
        let [s, g, r] = self.gear;
        let at = |v: &[f64], k: usize| v.get(k).copied().unwrap_or(0.0);
        at(&self.spec.shuttle, s) * at(&self.spec.group, g) * at(&self.spec.range, r)
    }

    /// Whether a group step is under way.
    #[must_use]
    pub const fn shifting(&self) -> bool {
        self.step.is_some()
    }

    /// The torque the engaged range pack put on the output over the last step.
    #[must_use]
    pub fn output_torque(&self) -> NewtonMeters {
        let r = self.gear[2];
        let i = self.spec.range.get(r).copied().unwrap_or(0.0);
        NewtonMeters::new(self.ranges.get(r).map_or(0.0, |p| -i * p.torque().value()))
    }

    /// The group packs, for their state.
    #[must_use]
    pub fn groups(&self) -> &[WetClutch] {
        &self.groups
    }

    /// The capacities, input side, for each group pack this step.
    fn group_caps(&self, h: f64) -> Vec<f64> {
        let full = self.spec.capacity.value();
        let mut caps: Vec<f64> = (0..self.groups.len()).map(|k| if k == self.gear[1] { full } else { 0.0 }).collect();
        if let Some(s) = self.step
            && !s.locked
        {
            let t = s.since + h;
            let te = self.input_torque;
            let (tp, ip) = (self.spec.torque_phase.value(), self.spec.inertia_phase.value());
            let m = self.spec.margin;
            let on = if t < tp && tp > 0.0 {
                te * t / tp
            } else {
                let x = if ip > 0.0 { ((t - tp) / ip).clamp(0.0, 1.0) } else { 1.0 };
                te * (1.0 + (m - 1.0) * x)
            };
            let off = if on < self.spec.release * te { m * (te - on).max(0.1 * te) } else { 0.0 };
            if let Some(c) = caps.get_mut(self.gear[1]) {
                *c = on.min(full);
            }
            if let Some(c) = caps.get_mut(s.from) {
                *c = off.min(full);
            }
        }
        caps
    }
}

/// Sets a pack's pressure for a capacity on its input side, as far as the oil's `supply` goes.
fn hold(pack: &mut WetClutch, torque: f64, supply: f64) {
    let p = if torque > 0.0 { pack.pressure_for(NewtonMeters::new(torque)).value() } else { 0.0 };
    pack.set_pressure(Pascals::new(p.min(supply)));
}

impl Part for Powershift {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        let (full, supply) = (self.spec.capacity.value(), self.supply);
        let caps = self.group_caps(motion.step());
        if let Some(s) = &mut self.step {
            s.since += motion.step();
        }
        let asked = if self.neutral { 0.0 } else { self.inching };
        let engage = self.spec.engage.value();
        // Its oil lets go at once and comes up through an orifice.
        let rise = if engage > 0.0 { motion.step() / engage } else { 1.0 };
        self.taken = asked.min(self.taken + rise);
        let [sh, _, r] = self.gear;
        for (k, p) in self.shuttle.iter_mut().enumerate() {
            hold(p, if k == sh { full * self.taken } else { 0.0 }, supply);
        }
        for (p, c) in self.groups.iter_mut().zip(caps) {
            hold(p, c, supply);
        }
        for (k, p) in self.ranges.iter_mut().enumerate() {
            hold(p, if k == r { full } else { 0.0 }, supply);
        }
        for p in self.shuttle.iter_mut().chain(&mut self.groups).chain(&mut self.ranges) {
            p.prepare(motion, plan);
        }
        // What came through each stage's packs onto the shaft behind it.
        let came = |packs: &[WetClutch], ratios: &[f64]| -> f64 {
            packs.iter().zip(ratios).map(|(p, i)| -i * p.torque().value()).sum()
        };
        let through = [
            came(&self.shuttle, &self.spec.shuttle),
            came(&self.groups, &self.spec.group),
            came(&self.ranges, &self.spec.range),
        ];
        for ((mesh, torque), shaft) in self.meshes.iter_mut().zip(through).zip(self.after) {
            mesh.prepare(plan, torque, motion.rate(shaft));
        }
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        for p in self.shuttle.iter_mut().chain(&mut self.groups).chain(&mut self.ranges) {
            p.settle(motion, solved);
        }
        for mesh in &mut self.meshes {
            mesh.settle(motion, solved);
        }
        let on = self.groups.get(self.gear[1]).is_some_and(|p| p.plates().sticking());
        if let Some(s) = &mut self.step {
            s.locked |= on;
            // Done once the oncoming pack has locked and the offgoing one is open.
            if s.locked {
                self.step = None;
            }
        }
    }

    fn heat(&self) -> f64 {
        let packs: f64 = self.shuttle.iter().chain(&self.groups).chain(&self.ranges).map(Part::heat).sum();
        packs + self.meshes.iter().map(MeshLoss::heat).sum::<f64>()
    }
}
