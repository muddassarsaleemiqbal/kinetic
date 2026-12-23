//! The two ranges of a tractor's power split, and the wet packs that change them (`machines-drivetrain.md` §4.5: "wet range clutches switch across
//! 2–4 mechanical ranges").
//!
//! One leg of oil serves two sums. In the first range the engine's carrier and the leg's sun turn the first set's ring, which stands with the sun at
//! `1 + k` times the engine's speed and goes faster as the leg slows, stops and turns the other way. There, at the far end of the leg's swing, the
//! second set's carrier comes to the output's speed too. Its ring is geared to the engine and its sun is the same leg's, so from there on the output
//! goes faster as the leg swings all the way back. The packs change over with nothing slipping, and for a moment both hold: then the gears alone
//! carry the load, and the leg's stroke moves over to what it needs in the other range, where the output pushes it the other way.

use kn_drivetrain::clutch::WetClutch;
use kn_drivetrain::gearbox::{GearStage, Mesh, Planetary};
use kn_drivetrain::{Handle, Shaft};
use kn_units::Pascals;

use super::{DT, SET};
use crate::machines::stand::Stand;
use crate::machines::tractor::box_spec;

/// The first set's teeth, sun and ring, as the split's; the second's, and its ring's speed over the engine's by a gear pair of these teeth.
const SECOND: (f64, f64) = (20.0, 80.0);
const GEARS: (f64, f64) = (45.0, 30.0);
const MESH: f64 = 0.985;
/// The gears from the first set's ring and the second's carrier to the output, their speeds over its.
const DOWN: [f64; 2] = [3.0, 0.6];
/// The output's speed over the engine's where the ranges meet, how near it must be for the other pack to take hold, and how long both do, s.
pub(super) const MEET: f64 = 1.0;
const NEAR: f64 = 0.005;
const BOTH: f64 = 0.3;
/// The oil that holds a pack.
const HOLDS: Pascals = Pascals::new(14e5);

/// The ranges.
#[derive(Debug)]
pub(super) struct Ranges {
    packs: [Handle<WetClutch>; 2],
    /// The range it is in, from 0, and how long both packs have held on the way to the other, s.
    pub(super) range: usize,
    both: Option<f64>,
    /// The output's shaft.
    pub(super) out: Shaft,
}

impl Ranges {
    /// Behind a split whose shafts are the engine's, the sun's and the ring's, with `inertia` kg·m² on its output, standing in the first range.
    pub(super) fn new(stand: &mut Stand, [crank, sun, ring]: [Shaft; 3], inertia: f64) -> Option<Self> {
        let (fast, k) = (SET * GEARS.0 / GEARS.1, SECOND.1 / SECOND.0);
        let over = stand.shaft(0.04, fast)?;
        // The sun turns at three times the engine's speed with the output standing.
        let carrier = stand.shaft(0.04, (k * fast + 3.0 * SET) / (1.0 + k))?;
        let out = stand.shaft(inertia, 0.0)?;
        let stage = GearStage::new(&mut stand.line, (crank, GEARS.0), (over, GEARS.1), Mesh::Internal, MESH);
        let _ = stand.line.add(stage);
        let set = Planetary::new(&mut stand.line, (Some(sun), Some(over), Some(carrier)), SECOND, MESH);
        let _ = stand.line.add(set);
        let pack = box_spec().pack;
        let first = WetClutch::geared(&mut stand.line, ring, Some((out, DOWN[0])), pack);
        let second = WetClutch::geared(&mut stand.line, carrier, Some((out, DOWN[1])), pack);
        let packs = [stand.line.add(first), stand.line.add(second)];
        Some(Self { packs, range: 0, both: None, out })
    }

    /// The sun's speed over the engine's that has the output at `ratio` of it, in the range it is going to.
    pub(super) fn sun(&self, ratio: f64) -> f64 {
        if self.range == 0 {
            // `ω_s = (1 + k) ω_c − k ω_r`, with `k` 2.
            3.0 - 2.0 * DOWN[0] * ratio
        } else {
            let k = SECOND.1 / SECOND.0;
            (1.0 + k) * DOWN[1] * ratio - k * GEARS.0 / GEARS.1
        }
    }

    /// The way the leg goes to make the output faster, with its stroke or against it.
    pub(super) const fn way(&self) -> f64 {
        if self.range == 0 { -1.0 } else { 1.0 }
    }

    /// What it may be asked for in the range it is in, of `ratio`.
    pub(super) const fn within(&self, ratio: f64) -> f64 {
        if self.range == 0 { ratio.min(MEET) } else { ratio.max(MEET) }
    }

    /// Whether both packs hold.
    pub(super) const fn meets(&self) -> bool {
        self.both.is_some()
    }

    /// The packs' oil for the step to come, with the output at `now` of the engine's speed and asked for `asked`.
    pub(super) fn shift(&mut self, stand: &mut Stand, (now, asked): (f64, f64)) {
        let other = if self.range == 0 { asked > MEET } else { asked < MEET };
        if let Some(since) = &mut self.both {
            *since += DT;
            if *since > BOTH {
                self.both = None;
            }
        } else if other && (now - MEET).abs() < NEAR {
            // The other pack takes hold, and the leg is asked for what it needs there.
            (self.range, self.both) = (1 - self.range, Some(0.0));
        }
        for (k, pack) in self.packs.iter().enumerate() {
            let on = k == self.range || self.both.is_some();
            if let Some(p) = stand.line.get_mut(*pack) {
                p.set_pressure(if on { HOLDS } else { Pascals::new(0.0) });
            }
        }
    }

    /// Whether the pack of its range holds without slipping.
    pub(super) fn holds(&self, stand: &Stand) -> bool {
        self.packs.get(self.range).and_then(|p| stand.line.get(*p)).is_some_and(|p| p.plates().sticking())
    }
}
