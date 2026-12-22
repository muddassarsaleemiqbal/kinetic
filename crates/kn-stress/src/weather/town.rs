//! A town's grid under lightning (W3; `weather.md` §5.1): Scene D's grid, its own faults off, its feeders laid out as
//! overhead lines across the storm's ground, every 30 m span a lightning target whose flashover is a fault on its
//! feeder; every other feeder guarded by an arrester; and tall cranes beside them. A strike the weather makes on a
//! span goes through `kn-couple-weather`'s taps, and the breakers clear it as they clear any fault.

use std::time::Instant;

use kn_couple_weather::{Conductor, LineTap, Overhead, Row, Taps};
use kn_units::{Amps, Henries, Joules, Meters, Ohms, Seconds, Volts};
use kn_weather_lightning::{Arrester, Earth, LightningStrikeEvent, Line, LineStrike, Rod, Shield, Target, TargetKind};
use kn_weather_synoptic::Sample;

use super::scenario::real;
use crate::scenes::grid::{BUSES, Controls, Grid};
use crate::scenes::machine::coupled_world;
use crate::{Part, Stage};

/// A span's length, m (the grid's cable runs 30 m a bus), and its conductors' height.
const SPAN: f64 = 30.0;
const CONDUCTOR: f64 = 10.0;

/// An 11 kV wood-pole line's surge impedance and insulation (95 kV BIL, IEC 60071-1 Table 2), and a distribution
/// arrester's residual voltage and energy rating (IEC 60099-4, a 10 kA class arrester of about 4.5 kJ/kV on 12 kV).
const LINE: Line = Line { impedance: Ohms::new(400.0), insulation: Volts::new(95e3) };
const ARRESTER: Arrester = Arrester { residual: Volts::new(30e3), rated: Joules::new(54e3) };

/// The earthed wire that can be strung over the lines: the same wire as theirs, a 3 m rod at each pole in moist soil, 10 m of down
/// conductor at a microhenry a metre.
const WIRE: Shield = Shield {
    rod: Rod { length: Meters::new(3.0), diameter: Meters::new(0.016) },
    earth: Earth::Moist,
    down: Henries::new(1.0e-6 * CONDUCTOR),
    impedance: Ohms::new(400.0),
    coupling: 0.3,
};

/// The cranes beside the lines at ×1.
pub const CRANES: u32 = 10;

/// A crane's boom tip's height, m (WTH-18's 45 m crane).
pub const BOOM: f64 = 45.0;

/// The spans of a feeder, one a bus.
const FEEDER: u32 = 50;
/// Every tenth pole is stayed along the line.
const STAYED: u32 = 10;

/// The numbers lightning targets start at: spans, then cranes.
const CRANE_IDS: u32 = 1_000_000;

/// What lightning has done to the town.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Tally {
    /// Strikes on the map.
    pub strikes: u64,
    /// Strikes on the town's spans.
    pub on_lines: u64,
    /// Strikes on its cranes.
    pub on_cranes: u64,
    /// Insulators that flashed over.
    pub flashovers: u64,
    /// Surges arresters clamped and survived.
    pub clamped: u64,
    /// Arresters that failed short.
    pub failed: u64,
    /// Spans that parted under their ice.
    pub parted: u64,
}

/// A town's grid under lightning, on a stage of its own.
pub struct Town {
    stage: Stage,
    lines: Lines,
}

/// A town's lines on some stage: its grid there, the lightning's taps on its spans, and what lightning has done.
/// Stepped round the stage's own step ([`Lines::before`], [`Lines::after`]), so other systems can share the stage
/// (`crate::shared`).
pub struct Lines {
    grid: Grid,
    taps: Taps,
    steps: u64,
    tally: Tally,
}

impl Town {
    /// [`Lines::add`] on a stage of its own.
    #[must_use]
    pub fn new(k: u32, seed: u64, centre: (Meters, Meters), across: Meters) -> (Self, Vec<Target>) {
        let mut stage = Stage::new(coupled_world());
        let (lines, targets) = Lines::add(&mut stage, (k, seed), centre, across);
        (Self { stage, lines }, targets)
    }

    /// The weather's `strikes`: each one on a span put on the grid, and counted.
    pub fn strike(&mut self, strikes: &[LightningStrikeEvent]) {
        self.lines.strike(&mut self.stage, strikes);
    }

    /// `dt` passes over its lines in `sample`'s weather ([`Lines::weigh`]).
    pub fn weigh(&mut self, sample: &Sample, dt: Seconds) {
        self.lines.weigh(&mut self.stage, sample, dt);
    }

    /// Puts new arresters on the feeders the town was built with them on, or takes every arrester off
    /// ([`Lines::guard`]).
    pub fn guard(&mut self, on: bool) {
        self.lines.guard(&mut self.stage, on);
    }

    /// Strings an earthed wire over its lines, or takes it down ([`Lines::shield`]).
    pub const fn shield(&mut self, on: bool) {
        self.lines.shield(on);
    }

    /// One step of the grid: its breakers' reclosing, the networks' solve, and the arcs whose current is cut going
    /// out. The time it took, ms.
    pub fn step(&mut self) -> f64 {
        let started = Instant::now();
        self.lines.before(&mut self.stage);
        let _ = self.stage.step();
        self.lines.after(&mut self.stage);
        started.elapsed().as_secs_f64() * 1e3
    }

    /// The town's save: its stage's world and networks (as the stress scenes save theirs, `crate::save`) and its
    /// lines' ([`Lines::save`]).
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let mut stage = Vec::new();
        crate::save::save_stage(&self.stage, &mut stage)?;
        kn_save::to_bytes(&(stage, self.lines.save()?)).map_err(|e| format!("saving the town: {e}"))
    }

    /// Reads [`Town::save`]'s bytes back into a town built the same way.
    ///
    /// # Errors
    ///
    /// Bytes that are not a town's save, or a save of another town.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (stage, lines): (Vec<Vec<u8>>, Vec<u8>) =
            kn_save::from_bytes(bytes).map_err(|e| format!("reading the town: {e}"))?;
        let mut reader = stage.iter();
        crate::save::load_stage(&mut self.stage, &mut reader)?;
        self.lines.load(&lines)
    }

    /// Its state, for the scene's hash: its stage's world, its grid's network and what lightning did.
    pub fn mix(&self, h: &mut crate::Hasher) {
        h.world(&self.stage.world);
        for c in &self.stage.ac {
            h.network(&c.net);
        }
        self.lines.mix(h);
    }
}

impl core::ops::Deref for Town {
    type Target = Lines;

    fn deref(&self) -> &Lines {
        &self.lines
    }
}

/// Whether span `id`'s feeder is built with arresters: every other one is.
const fn guarded(id: u32) -> bool {
    (id / FEEDER).is_multiple_of(2)
}

impl Lines {
    /// Scene D at scale `k` from `seed` put on `stage`, its feeders laid west to east in rows over a square `across` m wide centred
    /// on (`east`, `north`), with the lightning targets of its spans and of [`CRANES`] `k` cranes, their tops given
    /// above the ground.
    #[must_use]
    pub fn add(
        stage: &mut Stage,
        (k, seed): (u32, u64),
        centre: (Meters, Meters),
        across: Meters,
    ) -> (Self, Vec<Target>) {
        let grid = Grid::add(stage, k, seed).quiet();
        let feeders = grid.faults().len();
        let rows = crate::weather::scenario::whole(kn_math::det::sqrt(real(feeders)).ceil()).max(1);
        let rows = usize::try_from(rows).unwrap_or(1);
        let pitch = across.value() / real(rows);
        let length = SPAN * real(BUSES);
        let (west, south) = (centre.0.value() - across.value() / 2.0, centre.1.value() - across.value() / 2.0);
        let (mut taps, mut targets, mut poles) = (Vec::new(), Vec::new(), Vec::new());
        let mut id = 0u32;
        for (f, &fault) in grid.faults().iter().enumerate() {
            let (column, row) = (f % rows, f / rows);
            let start = west + (real(column) + 0.5) * pitch - length / 2.0;
            let north = south + (real(row) + 0.5) * pitch;
            let span = Overhead::new(Conductor::RABBIT, Meters::new(SPAN));
            poles.push((taps.len(), Row::new(id, FEEDER, STAYED)));
            for k in 0..BUSES {
                let arrester = guarded(id).then_some(ARRESTER);
                let east = start + (real(k) + 0.5) * SPAN;
                let (east, north, top) = (Meters::new(east), Meters::new(north), Meters::new(CONDUCTOR));
                targets.push(Target { id, kind: TargetKind::Line, east, north, top });
                taps.push(LineTap { target: id, fault, line: LINE, arrester, span });
                id = id.saturating_add(1);
            }
        }
        for c in 0..CRANES.saturating_mul(k.max(1)) {
            let along = (f64::from(c) + 0.5) / f64::from(CRANES.saturating_mul(k.max(1)));
            let east = Meters::new(west + along * across.value());
            let north = Meters::new(centre.1.value() + pitch / 2.0);
            let id = CRANE_IDS.saturating_add(c);
            targets.push(Target { id, kind: TargetKind::Machine, east, north, top: Meters::new(BOOM) });
        }
        (Self { grid, taps: Taps::new(taps).on_poles(poles), steps: 0, tally: Tally::default() }, targets)
    }

    /// The weather's `strikes`: each one on a span put on the grid on `stage`, and counted.
    pub fn strike(&mut self, stage: &mut Stage, strikes: &[LightningStrikeEvent]) {
        let Some(c) = stage.ac.get_mut(self.grid.net) else { return };
        for event in strikes {
            self.tally.strikes += 1;
            match event.target {
                Some((TargetKind::Line, _)) => self.tally.on_lines += 1,
                Some((TargetKind::Machine, _)) => self.tally.on_cranes += 1,
                _ => {}
            }
            match self.taps.strike(event, &mut c.net) {
                Some(LineStrike::Flashover { .. }) => self.tally.flashovers += 1,
                Some(LineStrike::Clamped { survived: true, .. }) => self.tally.clamped += 1,
                Some(LineStrike::Clamped { survived: false, .. }) => self.tally.failed += 1,
                _ => {}
            }
        }
    }

    /// `dt` passes over the lines in `sample`'s weather, freezing rain icing their spans, and one that parts is a fault on
    /// its feeder until the linesmen come ([`Lines::guard`]). The load's heat, which keeps ice off only near its rating, is
    /// left out.
    pub fn weigh(&mut self, stage: &mut Stage, sample: &Sample, dt: Seconds) {
        if let Some(c) = stage.ac.get_mut(self.grid.net) {
            let parted = self.taps.weigh(|_| Some(*sample), Amps::ZERO, dt, &mut c.net);
            self.tally.parted += u64::try_from(parted).unwrap_or(u64::MAX);
        }
    }

    /// The thickest ice on a span and how many lie on the ground.
    #[must_use]
    pub fn iced(&self) -> (Meters, usize) {
        let spans = || self.taps.taps().iter().map(|t| &t.span);
        let most = spans().map(|s| s.glaze.value()).fold(0.0, f64::max);
        (Meters::new(most), spans().filter(|s| s.down).count())
    }

    /// How many of the lines' poles have broken.
    #[must_use]
    pub fn fallen(&self) -> usize {
        self.taps.fallen()
    }

    /// Puts new arresters on every other feeder, as the lines were built, and strings anew the spans that are down, or
    /// takes every arrester off.
    pub fn guard(&mut self, stage: &mut Stage, on: bool) {
        if let Some(c) = stage.ac.get_mut(self.grid.net) {
            if on {
                self.taps.mend(&mut c.net);
            }
            self.taps.fit(|tap| (on && guarded(tap.target)).then_some(ARRESTER), &mut c.net);
        }
    }

    /// Strings an earthed wire over every line on rods at its poles, or takes it down: it takes the strokes, and 11 kV lines
    /// being as lightly insulated as they are, most flash back to them all the same (IEEE Std 1410).
    pub const fn shield(&mut self, on: bool) {
        self.taps.under(if on { Some(WIRE) } else { None });
    }

    /// Before `stage`'s step: the breakers' reclosing.
    pub fn before(&mut self, stage: &mut Stage) {
        let t = crate::time_of(self.steps, stage.dt);
        let _ = self.grid.control(stage, t, self.steps);
        self.steps += 1;
    }

    /// After `stage`'s step: the arcs whose current is cut going out.
    pub fn after(&mut self, stage: &mut Stage) {
        if let Some(c) = stage.ac.get_mut(self.grid.net) {
            self.taps.quench(&mut c.net);
        }
    }

    /// The lines' save: their arresters and arcs, the steps, the tally, and the grid's controls: a breaker waiting
    /// to be closed again is closed when it would have been. The grid's network is its stage's to save.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        kn_save::to_bytes(&(self.taps.save(), self.steps, self.tally, self.grid.controls()))
            .map_err(|e| format!("saving the lines: {e}"))
    }

    /// Reads [`Lines::save`]'s bytes back into lines built the same way.
    ///
    /// # Errors
    ///
    /// Bytes that are not such lines' save.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (taps, steps, tally, controls): (kn_couple_weather::TapsSaved, u64, Tally, Controls) =
            kn_save::from_bytes(bytes).map_err(|e| format!("reading the lines: {e}"))?;
        if !self.taps.load(&taps) {
            return Err("the town's save names a line this town does not have".to_owned());
        }
        if !self.grid.set_controls(controls) {
            return Err("the town's save has other breakers than this town".to_owned());
        }
        (self.steps, self.tally) = (steps, tally);
        Ok(())
    }

    /// What lightning has done so far.
    #[must_use]
    pub const fn tally(&self) -> Tally {
        self.tally
    }

    /// The breakers' trips so far, the arcs burning and the arresters still standing.
    #[must_use]
    pub fn state(&self) -> (usize, usize, usize) {
        let standing = self.taps.taps().iter().filter(|t| t.arrester.is_some()).count();
        (self.grid.trips, self.taps.arcs(), standing)
    }

    /// The town's spans and its feeders.
    #[must_use]
    pub fn size(&self) -> (usize, usize) {
        (self.taps.taps().len(), self.grid.faults().len())
    }

    /// What lightning did, for a scene's hash.
    pub fn mix(&self, h: &mut crate::Hasher) {
        let (trips, arcs, standing) = self.state();
        for n in [trips, arcs, standing] {
            h.u64(u64::try_from(n).unwrap_or(u64::MAX));
        }
        let t = self.tally;
        for n in [t.strikes, t.on_lines, t.on_cranes, t.flashovers, t.clamped, t.failed, t.parted] {
            h.u64(n);
        }
    }
}
