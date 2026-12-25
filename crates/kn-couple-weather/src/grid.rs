//! Lightning on the grid (`weather.md` §2, item 3; `weather-precip.md` §3). A stroke that lands on an overhead line's
//! conductor sends its surge along the line (`kn-weather-lightning`). If an insulator flashes over, the power-frequency
//! current follows the arc to earth: a line-to-earth fault on the AC network at the line's fault point, which its
//! breaker or fuse clears like any other. Once the protection has cut the current, the arc's path deionises and the
//! fault clears with it, so a reclosing breaker restores the line (IEEE Std 1243-1997 §4; IEC 60071-2 §5.3). An
//! arrester within reach clamps the surge instead and takes its energy; one that takes more than its rating fails
//! short to earth, a fault that stays until the arrester is replaced. An earthed wire over the lines ([`Taps::under`]) takes the
//! strokes instead, and flashes back to them where its poles' earths let it rise past their insulation. Freezing rain ices the same lines' spans
//! ([`Overhead`]); one that parts falls to earth, and so do those on a pole that breaks ([`Row`]), a fault that stays until the
//! line is mended.

use kn_math::Complex;
use kn_net::Handle;
use kn_net::Network;
use kn_net::ac::{Fault, FaultKind};
use kn_units::{Amps, Meters, Seconds};
use kn_weather_lightning::{Arrester, LightningStrikeEvent, Line, LineStrike, Shield, TargetKind, strike_line};
use kn_weather_synoptic::Sample;

use crate::pole::Fall;
use crate::{Overhead, Row};

/// The current under which an arc's path is taken to have deionised, A: far below any power-follow current.
const QUENCHED: f64 = 1.0;
/// The wind under which bare lines' poles are taken to stand, m/s.
const BLOWS: f64 = 20.0;

/// An overhead line lightning can strike: the lightning target it is, its fault point on the network, and its
/// arrester, if any.
#[derive(Clone, Copy, Debug)]
pub struct LineTap {
    /// The lightning target's number (a [`TargetKind::Line`] target).
    pub target: u32,
    /// The fault point at the line's mid-span.
    pub fault: Handle<Fault>,
    /// The line's surge impedance and insulation.
    pub line: Line,
    /// The arrester that protects it, until one fails.
    pub arrester: Option<Arrester>,
    /// The span, with the ice on it.
    pub span: Overhead,
}

/// An arc to earth burning at a fault point.
#[derive(Clone, Copy, Debug)]
struct Arc {
    fault: Handle<Fault>,
    /// Whether the network has stepped since it struck.
    stepped: bool,
}

/// What of a [`Taps`] changes in play, to save: the taps (by their place in the list) with no arrester standing
/// (never fitted, or failed), the arcs burning, by the tap they burn on and whether the network has stepped since, and the
/// spans iced or down.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TapsSaved {
    /// The taps with no arrester standing.
    pub unguarded: Vec<u32>,
    /// The arcs burning: their tap, and whether the network has stepped since it struck.
    pub arcs: Vec<(u32, bool)>,
    /// The spans with ice on them or down: their tap, the ice's thickness, and whether they are down.
    pub iced: Vec<(u32, Meters, bool)>,
    /// The poles that have broken: their row, their place in it, and how they fell.
    pub fallen: Vec<(u32, u32, Fall)>,
    /// The poles with no rot in them, new ones set up for broken ones among them: their row and their place in it.
    pub sound: Vec<(u32, u32)>,
    /// The earthed wire over them, if one is strung.
    pub shield: Option<Shield>,
}

/// The lines lightning can strike, and the arcs burning on them.
#[derive(Clone, Debug, Default)]
pub struct Taps {
    taps: Vec<LineTap>,
    arcs: Vec<Arc>,
    /// The poles they hang from, each row with the place in the list of the first span on it.
    rows: Vec<(usize, Row)>,
    /// The earthed wire over them.
    shield: Option<Shield>,
}

impl Taps {
    /// The lines `taps`.
    #[must_use]
    pub fn new(taps: Vec<LineTap>) -> Self {
        Self { taps, arcs: Vec::new(), rows: Vec::new(), shield: None }
    }

    /// The same lines on poles: `rows` of them, each with the place in the list of the first span on it.
    #[must_use]
    pub fn on_poles(self, rows: Vec<(usize, Row)>) -> Self {
        Self { rows, ..self }
    }

    /// Strings an earthed wire over them, or takes it down.
    pub const fn under(&mut self, shield: Option<Shield>) {
        self.shield = shield;
    }

    /// The earthed wire over them, if one is strung.
    #[must_use]
    pub const fn shield(&self) -> Option<&Shield> {
        self.shield.as_ref()
    }

    /// How many poles have broken.
    #[must_use]
    pub fn fallen(&self) -> usize {
        self.rows.iter().map(|(_, row)| row.fallen()).sum()
    }

    /// The lines, their arresters as they now stand.
    #[must_use]
    pub fn taps(&self) -> &[LineTap] {
        &self.taps
    }

    /// What changes in play, to save ([`TapsSaved`]); the lines themselves are built, as the grid is.
    #[must_use]
    pub fn save(&self) -> TapsSaved {
        let index = |i: usize| u32::try_from(i).unwrap_or(u32::MAX);
        let unguarded =
            self.taps.iter().enumerate().filter(|(_, t)| t.arrester.is_none()).map(|(i, _)| index(i)).collect();
        let arcs = (self.arcs.iter())
            .filter_map(|arc| self.taps.iter().position(|t| t.fault == arc.fault).map(|i| (index(i), arc.stepped)))
            .collect();
        let iced = (self.taps.iter().enumerate())
            .filter(|(_, t)| t.span.down || t.span.glaze.value() > 0.0)
            .map(|(i, t)| (index(i), t.span.glaze, t.span.down))
            .collect();
        let fallen = (self.rows.iter().enumerate())
            .flat_map(|(r, (_, row))| row.poles.iter().enumerate().map(move |(n, pole)| (r, n, pole.down)))
            .filter_map(|(r, n, down)| down.map(|how| (index(r), index(n), how)))
            .collect();
        let sound = (self.rows.iter().enumerate())
            .flat_map(|(r, (_, row))| row.poles.iter().enumerate().map(move |(n, pole)| (r, n, pole.rot.value())))
            .filter(|&(.., rot)| rot <= 0.0)
            .map(|(r, n, _)| (index(r), index(n)))
            .collect();
        TapsSaved { unguarded, arcs, iced, fallen, sound, shield: self.shield }
    }

    /// Reads [`Taps::save`] back into taps built the same way: the arresters that had failed taken off, the arcs lit
    /// again.
    /// Returns `false`, changing nothing, if it names a tap these taps do not have.
    pub fn load(&mut self, saved: &TapsSaved) -> bool {
        let count = self.taps.len();
        let tap = move |i: u32| usize::try_from(i).ok().filter(|&i| i < count);
        let named =
            saved.unguarded.iter().chain(saved.arcs.iter().map(|(i, _)| i)).chain(saved.iced.iter().map(|(i, ..)| i));
        if named.into_iter().any(|&i| tap(i).is_none()) {
            return false;
        }
        let place = |i: u32| usize::try_from(i).unwrap_or(usize::MAX);
        let stands = |r: u32, n: u32| self.rows.get(place(r)).is_some_and(|(_, row)| row.poles.get(place(n)).is_some());
        let poles = saved.fallen.iter().map(|&(r, n, _)| (r, n)).chain(saved.sound.iter().copied());
        if !poles.into_iter().all(|(r, n)| stands(r, n)) {
            return false;
        }
        self.shield = saved.shield;
        for &(r, n) in &saved.sound {
            if let Some(pole) = self.rows.get_mut(place(r)).and_then(|(_, row)| row.poles.get_mut(place(n))) {
                pole.rot = Meters::ZERO;
            }
        }
        for &(r, n, how) in &saved.fallen {
            if let Some(pole) = self.rows.get_mut(place(r)).and_then(|(_, row)| row.poles.get_mut(place(n))) {
                pole.down = Some(how);
            }
        }
        for &(i, glaze, down) in &saved.iced {
            if let Some(t) = tap(i).and_then(|i| self.taps.get_mut(i)) {
                (t.span.glaze, t.span.down) = (glaze, down);
            }
        }
        for &i in &saved.unguarded {
            if let Some(t) = tap(i).and_then(|i| self.taps.get_mut(i)) {
                t.arrester = None;
            }
        }
        self.arcs = (saved.arcs.iter())
            .filter_map(|&(i, stepped)| tap(i).and_then(|i| self.taps.get(i)).map(|t| Arc { fault: t.fault, stepped }))
            .collect();
        true
    }

    /// Fits each line with the arrester `each` gives for it, or takes its arrester off. A line whose arrester had failed
    /// short loses its fault with it: the failed one is taken down either way.
    pub fn fit(&mut self, each: impl Fn(&LineTap) -> Option<Arrester>, net: &mut Network<Complex>) {
        let down = self.earthed();
        for tap in &mut self.taps {
            tap.arrester = each(tap);
            if !down.contains(&tap.fault)
                && !self.arcs.iter().any(|arc| arc.fault == tap.fault)
                && let Some(fault) = net.get_mut(tap.fault)
            {
                fault.kind = FaultKind::None;
            }
        }
    }

    /// `dt` passes over the spans in the weather `air` gives for each line's target, with `load` through them: the wires of
    /// one that parts under its ice fall to earth, and those of one that breaks under them, a fault that stays on `net`. How many spans came down.
    pub fn weigh(
        &mut self,
        air: impl Fn(u32) -> Option<Sample>,
        load: Amps,
        dt: Seconds,
        net: &mut Network<Complex>,
    ) -> usize {
        let whole = self.taps.iter().filter(|t| !t.span.down).count();
        for tap in &mut self.taps {
            let Some(sample) = air(tap.target) else { continue };
            let _ = tap.span.stand(tap.target, &sample, load, dt);
        }
        for (first, row) in &mut self.rows {
            let on = *first..first.saturating_add(row.poles.len().saturating_sub(1));
            let Some(taps) = self.taps.get_mut(on) else { continue };
            let Some(sample) = taps.get(taps.len() / 2).and_then(|t| air(t.target)) else { continue };
            // Bare lines in an ordinary wind stand.
            if sample.wind.speed().value() < BLOWS && taps.iter().all(|t| t.span.glaze.value() <= 0.0 && !t.span.down) {
                continue;
            }
            let mut spans: Vec<Overhead> = taps.iter().map(|t| t.span).collect();
            if row.stand(&mut spans, &sample) > 0 {
                taps.iter_mut().zip(spans).for_each(|(tap, span)| tap.span = span);
            }
        }
        for fault in self.earthed() {
            if let Some(fault) = net.get_mut(fault) {
                fault.kind = FaultKind::LineToEarth;
            }
        }
        whole.saturating_sub(self.taps.iter().filter(|t| !t.span.down).count())
    }

    /// Sets up new poles for the broken ones, strings every span that is down anew, bare, and clears their faults.
    pub fn mend(&mut self, net: &mut Network<Complex>) {
        for fault in self.earthed() {
            if let Some(fault) = net.get_mut(fault) {
                fault.kind = FaultKind::None;
            }
        }
        self.rows.iter_mut().for_each(|(_, row)| row.mend());
        for tap in self.taps.iter_mut().filter(|t| t.span.down) {
            (tap.span.glaze, tap.span.down) = (Meters::ZERO, false);
        }
    }

    /// A tree brings down the span of the line that `target` is, a fault that stays on `net` until it is mended: whether it stood.
    pub fn fells(&mut self, target: u32, net: &mut Network<Complex>) -> bool {
        let Some(tap) = self.taps.iter_mut().find(|t| t.target == target && !t.span.down) else { return false };
        tap.span.down = true;
        if let Some(fault) = net.get_mut(tap.fault) {
            fault.kind = FaultKind::LineToEarth;
        }
        true
    }

    /// What each line that lies on the ground passes to it now, by its target: what `kn_fire::Kindling` lights dry grass with. The ground's own resistance is the
    /// fault's ([`Fault::through`]); dry ground passes too little for a fuse to notice.
    pub fn leaks(&self, net: &Network<Complex>) -> Vec<(u32, Amps)> {
        let lies = self.earthed();
        let on = |t: &LineTap| {
            let most = net.get(t.fault)?.currents().iter().map(|i| i.value()).fold(0.0, f64::max);
            lies.contains(&t.fault).then(|| (t.target, Amps::new(most)))
        };
        self.taps.iter().filter_map(on).collect()
    }

    /// The faults of the lines with a span down or a pole broken.
    fn earthed(&self) -> Vec<Handle<Fault>> {
        let parted = self.taps.iter().filter(|t| t.span.down).map(|t| t.fault);
        let hangs = self.rows.iter().flat_map(|(first, row)| {
            let broken = row.poles.iter().enumerate().filter(|(_, p)| p.down.is_some());
            // The last pole holds the last span.
            let on = move |n: usize| first.saturating_add(n.min(row.poles.len().saturating_sub(2)));
            broken.filter_map(move |(n, _)| self.taps.get(on(n)).map(|t| t.fault))
        });
        parted.chain(hangs).collect()
    }

    /// The number of arcs burning.
    #[must_use]
    pub fn arcs(&self) -> usize {
        self.arcs.len()
    }

    /// A stroke `event`: if it landed on one of the lines, what it did there, its flashover or failed arrester put on
    /// `net` as a fault to earth.
    pub fn strike(&mut self, event: &LightningStrikeEvent, net: &mut Network<Complex>) -> Option<LineStrike> {
        let Some((TargetKind::Line, id)) = event.target else {
            return None;
        };
        let tap = self.taps.iter_mut().find(|tap| tap.target == id)?;
        let struck = match &self.shield {
            Some(wire) => wire.strike(&event.stroke, &tap.line, tap.arrester.as_ref()),
            None => strike_line(&event.stroke, &tap.line, tap.arrester.as_ref()),
        };
        match struck {
            LineStrike::Flashover { .. } => {
                let fault = net.get_mut(tap.fault)?;
                // On a line that is down to earth already, by an arrester that failed short say, an arc's end mends nothing.
                if fault.kind == FaultKind::None {
                    fault.kind = FaultKind::LineToEarth;
                    self.arcs.push(Arc { fault: tap.fault, stepped: false });
                }
            }
            LineStrike::Clamped { survived: false, .. } => {
                net.get_mut(tap.fault)?.kind = FaultKind::LineToEarth;
                tap.arrester = None;
            }
            LineStrike::Clamped { survived: true, .. } | LineStrike::Withstood { .. } => {}
        }
        Some(struck)
    }

    /// After each step of `net`: every arc the protection has cut to almost no current goes out, its fault cleared.
    pub fn quench(&mut self, net: &mut Network<Complex>) {
        if self.arcs.is_empty() {
            return;
        }
        let down = self.earthed();
        self.arcs.retain_mut(|arc| {
            if !arc.stepped {
                arc.stepped = true;
                return true;
            }
            let Some(fault) = net.get_mut(arc.fault) else {
                return false;
            };
            if fault.currents().iter().all(|current| current.value() < QUENCHED) {
                if !down.contains(&arc.fault) {
                    fault.kind = FaultKind::None;
                }
                return false;
            }
            true
        });
    }
}

#[cfg(test)]
mod tests;
