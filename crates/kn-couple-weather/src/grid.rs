//! Lightning on the grid (`weather.md` §2, item 3; `weather-precip.md` §3). A stroke that lands on an overhead line's
//! conductor sends its surge along the line (`kn-weather-lightning`). If an insulator flashes over, the power-frequency
//! current follows the arc to earth: a line-to-earth fault on the AC network at the line's fault point, which its
//! breaker or fuse clears like any other. Once the protection has cut the current, the arc's path deionises and the
//! fault clears with it, so a reclosing breaker restores the line (IEEE Std 1243-1997 §4; IEC 60071-2 §5.3). An
//! arrester within reach clamps the surge instead and takes its energy; one that takes more than its rating fails
//! short to earth, a fault that stays until the arrester is replaced.

use kn_math::Complex;
use kn_net::Handle;
use kn_net::Network;
use kn_net::ac::{Fault, FaultKind};
use kn_weather_lightning::{Arrester, LightningStrikeEvent, Line, LineStrike, TargetKind, strike_line};

/// The current under which an arc's path is taken to have deionised, A: far below any power-follow current.
const QUENCHED: f64 = 1.0;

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
}

/// An arc to earth burning at a fault point.
#[derive(Clone, Copy, Debug)]
struct Arc {
    fault: Handle<Fault>,
    /// Whether the network has stepped since it struck.
    stepped: bool,
}

/// The lines lightning can strike, and the arcs burning on them.
#[derive(Clone, Debug, Default)]
pub struct Taps {
    taps: Vec<LineTap>,
    arcs: Vec<Arc>,
}

impl Taps {
    /// The lines `taps`.
    #[must_use]
    pub fn new(taps: Vec<LineTap>) -> Self {
        Self { taps, arcs: Vec::new() }
    }

    /// The lines, their arresters as they now stand.
    #[must_use]
    pub fn taps(&self) -> &[LineTap] {
        &self.taps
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
        let struck = strike_line(&event.stroke, &tap.line, tap.arrester.as_ref());
        match struck {
            LineStrike::Flashover { .. } => {
                net.get_mut(tap.fault)?.kind = FaultKind::LineToEarth;
                self.arcs.push(Arc { fault: tap.fault, stepped: false });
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
        self.arcs.retain_mut(|arc| {
            if !arc.stepped {
                arc.stepped = true;
                return true;
            }
            let Some(fault) = net.get_mut(arc.fault) else {
                return false;
            };
            if fault.currents().iter().all(|current| current.value() < QUENCHED) {
                fault.kind = FaultKind::None;
                return false;
            }
            true
        });
    }
}

#[cfg(test)]
mod tests;
