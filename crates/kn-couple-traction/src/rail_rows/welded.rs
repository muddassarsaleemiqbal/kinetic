//! Welded track under a train, in the sun and the frost (`rail.md` §4.3): an edge whose rails push along themselves when they are hot
//! ([`kn_rail::buckle`]), with what its wheelsets weigh on it and push it aside by, and the line it then lies on.
//!
//! Call [`Welded::warm`] with how much warmer its rails are than they were laid (`kn_couple_weather::Rails::at` has the temperature of a rail in the weather), and
//! [`Welded::step`] after the wheelsets' [`Wheelset::finish`]. The network's rails are then where the track is ([`Network::slew`]) and stand open
//! where one has broken ([`Network::part`]), and the wheels run on them so.

use kn_math::DVec3;
use kn_rail::buckle::{Load, Panel, Track};
use kn_rail_network::{Edge, EdgeId, Network, Side};
use kn_units::{DeltaKelvin, Meters, Newtons, Seconds};

use super::wheelset::Wheelset;

/// How slow a track no train is on must be to be left alone, m/s, and how much its rails' warmth may change meanwhile, K.
const STILL: f64 = 1e-6;
const AS_WARM: f64 = 0.02;
/// The wheel that a broken rail's ends are set for, m: a wagon's of 920 mm.
const WHEEL: Meters = Meters::new(0.46);

/// An edge of welded track.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Welded {
    edge: EdgeId,
    panel: Panel,
    /// How warm its rails are, and were when it was last stepped, K more than when laid.
    warmer: [f64; 2],
}

impl Welded {
    /// Edge `edge` of `network` is `track`, welded from end to end and held at both, laid `line` of a station off its line besides what the
    /// edge's own roughness has it. `None` where there is no such edge.
    #[must_use]
    pub fn new(network: &mut Network, edge: EdgeId, track: Track, line: impl Fn(Meters) -> Meters) -> Option<Self> {
        let laid = network.edge(edge)?;
        let length = laid.length();
        let settled = |s| network.lie(edge, Side::Inner, s).map_or(Meters::ZERO, |l| l.aside);
        let bends = |s| laid.frame(s).curvature.value();
        let panel = Panel::new(track, length, bends, |s| settled(s) + line(s));
        let welded = Self { edge, panel, warmer: [0.0; 2] };
        let own: Vec<Meters> = welded.panel.asides().enumerate().map(|(i, at)| at - settled(station(i))).collect();
        network.slew(edge, own.into_iter());
        Some(welded)
    }

    /// Its rails are `warmer` than when they were laid.
    pub fn warm(&mut self, warmer: DeltaKelvin) {
        let [now, _] = &mut self.warmer;
        *now = warmer.value();
        self.panel.warm(warmer);
    }

    /// The weld of the rail on `side` at `at` bears no more than `load`.
    pub fn flaw(&mut self, at: Meters, side: Side, load: Newtons) {
        self.panel.flaw(at, usize::from(side == Side::Outer), load);
    }

    /// The track itself.
    #[must_use]
    pub const fn panel(&self) -> &Panel {
        &self.panel
    }

    /// A step of `dt` under those of `sets` that stand on it.
    pub fn step<'a>(&mut self, network: &mut Network, sets: impl Iterator<Item = &'a Wheelset>, dt: Seconds) {
        let Some(laid) = network.edge(self.edge) else { return };
        let on = sets.filter(|s| s.cursor().edge == self.edge && !s.derailed());
        let loads: Vec<Load> = on.map(|s| load(laid, s)).collect();
        let [now, then] = self.warmer;
        if loads.is_empty() && self.panel.unrest() < STILL && (now - then).abs() < AS_WARM {
            return;
        }
        self.warmer = [now; 2];
        let before: Vec<Meters> = self.panel.asides().collect();
        self.panel.step(dt, &loads);
        // What the edge's roughness has it lie by is the network's own.
        let shown = |i: usize| network.slewed(self.edge, station(i)).unwrap_or_default();
        let lies = self.panel.asides().zip(before).enumerate();
        let own: Vec<Meters> = lies.map(|(i, (at, was))| shown(i) + (at - was)).collect();
        network.slew(self.edge, own.into_iter());
        for (at, rail, gap) in self.panel.gaps() {
            network.part(self.edge, (if rail == 0 { Side::Inner } else { Side::Outer }, at), gap, WHEEL);
        }
    }
}

fn station(sleeper: usize) -> Meters {
    Meters::new(f64::from(u32::try_from(sleeper).unwrap_or(u32::MAX)) * kn_rail::buckle::SPACING)
}

/// What `set` weighs on its rails and pushes them aside by.
fn load(laid: &Edge, set: &Wheelset) -> Load {
    let at = set.cursor().station;
    let frame = laid.frame(at);
    let [a, b] = set.pushes();
    let force = a + b;
    Load {
        at,
        down: Newtons::new(force.dot(DVec3::from(frame.up))),
        aside: Newtons::new(-force.dot(DVec3::from(frame.lateral))),
    }
}
