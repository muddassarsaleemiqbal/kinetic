//! Welded track in the sun and the frost (`rail.md` §4.3): rails with no gaps to grow into, that push along themselves when they are warmer than
//! they were laid and pull when they are colder.
//!
//! Warmed by `ΔT` a pair of rails held at both ends is pressed by `P = 2 E A α ΔT`, 1.46 MN on 60E1 at 40 K (`A` one
//! rail's 76.7 cm², steel's 207 GPa and 11.5 µm a metre a kelvin). The ballast between and beyond the
//! sleepers' ends keeps it straight, until a bend in it that the push widens gets past what the ballast holds. Then the track jumps sideways in
//! a fraction of a second, half a metre over some fifteen, and the rail either side feeds in through its ballast as its push falls. That is a
//! sun kink. A train sets it off sooner: between its bogies it lifts the track off its bed, and there the sleepers' undersides hold nothing.
//!
//! [`Panel`] is a length of track as the model of Kish and Samavedam, *Track Buckling Prevention: Theory, Safety Concepts, and Applications*,
//! DOT/FRA/ORD-13/16 (2013), and *Parametric Analysis and Safety Concepts of CWR Track Buckling*, DOT/FRA/ORD-93/26 (1993), has it, which they
//! solve for one buckle standing still and this one walks in time, a sleeper at a time:
//!
//! - the two rails bend sideways as one beam and stretch and shorten each by itself, with a buckled beam's stretch `½ w'²`;
//! - the ballast holds a sleeper sideways up to a peak a few millimetres on, and less the further it has been dragged:
//!   `F = F_L + (F_P − F_L) exp(−4 w / w_L)`;
//! - a train's weight adds the friction of the sleepers' undersides and its uplift takes the track's own away, and the ballast holds as much
//!   stiffer or softer (the report's holds all it can from the first movement on);
//! - along the track the ballast gives as a spring and slips past its limit;
//! - a rail breaks where its pull passes what its weld bears, and its ends draw apart;
//! - in a fishplated joint ([`Fish`], §1101) the ends slide in the plates' grip, until the gap is shut and they push, or as wide as the bolts let it and they
//!   pull.
//!
//! Both rails and the ballast beyond a panel's ends are taken as held there, as they are in the middle of a long welded length.

mod band;
mod fish;
#[cfg(test)]
mod tests;

pub use fish::Fish;

use kn_units::{DeltaKelvin, KilogramsPerMeter, Meters, Newtons, NewtonsPerMeter, Pascals, Seconds, SquareMeters};
use libm::{cos, exp, fabs, pow, sin};
use serde::{Deserialize, Serialize};

use band::Band;
use fish::Fished;

/// The sleepers' spacing, m, and so the panel's nodes': 600 mm, as the fastenings' (`kn_rail_network::Bed`).
pub const SPACING: f64 = 0.6;
/// Steel's stretch and its growth with heat, Pa and 1/K.
const STEEL: f64 = 207e9;
const GROWS: f64 = 1.15e-5;
/// Tries at a step's balance.
const TRIES: usize = 24;
/// How near its balance a step must come, m.
const NEAR: f64 = 1e-10;
/// The unknowns of a sleeper: how far the inner and the outer rail have moved along, and the track aside.
const EACH: usize = 3;

/// What the ballast holds a metre of track with.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Ballast {
    /// The most it holds sideways, unloaded.
    pub peak: NewtonsPerMeter,
    /// How far the track has moved there.
    pub at: Meters,
    /// What it holds once dragged.
    pub limit: NewtonsPerMeter,
    /// How far the track has been dragged by then.
    pub past: Meters,
    /// A sleeper's friction on the ballast under it.
    pub friction: f64,
    /// How stiffly it bears, per metre of track and metre sunk.
    pub bearing: Pascals,
    /// How stiffly it holds the track along itself, per metre of track and metre moved.
    pub along: Pascals,
    /// The most it holds along.
    pub grip: NewtonsPerMeter,
}

impl Ballast {
    /// Granite ballast that holds `peak`, by the fit FRA made to its pull tests: `F_L = 0.3 F_P + 25` lb/in and `w_L = 0.025 F_P + 2.6` in
    /// (1993, Table 3-3). The rest are that report's middle values: its friction 1.2, its wooden sleepers' bed of 6,000 psi and its 200 psi along,
    /// to where that spring is good, half an inch. Ballast takes hold fast and reaches its peak slowly, some 6 mm on; this one's straight line to it is as stiff as
    /// it begins, 2 mm (an estimate that keeps to what the report's heated tracks stood).
    #[must_use]
    pub fn granite(peak: NewtonsPerMeter) -> Self {
        let inch = 0.0254;
        let pounds = 4.448_221_615 / inch;
        let along = 200.0 * 6_894.757;
        Self {
            peak,
            at: Meters::new(0.002),
            limit: NewtonsPerMeter::new((0.3 * peak.value() + 25.0 * pounds).min(peak.value())),
            past: Meters::new((0.025 * peak.value() / pounds + 2.6) * inch),
            friction: 1.2,
            bearing: Pascals::new(6_000.0 * 6_894.757),
            along: Pascals::new(along),
            grip: NewtonsPerMeter::new(along * 0.5 * inch),
        }
    }
}

/// A metre of track.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Track {
    /// One rail's section.
    pub area: SquareMeters,
    /// One rail's second moments of area: sideways, then upright, m⁴.
    pub inertia: [f64; 2],
    /// How the fastenings hold the rails from turning on the sleepers: the moment per radian and per metre of track, N m/(rad m).
    pub turning: f64,
    /// The rails', the sleepers' and the fastenings' mass.
    pub mass: KilogramsPerMeter,
    /// What it lies in.
    pub ballast: Ballast,
    /// The pull at which a sound weld breaks.
    pub weld: Newtons,
}

impl Track {
    /// 60E1 rails on concrete sleepers in `ballast`: 76.7 cm², 512 and 3,038 cm⁴; two rails of 60.2 kg/m and a 300 kg sleeper every 600 mm. The
    /// fastenings' 111 kN m per radian and metre are FRA's concrete example's (2013, Table 3-1). A flash weld bears about steel's 880 MPa; a third of it is
    /// taken off for the winter's brittleness and the bending of the wheels over it (an estimate).
    #[must_use]
    pub const fn concrete(ballast: Ballast) -> Self {
        Self {
            area: SquareMeters::new(76.7e-4),
            inertia: [512e-8, 3_038e-8],
            turning: 111e3,
            mass: KilogramsPerMeter::new(2.0 * 60.2 + 300.0 / SPACING),
            ballast,
            weld: Newtons::new(76.7e-4 * 580e6),
        }
    }
}

/// A wheelset on the track.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Load {
    /// Where on the panel.
    pub at: Meters,
    /// Its weight on the rails.
    pub down: Newtons,
    /// What it pushes the track with, towards its lateral.
    pub aside: Newtons,
}

/// One sleeper and the rails on it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
struct Node {
    /// How far off its line it was laid, m.
    laid: f64,
    /// How far each rail has moved along and the track aside since it was laid, m, and how fast.
    moved: [f64; EACH],
    speed: [f64; EACH],
    /// What the ballast holds each back with, N.
    held: [f64; EACH],
    /// All the way it has been dragged aside, m.
    dragged: f64,
}

/// The rails between two sleepers.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
struct Span {
    /// How much warmer it is than when it was laid, K.
    warmer: f64,
    /// The line's curvature there, towards the track's lateral, 1/m.
    curvature: f64,
    /// What each rail's weld in it bears, N; nothing once it has parted.
    welds: [Option<f64>; 2],
    /// Each rail's pull, N.
    pull: [f64; 2],
    /// Each rail's joint in it, if it has one.
    fish: [Option<Fished>; 2],
}

impl Span {
    /// What rail `r`, `stiff`, pulls with, stretched by `stretched` more than its warmth has it, N, how much more for each unit of stretch, and how its joint
    /// then stands.
    fn pulls(&self, r: usize, (stretched, stiff): (f64, f64)) -> (f64, f64, Option<Fished>) {
        match self.fish.get(r).copied().flatten() {
            Some(joint) => {
                let (pull, gives, joint) = joint.pulls(stretched * SPACING, stiff / SPACING);
                (pull, gives * SPACING, Some(joint))
            }
            None => (stiff * stretched, stiff, None),
        }
    }
}

/// A length of welded track, from one held end to the other.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Panel {
    /// What it is made of.
    pub track: Track,
    nodes: Vec<Node>,
    spans: Vec<Span>,
}

#[expect(clippy::as_conversions, clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "a bounded count")]
fn index(sleepers: f64) -> usize {
    sleepers.clamp(0.0, 1e6) as usize
}

fn station(node: usize) -> f64 {
    f64::from(u32::try_from(node).unwrap_or(u32::MAX)) * SPACING
}

impl Panel {
    /// `length` of `track` as cool as it was laid, on a line that bends by `curvature` of a station towards its lateral and lies `line` of it
    /// aside of that.
    #[must_use]
    pub fn new(
        track: Track,
        length: Meters,
        curvature: impl Fn(Meters) -> f64,
        line: impl Fn(Meters) -> Meters,
    ) -> Self {
        let spans = index(libm::ceil(length.value() / SPACING)).max(4);
        let node = |i| Node { laid: line(Meters::new(station(i))).value(), ..Node::default() };
        let span = |i| Span {
            warmer: 0.0,
            curvature: curvature(Meters::new(station(i) + 0.5 * SPACING)),
            welds: [Some(track.weld.value()); 2],
            pull: [0.0; 2],
            fish: [None; 2],
        };
        Self { track, nodes: (0..=spans).map(node).collect(), spans: (0..spans).map(span).collect() }
    }

    /// Its rails are `warmer` than when they were laid.
    pub fn warm(&mut self, warmer: DeltaKelvin) {
        for span in &mut self.spans {
            span.warmer = warmer.value();
        }
    }

    /// The weld of one rail at `at`, the inner's or the outer's, bears no more than `load`.
    pub fn flaw(&mut self, at: Meters, rail: usize, load: Newtons) {
        if let Some(weld) = self.spans.get_mut(index(at.value() / SPACING)).and_then(|s| s.welds.get_mut(rail))
            && weld.is_some()
        {
            *weld = Some(load.value());
        }
    }

    /// One rail at `at`, the inner or the outer, is not welded but joined by `fish`.
    pub fn fish(&mut self, at: Meters, rail: usize, fish: Fish) {
        if let Some(span) = self.spans.get_mut(index(at.value() / SPACING))
            && let (Some(joint), Some(weld)) = (span.fish.get_mut(rail), span.welds.get_mut(rail))
        {
            (*joint, *weld) = (Some(Fished::new(fish)), Some(fish.bolts.value()));
        }
    }

    /// How far off its line the track lies at each sleeper, from its start on.
    pub fn asides(&self) -> impl Iterator<Item = Meters> + '_ {
        self.nodes.iter().map(|n| Meters::new(n.laid + n.moved[2]))
    }

    /// How far it is long.
    #[must_use]
    pub fn length(&self) -> Meters {
        Meters::new(station(self.spans.len()))
    }

    /// The furthest any of it has moved aside since it was laid, and where.
    #[must_use]
    pub fn furthest(&self) -> (Meters, Meters) {
        let moved = self.nodes.iter().enumerate().map(|(i, n)| (fabs(n.moved[2]), station(i)));
        let (by, at) = moved.fold((0.0, 0.0), |most, n| if n.0 > most.0 { n } else { most });
        (Meters::new(by), Meters::new(at))
    }

    /// The pull in each rail at `at`, a push below zero.
    #[must_use]
    pub fn pull(&self, at: Meters) -> [Newtons; 2] {
        self.spans.get(index(at.value() / SPACING)).map_or([Newtons::ZERO; 2], |s| s.pull.map(Newtons::new))
    }

    /// Its joints' gaps: where, which rail, how wide. One whose bolts have sheared is a broken rail ([`Self::gaps`]).
    pub fn joints(&self) -> impl Iterator<Item = (Meters, usize, Meters)> + '_ {
        self.spans.iter().enumerate().flat_map(|(i, span)| {
            let whole = span.fish.iter().zip(&span.welds).enumerate().filter(|(_, (_, weld))| weld.is_some());
            whole.filter_map(move |(r, (joint, _))| {
                Some((Meters::new(station(i) + 0.5 * SPACING), r, Meters::new(joint.as_ref()?.gap())))
            })
        })
    }

    /// The gaps its broken rails stand open by: where, which rail, how wide.
    pub fn gaps(&self) -> impl Iterator<Item = (Meters, usize, Meters)> + '_ {
        let ends = self.spans.iter().zip(self.nodes.iter().zip(self.nodes.iter().skip(1))).enumerate();
        ends.flat_map(move |(i, (span, (a, b)))| {
            [0, 1].into_iter().filter_map(move |r| {
                let broken = span.welds.get(r).is_some_and(Option::is_none);
                let wide = SPACING * (Self::stretch(span, r, (a, b)) - GROWS * span.warmer);
                broken.then_some((Meters::new(station(i) + 0.5 * SPACING), r, Meters::new(wide.max(0.0))))
            })
        })
    }

    /// The fastest any of it goes, m/s.
    #[must_use]
    pub fn unrest(&self) -> f64 {
        self.nodes.iter().flat_map(|n| n.speed).fold(0.0, |most, v| fabs(v).max(most))
    }

    /// How much rail `r` is stretched between two sleepers.
    fn stretch(span: &Span, r: usize, (a, b): (&Node, &Node)) -> f64 {
        let along = |n: &Node| n.moved.get(r).copied().unwrap_or(0.0);
        let (was, is) = (b.laid - a.laid, b.laid + b.moved[2] - a.laid - a.moved[2]);
        (along(b) - along(a)) / SPACING + 0.5 * (is * is - was * was) / (SPACING * SPACING)
            - 0.5 * span.curvature * (a.moved[2] + b.moved[2])
    }

    /// What each metre of the bed bears of the wheels' weight at a station beyond the track's own: Winkler's beam on its foundation.
    fn borne(&self, loads: &[Load]) -> impl Fn(f64) -> f64 + use<> {
        let bed = self.track.ballast.bearing.value();
        let beta = pow(bed / (4.0 * 2.0 * STEEL * self.track.inertia[1]), 0.25);
        let loads: Vec<(f64, f64)> = loads.iter().map(|l| (l.at.value(), l.down.value())).collect();
        move |s| {
            let bends = |&(at, down): &(f64, f64)| {
                let x = beta * fabs(s - at);
                0.5 * down * beta * exp(-x) * (cos(x) + sin(x))
            };
            loads.iter().map(bends).sum()
        }
    }

    /// Steps it by `dt` under `loads`.
    pub fn step(&mut self, dt: Seconds, loads: &[Load]) {
        let dt = dt.value();
        if dt.is_nan() || dt <= 0.0 {
            return;
        }
        let ballast = self.track.ballast;
        let borne = self.borne(loads);
        let own = self.track.mass.value() * 9.806_65;
        let holds: Vec<f64> = self
            .nodes
            .iter()
            .enumerate()
            .map(|(i, n)| {
                let (peak, limit) = (ballast.peak.value(), ballast.limit.value());
                let kept = limit + (peak - limit) * exp(-4.0 * n.dragged / ballast.past.value());
                SPACING * (kept + ballast.friction * borne(station(i)).max(-own)).max(0.0)
            })
            .collect();
        let mut pushed = vec![0.0; self.nodes.len()];
        for load in loads {
            let along = (load.at.value() / SPACING).max(0.0);
            let i = index(along);
            let ahead = along - libm::floor(along);
            for (k, share) in [(i, 1.0 - ahead), (i + 1, ahead)] {
                if let Some(slot) = pushed.get_mut(k) {
                    *slot += share * load.aside.value();
                }
            }
        }
        let before: Vec<Node> = self.nodes.clone();
        for node in &mut self.nodes {
            for (x, v) in node.moved.iter_mut().zip(node.speed) {
                *x += v * dt;
            }
        }
        // The last way it was moved, and how hard the forces pushed that way before.
        let mut last: Option<(Vec<f64>, f64)> = None;
        for _ in 0..TRIES {
            let mut band = Band::new(EACH * self.nodes.len());
            self.rails(&mut band);
            self.bends(&mut band);
            self.held(&mut band, (&before, dt), (&holds, &pushed));
            // Past the balance along that way by as much again as it was short of it, a sleeper that sticks and slips by turns: back to between.
            if let Some((way, was)) = last.take() {
                let now = band.along(&way);
                if now * was < 0.0 && fabs(now) > 0.5 * fabs(was) {
                    let back = now / (now - was);
                    self.shift(&way, -back);
                    continue;
                }
            }
            let off = band.off().to_vec();
            let way: Vec<f64> = band.solve().into_iter().map(|d| -d).collect();
            let was: f64 = off.iter().zip(&way).map(|(r, d)| r * d).sum();
            let most = self.shift(&way, 1.0);
            if most < NEAR {
                break;
            }
            last = Some((way, was));
        }
        self.settle(&before, dt, &holds);
    }

    /// Moves every sleeper `share` of `way`; the furthest any goes.
    fn shift(&mut self, way: &[f64], share: f64) -> f64 {
        let mut most = 0.0_f64;
        for (node, by) in self.nodes.iter_mut().zip(way.as_chunks::<EACH>().0) {
            for (x, d) in node.moved.iter_mut().zip(by) {
                *x += share * d;
                most = most.max(fabs(share * d));
            }
        }
        most
    }

    /// The rails' pull along themselves, and what it does to a track that lies bent.
    fn rails(&self, band: &mut Band) {
        let stiff = STEEL * self.track.area.value();
        for (i, (span, (a, b))) in self.spans.iter().zip(self.nodes.iter().zip(self.nodes.iter().skip(1))).enumerate() {
            let tilt = (b.laid + b.moved[2] - a.laid - a.moved[2]) / SPACING;
            for r in 0..2 {
                let (mut pull, mut gives, _) =
                    span.pulls(r, (Self::stretch(span, r, (a, b)) - GROWS * span.warmer, stiff));
                if pull > 0.0 && span.welds.get(r).is_some_and(Option::is_none) {
                    (pull, gives) = (0.0, 0.0);
                }
                let bow = 0.5 * SPACING * span.curvature;
                let by = [
                    (EACH * i + r, -1.0),
                    (EACH * i + 2, -tilt - bow),
                    (EACH * i + 3 + r, 1.0),
                    (EACH * i + 5, tilt - bow),
                ];
                for &(j, x) in &by {
                    band.push(j, pull * x);
                    for &(k, y) in by.iter().filter(|(k, _)| *k <= j) {
                        band.add(j, k, gives / SPACING * x * y);
                    }
                }
                band.spring((EACH * i + 2, EACH * i + 5), pull / SPACING);
            }
        }
    }

    /// The rails' own stiffness sideways, and the fastenings' that they turn in.
    fn bends(&self, band: &mut Band) {
        let stiff = 2.0 * STEEL * self.track.inertia[0] / (SPACING * SPACING * SPACING);
        let turns = self.track.turning / SPACING;
        let aside: Vec<f64> = self.nodes.iter().map(|n| n.moved[2]).collect();
        for (i, w) in aside.windows(3).enumerate() {
            let [a, b, c] = w else { continue };
            let bent = stiff * (a - 2.0 * b + c);
            let by = [(EACH * i + 2, 1.0), (EACH * i + 5, -2.0), (EACH * i + 8, 1.0)];
            for &(j, x) in &by {
                band.push(j, bent * x);
                for &(k, y) in by.iter().filter(|(k, _)| *k <= j) {
                    band.add(j, k, stiff * x * y);
                }
            }
        }
        for (i, w) in aside.windows(2).enumerate() {
            let [a, b] = w else { continue };
            band.push(EACH * i + 2, turns * (a - b));
            band.push(EACH * i + 5, turns * (b - a));
            band.spring((EACH * i + 2, EACH * i + 5), turns);
        }
    }

    /// The most the ballast holds each of a sleeper's three ways, and how stiffly.
    fn grips(&self, hold: f64) -> [(f64, f64); EACH] {
        let b = self.track.ballast;
        let along = (0.5 * SPACING * b.along.value(), 0.5 * SPACING * b.grip.value());
        [along, along, (hold / b.at.value(), hold)]
    }

    /// The ballast, the wheels' push and the track's own mass.
    fn held(&self, band: &mut Band, (before, dt): (&[Node], f64), (holds, pushed): (&[f64], &[f64])) {
        let last = self.nodes.len().saturating_sub(1);
        let mass = self.track.mass.value() * SPACING;
        for (i, ((node, was), (hold, push))) in self.nodes.iter().zip(before).zip(holds.iter().zip(pushed)).enumerate()
        {
            for (k, (stiff, most)) in self.grips(*hold).into_iter().enumerate() {
                let of = |x: &[f64; EACH]| x.get(k).copied().unwrap_or(0.0);
                let j = EACH * i + k;
                let trial = of(&node.held) + stiff * (of(&node.moved) - of(&was.moved));
                let slips = fabs(trial) > most;
                let heavy = if k == 2 { mass } else { 0.5 * mass };
                let speed = (of(&node.moved) - of(&was.moved)) / dt;
                let force = trial.clamp(-most, most) + heavy * (speed - of(&was.speed)) / dt;
                band.push(j, if k == 2 { force - push } else { force });
                band.add(j, j, heavy / (dt * dt) + if slips { 0.0 } else { stiff });
                if i == 0 || i == last {
                    band.hold(j);
                }
            }
        }
    }

    /// The step's end: its speeds, what slipped and the welds that broke.
    fn settle(&mut self, before: &[Node], dt: f64, holds: &[f64]) {
        let grips: Vec<_> = holds.iter().map(|&h| self.grips(h)).collect();
        for ((node, was), grips) in self.nodes.iter_mut().zip(before).zip(grips) {
            let ways = node.moved.iter().zip(was.moved).zip(&mut node.speed).zip(node.held.iter_mut().zip(grips));
            for (k, (((x, old), v), (held, (stiff, most)))) in ways.enumerate() {
                *v = (x - old) / dt;
                let trial = *held + stiff * (x - old);
                *held = trial.clamp(-most, most);
                if k == 2 && stiff > 0.0 {
                    node.dragged += fabs((trial - *held) / stiff);
                }
            }
        }
        let stiff = STEEL * self.track.area.value();
        let pulls: Vec<[_; 2]> = self
            .spans
            .iter()
            .zip(self.nodes.iter().zip(self.nodes.iter().skip(1)))
            .map(|(span, (a, b))| {
                [0, 1].map(|r| span.pulls(r, (Self::stretch(span, r, (a, b)) - GROWS * span.warmer, stiff)))
            })
            .collect();
        for (span, pulls) in self.spans.iter_mut().zip(pulls) {
            let rails = span.welds.iter_mut().zip(&mut span.pull).zip(&mut span.fish);
            for (((weld, slot), joint), (pull, _, now)) in rails.zip(pulls) {
                *joint = now;
                if weld.is_some_and(|bears| pull > bears) {
                    *weld = None;
                }
                *slot = if weld.is_none() { pull.min(0.0) } else { pull };
            }
        }
    }
}

/// What a rail with a clean break in it gapes by, held along by `grip` a metre and `colder` than it was laid: each side draws back until its
/// ballast holds it, `N² / (E A g)` over the two.
#[must_use]
pub fn gape(track: &Track, colder: DeltaKelvin) -> Meters {
    let stiff = STEEL * track.area.value();
    let pull = stiff * GROWS * colder.value();
    Meters::new(pull * pull / (stiff * 0.5 * track.ballast.grip.value()))
}

/// The push at which rails so much `warmer` stand straight, both together.
#[must_use]
pub fn push(track: &Track, warmer: DeltaKelvin) -> Newtons {
    Newtons::new(2.0 * STEEL * track.area.value() * GROWS * warmer.value())
}
