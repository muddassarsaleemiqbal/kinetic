//! The graph: edges, what each of their ends meets, the turnouts, the check rails and the fastenings.

use kn_units::{Meters, Newtons, NewtonsPerMeter};
use serde::{Deserialize, Serialize};

use super::bed::Bed;
use super::edge::{Edge, Frame};
use super::heads::Heads;
use super::joints::{Jointed, Joints};
use super::rough::{Lie, Rough, Roughness};
use super::slew::Slewed;

/// An edge's number in its network.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct EdgeId(pub u32);

/// A switch's number in its network.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct SwitchId(pub u32);

/// Which end of an edge: where its station is zero, or where it is the edge's length.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum End {
    /// Station zero.
    Start,
    /// Station at the edge's length.
    Finish,
}

/// One end of one edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct EdgeEnd {
    /// The edge.
    pub edge: EdgeId,
    /// Which end.
    pub end: End,
}

/// A turnout's three legs.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Leg {
    /// The single end, where facing traffic meets the blades' tips.
    Toe,
    /// The straight or main route.
    Normal,
    /// The diverging route.
    Reverse,
}

/// Where a switch's blades are.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum SwitchState {
    /// Set for the normal route.
    Normal,
    /// Set for the reverse route.
    Reverse,
    /// Between the two, this fraction of the way from normal to reverse.
    Moving(f64),
    /// Bent by a wheel run through it against its blades.
    Damaged,
}

/// A turnout.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Switch {
    /// The edge end at the toe.
    pub toe: EdgeEnd,
    /// The edge end on the normal route.
    pub normal: EdgeEnd,
    /// The edge end on the reverse route.
    pub reverse: EdgeEnd,
    /// Its blades.
    pub state: SwitchState,
}

impl Switch {
    /// The edge end of leg `leg`.
    #[must_use]
    pub fn leg(&self, leg: Leg) -> EdgeEnd {
        match leg {
            Leg::Toe => self.toe,
            Leg::Normal => self.normal,
            Leg::Reverse => self.reverse,
        }
    }
}

/// What an edge's end meets.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Link {
    /// Nothing yet: a network still being built.
    Open,
    /// A buffer stop.
    Buffer,
    /// Another edge's end, at a plain joint.
    Joint(EdgeEnd),
    /// A turnout, at this leg.
    Turnout(SwitchId, Leg),
}

/// Which rail of a track, looking along its stations.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Side {
    /// On the side positive curvature turns to.
    Inner,
    /// On the other.
    Outer,
}

/// A check rail beside a running rail across a crossing's gap, guiding the back of the flange of the wheel on that
/// rail, so the wheel on the other rail cannot reach the crossing's nose ([`Crossing`]).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct CheckRail {
    /// The edge it lies along.
    pub edge: EdgeId,
    /// Where it begins.
    pub from: Meters,
    /// Where it ends.
    pub to: Meters,
    /// The running rail it lies beside.
    pub side: Side,
    /// The gap between its face and that running rail's gauge face (the flangeway).
    pub gap: Meters,
    /// How much of its length at either end flares away from the rail, wider by [`CheckRail::FLARED`] at its tip.
    #[serde(default)]
    pub flare: Meters,
    /// Whether its first and its last end are cut square instead, where another track's flangeway goes through it.
    #[serde(default)]
    pub square: [bool; 2],
}

impl CheckRail {
    /// How much wider its flangeway is at its flared tips than between them: 25 mm, 1 in 60 over a 1.5 m flare. A choice of
    /// this design.
    pub const FLARED: Meters = Meters::new(0.025);

    /// The flangeway at `station`.
    #[must_use]
    pub fn gap_at(&self, station: Meters) -> Meters {
        let ends = [station - self.from, self.to - station].into_iter().zip(self.square);
        let end = ends.filter(|(_, square)| !square).fold(f64::INFINITY, |e, (off, _)| e.min(off.value())).max(0.0);
        let flare = self.flare.value();
        let share = if end < flare { 1.0 - end / flare } else { 0.0 };
        self.gap + Self::FLARED * share
    }
}

/// A crossing's gap: where a running rail breaks over a frog's throat, before the nose beyond it (`rail.md` §6.2).
/// Across it that rail has no gauge face, so nothing on that side holds a wheel's flange, and a wheelset shifted far
/// enough towards it carries its wheel's flange past the nose's gauge line: the wheel picks the nose. A check rail
/// beside the other running rail ([`CheckRail`]) holds the wheelset back by the back of its other wheel's flange.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Crossing {
    /// The edge it lies along.
    pub edge: EdgeId,
    /// Where the running rail breaks (the frog's throat).
    pub from: Meters,
    /// Where the nose's running edge begins.
    pub to: Meters,
    /// The running rail that breaks.
    pub side: Side,
    /// How far a wheel sinks midway across, from the wing rail that leaves it to the nose that takes it.
    #[serde(default)]
    pub dip: Meters,
}

impl Crossing {
    /// How far below its rail a wheel runs at `station`: down in a straight line to the middle and up again.
    #[must_use]
    pub fn sag(&self, station: Meters) -> Meters {
        let half = 0.5 * (self.to - self.from).value();
        let off = (station - self.middle()).value().abs();
        if half > 0.0 && off < half { self.dip * (1.0 - off / half) } else { Meters::new(0.0) }
    }

    /// Its middle, where the nose takes the wheel.
    #[must_use]
    pub fn middle(&self) -> Meters {
        (self.from + self.to) * 0.5
    }

    /// The angle the wheel's path is bent up by there.
    #[must_use]
    pub fn angle(&self) -> f64 {
        let long = (self.to - self.from).value();
        if long > 0.0 { 4.0 * self.dip.value() / long } else { 0.0 }
    }
}

/// A fault the network's check finds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Fault {
    /// An edge end meets nothing.
    Open(EdgeEnd),
    /// Two ends that meet are this far apart.
    Gap(EdgeEnd, EdgeEnd, Meters),
    /// Two ends that meet differ in heading by this much (radians, after turning one round).
    Kink(EdgeEnd, EdgeEnd, f64),
}

/// A track network.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Network {
    edges: Vec<Edge>,
    links: Vec<[Link; 2]>,
    switches: Vec<Switch>,
    checks: Vec<CheckRail>,
    #[serde(default)]
    pub(super) crossings: Vec<Crossing>,
    /// Track pushed off its line (`slew.rs`).
    #[serde(default)]
    pub(super) slewed: Vec<Slewed>,
    #[serde(default)]
    beds: Vec<Bed>,
    #[serde(default)]
    joints: Vec<Jointed>,
    #[serde(default)]
    rough: Vec<Rough>,
    #[serde(default)]
    heads: Vec<Heads>,
}

fn slot(end: End) -> usize {
    match end {
        End::Start => 0,
        End::Finish => 1,
    }
}

impl Network {
    /// An empty network.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds an edge, both its ends open.
    pub fn add(&mut self, edge: Edge) -> EdgeId {
        let id = EdgeId(u32::try_from(self.edges.len()).unwrap_or(u32::MAX));
        self.edges.push(edge);
        self.links.push([Link::Open, Link::Open]);
        id
    }

    /// The edge `id`.
    #[must_use]
    pub fn edge(&self, id: EdgeId) -> Option<&Edge> {
        self.edges.get(usize::try_from(id.0).ok()?)
    }

    /// What edge end `at` meets.
    #[must_use]
    pub fn link(&self, at: EdgeEnd) -> Link {
        let Some(pair) = usize::try_from(at.edge.0).ok().and_then(|i| self.links.get(i)) else { return Link::Open };
        pair.get(slot(at.end)).copied().unwrap_or(Link::Open)
    }

    fn set(&mut self, at: EdgeEnd, link: Link) {
        if let Some(pair) = usize::try_from(at.edge.0).ok().and_then(|i| self.links.get_mut(i))
            && let Some(l) = pair.get_mut(slot(at.end))
        {
            *l = link;
        }
    }

    /// Joins two edge ends at a plain joint.
    pub fn join(&mut self, a: EdgeEnd, b: EdgeEnd) {
        self.set(a, Link::Joint(b));
        self.set(b, Link::Joint(a));
    }

    /// Ends an edge at a buffer stop.
    pub fn buffer(&mut self, at: EdgeEnd) {
        self.set(at, Link::Buffer);
    }

    /// Lays a turnout, its blades set normal.
    pub fn turnout(&mut self, toe: EdgeEnd, normal: EdgeEnd, reverse: EdgeEnd) -> SwitchId {
        let id = SwitchId(u32::try_from(self.switches.len()).unwrap_or(u32::MAX));
        self.switches.push(Switch { toe, normal, reverse, state: SwitchState::Normal });
        self.set(toe, Link::Turnout(id, Leg::Toe));
        self.set(normal, Link::Turnout(id, Leg::Normal));
        self.set(reverse, Link::Turnout(id, Leg::Reverse));
        id
    }

    /// The switch `id`.
    #[must_use]
    pub fn switch(&self, id: SwitchId) -> Option<&Switch> {
        self.switches.get(usize::try_from(id.0).ok()?)
    }

    /// Sets switch `id`'s blades; a damaged switch stays damaged.
    pub fn throw(&mut self, id: SwitchId, state: SwitchState) {
        if let Some(sw) = usize::try_from(id.0).ok().and_then(|i| self.switches.get_mut(i))
            && sw.state != SwitchState::Damaged
        {
            sw.state = state;
        }
    }

    /// Marks switch `id` damaged, as a wheel run through it against its blades leaves it.
    pub fn damage(&mut self, id: SwitchId) {
        if let Some(sw) = usize::try_from(id.0).ok().and_then(|i| self.switches.get_mut(i)) {
            sw.state = SwitchState::Damaged;
        }
    }

    /// Adds a check rail.
    pub fn check_rail(&mut self, check: CheckRail) {
        self.checks.push(check);
    }

    /// The check rails along edge `edge` at station `station`.
    pub fn checks_at(&self, edge: EdgeId, station: Meters) -> impl Iterator<Item = &CheckRail> {
        self.checks.iter().filter(move |c| c.edge == edge && c.from <= station && station <= c.to)
    }

    /// The check rails, all of them.
    #[must_use]
    pub fn checks(&self) -> &[CheckRail] {
        &self.checks
    }

    /// Takes every check rail up.
    pub fn lift_checks(&mut self) {
        self.checks.clear();
    }

    /// The crossings' gaps, all of them.
    #[must_use]
    pub fn crossings(&self) -> &[Crossing] {
        &self.crossings
    }

    /// Adds a crossing's gap.
    pub fn crossing(&mut self, crossing: Crossing) {
        self.crossings.push(crossing);
    }

    /// The crossings' gaps along edge `edge` at station `station`.
    pub fn crossings_at(&self, edge: EdgeId, station: Meters) -> impl Iterator<Item = &Crossing> {
        self.crossings.iter().filter(move |c| c.edge == edge && c.from <= station && station <= c.to)
    }

    /// Holds edge `edge`'s rails sideways on fastenings of stiffness `stiffness` that give past `yield_load`, in place
    /// of any it had. An edge with none holds its rails rigidly. False where there is no such edge.
    pub fn fasten(&mut self, edge: EdgeId, stiffness: NewtonsPerMeter, yield_load: Newtons) -> bool {
        let Some(length) = self.edge(edge).map(Edge::length) else { return false };
        self.beds.retain(|b| b.edge != edge);
        self.beds.push(Bed::new(edge, length, stiffness, yield_load));
        true
    }

    /// Edge `edge`'s fastenings.
    #[must_use]
    pub fn bed(&self, edge: EdgeId) -> Option<&Bed> {
        self.beds.iter().find(|b| b.edge == edge)
    }

    /// Edge `edge`'s fastenings, to spread.
    pub fn bed_mut(&mut self, edge: EdgeId) -> Option<&mut Bed> {
        self.beds.iter_mut().find(|b| b.edge == edge)
    }

    /// Gives edge `edge`'s rails joints, in place of any they had. An edge with none is welded. False where there is no
    /// such edge.
    pub fn joint(&mut self, edge: EdgeId, joints: Joints) -> bool {
        self.joints.retain(|j| j.edge != edge);
        let known = self.edge(edge).is_some();
        if known {
            self.joints.push(Jointed { edge, joints });
        }
        known
    }

    /// Edge `edge`'s rail joints.
    #[must_use]
    pub fn joints(&self, edge: EdgeId) -> Option<&Joints> {
        self.joints.iter().find(|j| j.edge == edge).map(|j| &j.joints)
    }

    /// Lays edge `edge` as rough as `roughness` has it, in place of any it had. An edge with none lies true. False where
    /// there is no such edge.
    pub fn roughen(&mut self, edge: EdgeId, roughness: Roughness) -> bool {
        self.rough.retain(|r| r.edge != edge);
        let known = self.edge(edge).is_some();
        if known {
            self.rough.push(Rough { edge, roughness });
        }
        known
    }

    /// How `side`'s rail of edge `edge` lies off its line at `station`; `None` on an edge that lies true.
    #[must_use]
    pub fn lie(&self, edge: EdgeId, side: Side, station: Meters) -> Option<Lie> {
        let length = self.edge(edge)?.length();
        let settled = self.rough.iter().find(|r| r.edge == edge).map(|r| r.roughness.lie(side, station, length));
        let Some(slewed) = self.slewed.iter().find(|s| s.edge == edge) else { return settled };
        let lie = settled.unwrap_or_default();
        Some(Lie { aside: lie.aside + slewed.aside(station), ..lie })
    }

    /// Keeps what lies on edge `edge`'s rail heads from now on, clean and dry, in place of what lay there. The heads of an
    /// edge that keeps none are as the wheelset's caller says. False where there is no such edge.
    pub fn keep_heads(&mut self, edge: EdgeId) -> bool {
        let Some(length) = self.edge(edge).map(Edge::length) else { return false };
        self.heads.retain(|h| h.edge != edge);
        self.heads.push(Heads::new(edge, length));
        true
    }

    /// Edge `edge`'s rail heads.
    #[must_use]
    pub fn heads(&self, edge: EdgeId) -> Option<&Heads> {
        self.heads.iter().find(|h| h.edge == edge)
    }

    /// Edge `edge`'s rail heads, to lay a film or sand on.
    pub fn heads_mut(&mut self, edge: EdgeId) -> Option<&mut Heads> {
        self.heads.iter_mut().find(|h| h.edge == edge)
    }

    /// The frame at an edge end, its tangent pointing out of the edge.
    fn outward(&self, at: EdgeEnd) -> Option<Frame> {
        let edge = self.edge(at.edge)?;
        let mut frame = edge.frame(match at.end {
            End::Start => Meters::new(0.0),
            End::Finish => edge.length(),
        });
        if at.end == End::Start {
            frame.tangent = frame.tangent.map(|t| -t);
        }
        Some(frame)
    }

    /// Every end left open, and every pair of ends that meet more than `gap` apart or out of line by more than
    /// `kink` radians.
    #[must_use]
    pub fn check(&self, gap: Meters, kink: f64) -> Vec<Fault> {
        let mut faults = Vec::new();
        let mut pairs: Vec<(EdgeEnd, EdgeEnd)> = Vec::new();
        for (i, pair) in self.links.iter().enumerate() {
            let edge = EdgeId(u32::try_from(i).unwrap_or(u32::MAX));
            for (end, link) in [End::Start, End::Finish].into_iter().zip(pair.iter()) {
                let here = EdgeEnd { edge, end };
                match *link {
                    Link::Open => faults.push(Fault::Open(here)),
                    // Each joint once, from the end that sorts first.
                    Link::Joint(other) if (other.edge, slot(other.end)) > (edge, slot(end)) => {
                        pairs.push((here, other))
                    }
                    Link::Joint(_) => {}
                    Link::Turnout(id, Leg::Normal | Leg::Reverse) => {
                        if let Some(sw) = self.switch(id) {
                            pairs.push((here, sw.toe));
                        }
                    }
                    Link::Buffer | Link::Turnout(_, Leg::Toe) => {}
                }
            }
        }
        for (a, b) in pairs {
            let (Some(fa), Some(fb)) = (self.outward(a), self.outward(b)) else { continue };
            let d: f64 = fa.position.iter().zip(fb.position.iter()).map(|(p, q)| (*p - *q).value().powi(2)).sum();
            if d.sqrt() > gap.value() {
                faults.push(Fault::Gap(a, b, Meters::new(d.sqrt())));
            }
            // Ends that meet point opposite ways: their outward tangents sum to nothing.
            let s: f64 = fa.tangent.iter().zip(fb.tangent.iter()).map(|(p, q)| (p + q).powi(2)).sum();
            let off = 2.0 * libm::asin((s.sqrt() / 2.0).min(1.0));
            if off > kink {
                faults.push(Fault::Kink(a, b, off));
            }
        }
        faults
    }
}
