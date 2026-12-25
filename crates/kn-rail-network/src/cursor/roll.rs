//! The cursor and its roll.

use kn_units::Meters;
use serde::{Deserialize, Serialize};

use crate::graph::{EdgeEnd, EdgeId, End, Leg, Link, Network, SwitchId, SwitchState};

/// Which way along its edge a cursor faces.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Heading {
    /// Towards rising station.
    Up,
    /// Towards falling station.
    Down,
}

/// What a roll met on the way.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Event {
    /// It reached a buffer stop and stopped there.
    Buffer,
    /// It reached an end that meets nothing, and stopped there.
    Open,
    /// It met a facing switch whose blades are neither normal nor reverse, and stopped at the toe.
    Split(SwitchId),
    /// It ran through a trailing switch set for the other leg.
    RanThrough(SwitchId),
}

/// A wheel's place on the network.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Cursor {
    /// The edge it is on.
    pub edge: EdgeId,
    /// Its station along that edge.
    pub station: Meters,
    /// Which way it faces.
    pub heading: Heading,
}

/// No roll in one step crosses this many nodes.
const CROSSINGS: u32 = 64;

impl Cursor {
    /// The cursor having rolled `distance` forwards (backwards when negative) on `network`, and what it met: the first
    /// switch it ran through, or else what stopped it. A roll that stops early stops at the end it met.
    #[must_use]
    pub fn roll(self, network: &Network, distance: Meters) -> (Cursor, Option<Event>) {
        let (mut here, mut left) =
            if distance.value() < 0.0 { (self.turned(), -distance.value()) } else { (self, distance.value()) };
        let backwards = distance.value() < 0.0;
        let mut event = None;
        for _ in 0..CROSSINGS {
            let Some(edge) = network.edge(here.edge) else { break };
            let length = edge.length().value();
            let s = here.station.value();
            let room = match here.heading {
                Heading::Up => length - s,
                Heading::Down => s,
            };
            if left <= room {
                here.station = Meters::new(match here.heading {
                    Heading::Up => s + left,
                    Heading::Down => s - left,
                });
                break;
            }
            left -= room;
            let end = match here.heading {
                Heading::Up => End::Finish,
                Heading::Down => End::Start,
            };
            here.station = Meters::new(if end == End::Finish { length } else { 0.0 });
            let (next, met) = cross(network, EdgeEnd { edge: here.edge, end });
            // A stop is met again at the next roll; a switch run through is told of once.
            if !matches!(event, Some(Event::RanThrough(_))) {
                event = met.or(event);
            }
            match next {
                Some(entry) => here = entry,
                None => break,
            }
        }
        (if backwards { here.turned() } else { here }, event)
    }

    /// The same place, facing the other way.
    #[must_use]
    pub fn turned(self) -> Cursor {
        let heading = match self.heading {
            Heading::Up => Heading::Down,
            Heading::Down => Heading::Up,
        };
        Cursor { heading, ..self }
    }
}

/// Entering edge end `at` from outside: the cursor at that end, facing into the edge.
fn enter(network: &Network, at: EdgeEnd) -> Option<Cursor> {
    let edge = network.edge(at.edge)?;
    Some(match at.end {
        End::Start => Cursor { edge: at.edge, station: Meters::new(0.0), heading: Heading::Up },
        End::Finish => Cursor { edge: at.edge, station: edge.length(), heading: Heading::Down },
    })
}

/// Leaving by edge end `from`: where the cursor goes next, and what it met.
fn cross(network: &Network, from: EdgeEnd) -> (Option<Cursor>, Option<Event>) {
    match network.link(from) {
        Link::Open => (None, Some(Event::Open)),
        Link::Buffer => (None, Some(Event::Buffer)),
        Link::Joint(other) => (enter(network, other), None),
        Link::Turnout(id, leg) => {
            let Some(sw) = network.switch(id) else { return (None, Some(Event::Open)) };
            match leg {
                Leg::Toe => match sw.state {
                    SwitchState::Normal => (enter(network, sw.normal), None),
                    SwitchState::Reverse => (enter(network, sw.reverse), None),
                    SwitchState::Moving(_) | SwitchState::Damaged => (None, Some(Event::Split(id))),
                },
                Leg::Normal | Leg::Reverse => {
                    let set_for = match sw.state {
                        SwitchState::Normal => Some(Leg::Normal),
                        SwitchState::Reverse => Some(Leg::Reverse),
                        SwitchState::Moving(_) | SwitchState::Damaged => None,
                    };
                    let event = if set_for == Some(leg) { None } else { Some(Event::RanThrough(id)) };
                    (enter(network, sw.toe), event)
                }
            }
        }
    }
}
