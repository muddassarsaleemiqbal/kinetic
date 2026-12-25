//! A cursor through joints, a turnout both ways, and buffer stops.

use kn_units::Meters;

use super::*;
use crate::graph::tests::{diverging, straight};
use crate::graph::{EdgeEnd, EdgeId, End, Network, SwitchId, SwitchState};

fn m(v: f64) -> Meters {
    Meters::new(v)
}

/// Approach (0) into a turnout to normal (1) and reverse (2), normal joined on to a siding (3); buffers at the far
/// ends.
fn yard() -> (Network, SwitchId) {
    let mut net = Network::new();
    let approach = net.add(straight((0.0, 0.0), 0.0, 50.0));
    let normal = net.add(straight((50.0, 0.0), 0.0, 30.0));
    let reverse = net.add(diverging((50.0, 0.0)));
    let siding = net.add(straight((80.0, 0.0), 0.0, 20.0));
    let start = |edge| EdgeEnd { edge, end: End::Start };
    let finish = |edge| EdgeEnd { edge, end: End::Finish };
    let sw = net.turnout(finish(approach), start(normal), start(reverse));
    net.join(finish(normal), start(siding));
    net.buffer(start(approach));
    net.buffer(finish(reverse));
    net.buffer(finish(siding));
    (net, sw)
}

fn at(edge: u32, station: f64, heading: Heading) -> Cursor {
    Cursor { edge: EdgeId(edge), station: m(station), heading }
}

fn near(a: Cursor, b: Cursor) -> bool {
    a.edge == b.edge && a.heading == b.heading && (a.station - b.station).value().abs() < 1e-12
}

#[test]
fn a_facing_wheel_takes_the_leg_the_blades_are_set_for() {
    let (mut net, sw) = yard();
    let (c, e) = at(0, 45.0, Heading::Up).roll(&net, m(10.0));
    assert!(near(c, at(1, 5.0, Heading::Up)) && e.is_none(), "{c:?}");
    // On through the plain joint to the siding.
    let (c, e) = at(0, 45.0, Heading::Up).roll(&net, m(40.0));
    assert!(near(c, at(3, 5.0, Heading::Up)) && e.is_none());
    net.throw(sw, SwitchState::Reverse);
    let (c, _) = at(0, 45.0, Heading::Up).roll(&net, m(10.0));
    assert!(near(c, at(2, 5.0, Heading::Up)));
    // Points half thrown: it stops at the toe and reports the split.
    net.throw(sw, SwitchState::Moving(0.5));
    let (c, e) = at(0, 45.0, Heading::Up).roll(&net, m(10.0));
    assert!(near(c, at(0, 50.0, Heading::Up)) && e == Some(Event::Split(sw)));
}

#[test]
fn a_trailing_wheel_runs_through_and_buffers_stop_it() {
    let (mut net, sw) = yard();
    // From the reverse leg with the blades set normal: it reaches the toe and on down the approach, running through.
    let (c, e) = at(2, 5.0, Heading::Down).roll(&net, m(15.0));
    assert!(near(c, at(0, 40.0, Heading::Down)) && e == Some(Event::RanThrough(sw)), "{c:?}");
    net.damage(sw);
    // A damaged switch stays damaged, and splits facing traffic.
    net.throw(sw, SwitchState::Normal);
    assert_eq!(net.switch(sw).map(|s| s.state), Some(SwitchState::Damaged));
    let (_, e) = at(0, 45.0, Heading::Up).roll(&net, m(10.0));
    assert_eq!(e, Some(Event::Split(sw)));
    // Run through and at the buffer stop beyond in one roll: the switch is told of, the stop at the next roll.
    let (mut net, sw) = yard();
    let (c, e) = at(2, 5.0, Heading::Down).roll(&net, m(80.0));
    assert!(near(c, at(0, 0.0, Heading::Down)) && e == Some(Event::RanThrough(sw)), "{c:?} {e:?}");
    assert_eq!(c.roll(&net, m(1.0)).1, Some(Event::Buffer));
    net.damage(sw);
    // A buffer stop.
    let (c, e) = at(0, 3.0, Heading::Down).roll(&net, m(10.0));
    assert!(near(c, at(0, 0.0, Heading::Down)) && e == Some(Event::Buffer));
}

#[test]
fn rolling_back_retraces_the_roll() {
    let (net, _) = yard();
    let start = at(0, 45.0, Heading::Up);
    let (there, _) = start.roll(&net, m(42.5));
    assert!(near(there, at(3, 7.5, Heading::Up)));
    let (back, e) = there.roll(&net, m(-42.5));
    assert!(near(back, start) && e.is_none(), "{back:?}");
}
