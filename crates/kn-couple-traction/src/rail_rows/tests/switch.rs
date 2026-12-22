//! A switch run through against its blades and met with them bent (`rail.md` §6.2), on RL-06's turnout.

use kn_align::{Piece, Plan, Pose as Place};
use kn_rail::creep::Railhead;
use kn_rail_network::{Edge, EdgeEnd, EdgeId, End, Event, Network, SwitchId, SwitchState};
use kn_units::{Meters, Radians, RadiansPerMeter};

use super::climb::table;
use super::wagon::{START, Wagon, placed};

pub const LEG: f64 = 40.0;

fn edge(network: &mut Network, start: (f64, f64, f64), piece: Piece) -> EdgeId {
    let pose = Place { x: Meters::new(start.0), z: Meters::new(start.1), heading: Radians::new(start.2) };
    let plan = Plan::new(pose, &[piece]).unwrap();
    network.add(Edge::level(plan, Meters::new(0.0), 0.0, Meters::new(1.435)).unwrap())
}

/// A straight run along `+x` through a turnout at `x = 40`, its normal leg the first 40 m, its toe leading on, and its
/// 190 m reverse leg curving away backwards from the toe towards `+z`.
pub fn trailing(state: SwitchState) -> (Network, EdgeId, EdgeId, SwitchId) {
    let mut network = Network::new();
    let normal = edge(&mut network, (0.0, 0.0, 0.0), Piece::Line { length: Meters::new(LEG) });
    let on = edge(&mut network, (LEG, 0.0, 0.0), Piece::Line { length: Meters::new(80.0) });
    // Heading back along −x from the toe, a turn to the plan's right goes to +z: the negative curvature.
    let arc = Piece::Arc { length: Meters::new(30.0), curvature: RadiansPerMeter::new(-1.0 / 190.0) };
    let reverse = edge(&mut network, (LEG, 0.0, core::f64::consts::PI), arc);
    let at = |edge, end| EdgeEnd { edge, end };
    let switch = network.turnout(at(on, End::Start), at(normal, End::Finish), at(reverse, End::Start));
    network.throw(switch, state);
    (network, normal, on, switch)
}

/// The wagon run from the normal leg over the toe at 8 m/s, and the rails' mean push on its leading wheelset towards
/// the track's left over the last 4 m before the toe.
fn run(state: SwitchState) -> (Wagon, SwitchId, f64) {
    let (network, normal, on, switch) = trailing(state);
    let mut w = placed(table(), (network, normal), (0.0, 0.0), 8.0, Railhead::Dry);
    let (mut sum, mut steps) = (0.0, 0.0);
    while w.along() < LEG + 12.0 {
        w.step();
        if let Some(lead) = w.sets.first()
            && lead.cursor().edge == normal
            && lead.cursor().station.value() > LEG - 4.0
        {
            sum += lead.pushes().iter().map(|p| p.dot(w.lateral)).sum::<f64>();
            steps += 1.0;
        }
        for set in &mut w.sets {
            set.wear_track(&mut w.network);
        }
    }
    assert!(w.sets.iter().all(|s| s.cursor().edge == on));
    (w, switch, sum / steps)
}

/// Set for it, the wagon rolls through and leaves the switch as it was. Set against it, the first wheelset forces the
/// blades, held over against its stock rail, away from the reverse leg, by their 60 kN; and the switch is bent.
#[test]
fn running_through_bends_the_blades() {
    let (w, switch, quiet) = run(SwitchState::Normal);
    assert_eq!(w.network.switch(switch).unwrap().state, SwitchState::Normal);
    assert!(w.sets.iter().all(|s| s.event().is_none() && !s.derailed()));
    let (w, switch, held) = run(SwitchState::Reverse);
    eprintln!("set right: {quiet:.0} N across; forced: {held:.0} N to the left");
    assert_eq!(w.network.switch(switch).unwrap().state, SwitchState::Damaged);
    assert_eq!(w.sets.first().unwrap().event(), Some(Event::RanThrough(switch)));
    assert!(w.sets.iter().all(|s| !s.derailed()));
    // The blades push it towards −z, the track's right; the right rail pushes back to the left.
    assert!(quiet.abs() < 1.0, "{quiet}");
    assert!(held > 40e3 && held < 80e3, "{held}");
}

/// A straight approach to the toe of a turnout at `x = 40`, its normal leg straight on, its reverse a 190 m curve.
pub fn facing() -> (Network, EdgeId, SwitchId) {
    let mut network = Network::new();
    let approach = edge(&mut network, (0.0, 0.0, 0.0), Piece::Line { length: Meters::new(LEG) });
    let normal = edge(&mut network, (LEG, 0.0, 0.0), Piece::Line { length: Meters::new(40.0) });
    let arc = Piece::Arc { length: Meters::new(40.0), curvature: RadiansPerMeter::new(1.0 / 190.0) };
    let reverse = edge(&mut network, (LEG, 0.0, 0.0), arc);
    let at = |edge, end| EdgeEnd { edge, end };
    let switch = network.turnout(at(approach, End::Finish), at(normal, End::Start), at(reverse, End::Start));
    (network, approach, switch)
}

/// Met from its toe with the blades bent, the switch gives neither wheelset a rail to follow.
#[test]
fn bent_blades_derail_a_wagon_at_the_toe() {
    let (mut network, approach, switch) = facing();
    network.damage(switch);
    let mut w = placed(table(), (network, approach), (0.0, 0.0), 8.0, Railhead::Dry);
    while w.along() < LEG - 4.0 {
        w.step();
    }
    assert!(w.sets.iter().all(|s| !s.derailed()), "derailed before the toe, from {START}");
    for _ in 0..240 {
        w.step();
    }
    assert!(w.sets.iter().all(crate::Wheelset::derailed));
    assert_eq!(w.sets.first().unwrap().event(), Some(Event::Split(switch)));
}
