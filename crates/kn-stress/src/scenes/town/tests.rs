//! The ×100 tier: its sizes are 100 times the first game's biggest, and its town is one system that a fault takes only
//! the faulted street from.

use kn_net::ac::{Breaker, FaultKind};
use kn_net::{Element, Network, Scalar};

use crate::composite::Part;
use crate::scenes::machine::coupled_world;
use crate::{Kind, Stage, build};

/// How many of `net`'s elements are named `name`.
fn count<S: Scalar>(net: &Network<S>, name: &str) -> usize {
    let mut state = String::new();
    (0..net.element_count())
        .filter(|&i| {
            state.clear();
            net.element_state(i, &mut state);
            state.starts_with(name)
        })
        .count()
}

/// Plan 17.1a's row for each: 12,800 power cables in one harness, 8,300 cables on one AC system, 8,500 hoses in one
/// machine's hydraulics.
#[test]
fn the_tier_is_a_hundred_times_the_first_games_biggest() {
    let lines = |kind, scale, name| -> usize {
        let mut scene = build(kind, scale, 1);
        if kind == Kind::Town {
            scene.step();
            assert_eq!(scene.stages().iter().flat_map(|s| s.ac.iter()).map(|c| c.net.parts()).sum::<usize>(), 1);
        }
        let stages = scene.stages();
        let dc: usize = stages.iter().flat_map(|s| s.nets.iter()).map(|c| count(&c.net, name)).sum();
        dc + stages.iter().flat_map(|s| s.ac.iter()).map(|c| count(&c.net, name)).sum::<usize>()
    };
    for (kind, scale) in Kind::HUNDREDFOLD {
        assert!(kind.is_hundredfold(scale) && Kind::by_name(kind.name()) == Some(kind), "{}", kind.name());
    }
    assert!(Kind::Harness.is_hundredfold(6) && lines(Kind::Harness, 6, "Cable") >= 12_800);
    assert_eq!(lines(Kind::Town, 1, "Line"), 8_338);
    let hoses = lines(Kind::Hydraulics, 16, "Hose");
    assert!(hoses >= 8_000, "{hoses} hoses");
}

/// The third home of every street is within EN 50160's 10 % of 230 V; a three-phase fault in one street opens that street's own breaker and no
/// other in the town, and the rest go on within it.
#[test]
fn a_towns_fault_takes_one_street() {
    let mut stage = Stage::new(coupled_world());
    let mut town = super::add(&mut stage, 1, 1).quiet();
    let faulted = 57;
    let open = |stage: &Stage, breakers: &[kn_net::Handle<Breaker>]| -> Vec<usize> {
        let net = &stage.ac[0].net;
        breakers.iter().enumerate().filter(|(_, b)| !net.get(**b).unwrap().closed()).map(|(i, _)| i).collect()
    };
    for step in 0..12 {
        if step == 4 {
            let fault = town.faults()[faulted];
            stage.ac[0].net.get_mut(fault).unwrap().kind = FaultKind::ThreePhase;
        }
        town.control(&mut stage, 0.0, step);
        stage.step();
        assert_eq!(stage.solve_faults(), (0, 0), "step {step}");
        if step == 3 {
            assert_eq!(open(&stage, &town.breakers), Vec::<usize>::new());
        }
        if step == 3 || step == 11 {
            let net = &stage.ac[0].net;
            let mut lowest = f64::INFINITY;
            for (street, fault) in town.faults().iter().enumerate() {
                if street == faulted && step == 11 {
                    continue;
                }
                let [a, b, c, n] = net.get(*fault).unwrap().terminals() else { panic!("a fault has four terminals") };
                for phase in [a, b, c] {
                    let volts = (net.potential(*phase) - net.potential(*n)).abs();
                    assert!((volts / 230.0 - 1.0).abs() < 0.1, "street {street}: {volts} V at step {step}");
                    lowest = lowest.min(volts);
                }
            }
            assert!(lowest < 230.9, "the town draws no current");
        }
    }
    // Two breakers a street, its head's first.
    assert_eq!(open(&stage, &town.breakers), vec![2 * faulted]);
}
