//! The Norton handoff against hand calculations: a Thevenin source into a load, DC and AC, and its sensitivity.

use kn_math::Complex;
use kn_units::Seconds;

use super::*;
use crate::{Domain, Network};

const DT: Seconds = Seconds::new(1.0 / 240.0);

#[test]
fn a_thevenin_line_into_a_load_divides_and_its_sensitivity_is_the_two_in_parallel() {
    let (e, r, load) = (12.6, 0.02, 0.5);
    let mut net = Network::<f64>::default();
    let pos = net.node(Domain::Electric);
    let mut source = Norton::new(&[pos, Node::REFERENCE]).sensitive();
    source.set(NortonEquivalent::thevenin(e, r).unwrap());
    let source = net.add(source);
    let mut sink = Norton::new(&[pos, Node::REFERENCE]);
    sink.set(NortonEquivalent::two_terminal(1.0 / load, 0.0));
    let sink = net.add(sink);
    net.step(DT).unwrap();
    let v = net.get(source).unwrap().potentials()[0];
    let i = net.get(source).unwrap().currents()[0];
    println!("{v:.6} V, {i:.6} A");
    assert!((v - e * load / (r + load)).abs() < 1e-9);
    assert!((i - e / (r + load)).abs() < 1e-9);
    assert!((net.get(sink).unwrap().currents()[0] + i).abs() < 1e-9, "what one pushes out the other takes in");
    // One more ampere out of the source's positive terminal raises it by the two in parallel.
    let mut dv = Vec::new();
    net.solve(DT).unwrap();
    assert!(net.response(source, &[1.0, 0.0], &mut dv));
    let z = r * load / (r + load);
    assert!((dv[0] - z).abs() < 1e-12 * z.max(1.0), "{} against {z}", dv[0]);
    assert_eq!(dv[1], 0.0);
    // The load did not ask: its part answers for it only through the source.
    assert!(!net.response(sink, &[1.0, 0.0], &mut dv));
    assert!(dv.iter().all(|&x| x == 0.0));
    assert!(NortonEquivalent::thevenin(e, 0.0).is_none());
}

#[test]
fn an_ac_source_behind_its_impedance_into_a_load_and_its_sensitivity() {
    let e = Complex::polar(230.0, 0.3);
    let (z, zl) = (Complex::new(0.1, 0.5), Complex::new(10.0, 2.0));
    let mut net = Network::<Complex>::default();
    let a = net.node(Domain::Electric);
    let mut source = Norton::new(&[a, Node::REFERENCE]).sensitive();
    source.set(NortonEquivalent::thevenin(e, z).unwrap());
    let source = net.add(source);
    let mut sink = Norton::new(&[a, Node::REFERENCE]);
    sink.set(NortonEquivalent::two_terminal(Complex::ONE / zl, Complex::ZERO));
    net.add(sink);
    net.step(DT).unwrap();
    let v = net.get(source).unwrap().potentials()[0];
    let want = e * zl / (z + zl);
    assert!((v - want).abs() < 1e-9 * want.abs(), "{v:?} against {want:?}");
    let mut dv = Vec::new();
    net.solve(DT).unwrap();
    assert!(net.response(source, &[Complex::ONE, Complex::ZERO], &mut dv));
    let parallel = z * zl / (z + zl);
    assert!((dv[0] - parallel).abs() < 1e-12, "{:?} against {parallel:?}", dv[0]);
}

#[test]
fn a_multi_port_equivalent_stamps_its_coupling_and_its_branches_are_declared_only_for_one_pair() {
    // A two-port of a series branch between its terminals and a shunt at the first: f = Y v − I by hand.
    let mut eq = NortonEquivalent::<f64>::open(3);
    eq.add_branch(0, 1, 2.0);
    eq.add_admittance(0, 0, 0.5);
    eq.add_source(0, 2, 3.0);
    let mut f = [0.0; 3];
    eq.flows(&[1.0, -1.0, 0.0], &mut f);
    assert_eq!(f, [2.0 * 2.0 + 0.5 - 3.0, -4.0, 3.0]);
    assert!(!eq.is_pair());
    assert!(NortonEquivalent::two_terminal(0.5, 2.0).is_pair());
    assert!(!NortonEquivalent::two_terminal(Complex::new(0.5, -1.0), Complex::ZERO).is_pair());
}
