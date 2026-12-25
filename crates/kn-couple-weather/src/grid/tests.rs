use super::*;
use kn_net::ac::{Breaker, Generator, Transformer, Trip};
use kn_net::{Domain, Node, PortMotion};
use kn_units::{Amps, Henries, Joules, Meters, Ohms, Radians, RadiansPerSecond, Seconds, VoltAmperes, Volts};
use kn_weather_lightning::{Point, Stroke};

const DT: Seconds = Seconds::new(1.0 / 60.0);
/// 50 Hz, from a four-pole set at 1,500 rpm.
const OMEGA: f64 = 100.0 * core::f64::consts::PI;
const SPEED: f64 = 50.0 * core::f64::consts::PI;

/// `kn-net-ac`'s own rig (its `bolted_faults_match_iec_60909…` test): a 250 kVA, 690 V set, a Dyn11 transformer to
/// 400 V, a 250 A moulded-case breaker (1250 A instantaneous) and 20 m of line to a fault point.
fn rig() -> (Network<Complex>, Handle<Breaker>, Handle<Fault>) {
    let mut net = Network::<Complex>::default();
    let mut nodes = |n: usize| -> Vec<Node> { (0..n).map(|_| net.node(Domain::Electric)).collect() };
    let (hv, lv, after, end) = (nodes(4), nodes(3), nodes(3), nodes(4));
    let emf = Volts::new(690.0 / libm::sqrt(3.0));
    let g = net.add(Generator::new(
        [hv[0], hv[1], hv[2], hv[3]],
        VoltAmperes::new(250e3),
        Volts::new(690.0),
        4,
        RadiansPerSecond::new(SPEED),
        0.12,
        emf,
    ));
    net.set_motion(g, PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(SPEED) });
    net.set_frequency(RadiansPerSecond::new(OMEGA));
    let t = [hv[0], hv[1], hv[2], lv[0], lv[1], lv[2], Node::REFERENCE];
    net.add(Transformer::dyn11(t, VoltAmperes::new(250e3), Volts::new(690.0), Volts::new(400.0), 0.04, 0.012, OMEGA));
    let breaker = net.add(Breaker::moulded_case(
        [lv[0], lv[1], lv[2], after[0], after[1], after[2]],
        Amps::new(250.0),
        Amps::new(1250.0),
    ));
    let (r, l) = (Ohms::new(0.193e-3 * 20.0), Henries::new(0.080e-3 * 20.0 / OMEGA));
    net.add(kn_net::ac::Line::new(&[after[0], after[1], after[2], Node::REFERENCE], &end, r, l));
    let fault = net.add(Fault::new([end[0], end[1], end[2], end[3]]));
    (net, breaker, fault)
}

fn stroke_on(target: u32) -> LightningStrikeEvent {
    let at = Point { east: Meters::new(0.0), north: Meters::new(0.0), height: Meters::new(10.0) };
    let stroke = Stroke { peak: Amps::new(-30_000.0), positive: false };
    LightningStrikeEvent {
        step: 0,
        cell: 0,
        flash: 0,
        origin: Point { height: Meters::new(1500.0), ..at },
        landed: at,
        stroke,
        specific_energy: stroke.specific_energy(),
        charge: stroke.flash_charge(0.0),
        target: Some((TargetKind::Line, target)),
        channel_seed: 0,
    }
}

fn tap(fault: Handle<Fault>, arrester: Option<Arrester>) -> Taps {
    let line = Line { impedance: Ohms::new(400.0), insulation: Volts::new(95e3) };
    let span = Overhead::new(crate::Conductor::RABBIT, Meters::new(100.0));
    Taps::new(vec![LineTap { target: 7, fault, line, arrester, span }])
}

/// A 30 kA stroke on a 400 Ω line surges at ½ Z₀ I = 6 MV, far past the 95 kV insulators: the insulator flashes over,
/// the power-follow current trips the breaker on its magnetic release in the step it flows, and once the current
/// is cut the arc goes out and the fault clears. A stroke on some other target leaves the grid alone.
#[test]
fn a_flashover_trips_the_breaker_and_the_arc_goes_out() {
    let (mut net, breaker, fault) = rig();
    let mut taps = tap(fault, None);
    net.step(DT).unwrap();
    assert_eq!(taps.strike(&stroke_on(8), &mut net), None);
    let struck = taps.strike(&stroke_on(7), &mut net).unwrap();
    assert!(matches!(struck, LineStrike::Flashover { surge } if (surge.value() - 6e6).abs() < 1.0));
    taps.quench(&mut net);
    assert_eq!(taps.arcs(), 1, "the arc burns until the network has stepped");
    net.step(DT).unwrap();
    assert!(net.get(fault).unwrap().currents()[0].value() > 1000.0, "the power-follow current flows");
    assert_eq!(net.get(breaker).unwrap().trip().map(|t| t.0), Some(Trip::Magnetic));
    taps.quench(&mut net);
    assert_eq!(taps.arcs(), 1);
    net.step(DT).unwrap();
    taps.quench(&mut net);
    assert_eq!((taps.arcs(), net.get(fault).unwrap().kind), (0, FaultKind::None));
}

/// An arrester at 30 kV residual takes 30 kV × 30 kA × 50 µs / ln 2 = 64.9 kJ: rated 100 kJ it survives and the
/// line stays in service; rated 50 kJ it fails short to earth, a fault that stays until another is fitted, whatever strikes the line meanwhile.
#[test]
fn an_arrester_clamps_or_fails_short() {
    let arrester = |kj: f64| Arrester { residual: Volts::new(30e3), rated: Joules::new(kj * 1e3) };
    let (mut net, breaker, fault) = rig();
    let mut taps = tap(fault, Some(arrester(100.0)));
    net.step(DT).unwrap();
    let struck = taps.strike(&stroke_on(7), &mut net).unwrap();
    let LineStrike::Clamped { absorbed, survived } = struck else { panic!("{struck:?}") };
    assert!((absorbed.value() - 64_921.0).abs() < 1.0 && survived, "{absorbed:?}");
    net.step(DT).unwrap();
    assert!(net.get(breaker).unwrap().closed());

    let (mut net, breaker, fault) = rig();
    let mut taps = tap(fault, Some(arrester(50.0)));
    net.step(DT).unwrap();
    assert!(matches!(taps.strike(&stroke_on(7), &mut net), Some(LineStrike::Clamped { survived: false, .. })));
    for _ in 0..3 {
        net.step(DT).unwrap();
        taps.quench(&mut net);
    }
    assert!(!net.get(breaker).unwrap().closed());
    // A second stroke while the breaker is out: its arc's end does not mend the arrester.
    assert!(matches!(taps.strike(&stroke_on(7), &mut net), Some(LineStrike::Flashover { .. })));
    for _ in 0..3 {
        net.step(DT).unwrap();
        taps.quench(&mut net);
    }
    assert_eq!(net.get(fault).unwrap().kind, FaultKind::LineToEarth);
    assert_eq!(taps.taps()[0].arrester, None);
    taps.fit(|_| Some(arrester(100.0)), &mut net);
    assert!(net.get(fault).unwrap().kind == FaultKind::None && taps.taps()[0].arrester.is_some());
}

/// A span that parts under 40 mm of glaze falls to earth: the breaker trips, the fault stays through the arcs' quenching
/// and through new arresters, and is in the save; mending the line clears it.
#[test]
fn a_span_that_parts_under_ice_is_a_fault_until_it_is_mended() {
    let (mut net, breaker, fault) = rig();
    let mut taps = tap(fault, None);
    net.step(DT).unwrap();
    taps.taps[0].span.glaze = Meters::new(0.040);
    let storm = crate::testing::sample(-2.0, kn_weather_synoptic::PrecipKind::FreezingRain, 5.0);
    assert_eq!(taps.weigh(|id| (id == 7).then_some(storm), Amps::ZERO, Seconds::new(60.0), &mut net), 1);
    net.step(DT).unwrap();
    assert!(net.get(breaker).unwrap().trip().is_some());
    let _ = taps.strike(&stroke_on(7), &mut net);
    for _ in 0..3 {
        net.step(DT).unwrap();
        taps.quench(&mut net);
    }
    taps.fit(|_| None, &mut net);
    assert_eq!(net.get(fault).unwrap().kind, FaultKind::LineToEarth);
    let mut other = tap(fault, None);
    assert!(other.load(&taps.save()) && other.taps[0].span == taps.taps[0].span);
    taps.mend(&mut net);
    assert_eq!(net.get(fault).unwrap().kind, FaultKind::None);
    assert!(!taps.taps[0].span.down && taps.save().iced.is_empty());
}

/// A tree brings an 11 kV line down. On ground that earths it well, 3 Ω, its breaker sees 2 kA and cuts it in the step it flows, too soon for the grass; on dry ground, 500 Ω,
/// it passes 6,351 V / 500 Ω = 12.7 A, which a 250 A breaker carries for ever, and the grass is alight within a tenth of a second.
#[test]
fn dry_ground_hides_a_fallen_line_until_it_lights_the_grass() {
    let burns = |ground: f64| {
        let mut net = Network::<Complex>::default();
        let mut nodes = |n: usize| -> Vec<Node> { (0..n).map(|_| net.node(Domain::Electric)).collect() };
        let (hv, end) = (nodes(3), nodes(3));
        let (rated, volts) = (VoltAmperes::new(20e6), Volts::new(11e3));
        let emf = Volts::new(11e3 / libm::sqrt(3.0));
        let earth = Node::REFERENCE;
        let g = net.add(Generator::new(
            [hv[0], hv[1], hv[2], earth],
            rated,
            volts,
            4,
            RadiansPerSecond::new(SPEED),
            0.12,
            emf,
        ));
        net.set_motion(g, PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(SPEED) });
        net.set_frequency(RadiansPerSecond::new(OMEGA));
        let ends = [hv[0], hv[1], hv[2], end[0], end[1], end[2]];
        let breaker = net.add(Breaker::moulded_case(ends, Amps::new(250.0), Amps::new(1250.0)));
        let fault = net.add(Fault::new([end[0], end[1], end[2], earth]).through(Ohms::new(ground)));
        let mut taps = tap(fault, None);
        net.step(DT).unwrap();
        assert!(taps.leaks(&net).is_empty() && taps.fells(7, &mut net) && !taps.fells(7, &mut net));
        let (mut grass, mut lit, mut most) = (kn_fire::Kindling::default(), false, 0.0_f64);
        for _ in 0..30 {
            net.step(DT).unwrap();
            let current = taps.leaks(&net)[0].1;
            most = most.max(current.value());
            lit |= grass.step(kn_fire::Kindling::arc_takes(current, 0.05), DT);
        }
        println!("{ground} ohm: {most:.1} A, breaker {}, alight {lit}", net.get(breaker).unwrap().closed());
        (most, net.get(breaker).unwrap().closed(), lit)
    };
    let (wet, dry) = (burns(3.0), burns(500.0));
    assert!(wet.0 > 1_250.0 && !wet.1 && !wet.2, "{wet:?}");
    assert!((dry.0 - 12.7).abs() < 0.2 && dry.1 && dry.2, "{dry:?}");
}

/// A pole rotted 90 mm deep is blown over under 10 mm of ice in 25 m/s: no wire parts, but its line lies to earth, in the save too,
/// until a new pole is set.
#[test]
fn a_pole_that_breaks_puts_its_line_to_earth() {
    let (mut net, _, fault) = rig();
    let stand = || {
        let mut row = crate::Row::new(1, 1, 0);
        row.poles[1].rot = Meters::new(0.09);
        tap(fault, None).on_poles(vec![(0, row)])
    };
    let mut taps = stand();
    taps.taps[0].span.glaze = Meters::new(0.010);
    let wind = kn_weather_synoptic::Wind { north: kn_units::MetersPerSecond::new(25.0), ..Default::default() };
    let gale = Sample { wind, ..crate::testing::sample(-2.0, kn_weather_synoptic::PrecipKind::None, 0.0) };
    assert_eq!(taps.weigh(|_| Some(gale), Amps::ZERO, Seconds::new(1.0), &mut net), 0);
    assert_eq!((taps.fallen(), net.get(fault).unwrap().kind), (1, FaultKind::LineToEarth));
    let mut other = stand();
    assert!(other.load(&taps.save()) && other.rows == taps.rows);
    taps.mend(&mut net);
    assert_eq!((taps.fallen(), net.get(fault).unwrap().kind), (0, FaultKind::None));
    // The new pole is as sound after a load as it was set up.
    let mut other = stand();
    assert!(other.load(&taps.save()) && other.rows == taps.rows && other.rows[0].1.poles[1].rot == Meters::ZERO);
}

/// The same line under an earthed wire on 3 m rods in moist soil: the 30 kA stroke goes to the wire and still flashes back to
/// it, at some 340 kV and not 6 MV. An arrester rated at 50 kJ, which the stroke on the bare line blew, now takes a
/// twentieth of that and lives. The wire is in the save.
#[test]
fn an_earthed_wire_spares_the_arrester_and_not_the_bare_line() {
    let wire = kn_weather_lightning::Shield {
        rod: kn_weather_lightning::Rod { length: Meters::new(3.0), diameter: Meters::new(0.016) },
        earth: kn_weather_lightning::Earth::Moist,
        down: Henries::new(10e-6),
        impedance: Ohms::new(400.0),
        coupling: 0.3,
    };
    let (mut net, breaker, fault) = rig();
    let mut taps = tap(fault, None);
    taps.under(Some(wire));
    net.step(DT).unwrap();
    let back = taps.strike(&stroke_on(7), &mut net).unwrap();
    assert!(matches!(back, LineStrike::Flashover { surge } if (300e3..380e3).contains(&surge.value())), "{back:?}");
    net.step(DT).unwrap();
    assert!(!net.get(breaker).unwrap().closed());
    let mut other = tap(fault, None);
    assert!(other.load(&taps.save()) && other.shield() == Some(&wire));

    let (mut net, breaker, fault) = rig();
    let mut taps = tap(fault, Some(Arrester { residual: Volts::new(30e3), rated: Joules::new(50e3) }));
    taps.under(Some(wire));
    net.step(DT).unwrap();
    let spared = taps.strike(&stroke_on(7), &mut net).unwrap();
    assert!(matches!(spared, LineStrike::Clamped { absorbed, survived: true } if absorbed.value() < 5e3), "{spared:?}");
    net.step(DT).unwrap();
    assert!(net.get(breaker).unwrap().closed());
}
