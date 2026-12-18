//! The Norton handoff for a pack and a synchronous machine against their own laws and AC-09's hand calculation.

use kn_electric_machine::synchronous::machine::phase;
use kn_electric_machine::synchronous::sharing::{Droop, Rotor, reference};
use kn_electric_machine::synchronous::{Avr, AvrSettings, Supply, SyncMachine, SyncParams};
use kn_math::Complex;
use kn_net_ac::Load;
use kn_net_core::{Domain, Network, Node};
use kn_net_dc::Resistor;
use kn_storage::lead_acid::cranking_cell;
use kn_storage::pack::{Pack, Thermal};
use kn_units::{
    Amps, Coulombs, Hertz, JoulesPerKelvin, Kelvin, Ohms, Radians, RadiansPerSecond, Seconds, VoltAmperes, Volts,
    Watts, WattsPerKelvin,
};

use super::{GeneratorLink, PackLink};

const DT: Seconds = Seconds::new(1.0 / 240.0);
const TAU: f64 = 2.0 * core::f64::consts::PI;
const OMEGA: f64 = TAU * 50.0;

/// A 90 Ah, 760 CCA starting battery (ST-02's) at −18 °C; each cell's heat capacity about 3.8 kJ/K (a quarter of a
/// 23 kg battery's mass at 1 kJ/(kg·K)) and 0.5 W/K to the air (estimates; they move nothing in 30 s).
fn battery() -> Pack {
    let spec = cranking_cell(Coulombs::from_amp_hours(90.0), 1.25, Amps::new(760.0)).unwrap();
    let thermal = Thermal {
        heat_capacity: JoulesPerKelvin::new(3800.0),
        adjacent: WattsPerKelvin::new(1.0),
        cooling: WattsPerKelvin::new(0.5),
        coolant: Kelvin::from_celsius(-18.0).unwrap(),
    };
    Pack::new(spec, 6, thermal)
}

/// A battery on a 10 mΩ resistor through the link: each step the resistor's current is the pack's, its voltage the
/// pack's terminal voltage, and a twin pack advanced by hand with the same currents reads the same voltages to the bit:
/// the link adds nothing to the pack's law. The draw is about a cold-cranking current, so after 30 s at −18 °C the
/// battery still holds above SAE J537's 7.2 V (ST-02 through the network).
#[test]
fn a_pack_on_the_network_is_the_pack_stepped_with_the_current_it_carries() {
    let mut net = Network::<f64>::default();
    let pos = net.node(Domain::Electric);
    let link = PackLink::new(&mut net, pos, Node::REFERENCE);
    let load = net.add(Resistor::new(pos, Node::REFERENCE, Ohms::new(0.010)));
    let (mut pack, mut twin) = (battery(), battery());
    let mut last = (0.0, 0.0);
    for _ in 0..240 * 30 {
        link.before(&mut net, &pack, DT);
        net.step(DT).unwrap();
        let reading = link.after(&net, &mut pack, DT);
        let by_hand = twin.advance(reading.current, DT);
        let resistor = net.get(load).unwrap();
        assert!((resistor.current().value() - reading.current.value()).abs() < 1e-9 * reading.current.value());
        assert!((resistor.voltage().value() - reading.voltage.value()).abs() < 1e-9, "the network held the pack's own");
        assert_eq!(reading.voltage.value().to_bits(), by_hand.value().to_bits());
        last = (reading.current.value(), reading.voltage.value());
    }
    println!("battery at −18 °C on 10 mΩ: {:.0} A at {:.3} V after 30 s", last.0, last.1);
    assert!(last.0 > 700.0 && last.1 > 7.2, "{:.0} A, {:.3} V", last.0, last.1);
}

/// AC-08's per-unit machine at `rating`, with an amortisseur (as AC-09's sets, `kn-electric-machine`'s tests).
fn params(rating: f64) -> SyncParams {
    SyncParams {
        rating: VoltAmperes::new(rating),
        line: Volts::new(400.0),
        poles: 4,
        rated: RadiansPerSecond::new(OMEGA),
        xd: 1.2,
        xq: 1.2,
        xd1: 0.25,
        xd2: 0.15,
        ra: 0.03,
        td0: Seconds::new(2.0),
        td0_2: Seconds::new(0.03),
        tq0_2: Seconds::new(0.05),
        damping: 2.0,
    }
}

/// One set on its free shaft: its machine, link, AVR, governor (`kn-electric-machine`'s AC-09 stand-in: a PI on the
/// electrical frequency against the droop line, kp 20, ki 20 per unit) and inertia (H = 1 s).
struct Set {
    machine: SyncMachine,
    link: GeneratorLink,
    avr: Avr,
    droop: Droop,
    integral: f64,
    inertia: f64,
    angle: f64,
    rate: f64,
    power: f64,
}

impl Set {
    fn new(net: &mut Network<Complex>, bus: [Node; 3], rating: f64, active: f64, no_load: f64, droop: f64) -> Self {
        let p = params(rating);
        let avr = AvrSettings {
            set: 1.0,
            kp: 10.0,
            ki: 20.0,
            droop: 0.0,
            knee: 0.0,
            ceiling: 5.0,
            exciter: Seconds::new(0.05),
            supply: Supply::Shunt,
        };
        let w = p.rated_speed().value();
        Self {
            machine: SyncMachine::new(p, 1.0),
            link: GeneratorLink::new(net, [bus[0], bus[1], bus[2], Node::REFERENCE]),
            avr: Avr::new(avr, 1.0),
            droop: Droop { no_load: Hertz::new(no_load), droop, nominal: Hertz::new(50.0), rated: Watts::new(active) },
            integral: 0.0,
            inertia: 2.0 * rating / (w * w),
            angle: 0.3 / 2.0,
            rate: OMEGA / 2.0,
            power: 0.0,
        }
    }
}

/// An island: the sets on one bus with a load, stepped by the coupling protocol: motion, stamp, network, read back.
fn run(net: &mut Network<Complex>, sets: &mut [Set], seconds: f64) -> f64 {
    let (mut theta, mut frequency, mut t) = (0.0, OMEGA, 0.0);
    while t < seconds {
        let rotors: Vec<Rotor> = sets
            .iter()
            .map(|s| Rotor {
                inertia: kn_units::KilogramMetersSquared::new(s.inertia),
                poles: 4,
                speed: RadiansPerSecond::new(s.rate),
            })
            .collect();
        frequency = reference(&rotors).map_or(OMEGA, |w| w.value());
        net.set_frequency(RadiansPerSecond::new(frequency));
        for s in sets.iter_mut() {
            s.machine.set_motion(
                Radians::new(s.angle),
                RadiansPerSecond::new(s.rate),
                Radians::new(theta),
                RadiansPerSecond::new(frequency),
            );
            s.link.before(net, &s.machine);
        }
        net.step(DT).unwrap();
        let h = DT.value();
        for s in sets.iter_mut() {
            let p = *s.machine.params();
            let efd = s.avr.efd();
            let terminal = s.link.after(net, &mut s.machine, efd, DT);
            let (active, reactive) = terminal.power();
            s.power = active;
            let nu = s.rate * 2.0 / p.rated.value();
            s.avr.step(terminal.voltage() / p.phase_voltage(), reactive / p.rating.value(), nu, DT);
            let f = 2.0 * s.rate / TAU;
            let error = (s.droop.reference(Watts::new(s.power)).value() - f) / 50.0;
            s.integral += 20.0 * error * h;
            let mover = (20.0 * error + s.integral) * p.base_torque();
            let drive = s.machine.drive();
            s.rate =
                (s.inertia * s.rate + h * (mover + drive.torque.value())) / (s.inertia + h * drive.damping.value());
            s.angle += h * s.rate;
        }
        theta += h * frequency;
        t += h;
    }
    frequency / TAU
}

/// AC-09 (a) and (b) through the link on `kn-net-ac`'s star load (210 kW resistive at rated voltage): (a) both sets
/// at 4 % from 52 Hz share 70 and 140 kW at 50.60 Hz; (b) 3 % and 5 % from 51.5 Hz, 95.45 and 114.55 kW at 50.068 Hz
/// (by hand, validation.md). The same tolerances as `kn-electric-machine`'s own bus by hand.
#[test]
fn ac09_two_sets_share_by_their_droop_lines_through_the_network() {
    let v = 400.0 / libm::sqrt(3.0);
    for (droops, no_load, expected, f) in
        [([0.04, 0.04], 52.0, [70e3, 140e3], 50.60), ([0.03, 0.05], 51.5, [95.45e3, 114.55e3], 50.068)]
    {
        let mut net = Network::<Complex>::default();
        net.set_frequency(RadiansPerSecond::new(OMEGA));
        let bus = [net.node(Domain::Electric), net.node(Domain::Electric), net.node(Domain::Electric)];
        let third = Watts::new(70e3);
        net.add(Load::star([bus[0], bus[1], bus[2], Node::REFERENCE], [third; 3], 1.0, Volts::new(v), OMEGA));
        let mut sets = vec![
            Set::new(&mut net, bus, 125e3, 100e3, no_load, droops[0]),
            Set::new(&mut net, bus, 250e3, 200e3, no_load, droops[1]),
        ];
        let frequency = run(&mut net, &mut sets, 60.0);
        println!("AC-09: {:.0} and {:.0} W at {frequency:.4} Hz", sets[0].power, sets[1].power);
        for (s, &want) in sets.iter().zip(&expected) {
            assert!((s.power / want - 1.0).abs() < 0.005, "{:.0} W against {want:.0}", s.power);
        }
        assert!((frequency - f).abs() < 0.02, "{frequency:.4} Hz against {f}");
    }
}

/// The sensitivity from the network's factorisation against `decisions.md` §199's `Y″ (1 − Y″/ΣY)` on one bus, for
/// one set on a load and for two sets on it, at the network's frequency then.
#[test]
fn the_sensitivity_is_the_machine_admittance_less_what_its_emf_raises_the_bus_by() {
    let v = 400.0 / libm::sqrt(3.0);
    for count in [1_u32, 2] {
        let mut net = Network::<Complex>::default();
        net.set_frequency(RadiansPerSecond::new(OMEGA));
        let bus = [net.node(Domain::Electric), net.node(Domain::Electric), net.node(Domain::Electric)];
        let third = Watts::new(50e3);
        net.add(Load::star([bus[0], bus[1], bus[2], Node::REFERENCE], [third; 3], 0.8, Volts::new(v), OMEGA));
        let mut sets: Vec<Set> = (0..count).map(|_| Set::new(&mut net, bus, 125e3, 100e3, 52.0, 0.04)).collect();
        run(&mut net, &mut sets, 0.1);
        // The load's admittance by its own sizing: |Z| = U² pf / P, R = |Z| pf, X = |Z| sin φ.
        let w = net.frequency().value();
        let z = v * v * 0.8 / 50e3;
        let y_load = Complex::ONE / Complex::new(z * 0.8, z * 0.6 * w / OMEGA);
        let (r, l) = sets[0].machine.impedance();
        let y = Complex::ONE / Complex::new(r.value(), w * l.value());
        let all = y_load + y.scale(f64::from(count));
        let want = y * (Complex::ONE - y / all);
        let got = sets[0].link.read(&net).sensitivity;
        println!("{count} set(s): k = {got:?}, by hand {want:?}");
        assert!((got - want).abs() < 1e-9 * want.abs(), "{got:?} against {want:?}");
    }
    // A balanced forward volt pushes nothing round the star: the injection's star part is zero.
    let star: Complex = (0..3).fold(Complex::ZERO, |s, k| s + phase(k));
    assert!(star.abs() < 1e-12);
}
