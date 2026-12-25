//! DC circuits (`validation.md` §2.1): dividers, first-order steps, a diode, a relay's coil and copper cables.

use kn_net_core::{Domain, Network, Node};
use kn_net_dc::{Cable, Capacitor, Diode, Inductor, Relay, Resistor};
use kn_units::{Farads, Henries, Meters, Ohms, SquareMeters};

use crate::case::{Case, Run, Tier, beside, near};
use crate::outside::Outside;
use crate::rig::{Current, Emf, celsius, electric, read, run, step};

mod alternator;

/// The world's step, s.
const DT: f64 = 1.0 / 240.0;

/// Annealed copper's resistivity at 20 degrees, IEC 60028, in ohm metres.
const RHO_20: f64 = 1.7241e-8;

/// Copper's temperature coefficient, IEC 60028, per kelvin.
const ALPHA: f64 = 0.003_93;

pub(super) const CASES: &[Case] = &[
    Case {
        id: "DC-01",
        about: "a voltage divider, unloaded and loaded",
        source: "Alexander & Sadiku, Fundamentals of Electric Circuits, 6th ed., sections 2.5 and 2.6",
        tier: Tier::Ci,
        run: divider,
        outside: &[Outside::Spice(divider_deck)],
    },
    Case {
        id: "DC-02",
        about: "a capacitor charged through a resistor, and where the energy goes",
        source: "Alexander & Sadiku, section 7.2",
        tier: Tier::Ci,
        run: rc,
        outside: &[Outside::Spice(rc_deck)],
    },
    Case {
        id: "DC-03",
        about: "an inductor's current rising through a resistor",
        source: "Alexander & Sadiku, section 7.3",
        tier: Tier::Ci,
        run: rl,
        outside: &[Outside::Spice(rl_deck)],
    },
    Case {
        id: "DC-04",
        about: "a rectifier's forward drop and reverse leak",
        source: "Sedra & Smith, Microelectronic Circuits, 7th ed., section 4.2",
        tier: Tier::Ci,
        run: diode,
        outside: &[Outside::Spice(diode_deck)],
    },
    Case {
        id: "DC-05",
        about: "an automotive relay's closing time and loaded contact",
        source: "IEC 61810-1 clause 3; ISO 7588-1",
        tier: Tier::Ci,
        run: relay,
        outside: &[Outside::Spice(relay_deck)],
    },
    Case {
        id: "DC-09",
        about: "the voltage copper cables drop, cold and hot",
        source: "IEC 60028",
        tier: Tier::Ci,
        run: cables,
        outside: &[Outside::Spice(cables_deck)],
    },
    Case {
        id: "DC-14",
        about: "an alternator's bridge with a diode open or shorted: its output and its ripple",
        source: "ngspice's switched bridge; Mohan, Undeland & Robbins, Power Electronics, 3rd ed., ch. 5",
        tier: Tier::Ci,
        run: alternator::bridge,
        outside: &[Outside::Spice(alternator::deck)],
    },
];

/// 12 V behind 10 mΩ into 100 Ω and 200 Ω: the tap reads `12 × 200 / 300.01` = 7.9997 V; with 200 Ω more across it,
/// `12 × 100 / 200.01` = 5.9997 V at 59.997 mA.
fn divider() -> Run {
    let mut net = Network::<f64>::default();
    let [emf, source, tap] = electric(&mut net);
    net.add(Emf::new(emf, Node::REFERENCE, 12.0));
    net.add(Resistor::new(emf, source, Ohms::new(0.01)));
    let top = net.add(Resistor::new(source, tap, Ohms::new(100.0)));
    net.add(Resistor::new(tap, Node::REFERENCE, Ohms::new(200.0)));
    step(&mut net, DT)?;
    let unloaded = net.potential(tap);
    net.add(Resistor::new(tap, Node::REFERENCE, Ohms::new(200.0)));
    step(&mut net, DT)?;
    Ok(vec![
        near("unloaded", unloaded, 12.0 * 200.0 / 300.01, 1e-4, "V"),
        near("loaded", net.potential(tap), 12.0 * 100.0 / 200.01, 1e-4, "V"),
        near("current", read(&net, top)?.current().value(), 12.0 / 200.01, 1e-4, "A"),
    ])
}

fn divider_deck() -> String {
    "\
V1 e 0 DC 12
R0 e s 0.01
R1 s t 100
R2 t 0 200
V2 e2 0 DC 12
R3 e2 s2 0.01
R4 s2 t2 100
R5 t2 0 200
R6 t2 0 200
.control
op
let unloaded = v(t)
let loaded = v(t2)
let current = -i(v2)
echo kn unloaded $&unloaded
echo kn loaded $&loaded
echo kn current $&current
quit
.endc
"
    .to_owned()
}

const RC_VOLTS: f64 = 10.0;
const RC_OHMS: f64 = 1000.0;
const RC_FARADS: f64 = 100e-6;

/// The capacitor's voltage at each of `times`, stepped at `dt`, with the energy it holds and the energy its resistor
/// has burnt at the last of them.
fn charge<const N: usize>(dt: f64, times: [f64; N]) -> Result<([f64; N], f64, f64), String> {
    let mut net = Network::<f64>::default();
    let [emf, cap] = electric(&mut net);
    net.add(Emf::new(emf, Node::REFERENCE, RC_VOLTS));
    let r = net.add(Resistor::new(emf, cap, Ohms::new(RC_OHMS)));
    let c = net.add(Capacitor::new(cap, Node::REFERENCE, Farads::new(RC_FARADS)));
    let (mut t, mut burnt, mut volts) = (0.0, 0.0, [0.0; N]);
    for (&at, out) in times.iter().zip(&mut volts) {
        while t < at - 0.5 * dt {
            step(&mut net, dt)?;
            t += dt;
            let i = read(&net, r)?.current().value();
            burnt += i * i * RC_OHMS * dt;
        }
        *out = read(&net, c)?.voltage().value();
    }
    Ok((volts, read(&net, c)?.energy().value(), burnt))
}

/// 10 V on 1 kΩ and 100 µF (`τ` = 0.1 s): `10 (1 − e^(−t/τ))`, 3.935 V at 50 ms, 6.321 at 100, 9.502 at 300 and 9.933 at
/// 500. Within 1 % of the supply at 240 steps a second and 0.1 % at 2,400 (backward Euler's error is `Δt/2τ` of the
/// slope). Charged, it holds `C E²/2` = 5 mJ and its resistor has burnt as much, whatever its resistance; backward
/// Euler burns `Δt/2τ` more, 0.2 % at the finer step.
fn rc() -> Run {
    let tau = RC_OHMS * RC_FARADS;
    let hand = |t: f64| RC_VOLTS * (1.0 - libm::exp(-t / tau));
    let ([a, b, c, d], ..) = charge(DT, [0.05, 0.1, 0.3, 0.5])?;
    let ([fine], ..) = charge(0.1 * DT, [0.1])?;
    let (_, held, burnt) = charge(0.1 * DT, [2.0])?;
    let energy = 0.5 * RC_FARADS * RC_VOLTS * RC_VOLTS;
    Ok(vec![
        beside("v50", a, hand(0.05), 0.01 * RC_VOLTS, "V"),
        beside("v100", b, hand(0.1), 0.01 * RC_VOLTS, "V"),
        beside("v300", c, hand(0.3), 0.01 * RC_VOLTS, "V"),
        beside("v500", d, hand(0.5), 0.01 * RC_VOLTS, "V"),
        beside("v100_fine", fine, hand(0.1), 0.001 * RC_VOLTS, "V"),
        near("held", held, energy, 1e-4, "J"),
        near("burnt", burnt, energy, 5e-3, "J"),
    ])
}

fn rc_deck() -> String {
    format!(
        "\
V1 e 0 DC {RC_VOLTS}
R1 e c {RC_OHMS}
C1 c 0 {RC_FARADS} IC=0
B1 p 0 I=-(v(e)-v(c))*(v(e)-v(c))/{RC_OHMS}
C2 p 0 1 IC=0
.tran 20u 2 0 20u UIC
.control
run
meas tran v50 FIND v(c) AT=0.05
meas tran v100 FIND v(c) AT=0.1
meas tran v300 FIND v(c) AT=0.3
meas tran v500 FIND v(c) AT=0.5
meas tran vend FIND v(c) AT=1.999
meas tran burnt FIND v(p) AT=1.999
let held = 0.5*{RC_FARADS}*vend*vend
echo kn v50 $&v50
echo kn v100 $&v100
echo kn v300 $&v300
echo kn v500 $&v500
echo kn v100_fine $&v100
echo kn held $&held
echo kn burnt $&burnt
quit
.endc
"
    )
}

const RL_VOLTS: f64 = 24.0;
const RL_OHMS: f64 = 12.0;
const RL_HENRIES: f64 = 0.6;

fn rise<const N: usize>(dt: f64, times: [f64; N]) -> Result<[f64; N], String> {
    let mut net = Network::<f64>::default();
    let [emf, coil] = electric(&mut net);
    net.add(Emf::new(emf, Node::REFERENCE, RL_VOLTS));
    net.add(Resistor::new(emf, coil, Ohms::new(RL_OHMS)));
    let l = net.add(Inductor::new(coil, Node::REFERENCE, Henries::new(RL_HENRIES)));
    let (mut t, mut amps) = (0.0, [0.0; N]);
    for (&at, out) in times.iter().zip(&mut amps) {
        while t < at - 0.5 * dt {
            step(&mut net, dt)?;
            t += dt;
        }
        *out = read(&net, l)?.current().value();
    }
    Ok(amps)
}

/// 24 V on 12 Ω and 0.6 H (`τ` = 50 ms): `2 (1 − e^(−t/τ))`, 0.787 A at 25 ms, 1.264 at 50, 1.900 at 150 and 1.987 at
/// 250. Within 2 % of the final 2 A at 240 steps a second and 0.2 % at 2,400.
fn rl() -> Run {
    let (full, tau) = (RL_VOLTS / RL_OHMS, RL_HENRIES / RL_OHMS);
    let hand = |t: f64| full * (1.0 - libm::exp(-t / tau));
    let [a, b, c, d] = rise(DT, [0.025, 0.05, 0.15, 0.25])?;
    let [fine] = rise(0.1 * DT, [0.05])?;
    Ok(vec![
        beside("i25", a, hand(0.025), 0.02 * full, "A"),
        beside("i50", b, hand(0.05), 0.02 * full, "A"),
        beside("i150", c, hand(0.15), 0.02 * full, "A"),
        beside("i250", d, hand(0.25), 0.02 * full, "A"),
        beside("i50_fine", fine, hand(0.05), 0.002 * full, "A"),
    ])
}

fn rl_deck() -> String {
    format!(
        "\
V1 e 0 DC {RL_VOLTS}
R1 e l {RL_OHMS}
L1 l 0 {RL_HENRIES} IC=0
.tran 10u 0.26 0 10u UIC
.control
run
meas tran i25 FIND i(l1) AT=0.025
meas tran i50 FIND i(l1) AT=0.05
meas tran i150 FIND i(l1) AT=0.15
meas tran i250 FIND i(l1) AT=0.25
echo kn i25 $&i25
echo kn i50 $&i50
echo kn i150 $&i150
echo kn i250 $&i250
echo kn i50_fine $&i50
quit
.endc
"
    )
}

/// The lead-acid battery DC-04 and DC-05 stand on: 12.72 V behind 10 mΩ.
const BATTERY: f64 = 12.72;
const INTERNAL: f64 = 0.01;

/// A 1 A rectifier (`I_s` = 1 nA, `n` = 1.5) and 10 Ω on 12.72 V behind 10 mΩ: by iterating `I = (E − V)/10.01`,
/// `V = n V_T ln(I/I_s + 1)` with `V_T` = 25.852 mV, 0.81035 V and 1.18978 A. Reversed it leaks its saturation current
/// and SPICE's 1 pS shunt, 1.013 nA, and no more than 1.02.
fn diode() -> Run {
    let solve = |reversed: bool| -> Result<(f64, f64), String> {
        let mut net = Network::<f64>::default();
        let [emf, source, mid] = electric(&mut net);
        net.add(Emf::new(emf, Node::REFERENCE, BATTERY));
        net.add(Resistor::new(emf, source, Ohms::new(INTERNAL)));
        net.add(Resistor::new(source, mid, Ohms::new(10.0)));
        let (anode, cathode) = if reversed { (Node::REFERENCE, mid) } else { (mid, Node::REFERENCE) };
        let d = net.add(Diode::rectifier(anode, cathode));
        step(&mut net, DT)?;
        let d = read(&net, d)?;
        Ok((d.voltage().value(), d.current().value()))
    };
    let (forward, reverse) = (solve(false)?, solve(true)?);
    Ok(vec![
        near("drop", forward.0, 0.81035, 1e-4, "V"),
        near("current", forward.1, 1.18978, 1e-4, "A"),
        beside("leak", reverse.1.abs(), 1.013e-9, 0.02e-9, "A"),
    ])
}

fn diode_deck() -> String {
    format!(
        "\
.model rect D(IS=1n N=1.5)
.options temp=26.85 tnom=26.85 gmin=1p abstol=1e-15 reltol=1e-8
V1 e 0 DC {BATTERY}
R1 e s {INTERNAL}
R2 s a 10
D1 a 0 rect
V2 e2 0 DC {BATTERY}
R3 e2 s2 {INTERNAL}
R4 s2 k 10
D2 0 k rect
.control
op
let drop = v(a)
let current = -i(v1)
let leak = -i(v2)
echo kn drop $&drop
echo kn current $&current
echo kn leak $&leak
quit
.endc
"
    )
}

/// The relay's coil on the battery: `i = (12.72/85) (1 − e^(−t/2.353 ms))` passes its 105.88 mA pull-in at 2.89 ms, and
/// its armature closes the contact 5 ms later, at 7.89 ms; the engine closes it at the end of the step that falls in,
/// so within a step. Loaded with 1 Ω through its 5 mΩ contact it carries `V/1.005` and its coil `V/85` at
/// `V = 12.72 / (1 + 0.01 (1/85 + 1/1.005))` = 12.5932 V.
fn relay() -> Run {
    let mut net = Network::<f64>::default();
    let [emf, battery, load] = electric(&mut net);
    net.add(Emf::new(emf, Node::REFERENCE, BATTERY));
    net.add(Resistor::new(emf, battery, Ohms::new(INTERNAL)));
    let k = net.add(Relay::automotive([battery, Node::REFERENCE, battery, load]));
    net.add(Resistor::new(load, Node::REFERENCE, Ohms::new(1.0)));
    let mut closed = 0.0;
    while !read(&net, k)?.closed() && closed < 0.1 {
        step(&mut net, DT)?;
        closed += DT;
    }
    run(&mut net, DT, 0.1)?;
    let relay = read(&net, k)?;
    let tau = 0.2 / 85.0;
    let hand = -tau * libm::log(1.0 - 0.75 * 12.0 / BATTERY) + relay.operate_time().value();
    let volts = BATTERY / (1.0 + INTERNAL * (1.0 / 85.0 + 1.0 / 1.005));
    Ok(vec![
        beside("closes", closed, hand, DT, "s"),
        near("battery", net.potential(battery), volts, 1e-4, "V"),
        near("load", relay.contact_current().value(), volts / 1.005, 1e-4, "A"),
        near("coil", relay.coil_current().value(), volts / 85.0, 1e-4, "A"),
    ])
}

/// The coil's current crossing its pull-in, by the simulator, and the armature's 5 ms after it; then the closed circuit.
fn relay_deck() -> String {
    format!(
        "\
V1 e 0 DC {BATTERY}
R1 e b {INTERNAL}
L1 b c 0.2 IC=0
R2 c 0 85
V2 e2 0 DC {BATTERY}
R3 e2 b2 {INTERNAL}
R4 b2 0 85
R5 b2 l2 5m
R6 l2 0 1
.tran 1u 10m 0 1u UIC
.control
run
meas tran pulled WHEN i(l1)={} RISE=1
let closes = pulled + 5m
echo kn closes $&closes
op
let battery = v(b2)
let load = v(l2)/1
let coil = v(b2)/85
echo kn battery $&battery
echo kn load $&load
echo kn coil $&coil
quit
.endc
",
        0.75 * 12.0 / 85.0
    )
}

/// Annealed copper (1.7241e-8 Ω·m, 0.003 93 /K): a 10 m pair of 6 mm² (20 m of conductor) drops 1.724 V at 30 A and
/// 20 °C and 2.063 V at 70 °C, and of 2.5 mm² 1.379 V at 10 A.
/// The same three cables for ngspice: a current source into a resistor of IEC 60028's copper,
/// `rho * L / A`, each with the standard's temperature coefficient, and the hot one given its own
/// 70 degrees so that ngspice, not this file, applies the rise.
fn cables_deck() -> String {
    let ohms = |mm2: f64| RHO_20 * 20.0 / (mm2 * 1e-6);
    format!(
        ".options tnom=20\n.temp 20\n\
         Rsix cold 0 {six} tc1={ALPHA}\nIsix 0 cold 30\n\
         Rhot hot 0 {six} tc1={ALPHA} temp=70\nIhot 0 hot 30\n\
         Rsmall small 0 {small} tc1={ALPHA}\nIsmall 0 small 10\n\
         .control\nop\n\
         echo kn six_cold $&cold\necho kn six_hot $&hot\necho kn small_cold $&small\n\
         quit\n.endc\n",
        six = ohms(6.0),
        small = ohms(2.5),
    )
}

fn cables() -> Run {
    let drop = |mm2: f64, amps: f64, at: f64| -> Result<f64, String> {
        let mut net = Network::<f64>::default();
        let [far] = electric(&mut net);
        let core = net.node(Domain::Thermal);
        net.add(Emf::temperature(core, celsius(at)?));
        let area = SquareMeters::new(mm2 * 1e-6);
        net.add(Cable::copper(far, Node::REFERENCE, core, Meters::new(20.0), area));
        net.add(Current::new(far, Node::REFERENCE, amps));
        // The cable reads its conductor's temperature at a step's end.
        run(&mut net, DT, 3.0 * DT)?;
        Ok(net.potential(far))
    };
    let r = |mm2: f64| RHO_20 * 20.0 / (mm2 * 1e-6);
    Ok(vec![
        near("six_cold", drop(6.0, 30.0, 20.0)?, 30.0 * r(6.0), 1e-4, "V"),
        near("six_hot", drop(6.0, 30.0, 70.0)?, 30.0 * r(6.0) * (1.0 + ALPHA * 50.0), 1e-4, "V"),
        near("small_cold", drop(2.5, 10.0, 20.0)?, 10.0 * r(2.5), 1e-4, "V"),
    ])
}
