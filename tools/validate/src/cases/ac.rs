//! Three-phase AC at 50 Hz (`validation.md` §2.2): balanced and unbalanced loads, a transformer's vector groups, power
//! factor correction, and a cable's voltage drop and heating.

use kn_math::Complex;
use kn_net_ac::{CapacitorStar, Line, Load, Plate, Source, Transformer};
use kn_net_core::{Domain, Handle, Network, Node};
use kn_net_heat::{Conductance, Convection, HeatCapacity, HeatSource};
use kn_units::{Farads, Henries, JoulesPerKelvin, Ohms, RadiansPerSecond, VoltAmperes, Volts, Watts, WattsPerKelvin};

use crate::case::{Case, Run, Tier, beside, near};
use crate::outside::Outside;
use crate::rig::{celsius, change, electric, read, step};

const OMEGA: f64 = 100.0 * core::f64::consts::PI;
const DT: f64 = 1.0 / 60.0;

/// The drop IEC 60364-5-52 annex G publishes for this feeder, V.
const ANNEX_G: f64 = 6.771;

pub(super) const CASES: &[Case] = &[
    Case {
        id: "AC-01",
        about: "a balanced load in star and in delta",
        source: "Glover, Sarma & Overbye, Power System Analysis and Design, 6th ed., section 2.5",
        tier: Tier::Ci,
        run: star_delta,
        outside: &[Outside::Spice(star_delta_deck)],
    },
    Case {
        id: "AC-02",
        about: "an unbalanced four-wire load and its neutral's shift",
        source: "Glover, Sarma & Overbye, section 2.5; Alexander & Sadiku, section 12.7",
        tier: Tier::Ci,
        run: unbalanced,
        outside: &[Outside::Spice(unbalanced_deck)],
    },
    Case {
        id: "AC-03",
        about: "a transformer's vector groups, regulation and copper loss",
        source: "IEC 60076-1 clause 7 and annex D; Chapman, Electric Machinery Fundamentals, 5th ed., section 2.10",
        tier: Tier::Ci,
        run: transformer,
        outside: &[Outside::Spice(transformer_deck)],
    },
    Case {
        id: "AC-13",
        about: "a capacitor bank corrects a load's power factor",
        source: "Glover, Sarma & Overbye, section 2.5; Chapman, section 1.8",
        tier: Tier::Ci,
        run: power_factor,
        outside: &[Outside::Spice(power_factor_deck)],
    },
    Case {
        id: "AC-14",
        about: "a feeder's voltage drop",
        source: "IEC 60364-5-52 annex G",
        tier: Tier::Ci,
        run: feeder,
        outside: &[Outside::Spice(feeder_deck)],
    },
    Case {
        id: "AC-15",
        about: "a cable in air at its rated current",
        source: "IEC 60287-1-1 section 1.4",
        tier: Tier::Ci,
        run: ampacity,
        outside: &[Outside::Spice(ampacity_deck)],
    },
];

/// A 50 Hz network with a stiff balanced source of `volts` a phase, its star point earthed.
fn supply(volts: f64) -> (Network<Complex>, [Node; 3], Handle<Source>) {
    let mut net = Network::<Complex>::default();
    net.set_frequency(RadiansPerSecond::new(OMEGA));
    let [a, b, c] = electric(&mut net);
    let stiff = Ohms::new(1e-6);
    let source = Source::balanced([a, b, c, Node::REFERENCE], Volts::new(volts), 0.0, stiff, Henries::new(0.0));
    let source = net.add(source);
    (net, [a, b, c], source)
}

fn root3() -> f64 {
    libm::sqrt(3.0)
}

/// A phase to neutral, 400 V between lines.
fn phase_volts() -> f64 {
    400.0 / root3()
}

/// `z`'s argument, degrees.
fn degrees(z: Complex) -> f64 {
    libm::atan2(z.im, z.re).to_degrees()
}

/// `10 + j7.5 Ω` a phase on 400 V: in star `230.94/12.5` = 18.475 A, 10.240 kW and 7.680 kvar, nothing in the neutral;
/// in delta 32 A a leg, `32 √3` = 55.426 A a line and three times the power.
fn star_delta() -> Run {
    let (ohms, henries) = (Ohms::new(10.0), Henries::new(7.5 / OMEGA));
    let u = phase_volts();
    let (mut net, p, source) = supply(u);
    let [star] = electric(&mut net);
    net.add(Line::new(&p, &[star; 3], ohms, henries));
    let neutral = net.add(Line::new(&[star], &[Node::REFERENCE], Ohms::new(1e-3), Henries::new(0.0)));
    step(&mut net, DT)?;
    let s = read(&net, source)?;
    let (star_line, star_power) = (s.currents()[0].value(), s.power());
    let in_neutral = read(&net, neutral)?.currents()[0].value();
    let (mut net, [a, b, c], source) = supply(u);
    let legs = net.add(Line::new(&[a, b, c], &[b, c, a], ohms, henries));
    step(&mut net, DT)?;
    let d = read(&net, source)?;
    let (i, leg) = (u / 12.5, 400.0 / 12.5);
    Ok(vec![
        near("star_line", star_line, i, 1e-4, "A"),
        near("star_power", star_power.re, 3.0 * i * i * 10.0, 1e-4, "W"),
        near("star_reactive", star_power.im, 3.0 * i * i * 7.5, 1e-4, "var"),
        beside("star_neutral", in_neutral, 0.0, 1e-4 * i, "A"),
        near("delta_leg", read(&net, legs)?.currents()[0].value(), leg, 1e-4, "A"),
        near("delta_line", d.currents()[0].value(), leg * root3(), 1e-4, "A"),
        near("delta_power", d.power().re, 3.0 * leg * leg * 10.0, 1e-4, "W"),
    ])
}

/// Three phase sources `{prefix}a`, `b` and `c` of `volts` for a deck, B lagging A by 120° and C leading it.
fn sources(prefix: &str, volts: f64) -> String {
    format!(
        "V{prefix}a {prefix}a 0 AC {volts} 0\nV{prefix}b {prefix}b 0 AC {volts} -120\nV{prefix}c {prefix}c 0 AC {volts} 120\n"
    )
}

fn star_delta_deck() -> String {
    let henries = 7.5 / OMEGA;
    let u = phase_volts();
    let mut deck = sources("s", u) + &sources("d", u);
    for (p, q) in [("a", "b"), ("b", "c"), ("c", "a")] {
        deck += &format!("R{p}1 s{p} m{p} 10\nL{p}1 m{p} star {henries}\n");
        deck += &format!("R{p}2 d{p} n{p} 10\nL{p}2 n{p} d{q} {henries}\n");
    }
    deck + &format!(
        "\
Rn star 0 1m
.control
ac lin 1 50 50
let star_line = mag(i(vsa))
let star_power = 3*real(-v(sa)*conj(i(vsa)))
let star_reactive = 3*imag(-v(sa)*conj(i(vsa)))
let star_neutral = mag(v(star))/1m
let delta_leg = mag((v(da)-v(na))/10)
let delta_line = mag(i(vda))
let delta_power = 3*real(-v(da)*conj(i(vda)))
{}quit
.endc
",
        echo(&["star_line", "star_power", "star_reactive", "star_neutral", "delta_leg", "delta_line", "delta_power"])
    )
}

/// The lines of a deck that print these vectors of one point each.
fn echo(names: &[&str]) -> String {
    names.iter().map(|n| format!("echo kn {n} $&{n}\n")).collect()
}

/// 10, 20 and 40 Ω from the phases to a star point. Its neutral solid, the phases draw 23.094, 11.547 and 5.774 A and
/// the neutral their sum, 15.275 A at −19.11°; through 0.5 Ω, Millman's theorem moves the star by
/// `|V_A/10 + V_B/20 + V_C/40| / 2.175` = 7.023 V and the neutral carries 14.046 A.
fn unbalanced() -> Run {
    let u = phase_volts();
    let solve = |neutral: f64| -> Result<([f64; 3], Complex, Complex), String> {
        let (mut net, [a, b, c], source) = supply(u);
        let [star] = electric(&mut net);
        for (p, r) in [(a, 10.0), (b, 20.0), (c, 40.0)] {
            net.add(Line::new(&[p], &[star], Ohms::new(r), Henries::new(0.0)));
        }
        let n = net.add(Line::new(&[star], &[Node::REFERENCE], Ohms::new(neutral), Henries::new(0.0)));
        step(&mut net, DT)?;
        let i = read(&net, source)?.currents().map(|i| i.value());
        Ok((i, read(&net, n)?.phasors()[0], net.potential(star)))
    };
    let ([a, b, c], solid, _) = solve(1e-6)?;
    let (_, through, shift) = solve(0.5)?;
    Ok(vec![
        near("ia", a, u / 10.0, 1e-4, "A"),
        near("ib", b, u / 20.0, 1e-4, "A"),
        near("ic", c, u / 40.0, 1e-4, "A"),
        near("in_solid", solid.abs(), 15.275, 5e-4, "A"),
        beside("in_angle", degrees(solid), -19.107, 0.01, "°"),
        near("shift", shift.abs(), 7.0231, 1e-4, "V"),
        near("in_through", through.abs(), 14.0463, 2e-4, "A"),
    ])
}

fn unbalanced_deck() -> String {
    let mut deck = sources("s", phase_volts()) + &sources("t", phase_volts());
    for (p, r) in [("a", 10), ("b", 20), ("c", 40)] {
        deck += &format!("R{p}1 s{p} n1 {r}\nR{p}2 t{p} n2 {r}\n");
    }
    deck + &format!(
        "\
Rn1 n1 0 1u
Rn2 n2 0 0.5
.control
set units=degrees
ac lin 1 50 50
let ia = mag(i(vsa))
let ib = mag(i(vsb))
let ic = mag(i(vsc))
let in_solid = mag(v(n1)/1u)
let in_angle = ph(v(n1))
let shift = mag(v(n2))
let in_through = mag(v(n2)/0.5)
{}quit
.endc
",
        echo(&["ia", "ib", "ic", "in_solid", "in_angle", "shift", "in_through"])
    )
}

/// AC-03's transformer: 100 kVA, 11 kV to 400 V, `u_k` 4 %, `u_R` 1.2 %.
const PLATE: Plate = Plate {
    rating: VoltAmperes::new(100e3),
    high: Volts::new(11e3),
    low: Volts::new(400.0),
    uk: 0.04,
    ur: 0.012,
    omega: OMEGA,
};

/// A transformer between a stiff 11 kV supply and a star of `z` a phase whose neutral is `earthed`: phase a's voltage to
/// the star, its line's and its load's current, all phasors, and the primary's three line currents.
struct Loaded {
    volts: Complex,
    line: Complex,
    amps: f64,
    primary: [Complex; 3],
    loss: f64,
}

fn loaded(build: impl Fn([Node; 3], [Node; 3]) -> Transformer, z: Option<[Complex; 3]>) -> Result<Loaded, String> {
    let (mut net, hv, source) = supply(11e3 / root3());
    let lv: [Node; 3] = electric(&mut net);
    let [star] = electric(&mut net);
    let t = net.add(build(hv, lv));
    if let Some(z) = z {
        for (&p, z) in lv.iter().zip(z) {
            net.add(Line::new(&[p], &[star], Ohms::new(z.re), Henries::new(z.im / OMEGA)));
        }
        net.add(Line::new(&[star], &[Node::REFERENCE], Ohms::new(1e-6), Henries::new(0.0)));
    } else {
        net.add(Line::new(&[star], &[Node::REFERENCE], Ohms::new(1.0), Henries::new(0.0)));
    }
    step(&mut net, DT)?;
    let [a, b, _] = lv.map(|n| net.potential(n));
    let wound = read(&net, t)?;
    let r = 0.012 * 400.0 * 400.0 / 100e3;
    let windings = wound.currents().map(|i| i.value());
    Ok(Loaded {
        volts: a,
        line: a - b,
        amps: windings[0],
        primary: read(&net, source)?.current_phasors(),
        loss: windings.iter().map(|i| i * i * r).sum(),
    })
}

/// No load, the low side is 30° ahead in Dyn11, in phase in Yyn0 and 30° behind in Yd1. On `1.6 (0.8 + j0.6) Ω` a phase
/// (rated current at rated voltage): `I₂ = 230.94 / |Z_T + Z|` = 139.76 A with `Z_T = 0.0192 + j0.06105 Ω`, 387.31 V
/// between lines and `3 I₂² R_T` = 1,125 W in its copper, the same in all three groups. A load on one phase of a Dyn11
/// draws no zero sequence from the primary.
fn transformer() -> Run {
    let earth = Node::REFERENCE;
    let dyn11 = |[a, b, c]: [Node; 3], [u, v, w]: [Node; 3]| {
        let p = PLATE;
        Transformer::dyn11([a, b, c, u, v, w, earth], p.rating, p.high, p.low, p.uk, p.ur, p.omega)
    };
    let yyn0 = |[a, b, c]: [Node; 3], [u, v, w]: [Node; 3]| Transformer::yyn0([a, b, c, u, v, w, earth, earth], &PLATE);
    let yd1 = |[a, b, c]: [Node; 3], [u, v, w]: [Node; 3]| Transformer::yd1([a, b, c, u, v, w, earth], &PLATE);
    let z = Complex::new(1.28, 0.96);
    let balanced = Some([z; 3]);
    let full = loaded(dyn11, balanced)?;
    let star = loaded(yyn0, balanced)?;
    let delta = loaded(yd1, balanced)?;
    let open = Complex::new(1e9, 0.0);
    let single = loaded(dyn11, Some([z, open, open]))?;
    let zero = single.primary.iter().fold(Complex::ZERO, |s, &i| s + i).abs() / 3.0;
    // Against the primary's A phase, which stands at 0°, for the two whose windings are stars, and its line AB (30°).
    Ok(vec![
        beside("dyn11_shift", degrees(loaded(dyn11, None)?.volts), 30.0, 0.05, "°"),
        beside("yyn0_shift", degrees(loaded(yyn0, None)?.volts), 0.0, 0.05, "°"),
        beside("yd1_shift", degrees(loaded(yd1, None)?.line) - 30.0, -30.0, 0.05, "°"),
        near("amps", full.amps, 139.76, 1e-4, "A"),
        near("volts", full.line.abs(), 387.31, 2e-4, "V"),
        near("loss", full.loss, 1125.0, 2e-3, "W"),
        near("yyn0_volts", star.line.abs(), 387.31, 2e-4, "V"),
        near("yd1_volts", delta.line.abs(), 387.31, 2e-4, "V"),
        near("primary", full.primary[0].abs(), 139.76 * 400.0 / 11e3, 1e-3, "A"),
        beside("zero_sequence", zero, 0.0, 1e-6, "A"),
    ])
}

/// The three groups as ideal ratios (a voltage and a current source a winding) behind their short-circuit impedance.
fn transformer_deck() -> String {
    let (r, x) = (0.0192, libm::sqrt(0.064 * 0.064 - 0.0192 * 0.0192));
    let mut deck = String::new();
    // One winding pair: `n` volts of primary p-q to one of secondary, out of `u` against `w` behind `scale` times Z.
    let unit = |name: String, [p, q, u, w]: [&str; 4], n: f64, scale: f64| {
        let (r, l) = (scale * r, scale * x / OMEGA);
        format!(
            "E{name} e{name} {w} {p} {q} {}\nVm{name} e{name} f{name} 0\nRz{name} f{name} g{name} {r}\nLz{name} g{name} \
             {u} {l}\nF{name} {p} {q} Vm{name} {}\n",
            1.0 / n,
            1.0 / n
        )
    };
    let load = |p: &str, k: usize| format!("Rl{p}{k} {p} j{p} 1.28\nLl{p}{k} j{p} 0 {}\n", 0.96 / OMEGA);
    for (s, group) in [("d", 0), ("y", 1), ("z", 2), ("i", 3), ("u", 4), ("v", 5)] {
        deck += &sources(s, 11e3 / root3());
        for k in 0..3_usize {
            let at = |k: usize| ["a", "b", "c"].get(k % 3).copied().unwrap_or("a");
            let (hi, hi2) = (format!("{s}{}", at(k)), format!("{s}{}", at(k + 1)));
            let (lo, lo2) = (format!("{s}l{}", at(k)), format!("{s}l{}", at(k + 1)));
            let name = format!("{s}{k}");
            deck += &match group {
                0 | 3 => unit(name, [&hi, &hi2, &lo, "0"], 11e3 / (400.0 / root3()), 1.0),
                1 | 4 => unit(name, [&hi, "0", &lo, "0"], 11e3 / 400.0, 1.0),
                _ => unit(name, [&hi, "0", &lo, &lo2], 11e3 / root3() / 400.0, 3.0),
            };
            // Loaded: Dyn11, Yyn0 and Yd1 balanced. Then the three open: a megohm holds each phase.
            deck += &if group < 3 { load(&lo, k) } else { format!("Ro{s}{k} {lo} 0 1meg\n") };
        }
    }
    // A Dyn11 loaded on one phase.
    deck += &sources("k", 11e3 / root3());
    for (k, (p, q)) in [("a", "b"), ("b", "c"), ("c", "a")].iter().enumerate() {
        let (hi, hi2, lo) = (format!("k{p}"), format!("k{q}"), format!("kl{p}"));
        deck += &unit(format!("k{k}"), [&hi, &hi2, &lo, "0"], 11e3 / (400.0 / root3()), 1.0);
        deck += &if k == 0 { load(&lo, k) } else { format!("Rok{k} {lo} 0 1g\n") };
    }
    deck + &format!(
        "\
.control
set units=degrees
ac lin 1 50 50
let dyn11_shift = ph(v(ila))
let yyn0_shift = ph(v(ula))
let yd1_shift = ph(v(vla)-v(vlb)) - 30
let amps = mag(i(vmd0))
let volts = mag(v(dla)-v(dlb))
let loss = 3*0.0192*amps*amps
let yyn0_volts = mag(v(yla)-v(ylb))
let yd1_volts = mag(v(zla)-v(zlb))
let primary = mag(i(vda))
let zero_sequence = mag(i(vka)+i(vkb)+i(vkc))/3
{}quit
.endc
",
        echo(&[
            "dyn11_shift",
            "yyn0_shift",
            "yd1_shift",
            "amps",
            "volts",
            "loss",
            "yyn0_volts",
            "yd1_volts",
            "primary",
            "zero_sequence"
        ])
    )
}

/// 50 kW at `cos φ` 0.75 on 400 V, and the delta bank that lifts it to 0.95: `Q_c = 50 (tan φ₁ − tan φ₂)` = 27.66 kvar,
/// `C = Q_c / (3 ω 400²)` = 183.4 µF a leg.
fn bank() -> (f64, f64) {
    let tan = |pf: f64| libm::sqrt(1.0 - pf * pf) / pf;
    let q = 50e3 * (tan(0.75) - tan(0.95));
    (q, q / (3.0 * OMEGA * 400.0 * 400.0))
}

/// The line current falls from `50 kW / (√3 400 × 0.75)` = 96.23 A to 75.97 A.
fn power_factor() -> Run {
    let u = phase_volts();
    let (q, leg) = bank();
    let (mut net, [a, b, c], source) = supply(u);
    let each = Watts::new(50e3 / 3.0);
    net.add(Load::star([a, b, c, Node::REFERENCE], [each; 3], 0.75, Volts::new(u), OMEGA));
    step(&mut net, DT)?;
    let before = read(&net, source)?.currents()[0].value();
    // A delta of C a leg is a star of 3 C a phase.
    let [star] = electric(&mut net);
    let caps = net.add(CapacitorStar::new([a, b, c, star], Farads::new(3.0 * leg)));
    step(&mut net, DT)?;
    let s = read(&net, source)?;
    let (after, power) = (s.currents()[0].value(), s.power());
    let supplied = 3.0 * u * read(&net, caps)?.currents()[0].value();
    let line = |pf: f64| 50e3 / (3.0 * u * pf);
    Ok(vec![
        near("line_before", before, line(0.75), 1e-4, "A"),
        near("line_after", after, line(0.95), 1e-4, "A"),
        near("factor", power.re / power.abs(), 0.95, 1e-4, ""),
        near("bank", supplied, q, 1e-4, "var"),
    ])
}

fn power_factor_deck() -> String {
    let u = phase_volts();
    let (_, leg) = bank();
    let z = 3.0 * u * u * 0.75 / 50e3;
    let (r, l) = (z * 0.75, z * libm::sqrt(1.0 - 0.75 * 0.75) / OMEGA);
    let mut deck = sources("s", u) + &sources("t", u);
    for (p, q) in [("a", "b"), ("b", "c"), ("c", "a")] {
        deck += &format!("R{p}1 s{p} m{p} {r}\nL{p}1 m{p} 0 {l}\nR{p}2 t{p} n{p} {r}\nL{p}2 n{p} 0 {l}\n");
        deck += &format!("Vc{p} t{p} w{p} 0\nC{p} w{p} t{q} {leg}\n");
    }
    deck + &format!(
        "\
.control
ac lin 1 50 50
let line_before = mag(i(vsa))
let line_after = mag(i(vta))
let factor = cos(cph(-i(vta)))
let bank = 3*mag(i(vca))*400
{}quit
.endc
",
        echo(&["line_before", "line_after", "factor", "bank"])
    )
}

/// 50 m of 10 mm² at annex G's hot 0.0225 Ω·mm²/m and 0.08 mΩ/m, carrying 40 A at `cos φ` 0.85: the exact phasor drop,
/// and annex G's `√3 (R cos φ + X sin φ) I` = 6.771 V, within 1 %.
/// The same feeder for ngspice: the line's resistance and reactance in series with a load whose
/// impedance is the one that draws 40 A at 0.85 lagging from annex G's own received voltage, so
/// ngspice solves the network from the standard's figure rather than from this file's formula.
fn feeder_deck() -> String {
    let (r, x) = (0.0225 * 50.0 / 10.0, 0.08e-3 * 50.0);
    let sent = phase_volts();
    let cos = 0.85;
    let z = (sent - ANNEX_G / root3()) / 40.0;
    format!(
        "Vs s 0 DC 0 AC {sent}\nRline s m {r}\nLline m e {}\nRload e n {}\nLload n 0 {}\n\
         .ac lin 1 50 50\n.control\nrun\n\
         let i = mag(vs#branch)\nlet d = {}*({sent}-mag(v(e)))\n\
         echo kn current $&i\necho kn drop $&d\necho kn annex_g $&d\nquit\n.endc\n",
        x / OMEGA,
        z * cos,
        z * libm::sqrt(1.0 - cos * cos) / OMEGA,
        root3(),
    )
}

fn feeder() -> Run {
    let (r, x) = (0.0225 * 50.0 / 10.0, 0.08e-3 * 50.0);
    let (amps, cos) = (40.0, 0.85);
    let sin = libm::sqrt(1.0 - cos * cos);
    let sent = phase_volts();
    // The far end's voltage: `V_s² = (V + I (R cos + X sin))² + I² (X cos − R sin)²`.
    let across = amps * (x * cos - r * sin);
    let received = libm::sqrt(sent * sent - across * across) - amps * (r * cos + x * sin);
    let (mut net, from, _) = supply(sent);
    let to: [Node; 3] = electric(&mut net);
    let line = net.add(Line::new(&from, &to, Ohms::new(r), Henries::new(x / OMEGA)));
    let [a, b, c] = to;
    let each = Watts::new(received * amps * cos);
    net.add(Load::star([a, b, c, Node::REFERENCE], [each; 3], cos, Volts::new(received), OMEGA));
    step(&mut net, DT)?;
    let drop = root3() * (sent - net.potential(a).abs());
    Ok(vec![
        near("current", read(&net, line)?.currents()[0].value(), amps, 1e-4, "A"),
        near("drop", drop, root3() * (sent - received), 2e-4, "V"),
        near("annex_g", drop, ANNEX_G, 1e-2, "V"),
    ])
}

/// A metre of single-core 95 mm² PVC cable in 30 °C air (`R₂₀` 0.193 mΩ, `T₁` 0.203 and `T₄` 1.868 K·m/W): its 70 °C
/// rating is `√(40 / (R₇₀ (T₁ + T₄)))` = 289 A, and carrying that it settles 40 K up, with 3.9 K of it across the
/// insulation. A conductor carrying nothing stays at the air's temperature.
/// The same cable for ngspice, which solves the self-heating itself: the conductor is a resistor
/// whose value follows the core node's temperature, the ballast holds the rated current, and a
/// behavioural source pours the branch's own loss into a core-skin-air thermal network. A second
/// unheated network carries nothing, for the idle reading.
fn ampacity_deck() -> String {
    let (r20, t1, t4, air) = (0.193e-3, 0.203, 1.868, 30.0);
    let r70 = r20 * (1.0 + 0.00393 * 50.0);
    let rating = libm::sqrt(40.0 / (r70 * (t1 + t4)));
    let hot = format!("{r20}*(1+0.00393*(v(core)-20))");
    format!(
        "Vs s 0 DC 230\nRcab s mid R = '{hot}'\nRball mid 0 {}\n\
         Vamb amb 0 DC {air}\nRth1 core skin {t1}\nRth4 skin amb {t4}\n\
         Bheat amb core I = 'i(vs)*i(vs)*{hot}'\n\
         Rth1i corei skini {t1}\nRth4i skini amb {t4}\n\
         .control\nop\n\
         let a = abs(vs#branch)\nlet b = v(core)-{air}\nlet c = v(core)-v(skin)\n\
         echo kn rating $&a\necho kn rise $&b\necho kn insulation $&c\n\
         echo kn idle $&corei\nquit\n.endc\n",
        230.0 / rating - r70,
    )
}

fn ampacity() -> Run {
    let (r20, t1, t4, air) = (0.193e-3, 0.203, 1.868, 30.0);
    let r70 = r20 * (1.0 + 0.00393 * 50.0);
    let rating = libm::sqrt(40.0 / (r70 * (t1 + t4)));
    let (mut net, [a, b, _], _) = supply(230.0);
    let earth = Node::REFERENCE;
    // A series resistance far above the cable's holds the current.
    let [end] = electric(&mut net);
    let line = net.add(Line::new(&[a, b], &[end, b], Ohms::new(r20), Henries::new(0.0)));
    net.add(Line::new(&[end], &[earth], Ohms::new(230.0 / rating - r70), Henries::new(0.0)));
    let mut heat = Network::<f64>::default();
    let core = |net: &mut Network<f64>| -> Result<_, String> {
        let (core, skin) = (net.node(Domain::Thermal), net.node(Domain::Thermal));
        let body = net.add(HeatCapacity::new(core, JoulesPerKelvin::new(100.0), celsius(air)?));
        net.add(Conductance::new(core, skin, WattsPerKelvin::new(1.0 / t1)));
        net.add(Convection::new(skin, WattsPerKelvin::new(1.0 / t4), celsius(air)?));
        let source = net.add(HeatSource::new(core));
        Ok((body, source, skin))
    };
    let (loaded, idle) = (core(&mut heat)?, core(&mut heat)?);
    for _ in 0..600 {
        step(&mut net, 10.0)?;
        let losses = read(&net, line)?.losses();
        change(&mut heat, loaded.1)?.power = losses[0];
        change(&mut heat, idle.1)?.power = losses[1];
        step(&mut heat, 10.0)?;
        let (hot, cool) = (read(&heat, loaded.0)?.temperature(), read(&heat, idle.0)?.temperature());
        change(&mut net, line)?.set_temperatures([hot, cool, cool, cool]);
    }
    let at = |k: Handle<HeatCapacity>| -> Result<f64, String> { Ok(read(&heat, k)?.temperature().value() - 273.15) };
    let core = at(loaded.0)?;
    let skin = heat.potential(loaded.2) - 273.15;
    Ok(vec![
        near("rating", read(&net, line)?.currents()[0].value(), 289.0, 2e-3, "A"),
        near("rise", core - air, 40.0, 1e-4, "K"),
        near("insulation", core - skin, 40.0 * t1 / (t1 + t4), 1e-4, "K"),
        beside("idle", at(idle.0)?, air, 1e-6, "°C"),
    ])
}
