//! Protective devices (`validation.md` §2.1, DC-10 to DC-13, and §2.2, AC-11): each device in a circuit that drives a
//! constant current through it, timed until it opens, against its standard's bands.

use kn_math::Complex;
use kn_net_ac::{Breaker, Line, Source, Trip};
use kn_net_core::{Handle, Network, Node};
use kn_net_dc::Fuse;
use kn_net_protection::Curve;
use kn_units::{Amps, Henries, Ohms, RadiansPerSecond, Volts};

use crate::case::{Case, Reading, Run, Tier, near, within};
use crate::rig::{Current, change, electric, read, step};

/// Longer than any band: a device that has not opened by its time limit reads this.
const HELD: f64 = f64::INFINITY;
const HOUR: f64 = 3600.0;

pub(super) const CASES: &[Case] = &[
    Case {
        id: "DC-10",
        about: "a blade fuse's opening times",
        source: "ISO 8820-3 Table 4 (type C)",
        tier: Tier::Ci,
        run: blade,
        outside: &[],
    },
    Case {
        id: "DC-11",
        about: "gG cartridge fuses' conventional currents and time-current gates",
        source: "IEC 60269-1 Tables 2 and 3 (read in IS 13703-1:1993, the same text)",
        tier: Tier::Ci,
        run: cartridge,
        outside: &[],
    },
    Case {
        id: "DC-12",
        about: "a miniature breaker's thermal and magnetic releases, types B, C and D",
        source: "IEC 60898-1 Table 7",
        tier: Tier::Ci,
        run: miniature,
        outside: &[],
    },
    Case {
        id: "DC-13",
        about: "a moulded-case breaker's long-time and instantaneous releases",
        source: "IEC 60947-2 sections 7.2.1.2.4 and 8.3.3, Table 6",
        tier: Tier::Ci,
        run: moulded_case,
        outside: &[],
    },
    Case {
        id: "AC-11",
        about: "the nearest device clears a fault and the one upstream stays closed",
        source: "IEC 60947-2 Annex A; IEC 60364-5-53 clause 536",
        tier: Tier::Ci,
        run: discrimination,
        outside: &[],
    },
];

/// The step that times a device to about a two-hundredth of `limit`, but no finer than a millisecond: the devices' laws
/// are exact for a constant current over any step.
fn pace(limit: f64) -> f64 {
    kn_math::det::max(limit / 2000.0, 1e-3)
}

/// How long `fuse` carries `amps` from cold before it opens, s, or [`HELD`] past `limit`.
fn melts(fuse: fn(Node, Node, Amps) -> Fuse, rating: f64, amps: f64, limit: f64) -> Result<f64, String> {
    let mut net = Network::<f64>::default();
    let [a] = electric(&mut net);
    let f = net.add(fuse(a, Node::REFERENCE, Amps::new(rating)));
    net.add(Current::new(a, Node::REFERENCE, amps));
    let (dt, mut t) = (pace(limit), 0.0);
    while t < limit {
        step(&mut net, dt)?;
        t += dt;
        if read(&net, f)?.blown() {
            return Ok(t);
        }
    }
    Ok(HELD)
}

/// ISO 8820-3's bands for a 10 A fuse: 110 % for 100 h without opening, then 135, 200, 350 and 600 %.
fn blade() -> Run {
    let at = |multiple: f64, limit: f64| melts(Fuse::blade, 10.0, 10.0 * multiple, limit);
    Ok(vec![
        within("at_110", at(1.10, 100.0 * HOUR)?, 100.0 * HOUR, HELD, "s"),
        within("at_135", at(1.35, 600.0)?, 0.75, 600.0, "s"),
        within("at_200", at(2.0, 5.0)?, 0.15, 5.0, "s"),
        within("at_350", at(3.5, 0.5)?, 0.06, 0.5, "s"),
        within("at_600", at(6.0, 0.1)?, 0.02, 0.1, "s"),
    ])
}

/// IEC 60269-1 Table 3's gates: a rating, then the currents at which it must not melt within 10 s, must within 5 s,
/// must not within 0.1 s and must within 0.1 s, A.
const GATES: [(f64, [f64; 4]); 5] = [
    (16.0, [33.0, 65.0, 85.0, 150.0]),
    (32.0, [75.0, 150.0, 200.0, 350.0]),
    (50.0, [125.0, 250.0, 350.0, 610.0]),
    (63.0, [160.0, 320.0, 450.0, 820.0]),
    (100.0, [290.0, 580.0, 820.0, 1450.0]),
];
const GATE_NAMES: [[&str; 4]; 5] = [
    ["a16_33a", "a16_65a", "a16_85a", "a16_150a"],
    ["a32_75a", "a32_150a", "a32_200a", "a32_350a"],
    ["a50_125a", "a50_250a", "a50_350a", "a50_610a"],
    ["a63_160a", "a63_320a", "a63_450a", "a63_820a"],
    ["a100_290a", "a100_580a", "a100_820a", "a100_1450a"],
];

/// A 32 A fuse holds 1.25 times its rating for its conventional hour and melts within it at 1.6 (Table 2); and every
/// gate of Table 3 from 16 A to 100 A.
fn cartridge() -> Run {
    let mut out = vec![
        within("a32_40a", melts(Fuse::cartridge, 32.0, 40.0, HOUR)?, HOUR, HELD, "s"),
        within("a32_51a", melts(Fuse::cartridge, 32.0, 51.2, HOUR)?, 0.0, HOUR, "s"),
    ];
    for ((rating, amps), names) in GATES.iter().zip(GATE_NAMES) {
        let bands = [(10.0, HELD), (0.0, 5.0), (0.1, HELD), (0.0, 0.1)];
        for ((&i, name), (lo, hi)) in amps.iter().zip(names).zip(bands) {
            out.push(within(name, melts(Fuse::cartridge, *rating, i, 20.0)?, lo, hi, "s"));
        }
    }
    Ok(out)
}

/// How long `breaker` carries `amps` a pole before it opens, s ([`HELD`] past `limit`), and what opened it.
fn trips(breaker: impl Fn([Node; 6]) -> Breaker, amps: f64, limit: f64) -> Result<(f64, Option<Trip>), String> {
    const SERIES: f64 = 1000.0;
    let mut net = Network::<Complex>::default();
    net.set_frequency(RadiansPerSecond::new(100.0 * core::f64::consts::PI));
    let [a, b, c] = electric(&mut net);
    // A thousand ohms a phase holds the current whatever the breaker's contacts are.
    let emf = Volts::new(amps * SERIES);
    let earth = Node::REFERENCE;
    net.add(Source::balanced([a, b, c, earth], emf, 0.0, Ohms::new(SERIES), Henries::new(0.0)));
    let k = net.add(breaker([a, b, c, earth, earth, earth]));
    let (dt, mut t) = (pace(limit), 0.0);
    while t < limit {
        step(&mut net, dt)?;
        t += dt;
        if let Some((what, _)) = read(&net, k)?.trip() {
            return Ok((t, Some(what)));
        }
    }
    Ok((HELD, None))
}

/// How long until its magnetic release opens it, or [`HELD`] if that does not within a tenth of a second.
fn magnetic(breaker: impl Fn([Node; 6]) -> Breaker, amps: f64) -> Result<f64, String> {
    Ok(match trips(breaker, amps, 0.1)? {
        (t, Some(Trip::Magnetic)) => t,
        _ => HELD,
    })
}

/// IEC 60898-1 Table 7 for a 16 A breaker: 1.13 In held for an hour, 1.45 opened within it, 2.55 opened in 1 to 60 s;
/// each type's magnetic release shut at the bottom of its band (3, 5 and 10 In) and open within 0.1 s at its top
/// (5, 10 and 20).
fn miniature() -> Run {
    let of = |curve: Curve| move |t: [Node; 6]| Breaker::miniature(t, Amps::new(16.0), curve);
    let thermal = |multiple: f64, limit: f64| trips(of(Curve::C), 16.0 * multiple, limit).map(|t| t.0);
    Ok(vec![
        within("at_1_13", thermal(1.13, HOUR)?, HOUR, HELD, "s"),
        within("at_1_45", thermal(1.45, HOUR)?, 0.0, HOUR, "s"),
        within("at_2_55", thermal(2.55, 60.0)?, 1.0, 60.0, "s"),
        within("b_bottom", magnetic(of(Curve::B), 16.0 * 3.0)?, 0.1, HELD, "s"),
        within("b_top", magnetic(of(Curve::B), 16.0 * 5.0)?, 0.0, 0.1, "s"),
        within("c_bottom", magnetic(of(Curve::C), 16.0 * 5.0)?, 0.1, HELD, "s"),
        within("c_top", magnetic(of(Curve::C), 16.0 * 10.0)?, 0.0, 0.1, "s"),
        within("d_bottom", magnetic(of(Curve::D), 16.0 * 10.0)?, 0.1, HELD, "s"),
        within("d_top", magnetic(of(Curve::D), 16.0 * 20.0)?, 0.0, 0.1, "s"),
    ])
}

/// A 250 A breaker with its instantaneous release at 10 In: 1.05 In held for two hours, 1.30 opened within them; 2 In
/// opened in the 30 to 150 s a thermal-magnetic frame's published curves give; and its instantaneous release shut at
/// 80 % of its setting and open within 0.2 s at 120 % (section 8.3.3.1.2).
fn moulded_case() -> Run {
    let set = |t: [Node; 6]| Breaker::moulded_case(t, Amps::new(250.0), Amps::new(2500.0));
    let thermal = |multiple: f64, limit: f64| trips(set, 250.0 * multiple, limit).map(|t| t.0);
    Ok(vec![
        within("at_1_05", thermal(1.05, 2.0 * HOUR)?, 2.0 * HOUR, HELD, "s"),
        within("at_1_30", thermal(1.30, 2.0 * HOUR)?, 0.0, 2.0 * HOUR, "s"),
        within("at_2", thermal(2.0, 200.0)?, 30.0, 150.0, "s"),
        within("at_80", magnetic(set, 0.8 * 2500.0)?, 0.1, HELD, "s"),
        within("at_120", magnetic(set, 1.2 * 2500.0)?, 0.0, 0.2, "s"),
    ])
}

/// A 400/230 V board: a 100 A moulded-case breaker (10 In) feeds a bus, the bus a 16 A type C breaker, and that a fault
/// from phase A to the neutral.
struct Board {
    net: Network<Complex>,
    upstream: Handle<Breaker>,
    downstream: Handle<Breaker>,
}

impl Board {
    fn new(fault: f64) -> Self {
        let mut net = Network::<Complex>::default();
        net.set_frequency(RadiansPerSecond::new(100.0 * core::f64::consts::PI));
        let [a, b, c] = electric(&mut net);
        let bus: [Node; 3] = electric(&mut net);
        let out: [Node; 3] = electric(&mut net);
        let stiff = Ohms::new(1e-6);
        net.add(Source::balanced([a, b, c, Node::REFERENCE], Volts::new(230.0), 0.0, stiff, Henries::new(0.0)));
        let [d, e, f] = bus;
        let [u, v, w] = out;
        let upstream = net.add(Breaker::moulded_case([a, b, c, d, e, f], Amps::new(100.0), Amps::new(1000.0)));
        let downstream = net.add(Breaker::miniature([d, e, f, u, v, w], Amps::new(16.0), Curve::C));
        net.add(Line::new(&[u], &[Node::REFERENCE], Ohms::new(230.0 / fault), Henries::new(0.0)));
        Self { net, upstream, downstream }
    }

    /// Steps of `dt` until the downstream breaker opens: how long it took, the upstream one's heat, and whether that
    /// stayed closed.
    fn clear(mut self, dt: f64, limit: f64) -> Result<(f64, f64, bool), String> {
        change(&mut self.net, self.upstream)?.close();
        let mut t = 0.0;
        while t < limit && read(&self.net, self.downstream)?.closed() {
            step(&mut self.net, dt)?;
            t += dt;
        }
        let up = read(&self.net, self.upstream)?;
        Ok((if t < limit { t } else { HELD }, up.heat(), up.closed()))
    }
}

/// A 40 A overload (2.5 times the 16 A breaker's rating) and a 300 A fault (18.75 times it, 3 times the upstream one's):
/// the 16 A breaker opens, by its bimetal at `60 ln(2.5² / (2.5² − 1.35²))` = 20.7 s and by its magnet within a tenth of
/// a second, and the 100 A breaker stays closed under a fifth of the way to its own trip. So does a 63 A gG fuse in its
/// place, for as long as each fault lasts.
fn discrimination() -> Run {
    let mut out: Vec<Reading> = Vec::new();
    let law = 60.0 * libm::log(6.25 / (6.25 - 1.35 * 1.35));
    let fused = |amps: f64, seconds: f64| -> Result<f64, String> {
        let mut net = Network::<f64>::default();
        let [a] = electric(&mut net);
        let f = net.add(Fuse::cartridge(a, Node::REFERENCE, Amps::new(63.0)));
        net.add(Current::new(a, Node::REFERENCE, amps));
        crate::rig::run(&mut net, seconds / 100.0, seconds)?;
        Ok(read(&net, f)?.heat())
    };
    let (t, heat, closed) = Board::new(40.0).clear(0.02, 60.0)?;
    out.push(near("overload_clears", t, law, 5e-3, "s"));
    out.push(within("overload_upstream_heat", heat, 0.0, 0.2, "of its trip"));
    out.push(within("overload_upstream_closed", f64::from(u8::from(closed)), 1.0, 1.0, ""));
    out.push(within("overload_fuse_heat", fused(40.0, t)?, 0.0, 0.2, "of melting"));
    let (t, heat, closed) = Board::new(300.0).clear(1.0 / 240.0, 60.0)?;
    out.push(within("fault_clears", t, 0.0, 0.1, "s"));
    out.push(within("fault_upstream_heat", heat, 0.0, 0.2, "of its trip"));
    out.push(within("fault_upstream_closed", f64::from(u8::from(closed)), 1.0, 1.0, ""));
    out.push(within("fault_fuse_heat", fused(300.0, t)?, 0.0, 0.2, "of melting"));
    Ok(out)
}
