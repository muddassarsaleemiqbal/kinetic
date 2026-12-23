//! A loom's wire: its rating against wire tables, a jammed motor behind the right fuse, one three times too big and a nail.

use kn_units::{Amps, Coulombs, Kelvin, Meters, Ohms, Seconds, SquareMeters};

use kn_net_core::{Ctx, Domain, Element, Handle, Network, Node};

use crate::{Battery, Fuse, Insulated, Resistor, WireSpec};

const DT: Seconds = Seconds::new(1.0 / 240.0);
/// 1 mm², four metres of it.
const LEAD: WireSpec = WireSpec { length: Meters::new(4.0), area: SquareMeters::new(1e-6) };

fn day() -> Kelvin {
    Kelvin::STANDARD_AMBIENT
}

/// What a wire settles at in a loom when it carries `amps`, °C.
fn settles(amps: f64) -> f64 {
    let mut net = Network::<f64>::default();
    let a = net.node(Domain::Electric);
    let mut wire = Insulated::new([a, Node::REFERENCE], Node::REFERENCE, LEAD, day());
    let ctx = Ctx { dt: Seconds::new(0.05), omega: kn_units::RadiansPerSecond::ZERO };
    for _ in 0..20 * 1_200 {
        let volts = amps * wire.resistance().value();
        wire.commit(&ctx, &[volts, 0.0, 0.0]);
    }
    wire.temperature().to_celsius()
}

/// In a loom 1 mm² carries some 13 A for a rise of 40 K, 19 % less than its 16.5 A alone in 30 °C air for wires of 85 °C (makers'
/// derating for looms is 0.6 to 0.8), and heats by the current's square and a little more.
#[test]
fn it_carries_what_wire_tables_say() {
    let rows = [6.0, 10.0, 13.0, 16.0, 20.0, 25.0].map(|amps| (amps, settles(amps)));
    println!("{rows:.1?}");
    let rise = |k: usize| rows[k].1 - day().to_celsius();
    assert!((30.0..55.0).contains(&rise(2)) && rise(1) > 2.7 * rise(0), "{rows:?}");
    assert!(rows[1].1 < 60.0 && rows[5].1 > 160.0, "{rows:?}");
}

/// A battery, what is in the fuse's place, the wire, and a motor that has jammed and draws `ohms`.
struct Loom {
    net: Network<f64>,
    fuse: Option<Handle<Fuse>>,
    wire: Handle<Insulated>,
    ends: [Node; 2],
}

fn loom(fuse: Option<f64>, ohms: f64) -> Loom {
    let mut net = Network::<f64>::default();
    let [post, fed, load] = [(); 3].map(|()| net.node(Domain::Electric));
    net.add(Battery::lead_acid(post, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(60.0)));
    let fuse = match fuse {
        Some(amps) => Some(net.add(Fuse::blade(post, fed, Amps::new(amps)))),
        None => {
            net.add(Resistor::new(post, fed, Ohms::new(1e-4)));
            None
        }
    };
    let wire = net.add(Insulated::new([fed, load], Node::REFERENCE, LEAD, day()));
    net.add(Resistor::new(load, Node::REFERENCE, Ohms::new(ohms)));
    Loom { net, fuse, wire, ends: [fed, load] }
}

impl Loom {
    /// Runs until `done` or for `limit` s: when that was.
    fn until(&mut self, limit: f64, done: impl Fn(&Insulated, bool) -> bool) -> Option<f64> {
        let mut t = 0.0;
        while t < limit {
            self.net.step(DT).unwrap();
            t += DT.value();
            let blown = self.fuse.and_then(|f| self.net.get(f)).is_some_and(Fuse::blown);
            if done(self.net.get(self.wire).unwrap(), blown) {
                return Some(t);
            }
        }
        None
    }
}

/// A jammed motor of 0.4 Ω, some 26 A. The 10 A fuse opens in a second or two with the wire hardly warm. A 30 A one never does until the wire has
/// melted through its insulation and touched the one beside it, minutes on, and then opens at once, too late. A nail never does: the wire
/// goes on to glow and burns the loom.
#[test]
fn the_wrong_fuse_lets_it_melt() {
    let jammed = 0.4;
    let mut right = loom(Some(10.0), jammed);
    let opened = right.until(60.0, |_, blown| blown).unwrap();
    let warm = right.net.get(right.wire).unwrap().temperature().to_celsius();
    println!("10 A: opens after {opened:.2} s, the wire at {warm:.0} °C");
    assert!(opened < 5.0 && warm < 60.0);

    let mut big = loom(Some(30.0), jammed);
    let through = big.until(3_600.0, |w, _| w.shorted()).unwrap();
    let hot = big.net.get(big.wire).unwrap().temperature().to_celsius();
    assert!(!big.fuse.and_then(|f| big.net.get(f)).unwrap().blown());
    let then = big.until(60.0, |_, blown| blown).unwrap();
    println!("30 A: through its insulation after {through:.0} s at {hot:.0} °C, then the fuse opens in {then:.2} s");
    assert!((60.0..1_800.0).contains(&through) && (150.0..260.0).contains(&hot) && then < 1.0);

    let mut nail = loom(None, jammed);
    let through = nail.until(3_600.0, |w, _| w.shorted()).unwrap();
    let amps = nail.net.get(nail.wire).unwrap().currents()[0].value();
    let burns = nail.until(120.0, |w, _| w.smokes()[1]).unwrap();
    nail.until(60.0, |_, _| false);
    let w = nail.net.get(nail.wire).unwrap();
    let (glows, on) = (w.temperature().to_celsius(), w.currents()[0].value());
    println!(
        "a nail: through after {through:.0} s, {amps:.0} A, the loom alight {burns:.1} s on; a minute later {glows:.0} °C and {on:.0} A"
    );
    assert!(burns < 15.0 && glows > 600.0 && on > 50.0 && !w.parted());
    // One metre of it melts through: 1 mm² does past some 100 A (Preece).
    let mut short = loom(None, jammed);
    let spec = WireSpec { length: Meters::new(1.0), ..LEAD };
    *short.net.get_mut(short.wire).unwrap() = Insulated::new(short.ends, Node::REFERENCE, spec, day());
    let parts = short.until(3_600.0, |w, _| w.parted()).unwrap();
    println!("a metre of it: parted after {parts:.0} s");
    short.until(1.0, |_, _| false);
    assert!(short.net.get(short.wire).unwrap().currents()[0].value() < 1e-3);
}

/// Laid new it is whole; and at the load it is made for its insulation is good for years.
#[test]
fn at_its_own_load_it_lasts() {
    let mut l = loom(Some(10.0), 1.5);
    l.until(1_800.0, |_, _| false);
    let wire = l.net.get_mut(l.wire).unwrap();
    let years = 0.5 / (1.0 - wire.sound()) / 8_760.0;
    println!("8 A: {:.0} °C, {years:.0} years of it", wire.temperature().to_celsius());
    assert!(years > 5.0 && !wire.shorted());
    wire.renew();
    assert!(wire.sound() == 1.0 && wire.temperature() == day());
}
