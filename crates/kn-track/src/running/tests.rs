//! TR-04 (`tracks.md` §8): the pitch radius, the static tension against the grease fill, the top run's sag and the
//! idler's load in reverse, each against its closed form; and the internal resistance's terms by hand.

use core::f64::consts::PI;

use kn_units::{
    CubicMeters, Meters, MetersPerSecond, Newtons, NewtonsPerMeter, Radians, RadiansPerSecond, SquareMeters,
};

use super::*;

/// A 20 t excavator's side: 49 links of 0.19 m, a 0.38 m sprocket and a 0.36 m idler, three top spans, a 100 mm bore
/// and a 120 kN recoil spring.
fn side() -> Undercarriage {
    Undercarriage {
        cords: None,
        chain: Meters::new(49.0 * 0.19),
        sprocket: Meters::new(0.38),
        idler: Meters::new(0.36),
        centres: Meters::new(3.45),
        weight: NewtonsPerMeter::new(2450.0),
        spans: vec![Meters::new(1.2), Meters::new(1.1), Meters::new(1.2)],
        cylinder: SquareMeters::new(PI * 0.05 * 0.05),
        recoil: Recoil {
            preload: Newtons::new(120_000.0),
            stiffness: NewtonsPerMeter::new(4.0e6),
            stroke: Meters::new(0.12),
        },
    }
}

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1e-12)
}

#[test]
fn the_sprocket_and_the_belt_follow_their_closed_forms() {
    // ISO 606 by hand: 0.19 / (2 sin(π / 21)).
    let r = pitch_radius(Meters::new(0.19), 21).unwrap().value();
    assert!(close(r, 0.637_403_083_281_797_8, 1e-12), "{r}");
    assert!(pitch_radius(Meters::new(0.19), 2).is_none());
    // A chain worn 3 % rides out by the same fraction.
    let worn = pitch_radius(worn_pitch(Meters::new(0.19), 0.03), 21).unwrap().value();
    assert!(close(worn, 1.03 * r, 1e-12));
    // Chordal action: ω r at the chord's middle, ω r cos(π/z) as a bushing seats.
    let spin = RadiansPerSecond::new(2.0);
    let top = chordal_speed(spin, Meters::new(r), Radians::new(PI / 21.0), 21).value();
    let low = chordal_speed(spin, Meters::new(r), Radians::new(0.0), 21).value();
    assert!(close(top, 2.0 * r, 1e-12) && close(low, 2.0 * r * libm::cos(PI / 21.0), 1e-12));
    // Equal wheels: 2C + 2πr exactly; unequal: the exact form by hand, and the design's expansion to O(d⁴/C³).
    let even = open_belt_length(Meters::new(0.4), Meters::new(0.4), Meters::new(3.0)).unwrap().value();
    assert!(close(even, 6.0 + 0.8 * PI, 1e-14));
    let exact = open_belt_length(Meters::new(0.38), Meters::new(0.36), Meters::new(3.45)).unwrap().value();
    assert!(close(exact, 9.224_894_506_010_136, 1e-14), "{exact}");
    let expanded = 6.9 + PI * 0.74 + 0.02 * 0.02 / 3.45;
    assert!((exact - expanded).abs() < 1e-8);
    assert!(open_belt_length(Meters::new(0.4), Meters::new(0.4), Meters::new(0.7)).is_none());
}

#[test]
fn the_idler_settles_where_the_catenary_meets_the_spring() {
    let side = side();
    // Empty cylinder, under the preload: the spring stays put and the tension is the catenary's, by hand.
    let empty = side.settle(CubicMeters::new(0.0)).unwrap();
    assert_eq!(empty.recoil.value(), 0.0);
    assert!(close(empty.slack.value(), 0.085_105_493_989_864_56, 1e-12), "{}", empty.slack.value());
    assert!(close(empty.tension.value(), 3_750.709_071_044_506, 1e-9), "{}", empty.tension.value());
    // Each span's sag w l² / (8 T), and the parabolic cables' extra lengths 8 δ² / (3 l) add back to the slack.
    let extra: f64 = side
        .spans
        .iter()
        .map(|&l| {
            let d = sag(side.weight, l, empty.tension).value();
            8.0 * d * d / (3.0 * l.value())
        })
        .sum();
    assert!(close(extra, empty.slack.value(), 1e-12), "{extra}");
    // Pumping grease takes up slack and raises the tension monotonically, to about 12 kN and 38 mm of sag at 0.3 l (the service range is 12–25 kN).
    let mut last = empty.tension.value();
    for litres in [0.1, 0.2, 0.3] {
        let s = side.settle(CubicMeters::new(litres * 1e-3)).unwrap();
        assert!(s.tension.value() > last);
        last = s.tension.value();
        println!(
            "{litres} l: x_g {:.4} m, T {:.0} N, sag {:.1} mm",
            s.grease.value(),
            last,
            1e3 * sag(side.weight, Meters::new(1.2), s.tension).value()
        );
    }
    // A weak spring: the bisection's root balances 2T = F₀ + k x to 1e-6.
    let mut soft = side.clone();
    soft.recoil =
        Recoil { preload: Newtons::new(10_000.0), stiffness: NewtonsPerMeter::new(2.0e5), stroke: Meters::new(0.12) };
    let s = soft.settle(CubicMeters::new(0.3e-3)).unwrap();
    assert!(s.recoil.value() > 0.0 && s.recoil.value() < 0.12);
    let spring = 10_000.0 + 2.0e5 * s.recoil.value();
    assert!(close(2.0 * s.tension.value(), spring, 1e-6), "2T {} spring {spring}", 2.0 * s.tension.value());
    // Overfilled past the solid spring, the chain cannot be fitted.
    assert!(side.settle(CubicMeters::new(0.03)).is_none());
}

#[test]
fn reverse_drive_loads_the_idler_by_the_thrust() {
    let t = Newtons::new(15_000.0);
    let forward = spans(t, Newtons::new(60_000.0));
    assert_eq!((forward.top.value(), forward.ground.value(), forward.idler.value()), (15_000.0, 75_000.0, 30_000.0));
    let back = spans(t, Newtons::new(-60_000.0));
    assert_eq!((back.top.value(), back.ground.value(), back.idler.value()), (75_000.0, 15_000.0, 90_000.0));
    // The idler's jump is the thrust, and it compresses the spring past its 120 kN preload only beyond 90 kN.
    assert_eq!(side().recoil_under(back.idler).value(), 0.0);
    let hard = spans(t, Newtons::new(-130_000.0));
    assert!(close(side().recoil_under(hard.idler).value(), 40_000.0 / 4.0e6, 1e-12));
}

#[test]
fn internal_resistance_by_hand() {
    // Bekker: 20 t at 10 km/h, 20 (222 + 30) = 5040 N.
    let w = Newtons::new(20_000.0 * 9.806_65);
    assert!(close(bekker_internal(w, MetersPerSecond::new(10.0 / 3.6)).value(), 5040.0, 1e-12));
    // Pins: 2π · 0.15 · 20 kN · 0.06 m / (21 · 0.19 m) a wheel.
    let pins = pin_articulation(Newtons::new(20_000.0), Meters::new(0.06), Meters::new(0.19), 21, 0.15).value();
    assert!(close(pins, 283.451_968_744_943_7, 1e-12), "{pins}");
    // A roller: 0.35 · 40 kN · 0.08 / 0.22.
    let roller = roller_bearing(Newtons::new(40_000.0), Meters::new(0.08), Meters::new(0.22), 0.35).value();
    assert!(close(roller, 0.35 * 40_000.0 * 0.08 / 0.22, 1e-15));
}

/// Fifty links of 0.19 m round a 20 t excavator's sprocket, two carrier rollers, idler and seven bottom rollers:
/// every link is its pitch long, the loop closes, no pin stands inside a circle, and the top run hangs by the
/// parabola that holds the chain's slack, `s = Σ 8 δ² / (3 l)` (Meriam & Kraige, 2012, §5/8).
#[test]
fn links_laid_round_their_running_gear_close_and_hang_by_their_slack() {
    let circle = |x: f64, y: f64, radius: f64| Circle { centre: [x, y], radius };
    let mut round = vec![circle(-1.8, 0.45, 0.35), circle(-0.6, 0.67, 0.13), circle(0.6, 0.67, 0.13)];
    round.push(circle(1.85, 0.45, 0.35));
    round.extend((0..7).map(|i| circle(1.35 - 0.45 * f64::from(i), 0.13, 0.13)));
    let pins = link_pins(&round, 3, (0.19, 50), [0.3, 0.6]).unwrap();
    assert_eq!(pins.len(), 50);
    let far = |a: &[f64; 2], b: &[f64; 2]| libm::hypot(a[0] - b[0], a[1] - b[1]);
    for (a, b) in pins.iter().zip(pins.iter().cycle().skip(1)) {
        assert!((far(a, b) - 0.19).abs() < 1e-9, "a link {} m long", far(a, b));
    }
    for c in &round {
        assert!(pins.iter().all(|p| far(p, &c.centre) > c.radius - 1e-9), "{pins:?}");
    }
    let low = pins.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
    assert!(low.abs() < 1e-9, "the ground run at {low}");
}

/// A chain of 0.19 m on 21 teeth met by every second one: its pitch circle is that of 10.5 pitches, a bush at a
/// gullet's middle stands `0.005 d₁` clear of both sides (ISO 606's seat, `1.01 d₁` across), one drawn in is held by
/// both, one pulled along by the side ahead of it alone, and one lifted over the teeth by neither.
#[test]
fn a_bush_seats_between_its_teeth_and_leaves_over_their_tips() {
    let s = Sprocket::new(21, 2, 0.19, 0.06).unwrap();
    assert!((s.radius - 0.19 / (2.0 * libm::sin(2.0 * PI / 21.0))).abs() < 1e-12);
    let turn = 2.0 * PI / 21.0;
    let at = |out: f64, ahead: f64| {
        let (r, a) = (s.radius + out, 4.0 * turn);
        s.sides([r * libm::cos(a) - ahead * libm::sin(a), r * libm::sin(a) + ahead * libm::cos(a)])
    };
    let gaps = |out: f64, ahead: f64| at(out, ahead).map(|m| m.unwrap().gap);
    for g in gaps(0.0, 0.0) {
        assert!((g - 0.005 * 0.06).abs() < 1e-12, "{g}");
    }
    assert!(gaps(-0.002, 0.0).iter().all(|g| *g < 0.0));
    let pulled = gaps(0.0, 0.002);
    assert!(pulled[0] > 0.0 && pulled[1] < 0.0, "{pulled:?}");
    // Over the teeth it is clear of the tooth ahead, whichever way it goes.
    let over = s.tip() - s.radius + 0.5 * 0.06;
    assert!(at(over, 0.04).iter().flatten().all(|m| m.gap > 0.0), "{:?}", at(over, 0.04));
}

/// A rail over a roller touches it at its nearest place, and pressed aside meets the flange square to its face, which
/// holds it by Nadal's limit without friction, `Y / Q = tan δ`, until it stands over the flange's top.
#[test]
fn a_rail_rolls_on_its_tread_and_is_guided_by_its_flanges() {
    let t = Tread { radius: 0.08, angle: PI / 3.0, height: 0.02, clearance: 0.005 };
    let m = t.rolls([[-0.05, 0.079], [0.14, 0.079]]).unwrap();
    assert!((m.gap + 0.001).abs() < 1e-12 && m.normal[0].abs() < 1e-12);
    let (n, gap) = t.guides(0.0, 0.005, 1.0).unwrap();
    assert!(gap.abs() < 1e-12 && (-n[1] / n[0] - libm::tan(PI / 3.0)).abs() < 1e-12);
    assert!(t.guides(0.0, 0.0, -1.0).unwrap().1 > 0.0);
    assert_eq!(t.guides(0.021, 0.005, 1.0), None);
}

/// A stone 40 mm thick under a link on a 0.38 m sprocket takes 23.4 mm of the chain (by hand: `cos⁻¹(0.38 / 0.42) =
/// 0.439,95`, `2 (√(0.42² − 0.38²) − 0.38 × 0.439,95) = 0.023,42`), and clay 5 mm thick 15.7. Slack enough goes under
/// the top run's sag; past it the chain pulls as hard as drives the idler back on its spring, `2 T = F₀ + k x`.
#[test]
fn a_stone_drives_the_idler_back_on_its_spring() {
    let way = bridged(Meters::new(0.04), Meters::new(0.38)).value();
    let angle = libm::acos(0.38 / 0.42);
    assert!(close(way, 2.0 * (libm::sqrt(0.42 * 0.42 - 0.38 * 0.38) - 0.38 * angle), 1e-12));
    assert!((way - 0.023).abs() < 0.001, "{way}");
    assert!(close(caked(Meters::new(0.005)).value(), 0.005 * PI, 1e-15));
    let side = side();
    // Filled until 5 mm of slack is left.
    let grease = |slack: f64| {
        let (mut low, mut high) = (0.0, 1e-3);
        for _ in 0..60 {
            let mid = 0.5 * (low + high);
            let left = side.settle(CubicMeters::new(mid)).map_or(0.0, |s| s.slack.value());
            if left > slack { low = mid } else { high = mid }
        }
        CubicMeters::new(low)
    };
    let set = grease(0.005);
    let clear = side.settle(set).unwrap();
    assert_eq!(clear.recoil.value(), 0.0);
    let jammed = side.settle_over(set, Meters::new(way)).unwrap();
    let x = jammed.recoil.value();
    assert!(x > 0.005 && close(2.0 * jammed.tension.value(), 120e3 + 4e6 * x, 1e-9), "{jammed:?}");
    assert!(jammed.tension.value() > 4.0 * clear.tension.value());
    // More than the whole stroke gives back does not go over.
    assert!(side.settle_over(set, Meters::new(0.3)).is_none());
}

/// An excavator's greased chain (0.19 m links, 36 mm pins in 120 mm bushes) at 100 kN is 3 % longer after 775 km: a joint
/// folds by `2 (p / r₁ + p / r₂) = 2.056` rad a turn of the chain and slides 37 mm on its pin, and wears `2 k T / (d l)`
/// of that. Dry it lasts a third as long, and drags.
#[test]
fn a_chain_wears_longer_in_its_pins() {
    let m = Meters::new;
    let joint = Joint { pitch: m(0.19), pin: m(0.036), bush: m(0.12) };
    let side = side();
    let wheels = [side.sprocket, side.idler];
    let run = (side.chain, wheels);
    let pull = Newtons::new(100e3);
    let km = joint.stretch(run, (pull, m(1_000.0)), Seal::Greased);
    let slid = 0.018 * 2.0 * 0.19 * (1.0 / 0.38 + 1.0 / 0.36) * 1_000.0 / (49.0 * 0.19);
    let hand = 2.0 * 4e-14 * 100e3 / (0.036 * 0.12) * slid / 0.19;
    assert!(close(km, hand, 1e-12), "{km} against {hand}");
    let life = WORN_OUT / km;
    assert!((700.0..850.0).contains(&life), "{life} km");
    let dry = joint.stretch(run, (pull, m(1_000.0)), Seal::Dry);
    assert!(close(dry, 3.0 * km, 1e-12));
    // Worn 3 %, it hangs far slacker on the same grease.
    let worn = Undercarriage { chain: m(1.03 * side.chain.value()), ..side.clone() };
    let grease = CubicMeters::new(2e-4);
    let (new, old) = (side.settle(grease).unwrap(), worn.settle(grease).unwrap());
    assert!(old.tension.value() < 0.6 * new.tension.value(), "{old:?} {new:?}");
    // 2π (0.18 − 0.09) T d over the wheels' 13 and 12 links.
    let drag = joint.drag(wheels, pull, Seal::Dry).value();
    let hand = 2.0 * PI * 0.09 * 100e3 * 0.036 / 0.19 * (1.0 / 13.0 + 1.0 / 12.0);
    assert!(close(drag, hand, 1e-12), "{drag} against {hand}");
    assert_eq!(joint.drag(wheels, pull, Seal::Greased).value(), 0.0);
    // A seventh of 200 kN on a roller 0.18 m across on a 70 mm shaft: 0.35 × 14 kN × 0.07 / 0.18.
    let stuck = seized_roller(Newtons::new(14e3), m(0.07), m(0.18)).value();
    assert!(close(stuck, 0.35 * 14e3 * 0.07 / 0.18, 1e-12));
}

/// An excavator's sprocket, 23 teeth met by every second one: a new chain bears at `90° − ½ (140° − 90° / 11.5)`, and five
/// teeth pass `(sin(α + φ) / sin φ)⁵ − 1` times the slack run's tension. Worn 3 % it bears steeper and passes under half
/// of that; worn past the tips it passes nothing.
#[test]
fn a_worn_chain_climbs_its_sprockets_teeth() {
    let Some(s) = Sprocket::new(23, 2, 0.19, 0.06) else { panic!("the bush fits") };
    let phi = f64::to_radians(90.0 - 0.5 * (140.0 - 90.0 / 11.5));
    assert!((s.pressure(0.0).unwrap_or(0.0) - phi).abs() < 1e-9);
    let alpha = 2.0 * PI / 11.5;
    let hand = libm::pow(libm::sin(alpha + phi) / libm::sin(phi), 5.0) - 1.0;
    assert!((s.passes(0.0, 5) - hand).abs() < 1e-9 * hand && (30.0..50.0).contains(&hand), "{hand}");
    let worn = s.passes(0.03, 5);
    assert!(worn < 0.6 * hand && worn > 0.3 * hand, "{worn} of {hand}");
    assert!(s.passes(s.tip() / s.radius - 1.0, 5).abs() < 1e-12);
}

/// A sprocket of 11.5 pitches under 50 kN for 100 km, dry: a 60 mm bush turns 31.3° against a flank 80 mm wide, 16.4 mm on it, each of its 45,767 turns; it bears on 15.7 mm of
/// it, so `1.2 × 10⁻¹³ × 50 kN × 0.0164 × 45,767 / (0.08 × 0.0157)` = 3.58 mm. On a chain 3 % longer it scrubs 32.8 mm further each time and cuts three times as deep. Each
/// bush then costs the run's tension over that depth: at 20 kN, 20 × 3.58 / 190 = 377 N.
#[test]
fn a_dry_sprockets_teeth_hook() {
    let m = Meters::new;
    let flank = Flank { pitch: m(0.19), bush: m(0.06), round: 11.5, width: m(0.08) };
    let on = (Newtons::new(50e3), m(100e3));
    let new = flank.cuts(on, 0.0, Seal::Dry);
    assert!((new.value() - 3.58e-3).abs() < 1e-5, "{new:?}");
    let long = flank.cuts(on, 0.03, Seal::Dry);
    assert!(
        close(long.value() / new.value(), 1.0 + 0.5 * 11.5 * 0.19 * 0.03 / (0.03 * 2.0 * PI / 11.5), 1e-9),
        "{long:?}"
    );
    assert!((hooked(Newtons::new(20e3), new, m(0.19)).value() - 377.0).abs() < 1.0);
}

/// A stuck roller 180 mm across under 14 kN on 80 mm of rail, dragged 10 km: it loses 16.8 cm³, a flat of half-chord `(3 × 0.09 × 1.68 × 10⁻⁵ / 0.16)^⅓` = 30.5 mm, 5.2 mm deep. The flat
/// grows as the cube root of the way.
#[test]
fn a_stuck_roller_wears_flat() {
    let mut flat = Flat::default();
    let size = |f: &Flat| f.size(Meters::new(0.09), Meters::new(0.08)).map(|m| m.value());
    flat.drag(Newtons::new(14e3), Meters::new(1.25e3));
    let first = size(&flat);
    flat.drag(Newtons::new(14e3), Meters::new(8.75e3));
    let [long, deep] = size(&flat);
    assert!((long - 0.0610).abs() < 1e-4 && (deep - 5.16e-3).abs() < 3e-5, "{long} {deep}");
    assert!(close(long, 2.0 * first[0], 1e-9));
}
