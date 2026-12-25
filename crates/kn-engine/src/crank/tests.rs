use core::f64::consts::PI;

use kn_math::det;
use kn_units::Meters;

use super::*;
use crate::combustion::{Burn, Closed, EVO, Surroundings, TDC, Table, Timing, exchange};
use crate::gas;
use crate::spec::{Cycle, Geometry, Layout, cylinders};

fn geometry(n: usize) -> Geometry {
    Geometry::new(Meters::new(0.100), Meters::new(0.110), Meters::new(0.180), 17.0, n, Cycle::FourStroke).unwrap()
}

/// One fired diesel cycle at 1,500 rpm into `trace`.
fn fired(g: &Geometry, table: &Table, trace: &mut Trace) {
    let omega = 1500.0 * PI / 30.0;
    let env = Surroundings {
        omega,
        piston_speed: g.stroke * omega / PI,
        wall: 450.0,
        crankcase: 1e5,
        leak: 0.0,
        woschni: 3.26 * det::pow(g.bore, -0.2),
        swept: g.swept(),
        vent: None,
    };
    let m = 2.0e5 * table.volume[0] / (gas::R * 330.0);
    let mut c = Closed::trap(table, m, 330.0, &mut trace.p, &mut trace.work);
    c.advance(table, TDC - 6, Burn::None, 0.0, &env, &mut trace.p, &mut trace.work);
    let burn = Burn::Diesel { soi: -6f64.to_radians(), duration: 50f64.to_radians(), aid: 0.0, cooling: 15.0 };
    c.advance(table, EVO, burn, 0.06e-3 * 42.6e6, &env, &mut trace.p, &mut trace.work);
    exchange(table, Cycle::FourStroke, 2.2e5, 2.0e5, &mut trace.p, &mut trace.work);
}

/// Every cylinder of a layout holding the same fired cycle in both slots.
fn engine(layout: Layout, n: usize) -> (Table, Vec<(f64, Traces)>, Balance) {
    let g = geometry(n);
    let table = Table::new(&g, Timing::four_stroke());
    let mut trace = Trace::new(0);
    fired(&g, &table, &mut trace);
    let cyls = cylinders(layout, n, Cycle::FourStroke).unwrap();
    let held = cyls
        .iter()
        .map(|c| {
            let mut t = Traces::new(0);
            t.slots[0] = Trace { cycle: 0, ..trace.clone() };
            t.slots[1] = Trace { cycle: 1, ..trace.clone() };
            (c.fire + table.ivc() - 4.0 * PI, t)
        })
        .collect();
    (table, held, Balance::new(&cyls, 1.2, [g.crank(), g.rod, g.spacing()], false))
}

fn gas_work(table: &Table, held: &[(f64, Traces)], theta: f64) -> f64 {
    held.iter().map(|(start, t)| t.work(table, *start, theta)).sum()
}

#[test]
fn the_angle_average_is_exact_in_work() {
    let (table, held, balance) = engine(Layout::Inline, 4);
    let (start, t) = &held[0];
    // Steps of uneven size over one cycle add up to the cycle's work exactly.
    let omega = 157.0;
    let mut theta = *start;
    let mut sum = 0.0;
    let mut recip = 0.0;
    let mut k = 0;
    while theta < start + table.period {
        let d = (0.05 + 0.6 * f64::from(k % 7) / 7.0).min(start + table.period - theta);
        let w = (t.work(&table, *start, theta + d) - t.work(&table, *start, theta)) / d;
        sum += w * d;
        recip += balance.torque(theta, theta + d, omega) * d;
        theta += d;
        k += 1;
    }
    assert!((sum - t.slots[0].total()).abs() < 1e-9 * t.slots[0].total().abs());
    // The pistons' inertia does no net work over a cycle at constant speed.
    assert!(recip.abs() < 1e-9, "{recip}");
    println!("IMEP {:.2} bar", t.slots[0].total() / geometry(4).swept() / 1e5);
}

/// The amplitude of crank order `order` (per revolution) of `f` sampled over two revolutions.
fn order(samples: &[f64], order: f64) -> f64 {
    let n = samples.len();
    let nf = f64::from(u32::try_from(n).unwrap());
    let (mut re, mut im) = (0.0, 0.0);
    for (j, x) in samples.iter().enumerate() {
        let a = 2.0 * PI * order * 2.0 * f64::from(u32::try_from(j).unwrap()) / nf;
        re += x * a.cos();
        im += x * a.sin();
    }
    2.0 * (re * re + im * im).sqrt() / nf
}

#[test]
fn eng_06_the_mounts_feel_the_firing_order() {
    // ENG-06: the roll reaction's dominant order is 2× rev for an I4, 3× for an I6 and 4× for a 90° V8, at 1,500 rpm.
    let omega = 1500.0 * PI / 30.0;
    for (layout, n, expect) in [(Layout::Inline, 4, 2.0), (Layout::Inline, 6, 3.0), (Layout::Vee(PI / 2.0), 8, 4.0)] {
        let (table, held, balance) = engine(layout, n);
        let samples: Vec<f64> = (0..2880)
            .map(|j| {
                let th = 4.0 * PI * f64::from(j) / 2880.0;
                let h = 1e-5;
                let gas = (gas_work(&table, &held, th + h) - gas_work(&table, &held, th - h)) / (2.0 * h);
                balance.reaction(th, th, omega, gas).roll
            })
            .collect();
        let orders: Vec<(f64, f64)> =
            (1..=16).map(|k| (0.5 * f64::from(k), order(&samples, 0.5 * f64::from(k)))).collect();
        let top = orders.iter().fold((0.0, 0.0), |best, &o| if o.1 > best.1 { o } else { best });
        println!("{layout:?} {n}: dominant order {} at {:.0} N·m", top.0, top.1);
        assert_eq!(top.0, expect, "{orders:?}");
    }
}

#[test]
fn eng_06_balance_shafts_cancel_the_i4s_second_order() {
    let g = geometry(4);
    let cyls = cylinders(Layout::Inline, 4, Cycle::FourStroke).unwrap();
    let omega = 3000.0 * PI / 30.0;
    let vertical =
        |b: &Balance| -> Vec<f64> { (0..1440).map(|j| b.shaking(4.0 * PI * f64::from(j) / 1440.0, omega).1).collect() };
    let bare = Balance::new(&cyls, 1.2, [g.crank(), g.rod, g.spacing()], false);
    let shafts = Balance::new(&cyls, 1.2, [g.crank(), g.rod, g.spacing()], true);
    let (a, b) = (order(&vertical(&bare), 2.0), order(&vertical(&shafts), 2.0));
    // 4 m r λ ω² (Heywood 2018, §2.2) without; over 98 % cancelled with.
    let expect = 4.0 * 1.2 * g.crank() * (g.crank() / g.rod) * omega * omega;
    assert!((a / expect - 1.0).abs() < 1e-6, "{a} vs {expect}");
    assert!(b < 0.02 * a, "{b} of {a}");
    // An inline six, a cross-plane V8 and any boxer are balanced in force (primary turning parts on the counterweights).
    for (layout, n) in
        [(Layout::Inline, 6), (Layout::Vee(PI / 2.0), 8), (Layout::Flat, 2), (Layout::Flat, 4), (Layout::Flat, 6)]
    {
        let c = cylinders(layout, n, Cycle::FourStroke).unwrap();
        let bal = Balance::new(&c, 1.2, [g.crank(), g.rod, g.spacing()], false);
        let worst = (0..720)
            .map(|j| bal.shaking(f64::from(j).to_radians(), omega))
            .fold(0.0_f64, |m, (y, z)| m.max(y.hypot(z)));
        assert!(worst < 1e-6 * expect, "{layout:?} {n}: {worst}");
    }
}

/// ENG-06's rocking couples. An inline three's primary couple is `√3 m r ω² s` at its crank's worst plane (three
/// forces 120° apart, the ends `2 s` apart: Heywood 2018, §2.2's engines' balance; Taylor 1985, vol. 2, ch. 8), and
/// the counterweights leave half of it, turning against the crank: the same nodding and swinging amplitude; a balance
/// shaft leaves none of it. An inline four, an inline six and a cross-plane V8 rock with neither order. An inline five
/// is unbalanced in both, its second order the pistons' forces summed one by one.
#[test]
fn eng_06_the_block_rocks_as_its_layout_leaves_it() {
    let omega = 3000.0 * PI / 30.0;
    let of = |layout, n, shafts| {
        let g = geometry(n);
        let c = cylinders(layout, n, Cycle::FourStroke).unwrap();
        (Balance::new(&c, 1.2, [g.crank(), g.rod, g.spacing()], shafts), c, g)
    };
    let couple = |b: &Balance, pick: fn(Wrench) -> f64, n: f64| {
        let at = |j: i32| 4.0 * PI * f64::from(j) / 1440.0;
        order(&(0..1440).map(|j| pick(b.reaction(at(j), at(j), omega, 0.0))).collect::<Vec<_>>(), n)
    };
    let (three, _, g) = of(Layout::Inline, 3, false);
    let half = 0.5 * 3f64.sqrt() * 1.2 * g.crank() * omega * omega * g.spacing();
    let picks: [fn(Wrench) -> f64; 2] = [|w| w.pitch, |w| w.yaw];
    for pick in picks {
        let got = couple(&three, pick, 1.0);
        println!("inline three rocks by {got:.1} N·m, hand {half:.1} N·m");
        assert!((got / half - 1.0).abs() < 1e-6, "{got} against {half}");
        assert!(couple(&of(Layout::Inline, 3, true).0, pick, 1.0) < 1e-6 * half);
        for (layout, n) in [(Layout::Inline, 4), (Layout::Inline, 6), (Layout::Vee(PI / 2.0), 8)] {
            let b = of(layout, n, false).0;
            for turns in [1.0, 2.0] {
                assert!(couple(&b, pick, turns) < 1e-6 * half, "{layout:?} {n} rocks at order {turns}");
            }
        }
    }
    let (five, cylinders, g) = of(Layout::Inline, 5, false);
    let lambda = g.crank() / g.rod;
    let second: Vec<f64> = (0..1440)
        .map(|j| {
            let theta = 4.0 * PI * f64::from(j) / 1440.0;
            let push = |c: &crate::spec::Cylinder| c.axial * g.spacing() * lambda * (2.0 * (theta + c.throw)).cos();
            1.2 * g.crank() * omega * omega * cylinders.iter().map(push).sum::<f64>()
        })
        .collect();
    let (got, want) = (couple(&five, |w| w.pitch, 2.0), order(&second, 2.0));
    println!("inline five nods at twice the crank's rate by {got:.1} N·m, hand {want:.1} N·m");
    assert!(want > 0.1 * half && (got / want - 1.0).abs() < 1e-6, "{got} against {want}");
}

/// The block's push over a step is the forces' mean over the step's angle: a hundred short spans add up to one long
/// one's impulse. At 7,200 rpm a 240 Hz step holds one whole swing of an inline four's second order, and the block
/// feels none of it, where the force at each step's start stood still at its peak.
#[test]
fn the_block_takes_a_steps_whole_impulse() {
    let g = geometry(4);
    let b = Balance::new(
        &cylinders(Layout::Inline, 4, Cycle::FourStroke).unwrap(),
        1.2,
        [g.crank(), g.rod, g.spacing()],
        false,
    );
    let (omega, span) = (400.0, 400.0 / 240.0);
    let parts: f64 = (0..100)
        .map(|j| b.reaction(0.3 + span * f64::from(j) / 100.0, 0.3 + span * f64::from(j + 1) / 100.0, omega, 0.0))
        .map(|w| w.vertical / 100.0)
        .sum();
    let whole = b.reaction(0.3, 0.3 + span, omega, 0.0).vertical;
    assert!((parts / whole - 1.0).abs() < 1e-9, "{parts} and {whole}");
    let fast = 7200.0 * PI / 30.0;
    let (peak, felt) = (b.shaking(0.0, fast).1, b.reaction(0.0, fast / 240.0, fast, 0.0).vertical);
    assert!(peak > 1e4 && felt.abs() < 1e-9 * peak, "{felt} of {peak}");
}

#[test]
fn the_tooth_sensor_reads_the_interval_mean() {
    // A crank at 1,500 rpm with a ±10 % second-order ripple: the sensor reads the true mean of each interval.
    let mut s = ToothSensor::new(PI, 0.0);
    let (mut theta, mut t): (f64, f64) = (0.0, 0.0);
    let dt = 1.0 / 240.0;
    let w0 = 157.08;
    for _ in 0..240 {
        let w = w0 * (1.0 + 0.1 * (2.0 * theta).sin());
        s.read(theta, theta + w * dt, t, dt);
        theta += w * dt;
        t += dt;
    }
    assert!((s.speed / w0 - 1.0).abs() < 0.03, "{}", s.speed);
}
