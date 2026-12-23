//! Where a real engine's fuel goes, load by load, and what it smokes: Caterpillar's test sheet of a C9 (DM8501: a 112 by 149 mm
//! turbocharged six, 16.1 to 1, 250 kW of generator at 1,800 rpm), whose heats add up to its fuel's within a thousandth.

use core::f64::consts::PI;

use kn_units::Meters;

use super::scaling::charged;
use super::*;
use crate::spec::{Cycle, Geometry, Layout};

const DT: f64 = 1.0 / 240.0;

/// 1,800 rpm.
const SPEED: f64 = 1800.0 * PI / 30.0;

/// The sheet at one load, its shares in per cent of the fuel's lower heating value.
struct Sheet {
    /// Brake horsepower.
    power: f64,
    /// The crank's share.
    work: f64,
    /// The exhaust's and the charge cooler's, the steam's latent heat (which the sheet counts by the higher value) left out.
    exhaust: f64,
    /// The water's, the oil cooler's in it, and the air's around the engine.
    cooled: f64,
    /// The exhaust in its manifold, K.
    manifold: f64,
    /// NOx and particulates, g per kg of fuel.
    nox: f64,
    soot: f64,
}

/// 100, 75, 50, 25 and 10 % of the generator's load.
const SHEET: [Sheet; 5] = [
    Sheet { power: 398.0, work: 40.6, exhaust: 42.7, cooled: 16.7, manifold: 890.0, nox: 18.8, soot: 0.52 },
    Sheet { power: 302.0, work: 38.5, exhaust: 44.2, cooled: 17.4, manifold: 827.0, nox: 13.5, soot: 0.67 },
    Sheet { power: 211.0, work: 36.0, exhaust: 44.9, cooled: 19.1, manifold: 776.0, nox: 11.5, soot: 0.69 },
    Sheet { power: 124.0, work: 33.7, exhaust: 41.3, cooled: 25.0, manifold: 720.0, nox: 11.3, soot: 1.08 },
    Sheet { power: 68.9, work: 31.1, exhaust: 38.0, cooled: 30.9, manifold: 628.0, nox: 14.8, soot: 1.24 },
];

/// The class's engine in the C9's size, its turbine cut to give the sheet's 3.6 bar at full load.
fn c9() -> EngineSpec {
    let geometry = (0.112, 0.149, 6, Layout::Inline);
    let mut spec = charged(geometry, 3.62e5, SPEED * 0.149 / PI, 1.8, false);
    spec.geometry =
        Geometry::new(Meters::new(0.112), Meters::new(0.149), Meters::new(0.24), 16.1, 6, Cycle::FourStroke).unwrap();
    if let Some(turbo) = &mut spec.air.turbo {
        turbo.turbine.area *= 0.55;
    }
    spec
}

/// The model held at `power` (hp) for 30 s and then read over ten.
fn held(power: f64) -> Sheet {
    let target = power * 745.7 / SPEED;
    let mut e = Engine::new(c9(), 0.0, 101_325.0, 298.15, 363.15).unwrap();
    let (mut theta, mut rack, mut mean) = (0.0, 0.3, 0.0);
    let (mut start, mut work, mut cooler, mut cooled, mut nox, mut soot) = (Books::default(), 0.0, 0.0, 0.0, 0.0, 0.0);
    for k in 0..240_u32 * 40 {
        let out = e.step(&Inputs { t_ambient: 298.15, ..Inputs::warm(theta, SPEED, DT, rack) });
        let torque = out.torque - out.damping * SPEED;
        theta += SPEED * DT;
        mean += (torque - mean) * DT / 0.3;
        rack = (rack + (target - mean) / 1500.0 * DT).clamp(0.0, 1.0);
        if k == 240 * 30 {
            start = e.books;
        }
        if k >= 240 * 30 {
            work += torque * SPEED * DT;
            cooler += out.q_intercooler * DT;
            cooled += (out.q_coolant + out.q_oil) * DT;
            nox += out.emissions.nox * DT;
            soot += out.emissions.soot * DT;
        }
    }
    assert!((mean - target).abs() < 0.02 * target, "{mean} N·m of {target}");
    let (b, fuel) = (e.books, e.books.fuel - start.fuel);
    let share = |joules: f64| 100.0 * joules / (b.chemical - start.chemical);
    println!("{power} hp: the charge cooler takes {:.1} %", share(cooler));
    Sheet {
        power,
        work: share(work),
        // The books' exhaust is what it leaves with over what its cooled charge came in with: the cooler's share is in it.
        exhaust: share(b.exhaust - start.exhaust + b.unburnt() - start.unburnt()),
        cooled: share(cooled + b.blowby - start.blowby),
        manifold: e.t_exhaust,
        nox: 1e3 * nox / fuel,
        soot: 1e3 * soot / fuel,
    }
}

/// Its exhaust and its charge cooler carry off what the real one's do, within 3.2 points at every load; its water, oil and skin
/// within 5, always a little short; its crank keeps 1 to 5 points too much, the most at light load, where the real one injects later
/// than this model's fixed timing. Its manifold is as hot within 20 K down to half load, its NOx within a quarter at every load,
/// and its soot within a factor of two.
#[test]
fn eng_01_its_fuel_goes_where_a_real_engines_goes() {
    for want in SHEET {
        let got = held(want.power);
        println!(
            "{} hp: work {:.1} of {}, exhaust {:.1} of {}, cooled {:.1} of {}, {:.0} K of {}, NOx {:.1} of {}, soot {:.2} of {}",
            want.power,
            got.work,
            want.work,
            got.exhaust,
            want.exhaust,
            got.cooled,
            want.cooled,
            got.manifold,
            want.manifold,
            got.nox,
            want.nox,
            got.soot,
            want.soot
        );
        assert!((0.0..5.0).contains(&(got.work - want.work)));
        assert!((got.exhaust - want.exhaust).abs() < 3.2 && (0.0..5.0).contains(&(want.cooled - got.cooled)));
        assert!(want.power < 200.0 || (got.manifold - want.manifold).abs() < 20.0);
        assert!((got.nox / want.nox).ln().abs() < 1.3_f64.ln() && (got.soot / want.soot).ln().abs() < 2.0_f64.ln());
    }
}
