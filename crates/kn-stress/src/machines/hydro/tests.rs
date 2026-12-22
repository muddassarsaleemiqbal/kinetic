//! The hydrostatic loader and the oil-legged power split against hand calculation, on an engine that fires.

use super::*;

/// The loop's displacement, m³/rad, its rated pressure and speed, a unit's leak, m³/(s·Pa), and the two shares of its
/// rated loss (dry two thirds, sheared one: `kn_net_fluid`, `swash.rs`).
fn hand() -> (f64, f64, f64, f64, [f64; 2]) {
    let u = unit();
    let (d, p, w) = (u.displacement.value(), u.rated.value(), u.rated_speed);
    let lost = 1.0 / u.efficiency - 1.0;
    (d, p, w, u.slip * d * w / p, [lost * 2.0 / 3.0, lost / 3.0])
}

/// Half lever up a 30 % slope. The wheels pull the weight along it and the rolling resistance, `m g (0.3 + 0.03) /
/// √1.09` = 18.6 kN, so the motor's shaft turns against 195.3 N·m: with its own dry loss off its pressure and its
/// sheared one off its torque the lines stand `Δp = (T + T_v ω/ω_r) / (D (1 − c))` apart, and it turns at what the pump
/// moves less both units' leaks. Then what the engine gives is the climb, the rolling and the loop's heat.
#[test]
fn a_loader_climbs_on_oil_alone() {
    let mut r = HydroRig::new().unwrap();
    r.set_grade(0.3);
    r.park(true);
    r.run(1.0);
    r.set_lever(0.5);
    r.park(false);
    r.run(6.0);
    let s = r.reading();
    let (along, rolling) = r.loads();
    assert!((s.pull / (along + rolling) - 1.0).abs() < 5e-3, "pull {} of {}", s.pull, along + rolling);
    let (d, p, w, leak, [dry, sheared]) = hand();
    let turn = s.kmh / 3.6 / WHEEL * FINAL;
    let across = ((along + rolling) * WHEEL / FINAL + sheared * d * p * turn / w) / (d * (1.0 - dry)) / 1e5;
    eprintln!("{s:.2?}: across by hand {across:.1} bar");
    assert!(((s.bar[0] - s.bar[1]) / across - 1.0).abs() < 0.01, "{} bar against {across}", s.bar[0] - s.bar[1]);
    let moved = 0.5 * d * s.engine.0 * PI / 30.0 - leak * (2.0 * s.bar[0] - s.bar[1]) * 1e5;
    let kmh = moved / d * WHEEL / FINAL * 3.6;
    assert!((s.kmh / kmh - 1.0).abs() < 0.01, "{} km/h against {kmh}", s.kmh);
    let given = s.engine.1 * s.engine.0 * PI / 30.0;
    let used = s.pull * s.kmh / 3.6 + s.heat * 1e3;
    eprintln!("the engine gives {given:.0} W, the climb, the ground and the heat take {used:.0}");
    assert!((given / used - 1.0).abs() < 0.03, "{given} W against {used}");
    assert_eq!(r.faults(), (0, 0));
}

/// Rolled down 30 % at full lever it drives its pump: the astern line is the high one, and the engine, its fuel cut by
/// its governor, is spun over its set speed, where the control takes stroke off it and it holds the machine. Its lever centred, only the leaks let it
/// down: `ω = G (2 p − p₀) / D`, 0.4 km/h, as such a machine creeps on a hill with its brake off.
#[test]
fn a_loader_is_held_down_a_slope_by_its_engine() {
    let mut r = HydroRig::new().unwrap();
    r.set_grade(-0.3);
    r.set_lever(1.0);
    r.run(8.0);
    let s = r.reading();
    eprintln!("{s:.2?}");
    assert!(
        s.bar[1] > 5.0 * s.bar[0]
            && s.engine.1 < 0.0
            && (5.0..11.0).contains(&s.kmh)
            && s.engine.0 < 1.25 * SET * 30.0 / PI
    );
    r.set_lever(0.0);
    r.run(4.0);
    let s = r.reading();
    let (d, .., leak, _) = hand();
    let creep = leak * (2.0 * s.bar[1] - s.bar[0]) * 1e5 / d * WHEEL / FINAL * 3.6;
    eprintln!("creeps {:.3} km/h, by hand {creep:.3}", s.kmh);
    assert!((s.kmh / creep - 1.0).abs() < 0.02 && s.kmh < 0.5, "{} km/h against {creep}", s.kmh);
}

/// Driven at full lever into a bank it cannot move, it stands with its reliefs blowing the whole pump round, the line at
/// their 380 bar over the gallery and their override, and the engine lugged but not stalled.
#[test]
fn a_loader_stopped_by_a_bank_blows_its_reliefs_and_keeps_its_engine() {
    let mut r = HydroRig::new().unwrap();
    r.set_bank(80e3);
    r.run(1.0);
    r.set_lever(1.0);
    let mut least = f64::INFINITY;
    for _ in 0..240 * 4 {
        r.step();
        least = least.min(r.reading().engine.0);
    }
    let s = r.reading();
    let rated = 80e-3 * 2500.0;
    let want = s.bar[2] + 380.0 * (1.0 + 0.1 * s.blown / rated);
    eprintln!("{s:.1?}, the line by hand {want:.1} bar, the engine at least {least:.0} rpm");
    assert!(s.kmh.abs() < 1e-3 && s.blown > 50.0 && (s.bar[0] / want - 1.0).abs() < 2e-3);
    assert!(least > 0.84 * SET * 30.0 / PI, "the engine sagged to {least} rpm");
}

/// The split with its leg of oil, 65 kW at its ring. With its leg centred and every watt through the gears it keeps
/// 85.5 %, what is lost being the pump's drag, the charge pump and the leaks that hold the sun still; it keeps as much a
/// little past there, where the ring's torque and so the lines' pressure is less; with half the power round through the
/// oil it keeps 74 % (a tractor's boxes: 90 to 93 % at such a point and 82 to 86 % between, `machines-drivetrain.md` §4.5,
/// their units sized to a larger engine). Asked to stand under 300 N·m it stands with its engine turning, the creep of
/// its leaks trimmed off, and turns some 23 kW into heat doing it.
#[test]
fn a_split_with_a_leg_of_oil_peaks_where_the_leg_stands_and_holds_a_hill() {
    let mut r = split::SplitRig::new(300.0).unwrap();
    r.run(4.0);
    let s = r.reading();
    eprintln!("standing: {s:.3?}");
    assert!(s.ratio.abs() < 0.005 && s.stroke > 0.9 && s.engine > 2200.0, "{s:?}");
    let mut found = Vec::new();
    for ratio in [0.75, 1.5, 2.0, 2.5] {
        r.ask(ratio);
        r.set_load(65e3 / (ratio * SET));
        r.run(20.0);
        // Over two seconds: its engine's firing beats in the lines' pressures and so in the leg's heat.
        let (mut given, mut out) = (0.0, 0.0);
        for _ in 0..480 {
            r.step();
            let p = r.reading().power;
            (given, out) = (given + p.0, out + p.1);
        }
        let s = r.reading();
        found.push(out / given);
        eprintln!("{ratio}: {:.4}, {s:.3?}", out / given);
        assert!((s.ratio / ratio - 1.0).abs() < 0.02, "asked {ratio}, {}", s.ratio);
    }
    let [low, centred, past, high] = found[..] else { panic!("{found:?}") };
    assert!((centred - 0.855).abs() < 0.01 && (past - centred).abs() < 0.01, "{found:?}");
    assert!((low - 0.736).abs() < 0.02 && high < past, "{found:?}");
    assert_eq!(r.faults(), (0, 0));
}
