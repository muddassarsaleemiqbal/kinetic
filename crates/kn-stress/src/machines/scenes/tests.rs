//! The machine scenes, small: each runs as it should (the timing is the example's, `examples/machines.rs`).

use super::fleet::{Fleet, Mix};
use super::ground::Ground;
use super::yard::Yard;
use super::*;

/// M1 at ten units for 6 s: every engine holds between its rated and no-load speeds through the load steps (the
/// governor's droop line, 2,000 to 2,376 rpm, with room for the step's dip), and nothing turns at a non-finite rate.
#[test]
fn m1_engines_hold_their_governors_through_the_load_steps() {
    let mut f = Fleet::new(Mix::Engines, 10, Tiers::Whole).unwrap();
    let mut least = f64::INFINITY;
    let mut most = 0.0_f64;
    for _ in 0..360 {
        f.frame();
        let r = f.reading();
        assert!(r.finite);
        if r.time > 0.5 {
            (least, most) = (least.min(r.rpm.0), most.max(r.rpm.1));
        }
    }
    println!("M1 ×10 units: cranks from {least:.0} to {most:.0} rpm");
    assert!(least > 1900.0 && most < 2400.0, "{least} to {most}");
}

/// Twelve engines worked out once a frame, one cylinder for all of each one's, beside the same twelve in full for 10 s of load steps: each burns the same
/// fuel within 1 %, and its crank is within 1 % of its speed for 95 frames of 100, and within 4 % in those where one is taking up a load step.
#[test]
fn an_engine_nobody_stands_by_burns_and_turns_as_its_whole_twin() {
    let mut far = Fleet::new(Mix::Engines, 12, Tiers::Reduced).unwrap();
    let mut whole = Fleet::new(Mix::Engines, 12, Tiers::Whole).unwrap();
    far.leave();
    let mut apart = Vec::new();
    for _ in 0..600 {
        far.frame();
        whole.frame();
        if far.reading().time > 0.5 {
            for (a, b) in far.cranks().zip(whole.cranks()) {
                apart.push((a / b - 1.0).abs());
            }
        }
    }
    let fuel = |f: &Fleet| f.books().map(|b| (b.fuel, b.shaft)).collect::<Vec<_>>();
    let (a, b) = (fuel(&far), fuel(&whole));
    apart.sort_unstable_by(f64::total_cmp);
    let [middle, most, worst] = [apart.len() / 2, apart.len() * 19 / 20, apart.len() - 1].map(|i| 100.0 * apart[i]);
    println!("cranks {middle:.3} % apart, most within {most:.2}, worst {worst:.2}; {a:.4?} kg and J, whole {b:.4?}");
    assert!(most < 1.0 && worst < 4.0, "{most} and {worst} %");
    for ((f, w), (g, v)) in a.into_iter().zip(b) {
        assert!((f / g - 1.0).abs() < 0.01 && (w / v - 1.0).abs() < 0.01, "{f} of {g} kg, {w} of {v} J");
    }
}

/// M4 at four units (two tractors, two loaders) for 8 s: the tractors step their groups under load, up and down, and
/// every crank stays turning between 1,700 and 2,600 rpm (a step down at light load drives the crank past its
/// governor's no-load speed by up to the groups' 15 % ratio step until the governor and friction take it back:
/// engine braking).
#[test]
fn m4_tractors_shift_under_load_and_loaders_run_through_converters() {
    let mut f = Fleet::new(Mix::Machines, 4, Tiers::Whole).unwrap();
    let mut least = f64::INFINITY;
    let mut most = 0.0_f64;
    for _ in 0..480 {
        f.frame();
        let r = f.reading();
        assert!(r.finite);
        if r.time > 0.5 {
            (least, most) = (least.min(r.rpm.0), most.max(r.rpm.1));
        }
    }
    let r = f.reading();
    println!("M4 ×4 units: {} shifts; cranks from {least:.0} to {most:.0} rpm", r.shifts);
    assert!(r.shifts >= 4, "{} shifts", r.shifts);
    assert!(least > 1700.0 && most < 2600.0, "{least} to {most}");
}

/// M4 on the ground at two tractors and two loaders for 8 s: the tractors plough and step their groups up and down
/// under load, the loaders drag their blades through their converters, and every machine keeps moving forward with its
/// engine between 1,700 and 2,600 rpm.
#[test]
fn m4_on_the_ground_tractors_plough_and_shift_while_loaders_push() {
    let mut g = Ground::new(2, 2).unwrap();
    let (mut least, mut most, mut slowest) = (f64::INFINITY, 0.0_f64, f64::INFINITY);
    for _ in 0..480 {
        g.frame();
        let r = g.reading();
        assert!(r.finite);
        if r.time > 3.0 {
            (least, most, slowest) = (least.min(r.rpm.0), most.max(r.rpm.1), slowest.min(r.speed.0));
        }
    }
    let r = g.reading();
    println!(
        "M4 on the ground, 2 + 2: {} shifts; cranks from {least:.0} to {most:.0} rpm; slowest {slowest:.2} m/s; {r:?}",
        r.shifts
    );
    assert!(r.shifts >= 4, "{} shifts", r.shifts);
    assert!(least > 1700.0 && most < 2600.0, "{least} to {most}");
    assert!(slowest > 0.5, "slowest {slowest} m/s");
}

/// M3 at four sets for 19.5 s: through the 0 → 60 % and 60 → 100 % steps the bus dips within 10 % and through the
/// 100 → 0 % rejection rises within 12 % (MECH-06's G2 figures, `kn-engine`'s `genset.rs`), and 4.5 s after the
/// rejection it is back inside ±2 % of 50 Hz.
#[test]
fn m3_gensets_ride_the_load_cycle() {
    let mut g = Gensets::new(4).unwrap();
    let (mut least, mut most) = (f64::INFINITY, 0.0_f64);
    for _ in 0..1170 {
        g.frame();
        let r = g.farm().reading();
        if r.time > 1.0 {
            (least, most) = (least.min(r.hertz), most.max(r.hertz));
        }
    }
    let r = g.farm().reading();
    println!(
        "M3 ×4 sets: bus from {least:.3} to {most:.3} Hz; at {:.1} s {:.3} Hz, load {:.1}",
        r.time, r.hertz, r.load
    );
    assert!(least > 45.0 && most < 56.0, "{least} to {most}");
    assert!((r.hertz - 50.0).abs() < 1.0, "{}", r.hertz);
}

/// M5 at two of each for 20 s: the EV cells stay inside their BMS window, the cold-crank batteries sag under their
/// load but hold above ST-02's 7.2 V, and the bare wagon surges harder on its rails than the baffled one, both
/// braked to rest.
#[test]
fn m5_the_yard_runs_its_packs_rigs_and_wagons() {
    let mut y = Yard::new(2, 2, 2).unwrap();
    let mut cranking = f64::INFINITY;
    let (mut low, mut high) = (f64::INFINITY, 0.0_f64);
    for _ in 0..1200 {
        y.frame();
        let r = y.reading();
        cranking = cranking.min(r.cranking);
        (low, high) = (low.min(r.cells.0), high.max(r.cells.1));
    }
    let r = y.reading();
    println!(
        "M5 ×2 each: cells {low:.3} to {high:.3} V; cranking least {cranking:.2} V; surge bare {:.0} N, baffled {:.0} N; \
         {} rolling",
        r.surge.0, r.surge.1, r.rolling
    );
    assert!(low > 2.8 && high < 4.2, "{low} to {high}");
    assert!(cranking > 7.2 && cranking < 12.0, "{cranking}");
    assert!(r.surge.0 > r.surge.1, "bare {} baffled {}", r.surge.0, r.surge.1);
    assert_eq!(r.rolling, 0);
}

/// A few of each scene's machines saved part way through and read back into a scene never stepped go on bit for bit:
/// a tractor's and a loader's engines and drivelines on a stand and on the ground, two gensets sharing a load, and a
/// yard's packs, cranked battery and tank wagons under their brakes.
#[test]
fn machines_go_on_bit_for_bit_from_a_save() {
    let build: [fn() -> Option<MachineScene>; 4] = [
        || Some(MachineScene::Fleet(Box::new(Fleet::new(Mix::Machines, 2, Tiers::Reduced)?))),
        || Some(MachineScene::Ground(Box::new(Ground::new(1, 1)?))),
        || Some(MachineScene::Gensets(Box::new(Gensets::new(2)?))),
        || Some(MachineScene::Yard(Box::new(Yard::new(1, 1, 2)?))),
    ];
    for make in build {
        let r = crate::save::go_on(make().unwrap(), make().unwrap(), 6, 6).unwrap();
        assert_eq!(r.after[0], r.after[1], "{r:?}");
        assert_ne!(r.saved, r.after[0]);
    }
}
