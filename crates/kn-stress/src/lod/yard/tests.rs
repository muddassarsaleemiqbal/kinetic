//! The construction site, one of each machine.

use super::cranes::Crane;
use super::patrol::{Gauged, Patrol};
use super::{Yard, YardSize};
use crate::save::go_on;

/// A crane parked on its jacks and brakes has the joints of its outriggers, slew, winches, lift and boom sections locked
/// within a second and a half. A gauge put on it frees every one, and reads what its oil bears: the lift cylinder's
/// pressure within 2.5 % of what it was locked at, for its boom sways the oil by 5 % until just before it locks, wherever in
/// its sway that is, and lets it down another 1 % once it is free. The gauge off, they lock again. Its networks settle at every step. The weld at its boom's foot has had its share of life from the
/// lift's coming up to pressure, and the two changes of tier add no more than the sway does: a hundredth.
#[test]
fn a_parked_crane_locks_and_a_gauge_reads_it_live() {
    let mut crane = Crane::new(0).unwrap();
    // Between two times in quarter seconds.
    let run = |crane: &mut Crane, from: u64, to: u64| {
        for s in from * 60..to * 60 {
            let _ = crane.step(s);
        }
        (crane.locked().0, crane.lift_pressure())
    };
    let (locked, held) = run(&mut crane, 0, 32);
    assert!(!crane.works() && locked >= 16, "{locked} joints locked");
    let tired = crane.worn();
    crane.gauged = true;
    let (none, read) = run(&mut crane, 32, 36);
    assert_eq!(none, 0);
    assert!((read / held - 1.0).abs() < 0.025, "{read} Pa of {held}");
    crane.gauged = false;
    let (again, _) = run(&mut crane, 36, 39);
    assert!(again >= 16, "{again} joints locked again");
    assert!(tired > 0.0 && (tired..1.01 * tired).contains(&crane.worn()), "{tired} then {}", crane.worn());
    println!("{read} Pa, {tired}");
    assert_eq!((crane.faults(), crane.solve_faults()), (0, (0, 0)));
}

/// Once parked for four seconds a crane is stepped 60 times a second, not 120, and stands as it would: over the 28 s to its shift's end
/// its boom's tip stays within 2 mm of where a crane of 120 has it, its lift cylinder's pressure within 0.2 %, and its weld is as tired.
#[test]
fn a_parked_crane_stands_as_well_at_half_the_pace() {
    let [mut slow, mut quick] = [Crane::new(0).unwrap(), Crane::new(0).unwrap()];
    quick.keeps_pace = true;
    let tip = |c: &Crane| c.movers().map(|m| m.2.position).max_by(|a, b| a.y.total_cmp(&b.y)).unwrap();
    for s in 0..40 * 240 {
        rayon::join(|| slow.step(s), || quick.step(s));
        if s % 960 == 959 && s > 11 * 240 {
            let off = (tip(&slow) - tip(&quick)).length();
            let oil = slow.lift_pressure() / quick.lift_pressure();
            assert!(off < 2e-3 && (oil - 1.0).abs() < 2e-3, "{off} m, {oil} at {} s", s / 240);
        }
    }
    assert!((slow.worn() / quick.worn() - 1.0).abs() < 1e-3, "{} and {}", slow.worn(), quick.worn());
    assert_eq!((slow.faults(), slow.solve_faults()), (0, (0, 0)));
}

/// A crane nobody measures steps half as often as one with a gauge on it, and lifts, slews and lowers its load beside it for 20 s: its
/// boom's tip stays within 0.15 m of the other's, 14 m up a 60 m boom, and its lift cylinder's mean pressure within 0.4 MPa of up to 6.
#[test]
fn a_far_crane_works_as_its_gauged_twin() {
    let [mut near, mut far] = [Crane::new(1).unwrap(), Crane::new(1).unwrap()];
    near.gauged = true;
    let tip = |c: &Crane| c.movers().map(|m| m.2.position).max_by(|a, b| a.y.total_cmp(&b.y)).unwrap();
    let mut oil = [0.0; 2];
    for s in 0..20 * 240 {
        rayon::join(|| near.step(s), || far.step(s));
        // The oil over the half second before, for a valve's jolt falls some steps earlier in one than in the other.
        if s % 600 >= 480 {
            for (sum, crane) in oil.iter_mut().zip([&near, &far]) {
                *sum += crane.lift_pressure() / 120.0;
            }
        }
        if s % 600 == 599 {
            let apart = (tip(&near) - tip(&far)).length();
            println!("{} s: tips {apart:.3} m apart, {oil:.3?} Pa", (s + 1) / 240);
            assert!(apart < 0.15 && (oil[0] - oil[1]).abs() < 4e5, "{apart} m, {oil:?} Pa");
            oil = [0.0; 2];
        }
    }
    assert_eq!((far.faults(), far.solve_faults()), (0, (0, 0)));
}

/// Three seconds of the site's ground: the excavator digs its trench and the dozer pushes its heap with every tick of
/// soil accounted for, the hauler covers its 15 m of road within a tenth, the two sets hold their bus at 50 Hz within
/// 2 %, and nothing faults.
#[test]
fn the_ground_is_worked_and_the_sets_carry_the_site() {
    let mut yard = Yard::new(YardSize { cranes: 0, ..YardSize::SMALL }).unwrap();
    let start: Vec<_> = yard.machines().collect();
    let dug = yard.works().dug();
    for _ in 0..180 {
        let _ = yard.frame();
    }
    let moved: Vec<f64> = yard.machines().zip(&start).map(|(a, b)| (a - *b).length()).collect();
    assert_eq!(moved.len(), 4);
    assert!((moved[3] / 15.0 - 1.0).abs() < 0.1, "the hauler went {} m", moved[3]);
    assert!(moved[1] > 0.5 && moved[2] > 3.0, "the dozer and the loader went {moved:?} m");
    assert!(yard.works().dug() > dug && yard.works().balanced());
    let hertz = yard.sets().reading().hertz;
    assert!((hertz / 50.0 - 1.0).abs() < 0.02, "{hertz} Hz");
    assert_eq!(yard.faults(), (0, 0, 0));
}

/// On a small site the foreman's walk brings the first crane within his reach, and frees its joints; a camera set down
/// before the hauler's road holds what drives through its picture, and the flow view what it is turned on. The gauge on
/// one set takes the other with it.
#[test]
fn what_is_watched_is_held_whole() {
    use crate::lod::yard::cranes::place;
    use kn_math::DVec3;
    let mut yard = Yard::new(YardSize::SMALL).unwrap();
    let foreman = yard.foreman();
    let near = |k: u32| (place(k) - foreman).length() < 29.0;
    let _ = yard.frame();
    let reach = (0..2).filter(|&k| near(k)).count();
    assert_eq!(yard.reading().pins[4], reach, "{:?} from {foreman}", yard.reading().pins);
    let hauler = yard.machines().last().unwrap();
    yard.film(Some([hauler + DVec3::Z * 12.0, hauler]));
    yard.show_flow(Some((place(1), 5.0)));
    let _ = yard.frame();
    let pins = yard.reading().pins;
    assert_eq!((pins[2], pins[3]), (1, 1), "{pins:?}");
    yard.film(None);
    yard.show_flow(None);
    // With no crane on the site the gauge's first visit is to a set, 12 s in: the site from a second before that.
    let mut yard = Yard::new(YardSize { cranes: 0, ..YardSize::SMALL }).unwrap();
    yard.steps = 11 * 240;
    while yard.reading().gauge.is_none() {
        assert!(yard.time() < 13.0);
        let _ = yard.frame();
    }
    let _ = yard.frame();
    let pins = yard.reading().pins;
    // The other set goes with it: by their bus, or by standing 6 m off.
    assert!(pins[1] == 1 && pins.iter().sum::<usize>() >= 2, "{pins:?}");
}

/// The foreman's gauge goes on a crane or a set at 12 s and every 20 s after, for 10 s each, and in time on every one
/// of the fifteen of a whole site.
#[test]
fn the_foreman_gauges_every_crane_and_set() {
    let mut patrol = Patrol::new(YardSize::site(1));
    let mut seen = Vec::new();
    for second in 0..12 + 15 * 20 {
        let at = patrol.walk(second * 240);
        assert!((0.0..500.0).contains(&at.x) && (0.0..500.0).contains(&at.z));
        let due = second >= 12 && (second - 12) % 20 < 10;
        assert_eq!(patrol.on().is_some(), due, "at {second} s");
        if let Some(on) = patrol.on()
            && !seen.contains(&on)
        {
            seen.push(on);
        }
    }
    assert_eq!((seen.len(), patrol.attached()), (15, 15));
    assert_eq!(seen.iter().filter(|g| matches!(g, Gauged::Set(_))).count(), 5);
}

/// The site saved part way and read back goes on bit for bit.
#[test]
fn a_site_saved_goes_on_bit_for_bit() {
    let yard = || Yard::new(YardSize::SMALL).unwrap();
    let trip = go_on(yard(), yard(), 6, 6).unwrap();
    assert_eq!(trip.after[0], trip.after[1]);
}

/// The foreman far off, the machines on the ground go at 60 Hz and do the work they do at 240: over 8 s the excavator, the dozer, the
/// loader and the hauler are within 50 mm of where they come to at every tick, the bank has lost as much to a twentieth, and the ledger still closes to
/// the tick.
#[test]
fn far_machines_do_the_work_of_near_ones() {
    let size = YardSize { cranes: 0, sets: 0, ..YardSize::SMALL };
    let run = |full: bool| {
        let yard = Yard::new(size).unwrap();
        let mut yard = if full { yard.in_full() } else { yard };
        let start: Vec<_> = yard.machines().collect();
        for _ in 0..480 {
            let _ = yard.frame();
        }
        assert!(yard.works().balanced());
        assert_eq!(yard.faults(), (0, 0, 0));
        let ends: Vec<_> = yard.machines().collect();
        (start, ends, yard.works().dug())
    };
    let ((start, near, dug), (_, far, less)) = rayon::join(|| run(true), || run(false));
    println!("{dug} and {less} ticks dug");
    for ((a, b), from) in near.iter().zip(&far).zip(&start) {
        let (apart, went) = ((*a - *b).length(), (*a - *from).length());
        println!("{apart:.3} m apart after {went:.2} m");
        assert!(apart < 0.05, "{a} and {b}");
    }
    let of = |n: u64| f64::from(u32::try_from(n >> 8).unwrap());
    assert!((of(less) / of(dug) - 1.0).abs() < 0.05, "{less} of {dug}");
}
