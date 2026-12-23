use super::*;

fn show(s: &Scooter, what: &str) {
    let r = s.reading();
    println!(
        "{what}: {:.0} s, {:.0} rpm {:.1} N·m, belt {:.2} {:.0} N {:.2} slips {}, {:.0} °C {:.2} mm glazed {:.2} wet {:.2}, back {:.0} wheel {:.0} hold {}, {:.1} km/h {:.0} m",
        r.time,
        r.engine.0,
        r.engine.1,
        r.belt.0,
        r.belt.1,
        r.belt.2,
        r.belt.3,
        r.rubber.0,
        r.rubber.1,
        r.rubber.2,
        r.rubber.3,
        r.shoes.0,
        r.shoes.1,
        r.shoes.2,
        3.6 * r.road.0,
        r.road.1
    );
}

fn running() -> Scooter {
    let mut s = Scooter::new().expect("its engine is built");
    s.start();
    s.run(4.0);
    s
}

/// Its engine idles with its wheel still. With its throttle open it is through 50 km/h within some six seconds and tops out near 90 in its highest gear.
#[test]
fn it_pulls_away_and_shifts_itself_up() {
    let mut s = running();
    show(&s, "idles");
    let r = s.reading();
    assert!((1_200.0..2_600.0).contains(&r.engine.0) && r.road.0.abs() < 0.01 && !r.shoes.2);
    s.open(1.0);
    let mut fifty = 0.0;
    for k in 0..40 {
        s.run(1.0);
        if k < 12 || k == 39 {
            show(&s, "flat out");
        }
        if fifty == 0.0 && s.reading().road.0 > 50.0 / 3.6 {
            fifty = f64::from(k) + 1.0;
        }
    }
    let r = s.reading();
    assert!((3.0..9.0).contains(&fifty), "{fifty}");
    assert!((75.0..105.0).contains(&(3.6 * r.road.0)) && r.belt.0 < 0.9);
    s.tilt(0.20);
    s.run(25.0);
    show(&s, "up 20 %");
    let hill = s.reading();
    assert!(hill.belt.0 > 1.2 && hill.engine.0 > 0.75 * r.engine.0 && hill.road.0 > 8.0);
}

/// The first hundred metres with other rollers and springs: heavy rollers and a tired spring both cost it time, and the spring its belt.
#[test]
fn its_rollers_its_spring_and_water_tell() {
    let dash = |with: fn(&mut Scooter)| {
        let mut s = running();
        with(&mut s);
        s.open(1.0);
        let from = s.reading().time;
        while s.reading().road.1 < 100.0 && s.reading().time < from + 40.0 {
            s.step();
        }
        show(&s, "at 100 m");
        (s.reading().time - from, s.reading())
    };
    let (right, sound) = dash(|_| {});
    let (heavy, _) = dash(|s| _ = s.next_rollers());
    let (tired, burnt) = dash(|s| _ = s.tire());
    let (wet, _) = dash(Scooter::ford);
    println!("{right:.1} s right, {heavy:.1} heavy, {tired:.1} tired, {wet:.1} wet");
    assert!(heavy > right + 0.3 && tired > right + 0.3 && wet > right + 0.2);
    assert!(burnt.rubber.0 > sound.rubber.0 + 20.0);
}

/// A worn belt holds it below its top gear, and one worn through parts: the engine runs free, and it rolls to a stop.
#[test]
fn a_worn_belt_costs_its_top_gear_and_then_parts() {
    let cruise = |wear: usize| {
        let mut s = running();
        (0..wear).for_each(|_| s.wear());
        s.open(1.0);
        s.run(40.0);
        show(&s, "at speed");
        s
    };
    let (new, mut worn) = (cruise(0), cruise(3));
    assert!(worn.reading().belt.0 > 1.1 * new.reading().belt.0);
    (0..3).for_each(|_| worn.wear());
    assert!(worn.parted());
    let was = worn.reading().road.0;
    worn.run(3.0);
    show(&worn, "parted");
    let r = worn.reading();
    assert!(r.road.0 < was - 0.5 && r.belt.1.abs() < 1.0);
}

/// Its brakes stop it from 50 km/h in some three seconds. A frozen cable gives nothing to a hand, and a frayed one parts at the first pull; and a throttle on a rusted cable stays
/// open when its grip is let go.
#[test]
fn its_cables_bring_or_do_not_bring_its_hands() {
    let stops = |with: fn(&mut Scooter)| {
        let mut s = running();
        s.open(1.0);
        while s.reading().road.0 < 50.0 / 3.6 {
            s.step();
        }
        with(&mut s);
        s.open(-1.0);
        s.brake();
        s.run(4.0);
        show(&s, "braked");
        println!("{:?}", s.reading().cables);
        s
    };
    let sound = stops(|_| {});
    assert!(sound.reading().road.0 < 0.3 && sound.reading().cables.1 > 800.0);
    let frozen = stops(Scooter::freeze);
    assert!(frozen.reading().road.0 > 8.0 && frozen.reading().cables.1 < 1.0);
    let parted = stops(Scooter::fray);
    assert!(parted.reading().cables.2 && parted.reading().road.0 > 8.0);
    let stuck = stops(|s| _ = s.rust());
    assert!(stuck.reading().cables.0 > 0.8 && stuck.reading().cables.1 < 0.6 * sound.reading().cables.1);
}

/// Cruising at a part throttle on a cool damp day, ice closes its throat and the engine dies; the winter flap, or
/// a fair day, keeps it running.
#[test]
fn ice_closes_its_carburettor_on_a_damp_day_and_the_winter_flap_keeps_it_clear() {
    let cruise = |damp: bool, flap: bool| {
        let mut s = Scooter::new().expect("its engine is built");
        if damp {
            s.damp_day();
        }
        if flap {
            s.winter_flap();
        }
        s.start();
        s.run(4.0);
        s.open(0.2);
        s.run(900.0);
        show(&s, if damp { "damp" } else { "fair" });
        println!("ice {:?} day {:?}", s.reading().ice, s.reading().day);
        s.reading()
    };
    let fair = cruise(false, false);
    let damp = cruise(true, false);
    assert!(damp.ice.0 > 2.0 * fair.ice.0, "the damp day made {:.2} g of ice against {:.2}", damp.ice.0, fair.ice.0);
    assert!(damp.ice.1 < 0.4, "its throat is still {:.0} % clear", 100.0 * damp.ice.1);
    assert!(
        damp.road.0 < 0.65 * fair.road.0,
        "it still held {:.0} km/h of {:.0}",
        3.6 * damp.road.0,
        3.6 * fair.road.0
    );
    let helped = cruise(true, true);
    assert!(helped.ice.0 <= fair.ice.0, "with the flap it still made {:.2} g of ice", helped.ice.0);
    assert!(helped.road.0 > 0.9 * fair.road.0, "with the flap it held {:.0} km/h", 3.6 * helped.road.0);
    assert!(helped.ice.2 > damp.ice.2 + 30.0, "the flap left its plate at {:.0} °C", helped.ice.2);
}
