use super::*;
use kn_terrain_world::PatchKey;

/// The loose soil lying on soil `n`'s pit floor, two cells in from its walls, kg.
fn in_pit(site: &Site, n: i64) -> f64 {
    let ground = site.terrain().world();
    let floor = (2 - SIZE.1 / 2..SIZE.1 / 2 - 2).flat_map(|z| (2..SIZE.0 - 2).map(move |x| (x, z)));
    let ticks: u64 =
        floor.flat_map(|(x, z)| ground.loose_ticks(CellPos::new(PIT + x, row(n) + z))).map(u64::from).sum();
    f64::from(u32::try_from(ticks).unwrap()) * kn_terrain_soil::TICK.value()
}

/// Twenty seconds of the bench: the water cuts into every heap and brings its soil down to its pit, where it stands
/// millimetres deep; no tick of soil is lost; and the last second, from a save made before it, goes the same bit for bit.
#[test]
fn a_cloudburst_washes_three_heaps_into_their_pits() {
    let mut site = bench(Wetness::Moist);
    let top = |site: &Site, n: i64| site.terrain().world().surface(CellPos::new(PIT - BACK, row(n)));
    let before = [0, 1, 2].map(|n| (in_pit(&site, n), top(&site, n)));
    for _ in 0..4_560 {
        let _ = site.step();
    }
    let mut twin = bench(Wetness::Moist);
    twin.load(&site.save().unwrap()).unwrap();
    for _ in 0..240 {
        let _ = site.step();
        let _ = twin.step();
    }
    assert_eq!(site.hash(), twin.hash());
    assert!(site.balanced());
    for (n, (mud, high)) in (0..).zip(before) {
        let (mud, cut) = (in_pit(&site, n) - mud, high - top(&site, n));
        println!("{n}: {mud:.1} kg of mud in the pit, {:.0} mm cut", cut * 1e3);
        assert!(mud > 5.0 && cut > 5e-3, "soil {n}: {mud} kg came down, {cut} m cut");
        let deep = |x| {
            let cell = CellPos::new(x, row(n));
            let ground = site.terrain().world();
            ground.patch(PatchKey::of(cell)).and_then(|p| p.puddle_nm(cell)).unwrap()
        };
        assert!(deep(PIT + SIZE.0 / 2) > 5_000_000, "soil {n}: {} nm", deep(PIT + SIZE.0 / 2));
    }
    let (water, hangs) = site.water().unwrap();
    println!("{water:.2} m³ of water, {hangs:.1} kg in it");
    assert!(water > 0.5 && hangs > 1.0);
}

/// The spade digs a hole in the bench's loam and lays all of it down again beside the hole: no tick is lost, and nothing
/// is laid that was not dug.
#[test]
fn a_spade_moves_the_ground_and_loses_none_of_it() {
    let mut site = bench(Wetness::Moist);
    let (hole, bank) = (CellPos::new(PIT - BACK, row(1) + APART / 2), CellPos::new(PIT - BACK + 8, row(1) + APART / 2));
    let high = |site: &Site, cell| site.terrain().world().surface(cell);
    let flat = high(&site, hole);
    site.lay(bank);
    assert!(high(&site, bank) == flat && site.spare() == 0.0);
    for _ in 0..40 {
        site.dig(hole);
        let _ = site.step();
    }
    let (deep, dug) = (flat - high(&site, hole), site.spare());
    println!("{deep:.3} m deep, {dug:.1} kg dug");
    assert!((0.1..0.25).contains(&deep) && dug > 30.0 && site.balanced());
    for _ in 0..80 {
        site.lay(bank);
        let _ = site.step();
    }
    assert!(site.spare() == 0.0 && site.balanced());
    assert!(high(&site, bank) > flat + 0.05, "{}", high(&site, bank) - flat);
}

/// The sand's pit under saturated ground takes in water through its walls while the clay's and the loam's have next to none, and draws the
/// table down beside it. Its pump, which could move 12 L/s, takes the pit down, slower for the full sand that has run in round it; the others find too little to draw. A save holds
/// the water under the ground and goes on the same.
#[test]
fn water_comes_up_in_a_pit_until_it_is_pumped() {
    let mut site = bench(Wetness::Saturated);
    site.set_weather(Weather::default());
    for _ in 0..240 * 30 {
        let _ = site.step();
    }
    let deep = |site: &Site| {
        [0, 1, 2].map(|n| {
            let (ground, cell) = (site.terrain().world(), CellPos::new(PIT + SIZE.0 / 2, row(n)));
            f64::from(ground.patch(PatchKey::of(cell)).and_then(|p| p.puddle_nm(cell)).unwrap()) * 1e-9
        })
    };
    let table = |site: &Site, n: i64| {
        let beside = CellPos::new(PIT + SIZE.0 + 4, row(n));
        site.wells().unwrap().ground().table(beside).value()
    };
    let filled = deep(&site);
    println!("{filled:?} m deep, tables {:?}", [0, 1, 2].map(|n| table(&site, n)));
    assert!((0.04..0.2).contains(&filled[0]) && filled[1] < 0.01 && filled[2] < 0.01, "{filled:?}");
    assert!(table(&site, 0) < -0.4 && table(&site, 2) > -0.305);
    site.pump();
    let _ = site.step();
    let mut twin = bench(Wetness::Saturated);
    twin.load(&site.save().unwrap()).unwrap();
    for _ in 0..240 * 5 {
        let _ = site.step();
        let _ = twin.step();
    }
    assert_eq!(site.hash(), twin.hash());
    let gone = [0, 1, 2].map(|n| site.wells().unwrap().pumps()[n].gone().value());
    println!("{:?} m deep, {gone:?} m³ pumped", deep(&site));
    assert!((0.04..0.06).contains(&gone[0]) && gone[1] + gone[2] == 0.0, "{gone:?}");
    assert!(deep(&site)[0] < filled[0]);
}
