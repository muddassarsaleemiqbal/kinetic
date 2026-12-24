use super::*;

/// The soil kind the tests' ground is made of.
const KIND: usize = 1;
/// Its bank's density, kg/m³.
const BANK: f64 = 1_300.0;

/// Portneuf silt loam on WEPP's rills (Bjorneberg et al., fitted to Elliot et al.'s 1989 field runs, R² 0.71): `K_r` 9.1e-3
/// s/m over 2.9 Pa. Its aggregates settle as 0.1 mm grains.
fn portneuf() -> Erodible {
    Erodible { rill: 9.1e-3, critical: 2.9, fall: fall_speed(1e-4, 2_000.0), drops: 1.26e6 }
}

/// Ground of one kind that water cuts, its cut soil counted in ticks.
struct Bank {
    made: Vec<f64>,
    cut: Vec<i64>,
    kinds: [Erodible; KINDS],
    roughness: f64,
}

impl Bank {
    fn new(made: Vec<f64>, soil: Erodible, roughness: f64) -> Self {
        let mut kinds = ROCK;
        kinds[KIND] = soil;
        Self { cut: vec![0; made.len()], made, kinds, roughness }
    }

    /// A cell's height with what was cut out of it and laid on it.
    fn height(&self, i: usize) -> f64 {
        self.made[i] + f64::from(i32::try_from(self.cut[i]).unwrap()) * TICK / (BANK * CELL * CELL)
    }

    fn tick(&mut self, w: &mut Runoff) {
        self.tick_in(w, &[]);
    }

    /// A tick in `rain`, m/s on each cell.
    fn tick_in(&mut self, w: &mut Runoff, rain: &[f64]) {
        let heights: Vec<f64> = (0..self.made.len()).map(|i| self.height(i)).collect();
        let soils = vec![Some(Top::loose(KIND, u32::MAX)); heights.len()];
        let ground = Ground {
            heights: &heights,
            soils: &|i, _| soils[i],
            films: true,
            least: 0.0,
            kinds: &self.kinds,
            roughness: self.roughness,
            rain,
        };
        for m in w.tick(&ground) {
            assert_eq!(m.kind, KIND);
            self.cut[m.cell] += m.ticks;
        }
    }
}

/// Below the soil's threshold not a tick is lifted; over it some is.
#[test]
fn nothing_is_cut_below_the_critical_shear() {
    // 1 % and 6 % slopes carrying 5 L/s a metre, n = 0.03: τ = ρ g h S is 1.2 Pa and 4.2 Pa against 2.9.
    for (slope, cuts) in [(0.01, false), (0.06, true)] {
        let size = [60, 3];
        let mut bank = Bank::new(heights(size, |x, _| 10.0 - slope * x), portneuf(), 0.03);
        let mut w = Runoff::new(size, CELL, TICK, CHUTE);
        for _ in 0..ticks(20.0) {
            for row in 0..size[1] {
                let i = row * size[0] + 1;
                w.set_water(i, w.water(i) + nm(0.005 / CELL / f64::from(TICK_RATE)));
            }
            bank.tick(&mut w);
        }
        // Clear of the inlet, whose step of water is no slope's.
        let lifted = (20..50).any(|k| bank.cut[size[0] + k] < 0);
        assert_eq!(lifted, cuts, "slope {slope}");
    }
}

/// RO-5: WEPP's rill on Portneuf silt loam: 9 m at 5.3 %, 35 L/min let in at its head. Elliot et al. measured a shear of
/// 8.8 Pa there, and Bjorneberg et al.'s fit to their runs cuts `9.1 (8.8 − 2.9)` = 54 g/(m² s) into clear water. Here the
/// flow finds its own depth in a rill a cell wide, and cuts within 30 % of it over the first metres, before its load
/// slows it.
#[test]
fn ro_5_a_rill_is_cut_as_fast_as_weppss_was() {
    let size = [76, 3];
    // The rill's banks stand 0.2 m over it.
    let bed: Vec<f64> = heights(size, |x, _| 10.0 - 0.053 * x)
        .iter()
        .enumerate()
        .map(|(i, z)| if i / size[0] == 1 { *z } else { z + 0.2 })
        .collect();
    let mut bank = Bank::new(bed, portneuf(), 0.04);
    let mut w = Runoff::new(size, CELL, TICK, CHUTE);
    let feed = nm(35.0 / 60_000.0 / (CELL * CELL) / f64::from(TICK_RATE));
    let mut start = Vec::new();
    for t in 0..ticks(40.0) {
        if t == ticks(30.0) {
            start = bank.cut.clone();
        }
        w.set_water(size[0] + 1, w.water(size[0] + 1) + feed);
        bank.tick(&mut w);
    }
    // The second and third half metres.
    let cells = 5..13;
    let lost: i64 = cells.clone().map(|k| start[size[0] + k] - bank.cut[size[0] + k]).sum();
    let rate = f64::from(i32::try_from(lost).unwrap()) * TICK / (real(cells.len()) * CELL * CELL * 10.0) * 1e3;
    assert!((rate / 53.7 - 1.0).abs() < 0.30, "{rate} g/m2 s");
}

/// RO-1's first five minutes; the hour is [`ro_1_an_hours_storm_loses_nothing`].
#[test]
fn a_storm_loses_nothing() {
    storm(300.0);
}

/// RO-1: an hour's storm on a heap beside a pit.
#[test]
#[ignore = "a minute's run: `cargo nextest run -p kn-water-surface --run-ignored all`"]
fn ro_1_an_hours_storm_loses_nothing() {
    storm(3600.0);
}

/// `seconds` of a cloudburst on a heap beside a pit, a ditch bringing 1 L/s of it onto the heap's top. Every nanometre of rain is on the site or gone over its sides, and
/// every tick of soil in the ground, in the water or gone. The heap is lower for it and the pit's floor higher.
fn storm(seconds: f64) {
    let size = [24, 16];
    let bed = heights(size, |x, z| {
        let heap = 0.5 - 0.7 * libm::hypot(x - 0.9, z - 1.0);
        let pit = if (2.0..2.75).contains(&x) && (0.5..1.5).contains(&z) { -0.4 } else { 0.0 };
        heap.max(0.0) + pit - 0.02 * x
    });
    let mut bank = Bank::new(bed, portneuf(), 0.03);
    let mut w = Runoff::new(size, CELL, TICK, OPEN);
    // 100 mm/h. Falling on the heap itself, that runs off as a film too thin to cut a rill.
    let rain = nm(0.1 / 3600.0 / f64::from(TICK_RATE));
    let ditch = nm(1e-3 / (CELL * CELL) / f64::from(TICK_RATE));
    let top = 8 * size[0] + 7;
    let mut fell = 0u64;
    for t in 0..ticks(seconds) {
        for i in 0..bank.made.len() {
            w.set_water(i, w.water(i) + rain);
            fell += u64::from(rain);
        }
        w.set_water(top, w.water(top) + ditch);
        fell += u64::from(ditch);
        bank.tick(&mut w);
        if t % 1_000 == 0 {
            assert_eq!(w.volume() + w.left().water, fell, "water at tick {t}");
            let ground: i64 = bank.cut.iter().sum();
            let water = i64::try_from(w.carried()[KIND] + w.left().soil[KIND]).unwrap();
            assert_eq!(ground + water, 0, "soil at tick {t}");
        }
    }
    assert!(w.left().water > 0);
    let sum = |from: std::ops::Range<usize>| -> i64 {
        (0..bank.cut.len()).filter(|i| from.contains(&(i % size[0]))).map(|i| bank.cut[i]).sum()
    };
    assert!(sum(0..14) < 0, "the heap lost {}", sum(0..14));
    assert!(sum(16..22) > 0, "the pit gained {}", sum(16..22));
}

/// RO-9: rain on a plot too short and gentle to gather the shear a rill needs. It loses the soil WEPP's interrill rate
/// gives, `K_i i q S_f`: on 3 m of Portneuf silt loam at 9 %, 63 mm/h of rain and all of it running off (WEPP's own
/// rain and row slope), `1.26e6 (1.75e-5)² 0.454` = 0.175 g/(m² s), less what the film's depth takes off the drops. Without
/// `K_i` it loses nothing at all.
#[test]
fn ro_9_raindrops_loosen_what_wepps_interrill_rate_gives() {
    let rain = 63.0 / 3.6e6;
    let size = [24, 4];
    let lost = |soil: Erodible| {
        let mut bank = Bank::new(heights(size, |x, _| 1.0 - 0.09 * x), soil, 0.04);
        let mut w = Runoff::new(size, CELL, TICK, CHUTE);
        let falls = vec![rain; bank.made.len()];
        let mut from = 0;
        for t in 0..ticks(900.0) {
            if t == ticks(600.0) {
                from = w.left().soil[KIND];
            }
            for i in 0..bank.made.len() {
                w.set_water(i, w.water(i) + nm(rain / f64::from(TICK_RATE)));
            }
            bank.tick_in(&mut w, &falls);
        }
        let ground: i64 = bank.cut.iter().sum();
        assert_eq!(ground + i64::try_from(w.carried()[KIND] + w.left().soil[KIND]).unwrap(), 0);
        let deep = real(usize::try_from(w.volume()).unwrap() / bank.made.len()) * 1e-9;
        let kg = f64::from(u32::try_from(w.left().soil[KIND] - from).unwrap()) * TICK;
        (kg / (300.0 * real(bank.made.len()) * CELL * CELL), deep)
    };
    let slope = libm::sin(libm::atan(0.09));
    let whole = 1.26e6 * rain * rain * (1.05 - 0.85 * libm::exp(-4.0 * slope));
    let (rate, deep) = lost(portneuf());
    // Marshall & Palmer's median drop is 2.14 mm at 63 mm/h, its crater 6.4 mm deep.
    let through = 1.0 - deep / 6.4e-3;
    println!(
        "{:.4} g/m2 s of {:.4}, under {:.2} mm: {:.4}",
        rate * 1e3,
        whole * 1e3,
        deep * 1e3,
        whole * through * 1e3
    );
    assert!((rate / (whole * through) - 1.0).abs() < 0.05, "{rate} against {}", whole * through);
    assert_eq!(lost(Erodible { drops: 0.0, ..portneuf() }).0.to_bits(), 0.0_f64.to_bits());
}
