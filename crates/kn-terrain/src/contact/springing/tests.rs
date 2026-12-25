use super::*;

/// The depth found with a few looks is every halving's, bit for bit: a Bekker curve of each steepness from 0.2 to 1, from a stiff soil to one that gives all it carries.
#[test]
fn a_few_looks_find_the_loaded_depth_of_all() {
    let (mut met, mut most_given) = (0, 0);
    for n in [0.2, 0.5, 0.8, 1.0] {
        for k in [2e4, 3e5, 4e6] {
            for give in [1e-8, 2e-7, 3e-6] {
                for rut in [0.0, 0.003, 0.05, 0.4] {
                    let soil = Springing { give, most: Pascals::new(2.5e5) };
                    let curve = |z: f64| (k * libm::pow(z, n)).min(2.5e5);
                    let looks = core::cell::Cell::new(0);
                    let seen = |z: f64| {
                        looks.set(looks.get() + 1);
                        curve(z)
                    };
                    let few = loaded(seen, rut, soil, Some(n));
                    assert_eq!(few.to_bits(), loaded(curve, rut, soil, None).to_bits(), "{n} {k} {give} {rut}");
                    met += usize::from(looks.get() < 20);
                    most_given += usize::from(few >= rut + give * 2.5e5 * 0.999);
                }
            }
        }
    }
    assert!(met > 140 && most_given > 10, "{met} {most_given}");
}
