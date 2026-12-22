//! The panel's wetness word (#122).

use kn_stress::terrain::TerrainKind;
use kn_stress::terrain::benches::{Bench, Wetness};

use super::wetness;

#[test]
fn benches_that_wet_their_ground_name_the_wetness() {
    for n in [1, 2, 5, 7] {
        let bench = Bench::numbered(n).unwrap();
        assert_eq!(wetness(bench, Wetness::Dry), "dry ground", "bench {n}");
        assert_eq!(wetness(bench, Wetness::Saturated), "saturated ground", "bench {n}");
    }
}

#[test]
fn benches_with_their_own_ground_say_m_does_not_apply() {
    let mut benches = vec![Bench::numbered(3).unwrap(), Bench::numbered(4).unwrap()];
    benches.extend(TerrainKind::ALL.iter().map(|k| Bench::Monster(*k, 1)));
    for bench in benches {
        for wet in [Wetness::Dry, Wetness::Moist, Wetness::Saturated] {
            assert_eq!(wetness(bench, wet), "its own wetness (M does not apply)", "{}", bench.title());
        }
    }
}
