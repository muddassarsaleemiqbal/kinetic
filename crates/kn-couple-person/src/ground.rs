//! The boot on soft ground: how far it sinks (§2.4; PER-04 (b)).
//!
//! The sole is a plate of its own width `b` (the smaller side) under Bekker's pressure–sinkage law with Reece's
//! width correction, `kn-terrain-soil`'s [`Bekker`]: a foot carrying `W` over the sole's area `A` sinks to
//! `z₀ = (W / (A (k_c / b + k_φ (b / b_ref)^{1−n})))^{1/n}` in virgin ground (Bekker 1969; Reece 1965; Wong 2008,
//! §2.4).

use kn_person_balance::sole::BootSole;
use kn_terrain_soil::{Bekker, SoilParams};
use kn_units::{Meters, Pascals};

/// How far a boot of sole `sole` carrying `load` N sinks into virgin `soil`, m.
#[must_use]
pub fn sinkage(sole: &BootSole, soil: &SoilParams, load: f64) -> Meters {
    sinkage_in(sole, &soil.sinkage, load)
}

/// How far a boot of sole `sole` carrying `load` N sinks under the pressure–sinkage law `law`, m.
#[must_use]
pub fn sinkage_in(sole: &BootSole, law: &Bekker, load: f64) -> Meters {
    let b = kn_math::det::min(sole.width, sole.length);
    law.sinkage(Meters::new(b), Pascals::new(sole.pressure(load)))
}

#[cfg(test)]
mod tests {
    use kn_person_balance::lipm::G;
    use kn_person_balance::sole::BootSole;
    use kn_person_body::{Build, Layout};
    use kn_terrain_soil::SoilKind;

    use super::sinkage;

    /// PER-04 (b): the reference person on one boot in fresh snow (`terrain.md` §3.5, b = 0.105 m) sinks
    /// 0.218 m ± 5 %; on both, by `2^{−1/n}` as far.
    #[test]
    fn per04b_snow() {
        let layout = Layout::standing(Build::REFERENCE);
        let sole = BootSole::of(&layout);
        let weight = layout.build.mass().value() * G;
        let snow = SoilKind::Snow.params();
        let one = sinkage(&sole, snow, weight).value();
        let two = sinkage(&sole, snow, 0.5 * weight).value();
        eprintln!("snow: b {:.3} m, one boot {one:.4} m, two {two:.4} m", sole.width);
        assert!((sole.width - 0.105).abs() < 0.002, "{}", sole.width);
        assert!((one / 0.218 - 1.0).abs() < 0.05, "{one}");
        // Snow's n is 1.5: half the load sinks by 2^(−2/3).
        assert!((snow.sinkage.n - 1.5).abs() < 1e-12);
        assert!((two / one - 0.629_960_524_947_436_6).abs() < 1e-9);
    }
}
