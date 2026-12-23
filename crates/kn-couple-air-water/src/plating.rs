//! A hull's shell plating that tires from slamming (`damage-wear.md` §3.3: "wave slamming impulses feed hull-plate fatigue"): each
//! of its panels works at its frames' welds every time it slams ([`kn_hydro::Slamming`]), and cracks there.
//!
//! - **The stress.** A plate held at frames `s` apart under a pressure `p` bends as a strip clamped at both: `p s² / 12` at its welds, so
//!   `σ = p s² / (2 t²)` there (Timoshenko and Woinowsky-Krieger, *Theory of Plates and Shells*, 1959, art. 2), by the mean pressure over
//!   what the slam wets. The slam's peak runs over a bay in milliseconds and is left out, as is the plate's ringing after it.
//! - **The count.** A slam presses it once and lets it go, one cycle of that range by its weld's curve into Miner's sum ([`HotSpot`]).
//! - **Cracked through,** it lets the sea in by a slit along its frame, as wide as the plate is bowed open: a tenth of its thickness (an estimate). Under the
//!   sea's level it floods; over it, where a bow slams, each slam's own pressure drives a squirt through, `C_d A √(2 p / ρ)` for as long as it lasts.

use kn_fatigue::hotspot::{HotSpot, Segment};
use kn_fatigue::{Curve, Detail, Mean};
use kn_flood::{Opening, Room};
use kn_hydro::{HydroMesh, Impact};
use kn_math::det;
use kn_units::{CubicMeters, KilogramsPerCubicMeter, Meters, Pascals, Seconds, SquareMeters};

/// A slit's share of the ideal jet, as a sharp-edged hole's.
const PASSES: f64 = 0.62;
/// A crack's slit, in the plate's thickness.
const GAPES: f64 = 0.1;

/// How a hull is plated.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PlatingSpec {
    /// Its plates' thickness.
    pub thickness: Meters,
    /// Its frames' spacing.
    pub spacing: Meters,
    /// Its frames' fillet welds.
    pub weld: Detail,
}

impl PlatingSpec {
    /// Aluminium plate on frames welded across it: EN 1999-1-3's category 28 of slope 3.4, by the whole range.
    #[must_use]
    pub fn aluminium(thickness: Meters, spacing: Meters) -> Self {
        let weld = Detail { curve: Curve::aluminium(Pascals::new(28.0e6), 3.4), mean: Mean::Welded };
        Self { thickness, spacing, weld }
    }

    /// The stress at its frames' welds under `pressure`.
    #[must_use]
    pub fn stress(&self, pressure: Pascals) -> Pascals {
        let slender = self.spacing.value() / det::max(self.thickness.value(), 1e-6);
        pressure * (0.5 * slender * slender)
    }
}

/// A hull's plating, a weld to each triangle of its shell.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Plating {
    /// How it is plated.
    pub spec: PlatingSpec,
    welds: Vec<HotSpot>,
    /// How long it has worked since its count began, and since it last went on all at once, s.
    worked: [f64; 2],
}

impl Plating {
    /// New plating on `shell`.
    #[must_use]
    pub fn new(spec: PlatingSpec, shell: &HydroMesh) -> Self {
        Self { spec, welds: vec![HotSpot::new(spec.weld); shell.triangles().count()], worked: [0.0; 2] }
    }

    /// Takes a step's slams, `dt` of it; the hardest it stressed a weld.
    pub fn slam(&mut self, hits: &[Impact], dt: Seconds) -> Pascals {
        self.worked = self.worked.map(|t| t + dt.value());
        let mut hardest = 0.0;
        for hit in hits {
            let stress = self.spec.stress(hit.mean);
            hardest = det::max(hardest, stress.value());
            if let Some(weld) = self.welds.get_mut(hit.triangle) {
                weld.sample(Pascals::new(0.0));
                weld.sample(stress);
                weld.sample(Pascals::new(0.0));
            }
        }
        Pascals::new(hardest)
    }

    /// How long it would last yet, slammed as it has been since its count began, until its first weld cracks through; `None` for ever.
    #[must_use]
    pub fn lasts(&self) -> Option<Seconds> {
        let worst = self.welds.iter().map(HotSpot::damage).fold(0.0, det::max);
        (worst > 0.0).then(|| Seconds::new(det::max(1.0 - worst, 0.0) * self.worked[0] / worst))
    }

    /// Goes on so for `long`, all at once.
    pub fn go_on(&mut self, long: Seconds) {
        let [total, since] = self.worked;
        for weld in &mut self.welds {
            // Nothing new counted, it keeps the rate it went on at.
            if since > 0.0 {
                weld.end_duty_cycle(Seconds::new(since));
            }
            let _ = weld.advance_calendar(long, &[Segment { duration: long, share: 1.0 }]);
        }
        self.worked = [total + long.value(), 0.0];
    }

    /// Its most tired weld's Miner sum, and how many have cracked through.
    #[must_use]
    pub fn tired(&self) -> (f64, usize) {
        let worst = self.welds.iter().map(HotSpot::damage).fold(0.0, det::max);
        (worst, self.welds.iter().filter(|w| w.damage() >= 1.0).count())
    }

    /// What `hits` of `dt` squirt through its cracked panels, in water of `density`.
    #[must_use]
    pub fn squirts(&self, hits: &[Impact], density: KilogramsPerCubicMeter, dt: Seconds) -> CubicMeters {
        let cracked = |hit: &&Impact| self.welds.get(hit.triangle).is_some_and(|w| w.damage() >= 1.0);
        let jets =
            hits.iter().filter(cracked).map(|h| det::sqrt(2.0 * det::max(h.mean.value(), 0.0) / density.value()));
        CubicMeters::new(PASSES * self.slit().value() * jets.sum::<f64>() * dt.value())
    }

    /// A cracked panel's slit.
    fn slit(&self) -> SquareMeters {
        SquareMeters::new(self.spec.spacing.value() * GAPES * self.spec.thickness.value())
    }

    /// The slits its cracked panels let the sea into room 0 by, on `shell`'s axes.
    #[must_use]
    pub fn slits(&self, shell: &HydroMesh) -> Vec<Opening> {
        let area = self.slit();
        let cracked = self.welds.iter().zip(shell.triangles()).filter(|(w, _)| w.damage() >= 1.0);
        let slit = |[a, b, c]: [kn_math::DVec3; 3]| {
            let across = Meters::new(det::sqrt(4.0 * area.value() / core::f64::consts::PI));
            Opening::round((a + b + c) / 3.0, across, [Room::Sea, Room::Compartment(0)])
                .facing((b - a).cross(c - a).normalize_or(-kn_math::DVec3::Y))
        };
        cracked.map(|(_, triangle)| slit(triangle)).collect()
    }
}

#[cfg(test)]
mod tests {
    use kn_hydro::{HydroMesh, Impact};
    use kn_math::DVec3;
    use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Pascals, Radians, Seconds, SquareMeters};

    use super::{Plating, PlatingSpec};

    /// 5 mm plate on frames 250 mm apart is stressed to `½ (250 / 5)²` = 1,250 times a slam's pressure at its welds: 62.5 MPa by 50 kPa, which category 28 of
    /// slope 3.4 takes `2·10⁶ (28 / 62.5)^3.4` = 130,400 times. One slam every two seconds cracks it in 72 h, and its slit is of 125 mm².
    #[test]
    fn a_panel_slammed_over_and_over_cracks_at_its_frame() {
        let shell = HydroMesh::cuboid(DVec3::ONE);
        let mut plating = Plating::new(PlatingSpec::aluminium(Meters::new(0.005), Meters::new(0.25)), &shell);
        let hit = Impact {
            triangle: 3,
            pressure: Pascals::new(2e5),
            mean: Pascals::new(5e4),
            speed: MetersPerSecond::new(3.0),
            deadrise: Radians::new(0.3),
            area: SquareMeters::new(0.5),
            centre: DVec3::ZERO,
            normal: -DVec3::Y,
        };
        let sea = KilogramsPerCubicMeter::new(1_000.0);
        assert!(plating.lasts().is_none() && plating.squirts(&[hit], sea, Seconds::new(1.0)).value() == 0.0);
        for _ in 0..50 {
            let stress = plating.slam(&[hit], Seconds::new(2.0));
            assert!((stress.value() / 62.5e6 - 1.0).abs() < 1e-12, "{stress:?}");
        }
        let hours = plating.lasts().unwrap().value() / 3_600.0;
        assert!((hours / 72.4 - 1.0).abs() < 0.03, "{hours}");
        plating.go_on(Seconds::new(3_600.0 * 0.9 * hours));
        assert!(plating.tired().1 == 0 && plating.slits(&shell).is_empty(), "{:?}", plating.tired());
        plating.go_on(Seconds::new(3_600.0 * 0.11 * hours));
        let slits = plating.slits(&shell);
        assert!(plating.tired() == (1.0, 1) && slits.len() == 1, "{:?} {slits:?}", plating.tired());
        assert!((slits[0].area.value() - 1.25e-4).abs() < 1e-9, "{slits:?}");
        // 50 kPa drives a 10 m/s jet through it.
        assert!((plating.squirts(&[hit], sea, Seconds::new(1.0)).value() - 0.62 * 1.25e-3).abs() < 1e-9);
    }
}
