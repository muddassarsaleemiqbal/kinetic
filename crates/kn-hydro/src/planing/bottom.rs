//! A planing bottom read from the shell the builder made (§4.3: "extracted automatically from bottom-panel normals"), and
//! where it stands in the water.
//!
//! Savitsky's prism has one beam and one deadrise. A built bottom's are those of its after half, the part a planing hull
//! runs on: the faces there that look down, their deadrise averaged by area, their beam from side to side, and the keel's
//! foot at the transom, their lowest point furthest aft.

use kn_math::{DVec3, det};
use kn_units::{Meters, Radians};

use super::Planing;
use crate::HydroMesh;

/// How steeply a face may stand and still be bottom, not side: 60° from level, its normal's fall.
const BOTTOM: f64 = 0.5;

/// A planing bottom in its hull's axes, the keel along x.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bottom {
    /// Its chine beam and deadrise.
    pub planing: Planing,
    /// The keel's foot at the transom.
    pub keel: DVec3,
    /// The keel's length forward of it.
    pub length: Meters,
}

/// How a planing bottom stands in the water, its keel's transom end under water.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stance {
    /// The keel's wetted length.
    pub keel: f64,
    /// How far the chines stay dry aft of where the keel comes in, over the whole of it if they do throughout.
    pub dry: f64,
    /// The mean wetted length over the beam, `λ`.
    pub wetted: f64,
}

impl Bottom {
    /// The after bottom of `shell`; `None` for one with no face there that looks down.
    #[must_use]
    pub fn of(shell: &HydroMesh) -> Option<Self> {
        let xs = shell.vertices().iter().map(|v| v.x);
        let (aft, fore) = xs.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, f), x| (det::min(a, x), det::max(f, x)));
        let middle = 0.5 * (aft + fore);
        let (mut area, mut rise) = (0.0, 0.0);
        let (mut port, mut starboard) = (f64::INFINITY, f64::NEG_INFINITY);
        let mut keel = DVec3::new(aft, f64::INFINITY, 0.0);
        for [a, b, c] in shell.triangles() {
            let twice = (b - a).cross(c - a);
            let Some(n) = twice.try_normalize() else { continue };
            if n.y > -BOTTOM || (a.x + b.x + c.x) / 3.0 > middle {
                continue;
            }
            area += twice.length();
            // The deadrise is the bottom's slope across the keel, whatever its rocker along it.
            rise += twice.length() * det::atan2(n.z.abs(), -n.y);
            for v in [a, b, c] {
                (port, starboard) = (det::min(port, v.z), det::max(starboard, v.z));
                if v.x <= aft + 1e-6 * (fore - aft) && v.y < keel.y {
                    keel.y = v.y;
                }
            }
        }
        (area > 0.0 && keel.y.is_finite()).then(|| {
            keel.z = 0.5 * (port + starboard);
            Self {
                planing: Planing { beam: Meters::new(starboard - port), deadrise: Radians::new(rise / area) },
                keel,
                length: Meters::new(fore - aft),
            }
        })
    }

    /// How it stands with its transom's keel `depth` under the surface, trimmed `trim` rad to it: the water piles up
    /// ahead of the bottom so that the chines come in `b tan β / (π tan τ)` aft of the keel (Savitsky 1964).
    #[must_use]
    pub fn stance(&self, depth: f64, trim: f64) -> Stance {
        let (beam, rise) = (self.planing.beam.value(), det::tan(self.planing.deadrise.value()));
        let keel = det::clamp(depth / det::sin(trim), 0.0, self.length.value());
        let dry = beam * rise / (core::f64::consts::PI * det::tan(trim));
        let mean = if keel > dry { keel - 0.5 * dry } else { 0.5 * keel * keel / det::max(dry, 1e-9) };
        Stance { keel, dry, wetted: mean / beam }
    }

    /// What Savitsky's wedge displaces at rest in that stance, the bottom's own prism carried up as far as it is wet: its
    /// volume, m³, and its centre's distance forward of the transom, m. It ends where its keel comes out of the water, at
    /// the bow at the furthest, so of a hull wet all along its keel it is only what lies under a waterline from the
    /// bow's foot.
    #[must_use]
    pub fn wedge(&self, depth: f64, trim: f64) -> (f64, f64) {
        let (beam, rise) = (self.planing.beam.value(), det::tan(self.planing.deadrise.value()));
        let slope = det::tan(trim);
        let depth = det::clamp(depth, 0.0, self.length.value() * slope);
        // A section `h` deep is a triangle up to the chines, `h²/tan β`, and full across the beam above them. Its area
        // summed over the depth, by itself and by the depth it is at: the sections fall evenly along the keel.
        let chines = det::min(0.5 * beam * rise, depth);
        let (mut sum, mut first) = (0.0, 0.0);
        if rise > 0.0 {
            sum += chines * chines * chines / (3.0 * rise);
            first += chines * chines * chines * chines / (4.0 * rise);
        }
        let (d2, c2) = (depth * depth, chines * chines);
        sum += 0.5 * beam * (d2 - c2) - 0.25 * beam * beam * rise * (depth - chines);
        first += beam * (d2 * depth - c2 * chines) / 3.0 - 0.125 * beam * beam * rise * (d2 - c2);
        if sum <= 0.0 { (0.0, 0.0) } else { (sum / slope, (depth - first / sum) / slope) }
    }
}

impl Stance {
    /// The water each metre of keel sets moving, `full` where the chines are wet and as the square of the beam wetted
    /// ahead of them, summed over the wetted length: at the transom, its whole, and its first moment about the
    /// transom.
    #[must_use]
    pub fn carried(&self, full: f64) -> [f64; 3] {
        let (level, growing) = if self.keel > self.dry { (self.keel - self.dry, self.dry) } else { (0.0, self.keel) };
        let share = growing / det::max(self.dry, 1e-9);
        let stern = full * share * share;
        [
            stern,
            stern * (level + growing / 3.0),
            stern * (0.5 * level * level + level * growing / 3.0 + growing * growing / 12.0),
        ]
    }
}
