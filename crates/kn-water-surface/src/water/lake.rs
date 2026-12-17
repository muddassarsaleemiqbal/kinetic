//! A lake or reservoir (§2.1): a basin outline with a flat water surface and no current.

use kn_units::Meters;

/// A lake: its shoreline as a polygon in the horizontal plane `(x, z)` and its water surface's elevation.
#[derive(Clone, Debug, PartialEq)]
pub struct Lake {
    /// The shoreline's corners in order, either way round.
    pub outline: Vec<[f64; 2]>,
    /// The water surface.
    pub surface: Meters,
}

impl Lake {
    /// Whether `(x, z)` lies inside the outline, by the even-odd crossing rule (Shimrat 1962, Algorithm 112).
    #[must_use]
    pub fn contains(&self, x: f64, z: f64) -> bool {
        let n = self.outline.len();
        let mut inside = false;
        for (i, &[xi, zi]) in self.outline.iter().enumerate() {
            let [xj, zj] = self.outline.get((i + n - 1) % n.max(1)).copied().unwrap_or([xi, zi]);
            if (zi > z) != (zj > z) && x < xi + (z - zi) * (xj - xi) / (zj - zi) {
                inside = !inside;
            }
        }
        inside
    }
}
