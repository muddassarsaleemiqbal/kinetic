//! One strata profile.

use kn_terrain_soil::SoilKind;

/// The layers under a cell's macro ground, from the top: each a soil kind and a thickness in 40 µm units, with
/// bedrock under the last.
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Strata {
    layers: Vec<(SoilKind, i64)>,
}

impl Strata {
    /// At most eight layers (the rest are dropped), each of positive thickness (others are dropped).
    #[must_use]
    pub fn new(layers: &[(SoilKind, i64)]) -> Self {
        Self { layers: layers.iter().copied().filter(|&(_, t)| t > 0).take(8).collect() }
    }

    /// The layers, from the top.
    #[must_use]
    pub fn layers(&self) -> &[(SoilKind, i64)] {
        &self.layers
    }

    /// How deep bedrock lies under the macro ground, in units.
    #[must_use]
    pub fn soil_depth(&self) -> i64 {
        self.layers.iter().map(|&(_, t)| t).sum()
    }

    /// The soil at `depth` units under the macro ground: the top layer above it (ground built up past the macro
    /// height), `None` in bedrock.
    #[must_use]
    pub fn kind_at(&self, depth: i64) -> Option<SoilKind> {
        let mut top = 0;
        for &(k, t) in &self.layers {
            if depth < top + t {
                return Some(k);
            }
            top += t;
        }
        None
    }

    /// The units of each kind between `depth` and `depth + thick` under the macro ground; ground above the macro
    /// height counts as the top layer, bedrock counts as nothing.
    #[must_use]
    pub fn split(&self, depth: i64, thick: i64) -> [i64; 8] {
        let mut out = [0i64; 8];
        let (from, to) = (depth, depth + thick.max(0));
        let mut add = |k: SoilKind, n: i64| {
            if let Some(o) = out.get_mut(k.index()) {
                *o += n.max(0);
            }
        };
        if let Some(&(first, _)) = self.layers.first() {
            add(first, to.min(0) - from.min(0));
        }
        let mut top = 0;
        for &(k, t) in &self.layers {
            add(k, to.min(top + t) - from.max(top));
            top += t;
        }
        out
    }
}
