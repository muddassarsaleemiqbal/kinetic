//! Where a pump's suction hose lies in the water on the ground.

use kn_terrain::Terrain;
use kn_terrain_world::{CELL, CellPos, PatchKey, World};
use kn_units::{CubicMeters, Meters};

/// The strainer at the end of a placed pump's suction hose, lying on the ground of a pit.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Sump {
    /// The cell it lies on.
    pub at: CellPos,
    /// How far over the ground there its inlet is: water shallower than that it draws air with, and none of.
    pub inlet: Meters,
    /// How far round it the water it draws comes from in a step.
    pub reach: Meters,
}

impl Sump {
    /// The level of the water over its inlet, for its pump's suction; none where it sucks air.
    #[must_use]
    pub fn level(&self, world: &World) -> Option<Meters> {
        let stands = depth(world, self.at);
        (stands > self.inlet.value()).then(|| Meters::new(world.surface(self.at) + stands))
    }

    /// Takes up to `water` out of what stands round it over its inlet's height, the same depth off each cell; and what it took.
    pub fn draw(&self, terrain: &mut Terrain, water: CubicMeters) -> CubicMeters {
        let world = terrain.world();
        let Some(level) = self.level(world) else { return CubicMeters::new(0.0) };
        let dry = level.value() - depth(world, self.at) + self.inlet.value();
        let cells = whole(self.reach.value() / CELL.value());
        let round = (-cells..=cells).flat_map(|z| (-cells..=cells).map(move |x| (x, z)));
        let near = round.filter(|(x, z)| x * x + z * z <= cells * cells);
        // Each cell it draws from, and how much stands on it over the inlet.
        let mut wet: Vec<(CellPos, f64)> = near
            .map(|(x, z)| CellPos::new(self.at.x + x, self.at.z + z))
            .map(|c| (c, depth(world, c).min(world.surface(c) + depth(world, c) - dry)))
            .filter(|&(_, over)| over > 0.0)
            .collect();
        wet.sort_by(|a, b| a.1.total_cmp(&b.1));
        let area = CELL.value() * CELL.value();
        let (mut left, mut count) = (water.value().max(0.0), wet.len());
        let mut took = 0.0;
        for (cell, over) in wet {
            // The shallow ones first, so that what they lack is asked of the rest.
            let Ok(n) = u32::try_from(count) else { break };
            let share = (left / (area * f64::from(n.max(1)))).min(over);
            count -= 1;
            left -= share * area;
            let was = terrain.world().patch(PatchKey::of(cell)).and_then(|p| p.puddle_nm(cell)).unwrap_or(0);
            let now = was.saturating_sub(super::whole(share * 1e9));
            if terrain.set_water(cell, now) {
                took += f64::from(was - now) * 1e-9 * area;
            }
        }
        CubicMeters::new(took)
    }
}

/// The water standing on `cell`, m.
fn depth(world: &World, cell: CellPos) -> f64 {
    super::stands(world, cell)
}

/// The whole cells in `x`, no more than a site's.
#[expect(clippy::as_conversions, clippy::cast_possible_truncation, reason = "clamped to a site's size")]
fn whole(x: f64) -> i64 {
    x.clamp(1.0, 64.0) as i64
}
