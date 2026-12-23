//! What keeps the sun's beam off the ground without standing over it: a wall, a tree, and the ground's own hills
//! (`weather-radiation.md` §2.4's `s_shadow`).
//!
//! The beam comes down in a straight line, so what stands in it is found from the ground back up toward the sun: a wall is a block from the ground to its top,
//! a crown an ellipsoid that lets some of the beam through, and the ground is looked at along the way in steps that grow by a fifth.

use kn_units::Meters;

use super::World;
use crate::coord::CellPos;

/// The share of the beam that a crown lets through in leaf and bare (J. Konarska et al., "Transmissivity of solar radiation through crowns of
/// single urban trees", *Theor. Appl. Climatol.* 117, 2014: 1.3 to 5.3 % and 40.2 to 51.9 %).
const LEAFY: f64 = 0.03;
const BARE: f64 = 0.46;
/// How far toward the sun the ground is looked at, and how high over where the look begins, m; the first step, and how much longer each next one is.
const FARTHEST: f64 = 2_000.0;
const HIGHEST: f64 = 400.0;
const FIRST: f64 = 0.25;
const GROWS: f64 = 1.2;
/// How far the ground must stand into the beam to stop it, m: less is a rut's own roughness.
const INTO: f64 = 0.05;

/// Something that stands on the ground and throws a shadow.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Caster {
    /// A wall, a building or a parked load, four-sided in plan.
    Wall {
        /// Its corners' x and z, m, in order round it either way; its outline bulges outward everywhere.
        corners: [[f64; 2]; 4],
        /// The height of its top.
        top: Meters,
    },
    /// A tree's crown.
    Crown {
        /// Its middle's x, height and z, m.
        middle: [f64; 3],
        /// Half its spread and half its height.
        half: [Meters; 2],
        /// The share of the beam that gets through it.
        through: f64,
    },
}

impl Caster {
    /// A wall round (`x`, `z`), `half` to each side along its own two axes, the first of them turned `yaw` radians from x toward z.
    #[must_use]
    pub fn wall(at: [f64; 2], half: [f64; 2], yaw: f64, top: Meters) -> Self {
        Self::Wall { corners: super::Roof::new(at, half, yaw, top).corners, top }
    }

    /// A tree `tall` over the ground at (`x`, `height`, `z`), its crown the upper two thirds of it and two thirds as wide as the tree is tall, in leaf or bare.
    #[must_use]
    pub fn tree([x, height, z]: [f64; 3], tall: Meters, leaves: bool) -> Self {
        let third = tall.value() / 3.0;
        Self::Crown {
            middle: [x, height + 2.0 * third, z],
            half: [Meters::new(third); 2],
            through: if leaves { LEAFY } else { BARE },
        }
    }

    /// The share of the beam that reaches `at`, its x, height and z, past it, the light going `light` in x and z for each metre down.
    #[must_use]
    pub fn passes(&self, at: [f64; 3], light: [f64; 2]) -> f64 {
        let stops = match *self {
            Self::Wall { corners, top } => {
                let up = top.value() - at[1];
                up > 0.0 && crosses(&corners, [at[0], at[2]], [-light[0] * up, -light[1] * up])
            }
            Self::Crown { middle, half, .. } => {
                // The ray up toward the sun in the crown's own measure, where it is a ball of radius one.
                let size = [half[0], half[1], half[0]].map(Meters::value);
                let ray = [-light[0] / size[0], 1.0 / size[1], -light[1] / size[2]];
                let to = [0, 1, 2].map(|k: usize| {
                    let of = |v: &[f64; 3]| v.get(k).copied().unwrap_or(0.0);
                    (of(&middle) - of(&at)) / of(&size)
                });
                let dot = |a: &[f64; 3], b: &[f64; 3]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
                let (along, long) = (dot(&to, &ray), dot(&ray, &ray));
                along > 0.0 && dot(&to, &to) - along * along / long < 1.0
            }
        };
        match self {
            Self::Crown { through, .. } if stops => *through,
            _ if stops => 0.0,
            _ => 1.0,
        }
    }
}

/// Whether the way from `from` by `way` crosses the four-sided plan of `corners` (Cyrus and Beck's clipping of a line by a convex outline).
fn crosses(corners: &[[f64; 2]; 4], from: [f64; 2], way: [f64; 2]) -> bool {
    let [a, b, c, d] = *corners;
    let turns = |p: [f64; 2], q: [f64; 2], r: [f64; 2]| (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
    let round = if turns(a, b, c) >= 0.0 { 1.0 } else { -1.0 };
    let (mut enters, mut leaves) = (0.0_f64, 1.0_f64);
    for [p, q] in [[a, b], [b, c], [c, d], [d, a]] {
        let inside = round * turns(p, q, from);
        let gains = round * ((q[0] - p[0]) * way[1] - (q[1] - p[1]) * way[0]);
        if gains == 0.0 {
            if inside < 0.0 {
                return false;
            }
        } else if gains > 0.0 {
            enters = enters.max(-inside / gains);
        } else {
            leaves = leaves.min(-inside / gains);
        }
    }
    enters <= leaves
}

impl World {
    /// Sets what throws its shadow on the ground from now on.
    pub fn set_casters(&mut self, casters: Vec<Caster>) {
        self.casters = casters;
    }

    /// What throws its shadow on the ground.
    #[must_use]
    pub fn casters(&self) -> &[Caster] {
        &self.casters
    }

    /// The share of the beam that the casters let through to the middle of `cell` ([`Caster::passes`]).
    #[must_use]
    pub fn passes(&self, cell: CellPos, light: [f64; 2]) -> f64 {
        if self.casters.is_empty() {
            return 1.0;
        }
        let at = self.middle(cell);
        self.casters.iter().map(|c| c.passes(at, light)).product()
    }

    /// Whether the ground itself, a hill, a bank or a heap, stands between `cell` and the sun.
    #[must_use]
    pub fn behind_ground(&self, cell: CellPos, light: [f64; 2]) -> bool {
        let slope = libm::hypot(light[0], light[1]);
        if slope <= 0.0 {
            return false;
        }
        let [x, height, z] = self.middle(cell);
        let (mut far, mut step) = (FIRST, FIRST);
        while far < FARTHEST && far < HIGHEST * slope {
            let on = CellPos::under(Meters::new(x - light[0] / slope * far), Meters::new(z - light[1] / slope * far));
            if self.surface(on) > height + far / slope + INTO {
                return true;
            }
            step *= GROWS;
            far += step;
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::macro_tile::{MacroCell, MacroMap, MacroTile};
    use crate::strata::Strata;

    /// A wall 3 m high, 10 m long and 0.4 thick across x, the sun 45° up over it: its shadow is 3 m long from its far face. With the sun along it, none falls
    /// beside it; and its own top is lit.
    #[test]
    fn a_wall_s_shadow_is_as_long_as_the_sun_is_low() {
        let wall = Caster::wall([0.0, 0.0], [0.2, 5.0], 0.0, Meters::new(3.0));
        let lit = |x: f64, z: f64, light: [f64; 2]| wall.passes([x, 0.0, z], light) > 0.0;
        assert!(!lit(0.3, 0.0, [1.0, 0.0]) && !lit(3.1, 4.9, [1.0, 0.0]) && lit(3.3, 0.0, [1.0, 0.0]));
        assert!(lit(-0.3, 0.0, [1.0, 0.0]) && lit(1.0, 5.1, [1.0, 0.0]) && lit(1.0, 0.0, [0.0, 1.0]));
        assert!(!lit(6.0, 0.0, [2.0, 0.0]) && wall.passes([0.0, 3.0, 0.0], [1.0, 0.0]) == 1.0);
    }

    /// An oak 9 m tall: a crown 6 m across from 3 m up to 9. The sun 45° up puts its middle's shadow 6 m off, with 4.24 m to either side of that along
    /// the light (a ball's, √2 of its radius) and 3 m across it; the ground at its foot is lit under the crown. Bare, near half gets through.
    #[test]
    fn a_tree_s_shadow_lies_off_its_foot() {
        let of = |leaves: bool, x: f64, z: f64| {
            Caster::tree([0.0; 3], Meters::new(9.0), leaves).passes([x, 0.0, z], [1.0, 0.0])
        };
        assert!(of(true, 0.0, 0.0) == 1.0 && of(true, 1.7, 0.0) == 1.0 && of(true, 1.8, 0.0) == LEAFY);
        assert!(of(true, 10.2, 0.0) == LEAFY && of(true, 10.3, 0.0) == 1.0);
        assert!(of(true, 6.0, 2.9) == LEAFY && of(true, 6.0, 3.1) == 1.0 && of(false, 6.0, 0.0) == BARE);
    }

    /// Ground that climbs a metre in two to the west, 26.6°: 5 m off its foot a sun 15° up behind it is hidden, and one 40° up is not.
    #[test]
    fn a_hill_hides_the_low_sun() {
        let mut map = MacroMap::flat(0, Strata::new(&[]));
        let mut tile = MacroTile::filled(MacroCell::default());
        for (i, j) in (0..128).flat_map(|i| (0..128).map(move |j| (i, j))) {
            // Its nodes are 2 m apart, the last 2 m west of the origin.
            tile.cell_mut(i, j).unwrap().elevation_mm = i32::try_from(1_000 * (128 - i)).unwrap();
        }
        map.set_tile(-1, 0, tile);
        let world = World::new(map);
        let low = |degrees: f64| {
            let slope = 1.0 / libm::tan(degrees.to_radians());
            world.behind_ground(CellPos::under(Meters::new(5.0), Meters::new(20.0)), [slope, 0.0])
        };
        assert!(low(15.0) && !low(40.0));
    }
}
