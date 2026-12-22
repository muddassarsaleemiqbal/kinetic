//! C1's ground: T2's field laid in bands across its lanes (asphalt, gravel, mud, snow, asphalt), and the raised
//! crossings on its asphalt.

use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, MacroCell, MacroMap, MacroTile, Strata};
use kn_units::{Meters, Seconds};

use crate::terrain::mud::{FIELD, LANES, MUD, RADIUS};

/// 40 µm units in a metre.
const PER_METER: i64 = 25_000;
/// Where each band starts along x, m, at the field's 2 m macro nodes: asphalt from 0, gravel from 44, mud from 82,
/// snow from 120 and asphalt again from 158. The lanes' straights run from 18 to 182 m and their half circles reach 8 m
/// past, so of each 378 m lap 150 m are on asphalt (two 26 m and two 24 m of straight and both turns), and 76 m on each
/// of the others: 40 % and 20 % each.
const BANDS: [f64; 4] = [44.0, 82.0, 120.0, 158.0];
/// The soft bands' depths over what lies under them, m: an unsealed road's 0.3 m of gravel over loam, and 0.15 m of
/// snow over loam, as a field lies after a snowfall (`terrain.md` §3.1's snow, Wong's, *Theory of Ground Vehicles*,
/// 4th ed., 2008, Table 2.3).
const GRAVEL: i64 = PER_METER * 3 / 10;
const SNOW: i64 = PER_METER * 3 / 20;
/// Where the snow thins toward the asphalt, x in m, and its depth from there on: to a third over its last two metres,
/// as a ploughed road's edge is feathered, so that a tyre leaving its rut in the snow meets a step no higher than a
/// kerb and not the asphalt's square edge 19 cm up.
const FEATHER: [(f64, i64); 2] = [(154.0, SNOW * 2 / 3), (156.0, SNOW / 3)];
/// The raised crossings: where they stand along x, m (one in each asphalt end, clear of the turns and of the soft
/// bands), how far either side of a straight's middle they reach, m, and their height, m: a kerb's upstand, at the
/// low end of the 100–150 mm that road design guides give for kerbs where vehicles may cross them.
pub(super) const TABLES: [[f64; 2]; 2] = [[30.0, 33.0], [167.0, 170.0]];
const HALF: f64 = 2.5;
pub(super) const KERB: i64 = PER_METER / 10;

/// The ground for `fields` fields side by side along z, each 200 m square, laid in bands along x.
pub(super) fn ground(fields: u32) -> MacroMap {
    let mut map = MacroMap::flat(0, Strata::new(&[]));
    bands(&mut map, 100 * i64::from(fields));
    map
}

/// Lays the bands on `map` over its first `rows` rows of macro nodes along z and a field's length along x.
pub(crate) fn bands(map: &mut MacroMap, rows: i64) {
    bands_from(map, rows, [0, 0]);
}

/// As [`bands`], from the corner of the macro tile `from`, east and south.
pub(crate) fn bands_from(map: &mut MacroMap, rows: i64, from: [i64; 2]) {
    let asphalt = Strata::new(&[]);
    let paved = map.add_strata(asphalt);
    let gravel = map.add_strata(Strata::new(&[(SoilKind::Gravel, GRAVEL), (SoilKind::Loam, 5 * PER_METER)]));
    let clay = map.add_strata(Strata::new(&[(SoilKind::Clay, 5 * PER_METER)]));
    let mut snowy =
        |depth: i64| map.add_strata(Strata::new(&[(SoilKind::Snow, depth), (SoilKind::Loam, 5 * PER_METER)]));
    let snow = snowy(SNOW);
    let feather = FEATHER.map(|(x, depth)| (x, snowy(depth)));
    // Macro nodes are 2 m apart, 128 to a tile; a field is 100 nodes square.
    let node = |x: f64| x / 2.0;
    for tz in 0..=rows / 128 {
        let mut tile = MacroTile::filled(MacroCell::default());
        for j in 0i64..128 {
            for i in 0i32..100 {
                if let Some(c) = tile.cell_mut(i64::from(i), j)
                    && tz * 128 + j < rows
                {
                    let band = BANDS.iter().filter(|b| f64::from(i) >= node(**b)).count();
                    c.strata = match band {
                        1 => gravel,
                        2 => clay,
                        3 => feather.iter().rfind(|(x, _)| f64::from(i) >= node(*x)).map_or(snow, |&(_, s)| s),
                        _ => paved,
                    };
                    if band == 2 {
                        c.base_moisture = MUD;
                    }
                }
            }
        }
        map.set_tile(from[0], from[1] + tz, tile);
    }
}

/// Raises the crossings on every lane's straights in `fields` fields: the bank of each cell under a table set
/// `KERB` above the asphalt, its ends square, as a kerb's face is; the first field's corner at `from`, m east and south.
pub(crate) fn crossings(terrain: &mut Terrain, fields: u32, from: [f64; 2]) {
    let cells = |metres: f64| CellPos::under(Meters::new(metres), Meters::new(0.0)).x;
    let mut commits = Vec::new();
    for field in 0..fields {
        for l in 0..LANES {
            let z = from[1] + FIELD * f64::from(field) + FIELD / f64::from(LANES) * (f64::from(l) + 0.5);
            for side in [z - RADIUS, z + RADIUS] {
                for [a, b] in TABLES {
                    for zc in cells(side - HALF)..cells(side + HALF) {
                        for xc in cells(from[0] + a)..cells(from[0] + b) {
                            let cell = CellPos::new(xc, zc);
                            let top = terrain.world().solid_units(cell) + KERB;
                            let Ok(units) = i32::try_from(top) else { continue };
                            let sub = u32::try_from(commits.len()).unwrap_or(u32::MAX);
                            commits.push(Commit { body: 0, sub, edit: Edit::Bank { cell, units } });
                        }
                    }
                }
            }
        }
    }
    let dt = Seconds::new(1.0 / 240.0);
    let _ = terrain.step(commits, &Weather::default(), dt);
    for _ in 0..4 {
        let _ = terrain.step(Vec::new(), &Weather::default(), dt);
    }
}
