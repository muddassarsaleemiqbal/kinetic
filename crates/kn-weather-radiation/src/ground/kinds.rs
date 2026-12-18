//! The columns every weather cell keeps (`weather-radiation.md` §3.2): natural soil, a paved road on its base and
//! subgrade, and a bridge deck with nothing under it but air. Each is cut finer near the top, where the day's swing
//! lives, and coarser below. The values are typical, not any one place's: moist soil of the order Oke (1987, Table 2.1)
//! gives, dense asphalt pavement, and stone-mix concrete (Incropera & DeWitt 2011, Table A.3: ρ 2,300 kg/m³,
//! c 880 J/(kg·K), k 1.4 W/(m·K)). A map or a part can make its own with [`Column::new`].

use kn_units::{JoulesPerCubicMeterKelvin, Kelvin, Meters, WattsPerMeterKelvin};

use super::column::{Base, Column, Layer, Skin};

fn layer(thickness: f64, conductivity: f64, heat_capacity: f64, cells: u16) -> Layer {
    Layer {
        thickness: Meters::new(thickness),
        conductivity: WattsPerMeterKelvin::new(conductivity),
        heat_capacity: JoulesPerCubicMeterKelvin::new(heat_capacity),
        cells,
    }
}

/// Moist soil: k 1.2 W/(m·K), ρc 2.5 MJ/(m³·K).
fn soil_layers(top: f64) -> [Layer; 3] {
    [layer(top, 1.2, 2.5e6, 5), layer(0.25, 1.2, 2.5e6, 5), layer(1.2, 1.2, 2.5e6, 8)]
}

/// Dense asphalt: k 0.75 W/(m·K), ρc 2.0 MJ/(m³·K).
fn asphalt() -> Layer {
    layer(0.05, 0.75, 2.0e6, 5)
}

impl Column {
    /// Grass over 1.5 m of moist soil on the season's `subsoil` temperature, starting there: albedo 0.23, ε 0.95
    /// (Oke 1987, Table 1.1).
    #[must_use]
    pub fn soil(subsoil: Kelvin) -> Self {
        Self::new(&soil_layers(0.05), Skin { albedo: 0.23, emissivity: 0.95 }, Base::Deep(subsoil), subsoil)
    }

    /// A road: 5 cm of asphalt (albedo 0.14, ε 0.93) on a 25 cm granular base (k 1.2 W/(m·K), ρc 1.9 MJ/(m³·K))
    /// and 1.2 m of subgrade soil on the season's `subsoil` temperature, starting there.
    #[must_use]
    pub fn road(subsoil: Kelvin) -> Self {
        let layers = [asphalt(), layer(0.25, 1.2, 1.9e6, 5), layer(1.2, 1.2, 2.2e6, 8)];
        Self::new(&layers, Skin { albedo: 0.14, emissivity: 0.93 }, Base::Deep(subsoil), subsoil)
    }

    /// A bridge deck: the road's 5 cm of asphalt on 20 cm of concrete, open to the air beneath (underside ε 0.9),
    /// starting at `start`.
    #[must_use]
    pub fn bridge(start: Kelvin) -> Self {
        let layers = [asphalt(), layer(0.2, 1.4, 2_300.0 * 880.0, 8)];
        Self::new(&layers, Skin { albedo: 0.14, emissivity: 0.93 }, Base::Open { emissivity: 0.9 }, start)
    }
}
