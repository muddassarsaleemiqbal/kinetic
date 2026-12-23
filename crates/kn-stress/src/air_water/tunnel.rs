//! The wind tunnel (`air-water.md` §8.2, bench 1): six models in a steady wind along x, each read by the balance it
//! stands on: a sharp cube, a round pole through its drag crisis, a pickup with its bonnet shut or up, a wing with a
//! flap over a floor, a radiator with its fan, and a wing on a spar that gives (`flutter.rs`).
//!
//! The models stand still in the world to be seen; the balance reads `kn_aero_surface`'s and [`super::stacked`]'s loads
//! at the wind's speed; the sprung wing alone moves. A hand does one thing on each stand ([`Tunnel::act`]): lift the bonnet, set the wing clean,
//! flapped or near the floor, work the engine harder, or balance the sprung wing.

use kn_aero_surface::{
    Cylinder, Flap, Flow, Occlusion, Panel, Section, Shape as Skin, Strip, Wing, wing::wieselsberger,
};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds, Radians};

use super::cooling::AMBIENT;
use super::fleet::{PER_FRAME, STEPS};
use super::flutter::{Leaded, Sprung};
use super::seen::Sweep;
use super::stacked::Stacked;
use core::f64::consts::TAU;

/// Sea-level air: density, kg/m³, viscosity, Pa·s, and the speed of sound, m/s (ISO 2533).
const AIR: (f64, f64, f64) = (1.225, 1.789_4e-5, 340.3);
/// The pole's length and diameter, m.
const POLE: (f64, f64) = (4.0, 0.2);
/// How rough it is rusted, m.
const RUST: f64 = 1e-3;
/// The wing's span and chord, m, its angle to the wind, rad (5°), its flap's share of the chord and its deflection,
/// rad (15°), and the height over the floor it is lowered to, m.
const WING: (f64, f64, f64, (f64, f64), f64) = (6.0, 0.8, 0.087_266_46, (0.25, 0.261_799_4), 0.6);
/// The radiator stand's heats, W, the engine's at a cruise and working hard with none from the air conditioner, then hard with it on, and how much
/// faster than real time it runs.
const RADIATOR: ([[f64; 2]; 3], u32) = ([[25_000.0, 0.0], [60_000.0, 0.0], [60_000.0, 9_000.0]], 10);

/// Its fan as drawn: its blades, their radius and their chord, m.
const FAN: (f64, f64, f64) = (7.0, 0.27, 0.075);

/// The tunnel's stands.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Model {
    /// A sharp-edged 1 m cube.
    #[default]
    Cube,
    /// A smooth round pole, 0.2 m by 4 m.
    Pole,
    /// A pickup's body with its engine under the bonnet.
    Pickup,
    /// A 6 m wing of NACA 0012 with a plain flap, over a floor.
    Wing,
    /// A radiator behind a grille with its fan on a viscous clutch.
    Radiator,
    /// A foam wing 2 m high on a flat spar, which bends and twists until it flutters.
    Sprung,
}

impl Model {
    /// The next stand, back to the first after the last.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Cube => Self::Pole,
            Self::Pole => Self::Pickup,
            Self::Pickup => Self::Wing,
            Self::Wing => Self::Radiator,
            Self::Radiator => Self::Sprung,
            Self::Sprung => Self::Cube,
        }
    }
}

/// How the wing is set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rigged {
    /// Clean, in free air.
    Clean,
    /// Its flap 15° down.
    Flapped,
    /// Clean, 0.6 m over the floor.
    Low,
}

/// What the balance reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Balance {
    /// The cube.
    Cube {
        /// Its drag, N.
        drag: f64,
        /// Its drag coefficient on its face.
        coefficient: f64,
    },
    /// The pole.
    Pole {
        /// Its drag, N.
        drag: f64,
        /// Its drag coefficient on its side.
        coefficient: f64,
        /// Its Reynolds number on its diameter.
        reynolds: f64,
        /// How rough it is, m.
        rough: f64,
    },
    /// The pickup.
    Pickup {
        /// Its drag, N.
        drag: f64,
        /// Whether its bonnet is up.
        open: bool,
        /// The share of the engine's top that the air above reaches.
        reached: f64,
    },
    /// The wing.
    Wing {
        /// Its lift, N.
        lift: f64,
        /// Its drag, N.
        drag: f64,
        /// Its lift coefficient.
        coefficient: f64,
        /// How it is set.
        rigged: Rigged,
        /// The share of its own downwash that the floor leaves it.
        downwash: f64,
    },
    /// The radiator.
    Radiator {
        /// The coolant's temperature, °C.
        coolant: f64,
        /// The fan's speed, rad/s.
        fan: f64,
        /// The heat the air takes, W.
        taken: f64,
        /// The heat the engine gives, W.
        given: f64,
        /// The refrigerant's temperature in the condenser ahead of it, and that of the air between them, °C, and the heat the condenser gives, W.
        cooler: [f64; 3],
    },
    /// The sprung wing.
    Sprung {
        /// How far its tip sways, m, over the last second or so.
        sway: f64,
        /// How far its tip is twisted, rad; `None` once its spar has broken.
        twist: Option<f64>,
        /// The most its spar is loaded, a share of what breaks it.
        loaded: f64,
        /// How it is balanced.
        leaded: Leaded,
    },
}

/// The wind tunnel.
pub struct Tunnel {
    world: World,
    /// The model on the balance.
    pub model: Model,
    /// The wind, m/s.
    pub wind: f64,
    /// How many times the hand has acted.
    acts: u32,
    cooling: Option<Box<Stacked>>,
    /// How far the radiator's fan has turned, rad.
    turned: f64,
    /// The wing that gives, in a world of its own.
    sprung: Option<Box<Sprung>>,
}

/// The pickup: its bay's shell (the bonnet its last panel), the engine in it, then the cab and bed behind.
fn pickup(open: bool) -> Skin {
    let mut panels = Vec::new();
    let mut add = |centre: DVec3, size: DVec3, edge: f64| {
        let block = Skin::cuboid(size, Meters::new(edge));
        panels.extend(block.panels.iter().map(|p| Panel { centroid: p.centroid + centre, ..*p }));
    };
    add(DVec3::new(0.0, 0.8, 0.0), DVec3::new(0.7, 0.6, 0.6), 0.0);
    add(DVec3::new(2.0, 1.2, 0.0), DVec3::new(2.4, 1.5, 1.8), 0.1);
    add(DVec3::new(4.0, 0.85, 0.0), DVec3::new(1.6, 0.8, 1.8), 0.05);
    add(DVec3::new(0.0, 0.85, 0.0), DVec3::new(1.6, 0.8, 1.8), 0.1);
    // The bay's top face is the bonnet: up, it stands at 60° on its hinge along the back edge.
    if open && let Some(lid) = panels.iter_mut().rev().take(6).find(|p| p.normal.y > 0.5) {
        let turn = DQuat::from_rotation_z(-60_f64.to_radians());
        let line = DVec3::new(0.8, 1.25, 0.0);
        lid.centroid = line + turn * (lid.centroid - line);
        lid.normal = turn * lid.normal;
        lid.half = lid.half.map(|h| turn * h);
        let under = Panel { normal: -lid.normal, half: [lid.half[1], lid.half[0]], ..*lid };
        panels.push(under);
    }
    Skin { panels, ..Skin::default() }
}

/// The engine's top face among the pickup's panels.
fn engine_top(skin: &Skin) -> usize {
    skin.panels.iter().take(6).position(|p| p.normal.y > 0.5).unwrap_or(0)
}

/// The wing on its balance, set as `rigged`.
fn wing(rigged: Rigged) -> Wing {
    let section = Section {
        lift_slope: 2.0 * core::f64::consts::PI,
        zero_lift: Radians::new(0.0),
        lift_max: 1.4,
        lift_min: -1.4,
        drag_min: 0.008,
        drag_lift: 0.006,
        moment: 0.0,
        thickness: 0.12,
        aspect: WING.0 / WING.1,
        reynolds: 3.0e6,
    };
    let plain = Wing::rectangular(Meters::new(WING.0), Meters::new(WING.1), 12, section);
    let flapped = rigged == Rigged::Flapped;
    let flap = |s: &Strip| Strip {
        flap: flapped.then(|| Flap { deflection: Radians::new(WING.3.1), ..Flap::new(WING.3.0) }),
        ..*s
    };
    let strips: Vec<Strip> = plain.strips().iter().map(flap).collect();
    let mut out = Wing::new(strips, DVec3::X);
    if rigged == Rigged::Low {
        out.set_ground(Some(Meters::new(WING.4)));
    }
    out
}

impl Tunnel {
    /// The tunnel with `model` on its balance in a wind of `wind` m/s.
    #[must_use]
    pub fn new(model: Model, wind: f64) -> Self {
        let world = World::new(Settings::default());
        let mut out = Self { world, model, wind, acts: 0, cooling: None, turned: 0.0, sprung: None };
        out.stand();
        out
    }

    /// The world, to draw.
    #[must_use]
    pub fn world(&self) -> &World {
        self.sprung.as_deref().map_or(&self.world, |s| &s.world)
    }

    /// Sets the model up in a new world, over the tunnel's floor.
    fn stand(&mut self) {
        let mut world = World::new(Settings::default());
        let mut fix = |shape: Shape, material: Material, pose: Pose| {
            let _ = world.add_body(&BodyDesc::fixed(shape, material, pose));
        };
        let floor = Shape::cuboid(DVec3::new(14.0, 0.2, 8.0));
        self.sprung = None;
        if self.model == Model::Sprung {
            let desc = BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.1));
            let floor = world.add_body(&desc).ok();
            self.sprung = floor.and_then(|floor| Sprung::new(world, floor, Leaded::nth(self.acts))).map(Box::new);
            return;
        }
        fix(floor, Material::CONCRETE, Pose::at(DVec3::new(2.0, -0.1, 0.0)));
        match self.model {
            Model::Cube => fix(Shape::cuboid(DVec3::ONE), Material::STEEL, Pose::at(DVec3::Y * 1.5)),
            Model::Pole => {
                let shape =
                    Shape::Cylinder { half_length: Meters::new(POLE.0 / 2.0), radius: Meters::new(POLE.1 / 2.0) };
                let upright = DQuat::from_rotation_arc(DVec3::X, DVec3::Y);
                fix(shape, Material::STEEL, Pose::new(DVec3::Y * (POLE.0 / 2.0), upright));
            }
            Model::Pickup => {
                // Its panels, 1 cm thick, so that the bonnet and what is under it are seen.
                for p in pickup(self.open()).panels {
                    let [a, b] = p.half;
                    let turn = DQuat::from_mat3(&kn_math::DMat3::from_cols(
                        a.normalize_or_zero(),
                        b.normalize_or_zero(),
                        a.cross(b).normalize_or_zero(),
                    ));
                    let size = DVec3::new(2.0 * a.length(), 2.0 * b.length(), 0.01);
                    fix(Shape::cuboid(size), Material::ALUMINIUM, Pose::new(p.centroid, turn));
                }
            }
            Model::Wing => {
                let height = if self.rigged() == Rigged::Low { WING.4 } else { 2.0 };
                let turn = DQuat::from_rotation_z(-WING.2);
                let plate = Shape::cuboid(DVec3::new(WING.1, 0.12 * WING.1, WING.0));
                fix(plate, Material::ALUMINIUM, Pose::new(DVec3::new(0.25 * WING.1, height, 0.0), turn));
                if self.rigged() == Rigged::Flapped {
                    let (chord, down) = (WING.3.0 * WING.1, WING.2 + WING.3.1);
                    let hinge = DVec3::new(0.25 * WING.1, height, 0.0) + turn * (DVec3::X * (0.5 * WING.1));
                    let turn = DQuat::from_rotation_z(-down);
                    let flap = Shape::cuboid(DVec3::new(chord, 0.03, WING.0));
                    fix(flap, Material::ALUMINIUM, Pose::new(hinge + turn * (DVec3::X * (0.5 * chord)), turn));
                }
            }
            Model::Radiator => {
                fix(Shape::cuboid(DVec3::new(0.06, 0.6, 0.6)), Material::ALUMINIUM, Pose::at(DVec3::Y * 1.0));
                // The condenser ahead of it, thinner.
                let ahead = Pose::at(DVec3::new(-0.07, 1.0, 0.0));
                fix(Shape::cuboid(DVec3::new(0.02, 0.5, 0.6)), Material::ALUMINIUM, ahead);
                self.cooling = Stacked::new(AMBIENT + 40.0).map(Box::new);
            }
            Model::Sprung => {}
        }
        self.world = world;
    }

    /// Whether the pickup's bonnet is up.
    const fn open(&self) -> bool {
        self.acts % 2 == 1
    }

    /// How the wing is set.
    const fn rigged(&self) -> Rigged {
        match self.acts % 3 {
            0 => Rigged::Clean,
            1 => Rigged::Flapped,
            _ => Rigged::Low,
        }
    }

    /// The engine's heat into the coolant and the refrigerant's into the condenser, W.
    fn heats(&self) -> [f64; 2] {
        let [cruise, hard, both] = RADIATOR.0;
        match self.acts % 3 {
            0 => cruise,
            1 => hard,
            _ => both,
        }
    }

    /// The stand's one act: the bonnet up or down, the wing clean, flapped or low, the pole rusted or smooth, the engine harder, the air conditioner
    /// on as well or neither, the
    /// sprung wing stood again balanced another way.
    pub fn act(&mut self) {
        self.acts += 1;
        if matches!(self.model, Model::Pickup | Model::Wing | Model::Sprung) {
            self.stand();
        }
    }

    /// One 60 fps frame: the radiator's loop, ten times faster than real time, and the sprung wing; the other
    /// models stand still.
    pub fn frame(&mut self) {
        if let Some(sprung) = &mut self.sprung {
            sprung.frame(self.wind, AIR);
        }
        let (wind, heat) = (self.wind, self.heats());
        let density = KilogramsPerCubicMeter::new(AIR.0);
        if let Some(cooling) = &mut self.cooling
            && self.model == Model::Radiator
        {
            for _ in 0..PER_FRAME * RADIATOR.1 {
                cooling.step((wind, density), heat, 1.0 / f64::from(STEPS));
            }
            // The loop runs faster than real time, and the fan is seen at its own speed.
            self.turned = (self.turned + cooling.fan_speed * f64::from(PER_FRAME) / f64::from(STEPS)).rem_euclid(TAU);
        }
    }

    /// The radiator's fan behind it, which draws the air on; none on the other stands.
    #[must_use]
    pub fn fan(&self) -> Option<Sweep> {
        let cooling = self.cooling.as_ref().filter(|_| self.model == Model::Radiator)?;
        let (count, radius, chord) = FAN;
        let middle = DVec3::new(0.14, 1.0, 0.0);
        let blades = core::iter::successors(Some(0.0), |b| Some(b + 1.0)).take_while(|b| *b < count).map(|b| {
            let turn = DQuat::from_rotation_x(self.turned + TAU * b / count);
            let place = middle + turn * (DVec3::Y * (0.58 * radius));
            (DVec3::new(0.004, 0.84 * radius, chord), Pose::new(place, turn * DQuat::from_rotation_y(0.45)))
        });
        Some(Sweep {
            blades: blades.collect(),
            rate: cooling.fan_speed,
            disc: Pose::at(middle),
            radius,
            covers: count * chord / (TAU * 0.7 * radius),
        })
    }

    /// The wind on a built shape.
    fn flow(&self) -> Flow {
        Flow {
            air: DVec3::X * self.wind,
            spin: DVec3::ZERO,
            density: KilogramsPerCubicMeter::new(AIR.0),
            viscosity: PascalSeconds::new(AIR.1),
        }
    }

    /// What the balance reads.
    #[must_use]
    pub fn balance(&self) -> Balance {
        let flow = self.flow();
        let pressure = det::max(0.5 * AIR.0 * self.wind * self.wind, 1e-9);
        match self.model {
            Model::Cube => {
                let drag = Skin::cuboid(DVec3::ONE, Meters::new(0.0)).loads(&flow, None).force.x;
                Balance::Cube { drag, coefficient: drag / pressure }
            }
            Model::Pole => {
                let (length, diameter) = POLE;
                let rod = Cylinder {
                    centre: DVec3::ZERO,
                    axis: DVec3::Y,
                    length: Meters::new(length),
                    diameter: Meters::new(diameter),
                };
                let rough = if self.acts % 2 == 1 { RUST } else { 0.0 };
                let skin = Skin { cylinders: vec![rod], rough: Meters::new(rough), ..Skin::default() };
                let drag = skin.loads(&flow, None).force.x;
                let reynolds = AIR.0 * self.wind * diameter / AIR.1;
                Balance::Pole { drag, coefficient: drag / (pressure * length * diameter), reynolds, rough }
            }
            Model::Pickup => {
                let skin = pickup(self.open());
                let table = Occlusion::build(&skin);
                let drag = skin.loads(&flow, Some(&table)).force.x;
                let reached = table.exposure(engine_top(&skin), DVec3::NEG_Y);
                Balance::Pickup { drag, open: self.open(), reached }
            }
            Model::Wing => {
                let mut wing = wing(self.rigged());
                // The wing's own axes: x downstream, z its lift, y along its span.
                let air = DVec3::new(det::cos(WING.2), 0.0, det::sin(WING.2)) * self.wind;
                let air: Vec<DVec3> = wing.control_points().map(|_| air).collect();
                let sound = MetersPerSecond::new(AIR.2);
                let force = wing.solve(&air, KilogramsPerCubicMeter::new(AIR.0), sound).force;
                let (sin, cos) = (det::sin(WING.2), det::cos(WING.2));
                let (lift, drag) = (force.z * cos - force.x * sin, force.x * cos + force.z * sin);
                let rigged = self.rigged();
                let spared = wieselsberger(Meters::new(WING.4), Meters::new(WING.0));
                let downwash = if rigged == Rigged::Low { 1.0 - spared } else { 1.0 };
                Balance::Wing { lift, drag, coefficient: lift / (pressure * WING.0 * WING.1), rigged, downwash }
            }
            Model::Radiator => {
                let fan = self.cooling.as_ref().map_or(0.0, |c| c.fan_speed);
                let (warm, air, given) = self
                    .cooling
                    .as_ref()
                    .map(|c| c.cores())
                    .map_or(([AMBIENT; 2], AMBIENT, [0.0; 2]), |c| (c.warm, c.air, c.given));
                let [coolant, cold] = warm.map(|t| t - 273.15);
                let ([taken, by], [heat, _]) = (given, self.heats());
                Balance::Radiator { coolant, fan, taken, given: heat, cooler: [cold, air - 273.15, by] }
            }
            Model::Sprung => self.sprung.as_ref().map_or(
                Balance::Sprung { sway: 0.0, twist: None, loaded: 0.0, leaded: Leaded::Bare },
                |s| Balance::Sprung {
                    sway: s.sway(),
                    twist: s.tip().map(|(_, twist)| twist),
                    loaded: s.loaded(),
                    leaded: Leaded::nth(self.acts),
                },
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Balance, Model, Tunnel};

    fn wing(tunnel: &Tunnel) -> (f64, f64) {
        let Balance::Wing { lift, drag, .. } = tunnel.balance() else { panic!("not the wing") };
        (lift, drag)
    }

    /// The pickup's engine feels the air above it only with the bonnet up, and the raised bonnet adds drag.
    #[test]
    fn the_air_reaches_the_engine_only_with_the_bonnet_up() {
        let mut tunnel = Tunnel::new(Model::Pickup, 25.0);
        let read = |t: &Tunnel| {
            let Balance::Pickup { drag, reached, .. } = t.balance() else { panic!("not the pickup") };
            (drag, reached)
        };
        let (shut, hidden) = read(&tunnel);
        tunnel.act();
        let (up, reached) = read(&tunnel);
        assert!(hidden < 0.01 && reached > 0.3, "{hidden} shut, {reached} up");
        assert!(shut > 0.0 && up > 1.1 * shut, "{shut} N shut, {up} N up");
    }

    /// The flap lifts the wing more and costs it drag; the floor spares it induced drag for more lift.
    #[test]
    fn the_flap_and_the_floor_lift_the_wing() {
        let mut tunnel = Tunnel::new(Model::Wing, 40.0);
        let (lift, drag) = wing(&tunnel);
        tunnel.act();
        let (flapped, cost) = wing(&tunnel);
        tunnel.act();
        let (low, spared) = wing(&tunnel);
        assert!(flapped > 1.5 * lift && cost > drag, "flap: {lift} to {flapped} N, drag {drag} to {cost}");
        assert!(low > lift && spared < drag, "floor: {lift} to {low} N, drag {drag} to {spared}");
    }

    /// Left to settle, the air takes the engine's heat whole: a steady coolant's balance, within 1 %.
    #[test]
    fn the_radiator_settles_where_the_air_takes_the_engines_heat() {
        let mut tunnel = Tunnel::new(Model::Radiator, 15.0);
        for _ in 0..60 * 60 {
            tunnel.frame();
        }
        let Balance::Radiator { coolant, taken, given, .. } = tunnel.balance() else { panic!("not the radiator") };
        assert!((taken / given - 1.0).abs() < 0.01 && (30.0..110.0).contains(&coolant), "{:?}", tunnel.balance());
    }

    /// By hand, what the condenser gives warms the air the radiator gets by `Q / (ṁ c)`, and an engine working hard runs hotter by as much, less what a
    /// faster fan makes up.
    #[test]
    fn an_air_conditioner_ahead_of_it_warms_the_engine() {
        let [without, with] = [1, 2].map(|acts| {
            let mut tunnel = Tunnel::new(Model::Radiator, 15.0);
            (0..acts).for_each(|_| tunnel.act());
            (0..60 * 60).for_each(|_| tunnel.frame());
            println!("{:?}", tunnel.balance());
            let Balance::Radiator { coolant, cooler, .. } = tunnel.balance() else { panic!("not the radiator") };
            (coolant, cooler)
        });
        let (hotter, warmed) = (with.0 - without.0, with.1[1] - without.1[1]);
        assert!(
            warmed > 3.0 && (0.6..1.02).contains(&(hotter / warmed)),
            "{hotter} K hotter for air {warmed} K warmer"
        );
        assert!((with.1[2] / 9_000.0 - 1.0).abs() < 0.01 && with.1[0] > with.1[1], "{with:?}");
    }
}
