//! The crane's lifting magnet ([`LiftingMagnet`]) on its own supply, and the steel plates it picks up: nothing joins them to it but its pull.
//!
//! Each quarter of its face finds the plates under it, one below the other. The flux goes into the first until that is full, and what is left over goes on into the
//! next, less with every gap it has to cross; each gap pulls together what is above it and what is below. So of a stack of thin plates the
//! upper come up and the lower stay, and when the current goes the lowest falls first.

use core::f64::consts::PI;

use kn_math::DVec3;
use kn_net::dc::{Battery, Diode, LiftingMagnet, LiftingMagnetSpec, Switch};
use kn_net::{Domain, Handle, Network, Node};
use kn_physics::{BodyId, World};
use kn_units::{Coulombs, Kelvin, Meters, Ohms, Seconds, SquareMeters};

use super::DT;

/// The magnet's size, m, and mass, kg (the makers' 1.1 m class; a square of the disc's face), its middle pole's radius and how far out its quarters' middles are, m.
pub(super) const SIZE: DVec3 = DVec3::new(0.97, 0.30, 0.97);
pub(super) const MASS: f64 = 1_350.0;
const POLE: f64 = 0.20;
const QUARTER: f64 = 0.27;
/// The plates on the ground: how many, their size, m.
pub(super) const PLATES: u32 = 3;
pub(super) const PLATE: DVec3 = DVec3::new(2.0, 0.025, 2.0);
/// How far down its flux looks for steel, m.
const REACH: f64 = 0.5;
/// How often its coil's warmth is reckoned, in steps.
const WARMS: u32 = 240;

/// What the magnet shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MagnetReading {
    /// Whether it is switched on.
    pub on: bool,
    /// Its current, A, and its coil's temperature, °C.
    pub coil: (f64, f64),
    /// How hard it pulls the first plate under it, kN.
    pub pulls: f64,
    /// How many plates are off the ground.
    pub lifted: usize,
}

/// The magnet and its plates.
pub(super) struct Magnet {
    net: Network<f64>,
    switch: Handle<Switch>,
    coil: Handle<LiftingMagnet>,
    pub plates: Vec<BodyId>,
    pulls: f64,
    steps: u32,
}

impl Magnet {
    /// The magnet off, over `plates`.
    pub fn new(plates: Vec<BodyId>) -> Self {
        let mut net = Network::<f64>::default();
        let [supply, plus] = [(); 2].map(|()| net.node(Domain::Electric));
        let earth = Node::REFERENCE;
        // The rectifier on the crane's generator: 220 V behind 20 mΩ, stood in for by a battery that never runs down.
        net.add(Battery::lead_acid(supply, earth, 104, Ohms::new(0.02), Coulombs::new(1e12)));
        let switch = net.add(Switch::new(supply, plus));
        net.add(Diode::rectifier(earth, plus));
        let air = Kelvin::STANDARD_AMBIENT;
        let coil = net.add(LiftingMagnet::new([plus, earth], LiftingMagnetSpec::scrap(), air));
        Self { net, switch, coil, plates, pulls: 0.0, steps: 0 }
    }

    /// Switches it on or off, and says which.
    pub fn switch(&mut self) -> bool {
        self.net.get_mut(self.switch).is_some_and(|s| {
            s.closed = !s.closed;
            s.closed
        })
    }

    /// Whether it is on.
    pub fn on(&self) -> bool {
        self.net.get(self.switch).is_some_and(|s| s.closed)
    }

    /// The plates under the point `at` of its face, which looks along `down`, the nearest first: how far under it, and which.
    fn under(&self, world: &World, at: DVec3, down: DVec3) -> Vec<(f64, BodyId)> {
        let mut found: Vec<(f64, BodyId)> = self
            .plates
            .iter()
            .filter_map(|&b| {
                let pose = world.pose(b)?;
                let (p, d) = (pose.inverse().transform_point(at), pose.rotation.inverse() * down);
                let gap = (p.y - 0.5 * PLATE.y) / (-d.y).max(1e-3);
                let hit = p + d * gap;
                let over = hit.x.abs() < 0.5 * PLATE.x && hit.z.abs() < 0.5 * PLATE.z;
                (d.y < -0.5 && over && (-0.02..REACH).contains(&gap)).then_some((gap.max(0.0), b))
            })
            .collect();
        found.sort_by(|a, b| a.0.total_cmp(&b.0));
        found
    }

    /// Before the world's step: its supply's step, and its pull on what lies under `magnet`.
    pub fn pull(&mut self, world: &mut World, magnet: BodyId) {
        let Some(pose) = world.pose(magnet) else { return };
        let down = pose.rotation * DVec3::NEG_Y;
        let section = 0.25 * 2.0 * PI * POLE * PLATE.y;
        let signs = [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)];
        let faces = signs.map(|(x, z)| pose.transform_point(DVec3::new(x * QUARTER, -0.5 * SIZE.y, z * QUARTER)));
        let below = faces.map(|at| self.under(world, at, down));
        if let Some(coil) = self.net.get_mut(self.coil) {
            for (k, plates) in below.iter().enumerate() {
                let gap = plates.first().map_or(0.0, |(g, _)| *g);
                let steel = plates.iter().map(|_| section).sum();
                coil.lay(k, Meters::new(gap), SquareMeters::new(steel));
            }
        }
        // A step that did not settle leaves the current as it was.
        let _ = self.net.step(Seconds::new(DT));
        let Some(coil) = self.net.get_mut(self.coil) else { return };
        self.steps += 1;
        if self.steps >= WARMS {
            self.steps = 0;
            coil.warm(f64::from(WARMS) * DT, Kelvin::STANDARD_AMBIENT);
        }
        let spec = *coil.spec();
        let drive = spec.turns * coil.current().value();
        self.pulls = 0.0;
        for (k, (at, plates)) in faces.into_iter().zip(&below).enumerate() {
            let (mut flux, mut above, mut last) = (coil.flux(k), magnet, 0.0);
            for (n, (gap, plate)) in plates.iter().enumerate() {
                if n > 0 {
                    // Past the plate above, whatever that could not carry, over the gaps so far.
                    let crosses = (gap - last - PLATE.y).max(0.0);
                    let past = flux - LiftingMagnetSpec::full(SquareMeters::new(section));
                    flux = past.min(spec.across(drive, Meters::new(crosses))).max(0.0);
                }
                last = *gap;
                let force = spec.pull(flux).value();
                let on = at + down * *gap;
                world.apply_force(*plate, -down * force, on);
                world.apply_force(above, down * force, on);
                above = *plate;
                if n == 0 {
                    self.pulls += force;
                }
            }
        }
    }

    /// What it shows.
    pub fn reading(&self, world: &World) -> MagnetReading {
        let coil = self.net.get(self.coil).map_or((0.0, 0.0), |c| (c.current().value(), c.temperature().to_celsius()));
        let lies = (f64::from(PLATES) - 0.5) * PLATE.y;
        let lifted = |b: &&BodyId| world.pose(**b).is_some_and(|p| p.position.y > lies + 0.05);
        MagnetReading {
            on: self.on(),
            coil,
            pulls: 1e-3 * self.pulls,
            lifted: self.plates.iter().filter(lifted).count(),
        }
    }
}
