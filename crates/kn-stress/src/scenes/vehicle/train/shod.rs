//! The road train on tyres (#107): each wheel's fifteen parts are the rim of a 315/70R22.5 truck tyre, the size its
//! load wants (26.8 kN a wheel; EN heavy vehicles' usual one), touching end to end round it, and the tyre carries it on
//! the road (`kn_couple_traction::Tyre`). A solid wheel's cylinder stood on its tread's two edges, 0.965 of its load on
//! one of them, which statics leaves open (`tyres.md` §2.2's crown decides it); its rim's welds then read three times
//! what they do on compliant contacts. The road comes into a tyred rim over the bead seats' arc
//! (`kn_couple_traction::Tyre::seat`).

use kn_couple_traction::{Plane, Tyre};
use kn_math::DVec3;
use kn_physics::BodyLoad;
use kn_tyre::size::{Designation, Generated};
use kn_units::{Newtons, Radians};

use super::{COLUMNS, PART_MASS, PER_WAGON, PITCH, RIM, ROWS, Train, WAGONS, Wheel, real};
use crate::Stage;
use crate::composite::Part;

/// The wheels' tyre.
const SIZE: &str = "315/70R22.5 152L";

/// The train on its tyres, on a flat road.
pub(crate) struct Shod {
    train: Train,
    /// Each tyre and its wheel's place among the train's bodies.
    tyres: Vec<(usize, Tyre)>,
    road: Plane,
    /// Whether the tyres have been through a step.
    ran: bool,
}

impl Shod {
    /// The train of [`Train::lay_down`] on tyres, standing at rest as its weight presses them.
    pub(crate) fn add(stage: &mut Stage, k: u32, origin: DVec3) -> Option<Self> {
        let size = Generated::from(&Designation::parse(SIZE)?, None)?;
        let load = real(COLUMNS * ROWS + 4 * RIM) * PART_MASS * stage.world.settings().g().value() / 4.0;
        let rim = size.rim.value() / 2.0;
        let height = size.free.value() - size.spring.deflection(Newtons::new(load), size.placard).value();
        let rows = usize::try_from(k.max(1)).unwrap_or(1);
        let wheel = Wheel { ring: rim - PITCH / 2.0, radius: rim, height };
        let (train, hubs) = Train::build(stage, ((rows, WAGONS), true), origin, &wheel)?;
        let mut tyres = Vec::with_capacity(hubs.len());
        let wheels = (0..).filter(|b| !usize::is_multiple_of(*b, PER_WAGON));
        for (b, hub) in wheels.zip(hubs) {
            let id = train.bodies.get(b)?.id;
            tyres.push((b, Tyre::new(&mut stage.world, (id, hub), DVec3::X, size, size.placard).ok()?));
        }
        let mut road = Plane::slope(Radians::new(0.0));
        road.road.point = DVec3::Y * origin.y;
        Some(Self { train, tyres, road, ran: false })
    }

    /// Reads the tyres back after the step, and where each brings its road into its rim.
    fn settle(&mut self, stage: &Stage) {
        let mut seats: Vec<Vec<BodyLoad>> = vec![Vec::new(); self.train.bodies.len()];
        for (b, tyre) in &mut self.tyres {
            tyre.finish(&stage.world);
            if let Some(seat) = seats.get_mut(*b) {
                tyre.seat(&stage.world, seat);
            }
        }
        self.train.seats = seats;
    }
}

impl Part for Shod {
    fn each_step(&self) -> bool {
        true
    }

    fn control(&mut self, stage: &mut Stage, t: f64, step: u64) -> bool {
        if self.ran {
            self.settle(stage);
        }
        let changed = self.train.control(stage, t, step);
        for (_, tyre) in &mut self.tyres {
            // A wheel the world has let go of, or a row it refuses, leaves that tyre off the road.
            let _ = tyre.prepare(&mut stage.world, &self.road);
        }
        self.ran = true;
        changed
    }

    fn counts(&self) -> (usize, usize, usize, usize) {
        self.train.counts()
    }

    fn status(&self, stage: &Stage) -> String {
        let down = self.tyres.iter().filter(|t| t.1.touching()).count();
        format!("{}; {down} of {} tyres on the road", self.train.status(stage), self.tyres.len())
    }
}

#[cfg(test)]
mod tests;
