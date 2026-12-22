//! Reading the link chain back after the step: its shoes' state for the next, their ruts, and what it carries.

use kn_math::DVec3;
use kn_physics::World;
use kn_terrain::Commit;
use kn_terrain_contact::SurfaceClass;
use kn_terrain_world::{CELL, UNIT, World as Ground};
use kn_units::{Meters, Newtons};

use super::super::ground::{Found, borne, commits, digs, left};
use super::mesh::SETTLING;
use super::shoes::Shoe;
use super::{Floor, LinkTrack, Print, Rail, Row};
use crate::dig::Slipping;

/// The print of `shoe`, `pitch` long, on the `floors` its quarters pressed: the plane through its two ends' and its two
/// sides' floors. `None` while a quarter has touched nothing.
fn print(found: Found, shoe: &Shoe, floors: &[Floor; 4], pitch: f64) -> Option<Print> {
    let heights = floors.each_ref().map(|f| f.pressed.map(|p| f.datum - p));
    let [Some(rl), Some(rr), Some(fl), Some(fr)] = heights else { return None };
    let [forward, right] = shoe.level;
    let width = found.query.width.value();
    // The quarters' middles stand half the shoe's length and half its width apart.
    let (rise, bank) = ((fl + fr - rl - rr) / pitch, (rr + fr - rl - fl) / width);
    let normal = (DVec3::Y - forward * rise - right * bank).normalize_or_zero();
    let at = DVec3::new(shoe.point.x, 0.25 * (rl + rr + fl + fr), shoe.point.z);
    Some(Print { found, at, normal })
}

impl LinkTrack {
    /// After the step: each wheel's load, and each grounded shoe's forces, carried shear, slip and sheared travel.
    pub fn finish(&mut self, world: &World) {
        let read = |row: &Row| row.and_then(|r| world.external_row_force(r)).unwrap_or(0.0);
        let h = world.settings().step.value();
        // The frame's speed over the ground at the chain: turning, the machine carries its two tracks opposite ways.
        let frame = world.velocity(self.mount.frame).zip(world.pose(self.mount.frame));
        let frame = frame.map_or(0.0, |((v, w), pose)| {
            (v + w.cross(pose.rotation * self.mount.origin)).dot(pose.rotation * self.mount.heading)
        });
        for slot in self.wheels.iter_mut().flat_map(|w| &mut w.slots).filter(|s| s.link.is_some()) {
            slot.load = slot.treads.iter().map(read).sum();
        }
        let shoes: Vec<Option<Shoe>> =
            self.ground.iter().map(|g| self.shoe(&world.pose(*self.links.get(g.link?)?)?)).collect();
        for (place, shoe) in self.ground.iter_mut().zip(shoes).filter(|(g, _)| g.link.is_some()) {
            let [along, across] = place.shear;
            let state = &mut place.state;
            state.load = place.loads.iter().map(read).sum();
            state.force = [read(&along), read(&across)];
            // Each quarter's soil gives for good, at the most it carries, what its shoe came down past the elastic
            // press that force leaves in it: the row's own spring and damper stepped back from there.
            if let (Some(found), Some(shoe)) = (place.found, shoe) {
                let up = place.up.max(1e-6);
                let k = 0.25 * found.stiffness;
                for ((floor, row), middle) in place.floors.iter_mut().zip(&place.loads).zip(shoe.quarters) {
                    let depth = floor.datum - middle.y;
                    let load = read(row);
                    if load > 0.0 && load >= floor.cap * (1.0 - 1e-6) {
                        let most = if k.is_finite() { floor.cap / k } else { 0.0 };
                        let was = (-floor.gap).clamp(0.0, most);
                        let elastic = (most + SETTLING * was) / (1.0 + SETTLING);
                        floor.pressed = floor.pressed.map(|p| p.max(depth - elastic / up));
                    }
                }
            }
            state.bend = [along, across].map(|r| r.and_then(|r| world.external_row_position(r)).unwrap_or(0.0));
            let slip = [along, across].map(|r| r.and_then(|r| world.external_row_rate(r)).unwrap_or(0.0));
            state.slip = libm::hypot(slip[0], slip[1]);
            place.rate = slip;
            place.slid += slip[1].abs() * h;
            // A slipping shoe digs, each quarter of it as the whole.
            if let Some(found) = place.found.filter(|_| state.load > 0.0) {
                let moves = Slipping { ground: frame, tread: frame - slip[0], step: h };
                for floor in &mut place.floors {
                    floor.pressed = floor.pressed.map(|p| p + digs(&found, p, state.load, moves));
                }
            }
            if let (true, Some(found), Some(shoe)) = (state.load > 0.0, place.found, shoe) {
                place.print = print(found, &shoe, &place.floors, self.link.pitch).or(place.print);
                if place.slid > CELL.value() {
                    place.slid = 0.0;
                    self.prints.extend(place.print.take());
                }
            }
            // Between two rollers the chain lets the soil under a shoe go, and the next roller shears it afresh (Wong
            // 2008, ch. 2, repetitive shear loading).
            if state.load > 0.0 {
                state.travel += state.slip * h;
            } else {
                (state.bend, state.travel, state.slip) = ([0.0; 2], 0.0, 0.0);
            }
        }
    }

    /// After the step ([`Self::finish`]): the ruts of the shoes that lifted off `ground`, as the terrain's commits, and
    /// what those on it bear down with, for the faces near them. A shoe carries the soil under it itself until it lifts
    /// off (`Floor`).
    #[must_use]
    pub fn commits(&mut self, ground: &Ground) -> Vec<Commit> {
        let mut edits = Vec::new();
        for Print { found, at, normal } in self.prints.drain(..) {
            let rock = found.sample.surface_height.value() - found.sample.bedrock_clearance.value();
            let floor = at.y.max(rock);
            let give = (found.sample.surface_height.value() - floor).max(0.0);
            if found.sample.surface_class != SurfaceClass::Rigid && give >= UNIT.value() {
                edits.extend(left(ground, &found, (at.to_array(), floor, give), normal.to_array()));
            }
        }
        let standing = self.ground.iter().filter(|g| g.link.is_some());
        edits.extend(standing.filter_map(|g| Some(borne(ground, g.found.as_ref()?, g.state.load))).flatten());
        commits(edits, self.id, &mut self.sub)
    }

    /// The ground's force on the chain over the last step: along the track, positive forward, across it, and up.
    #[must_use]
    pub fn thrust(&self) -> [Newtons; 3] {
        let sum = self
            .ground
            .iter()
            .fold([0.0; 3], |[a, b, c], g| [a + g.state.force[0], b + g.state.force[1], c + g.state.load]);
        sum.map(Newtons::new)
    }

    /// How deep each grounded shoe leaves its rut under the virgin ground this step, by link.
    #[must_use]
    pub fn sinkage(&self) -> Vec<(usize, Meters)> {
        let rut = |g: &super::Grounded| {
            let floors = g.floors.iter().map(|f| f.pressed.unwrap_or(0.0)).sum::<f64>();
            Some((g.link?, Meters::new(0.25 * floors)))
        };
        self.ground.iter().filter_map(rut).collect()
    }

    /// The load each wheel's treads carried over the last step: the idler's, the carrier rollers' and the rollers' on
    /// the ground run.
    #[must_use]
    pub fn wheel_loads(&self) -> Vec<Newtons> {
        let load = |slots: &Vec<Rail>| Newtons::new(slots.iter().map(|s| s.load).sum());
        self.wheels.iter().map(|w| load(&w.slots)).collect()
    }

    /// The chain's tension at the pin at each link's front over the last step: the pin's force along the plane.
    #[must_use]
    pub fn tensions(&self, world: &World) -> Vec<Newtons> {
        let pull = |f: DVec3| Newtons::new(libm::hypot(f.y, f.z));
        let [along, out] = self.closing.map(|r| r.and_then(|r| world.external_row_force(r)).unwrap_or(0.0));
        let pins = self.joints.iter().map(|j| world.joint_load(*j).map_or(Newtons::new(0.0), |l| pull(l.force)));
        pins.chain([Newtons::new(libm::hypot(along, out))]).collect()
    }
}
