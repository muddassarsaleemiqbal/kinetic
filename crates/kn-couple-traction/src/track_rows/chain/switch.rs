//! Going from the link chain to the analytic belt and back as a machine leaves the camera or comes near it
//! (`tracks.md` §2, "agreement between the tiers"): the same track on the same ground, its belt's phase, speed and
//! tension and its shoes' shear kept. The machine moves the chain's mass out of its frame or into it
//! ([`World::set_mass`]).
//!
//! The sprocket and its hinge stay in the world across a switch, so they carry the belt's speed and its phase: a chain
//! laid again finds a pin in every gullet it wraps ([`LinkTrack::new`]), its links running at the sprocket's speed. The
//! shoes of a station's cell stand on the ground where the links that make up the cell do, so a station takes the mean
//! of its links' shear and travel, and a link takes its station's.

use kn_math::DVec3;
use kn_physics::{BodyId, JointError, World};
use kn_terrain::Commit;
use kn_terrain_world::World as Ground;
use kn_units::Newtons;

use super::super::crawler::{Gear, Run, State, Station, Track};
use super::super::ground::GroundTrack;
use super::{Chain, Grounded, LinkTrack, Mount};

/// The mean of `states`, each with its share.
fn mean(states: impl Iterator<Item = State>) -> State {
    let (mut sum, mut n) = (State::default(), 0.0);
    for s in states {
        sum.load += s.load;
        sum.slip += s.slip;
        sum.travel += s.travel;
        for ((f, b), (g, c)) in sum.force.iter_mut().zip(&mut sum.bend).zip(s.force.into_iter().zip(s.bend)) {
            (*f, *b) = (*f + g, *b + c);
        }
        n += 1.0;
    }
    if n <= 0.0 {
        return sum;
    }
    // The forces are the cell's own, summed over its links; what its soil has been sheared by is their mean.
    State { bend: sum.bend.map(|b| b / n), slip: sum.slip / n, travel: sum.travel / n, ..sum }
}

impl LinkTrack {
    /// The analytic belt that carries on from this chain, over `run` on `gear`, and the ruts its shoes leave on
    /// `ground` as the terrain's commits; the chain's bodies and rows go out of the world.
    ///
    /// # Errors
    ///
    /// As [`Track::new`] and [`GroundTrack::new`]: the chain then stays as it was.
    pub fn into_belt(
        mut self,
        world: &mut World,
        ground: &Ground,
        (gear, run): (Gear, &Run),
    ) -> Result<(GroundTrack, Vec<Commit>), JointError> {
        let frame = world.pose(self.mount.frame).ok_or(JointError::NoSuchBody)?;
        let tension = self.standing_tension(world);
        let mut track = Track::new(world, gear, run)?.on_links(tension);
        let heading = track.gear.heading;
        let place = |g: &Grounded| {
            let at = world.pose(*self.links.get(g.link?)?)?.position;
            Some((frame.inverse().transform_point(at).dot(heading), g.state))
        };
        let shoes: Vec<(f64, State)> = self.ground.iter().filter_map(place).collect();
        for station in &mut track.stations {
            let along = station.local.dot(heading);
            let own = shoes.iter().filter(|(x, s)| (x - along).abs() <= 0.5 * track.cell && s.load > 0.0);
            station.state = mean(own.map(|(_, s)| *s));
        }
        track.speed = self.speed(world);
        track.brake = self.brake;
        let belt = GroundTrack::new(world, track, self.id)?;
        self.prints.extend(self.ground.iter_mut().filter_map(|g| g.print.take()));
        let ruts = self.commits(ground);
        for body in self.links.iter().chain([&self.idler.0]) {
            world.remove_body(*body);
        }
        world.remove_external_row(self.hub);
        Ok((belt, ruts))
    }

    /// The chain that carries on from the analytic `belt`, `chain` laid on `mount` in collision group `group`; the
    /// belt's rows go out of the world.
    ///
    /// # Errors
    ///
    /// As [`LinkTrack::new`]: the belt's rows then stay as they were.
    pub fn from_belt(
        world: &mut World,
        belt: &GroundTrack,
        (mount, chain): (Mount, &Chain),
        group: u32,
    ) -> Result<Self, JointError> {
        let track = belt.track();
        let mut links = Self::new(world, mount, chain, (group, belt.id()))?;
        links.brake = track.brake;
        let shared =
            world.pose(mount.frame).map(|frame| links.shared(world, track, |p| frame.inverse().transform_point(p)));
        for (place, (link, state)) in links.ground.iter_mut().zip(shared.unwrap_or_default()) {
            (place.link, place.state) = (Some(link), state);
        }
        belt.remove(world);
        Ok(links)
    }

    /// Each link that lies over one of the stations of `track`, and its share of that station's state.
    fn shared(&self, world: &World, track: &Track, local: impl Fn(DVec3) -> DVec3) -> Vec<(usize, State)> {
        let heading = track.gear.heading;
        let share = self.link.pitch / track.cell;
        let over = |i: usize, body: &BodyId| {
            let pose = world.pose(*body)?;
            self.shoe(&pose)?;
            let along = local(pose.position).dot(heading);
            let near = |s: &&Station| (s.local.dot(heading) - along).abs() <= 0.5 * track.cell;
            let state = track.stations.iter().find(near)?.state;
            let force = state.force.map(|f| f * share);
            Some((i, State { load: state.load * share, force, ..state }))
        };
        self.links.iter().enumerate().filter_map(|(i, b)| over(i, b)).collect()
    }

    /// The chain's speed over the frame, forward positive: `z p / 2 π` a radian of the sprocket's turn.
    #[must_use]
    pub fn speed(&self, world: &World) -> f64 {
        let turn = |b| world.velocity(b).map(|(_, w)| w);
        let (Some(ws), Some(wf), Some(frame)) =
            (turn(self.mount.sprocket), turn(self.mount.frame), world.pose(self.mount.frame))
        else {
            return 0.0;
        };
        let aside = frame.rotation * self.mount.heading.cross(self.mount.up);
        (wf - ws).dot(aside) * self.sprocket.teeth.round() * self.link.pitch / core::f64::consts::TAU
    }

    /// The chain's static tension, the middle one of its links': the pull of the thrust goes round one side of the
    /// sprocket, and the other side and the idler's wrap, more than half of the links, keep the static one.
    fn standing_tension(&self, world: &World) -> Newtons {
        let mut pulls: Vec<f64> = self.tensions(world).into_iter().map(|t| t.value()).collect();
        pulls.sort_by(f64::total_cmp);
        Newtons::new(pulls.get(pulls.len() / 2).copied().unwrap_or(0.0))
    }
}
