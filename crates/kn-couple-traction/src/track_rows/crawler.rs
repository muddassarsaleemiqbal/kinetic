//! A track on its frame: the sprocket that drives its belt, its stations, its rows and the state its last step left.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, JointId, RowSide, World};
use kn_track::rubber::{capstan_limit, friction_drive};
use kn_track::shoe::Plate;
use kn_units::{Meters, NewtonMeters, Newtons, Radians};

use crate::decks::Sides;

/// The frame a track hangs on and the sprocket that drives its belt.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Gear {
    /// The track frame (or the machine's body, where the track hangs on it).
    pub frame: BodyId,
    /// Forward along the track, in the frame's frame.
    pub heading: DVec3,
    /// The sprocket.
    pub sprocket: BodyId,
    /// The sprocket's hinge on the frame.
    pub hub: JointId,
    /// The sprocket's spin axis in its own frame.
    pub axle: DVec3,
    /// The sprocket's pitch radius `r_s` (`kn_track::running`).
    pub radius: Meters,
}

/// The track's ground run.
#[derive(Clone, Debug, PartialEq)]
pub struct Run {
    /// Each road wheel's station: the middle of the shoe under it, on the track's bottom face, in the frame's frame.
    pub stations: Vec<DVec3>,
    /// The run's contact length `L`, which the stations share equally.
    pub length: Meters,
    /// The shoes.
    pub plate: Plate,
}

/// What one step's solve left a station with, for the next.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct State {
    /// The ground's normal force on the station.
    pub load: f64,
    /// The along and across forces on the frame.
    pub force: [f64; 2],
    /// The along and across rows' tangential deflections, as the solver carried them on: on soil, the shoes' shear
    /// displacement `z` (`soil`).
    pub bend: [f64; 2],
    /// The shoes' slip speed over the ground at the step's end, `|w u|` of the Dahl bristle (`kn_track::shoe`).
    pub slip: f64,
    /// The shoes' total sheared travel `j` since they touched down, carried rearward with them.
    pub travel: f64,
}

/// One road wheel's station.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Station {
    /// The shoe's middle, in the frame's frame.
    pub local: DVec3,
    /// Normal, along and across.
    pub rows: [ExternalRowId; 3],
    /// The deck they push back on (`crate::decks`), `None` on the ground.
    #[serde(default)]
    pub on: Option<BodyId>,
    pub state: State,
}

/// A station's rows on the track of `gear`, its shoe's middle at `point` and its sprocket's at `hub` (world), pushing back
/// on deck `on`, holding nothing yet.
fn station_rows(
    world: &mut World,
    gear: &Gear,
    (point, hub): (DVec3, DVec3),
    on: Option<BodyId>,
) -> Result<[ExternalRowId; 3], JointError> {
    // The along row's second side turns the sprocket: the belt it drives (`prepare`).
    let belt = RowSide::Body { body: gear.sprocket, force: DVec3::ZERO, point: hub, moment: DVec3::ZERO };
    let side = |force: DVec3, second: Option<RowSide>| {
        let own = RowSide::Body { body: gear.frame, force, point, moment: DVec3::ZERO };
        Sides::new((own, second), on, (force, point, DVec3::ZERO))
    };
    let normal = world.add_external_row(side(DVec3::Y, None).all(), IDLE_NORMAL)?;
    let along = world.add_external_row(side(DVec3::X, Some(belt)).all(), IDLE_SERIES)?;
    let across = world.add_external_row(side(DVec3::Z, None).all(), IDLE_SERIES)?;
    if world.pair_external_rows(along, across) { Ok([normal, along, across]) } else { Err(JointError::BadExternalRow) }
}

/// The drum that drives a rubber track by friction alone, an agricultural tractor's (`tracks.md` §6.2).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Drum {
    /// The tension the band is stretched to round its wheels with nothing pulling: `kn_track::rubber::Band::tension_at`'s.
    pub tension: Newtons,
    /// How far round the drum it lies.
    pub wrap: Radians,
    /// The friction between them: some 0.5 dry, a tenth or two with wet mud between.
    pub friction: f64,
}

impl Drum {
    /// The most the drum passes to the band. The band's stretch, and so the tight and the slack runs' tensions together,
    /// stays what it was, `T₁ + T₂ = 2 T₀`, and the slack one falls to `2 T₀ / (1 + e^{μθ})` before the band slips.
    #[must_use]
    pub fn limit(&self) -> Newtons {
        let one = capstan_limit(Newtons::new(1.0), self.wrap, self.friction).value();
        friction_drive(self.tension * (2.0 / (1.0 + one)), self.wrap, self.friction)
    }
}

/// A crawler track on its frame, in the analytic belt's tier on firm ground.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Track {
    pub(super) gear: Gear,
    pub(super) stations: Vec<Station>,
    /// The stations by place along the track, front first.
    pub(super) order: Vec<usize>,
    /// A station's share of the run.
    pub(super) cell: f64,
    pub(super) plate: Plate,
    /// The hinge's bounded row: brake and internal resistance.
    pub(super) hub: ExternalRowId,
    /// The travel brake's torque.
    pub(super) brake: f64,
    /// What its worn running gear drags on the belt over a sound one, N.
    #[serde(default)]
    pub(super) drag: f64,
    /// The drum that drives it by friction; `None` for a sprocket's teeth.
    #[serde(default)]
    pub(super) drum: Option<Drum>,
    /// The most its sprocket's teeth pull it with before it skips over them, N; `None` where they never let go.
    #[serde(default)]
    pub(super) teeth: Option<f64>,
    /// The belt's speed over the frame over the last step, forward positive.
    pub(super) speed: f64,
    /// The ground run's tension, where the belt is links between its rollers ([`Track::on_links`]); `None` for a belt
    /// too stiff to bow.
    pub(super) links: Option<f64>,
    /// `1` where the sprocket's axle points to the track's left over its ground, `−1` where to its right.
    pub(super) turn: f64,
}

/// A normal row that touches nothing.
pub(super) const IDLE_NORMAL: ExternalKind =
    ExternalKind::Compliant { stiffness: 1.0, damping: 0.0, position: 0.0, least: 0.0, most: 0.0 };

/// A series row that carries nothing.
pub(super) const IDLE_SERIES: ExternalKind =
    ExternalKind::Series { stiffness: 0.0, damping: 0.0, deflection: 0.0, tread: 0.0, drift: 0.0, cap: 0.0 };

impl Track {
    /// A track on `gear` over `run`. Its rows are added to `world`, holding nothing until [`Self::prepare`] finds its
    /// ground.
    ///
    /// # Errors
    ///
    /// The world's refusal of a row (a body not in it, a hub not a joint of a tree), a heading or axle that is not a
    /// direction, a radius or length that is not positive, or a run without stations.
    pub fn new(world: &mut World, gear: Gear, run: &Run) -> Result<Self, JointError> {
        let heading = gear.heading.try_normalize().ok_or(JointError::BadExternalRow)?;
        let axle = gear.axle.try_normalize().ok_or(JointError::BadExternalRow)?;
        let (radius, length) = (gear.radius.value(), run.length.value());
        let count = run.stations.iter().map(|_| 1.0).sum::<f64>();
        if !(radius > 0.0 && length > 0.0 && count > 0.0) || run.stations.iter().any(|s| !s.is_finite()) {
            return Err(JointError::BadExternalRow);
        }
        let pose = world.pose(gear.frame).ok_or(JointError::NoSuchBody)?;
        let hub_at = world.pose(gear.sprocket).ok_or(JointError::NoSuchBody)?.position;
        let mut stations = Vec::new();
        for local in &run.stations {
            let rows = station_rows(world, &gear, (pose.transform_point(*local), hub_at), None)?;
            stations.push(Station { local: *local, rows, on: None, state: State::default() });
        }
        let mut order: Vec<usize> = (0..stations.len()).collect();
        let along = |k: &usize| stations.get(*k).map_or(0.0, |s: &Station| s.local.dot(heading));
        order.sort_by(|a, b| along(b).total_cmp(&along(a)));
        let held = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        let hub = world.add_external_row(&[RowSide::Joint { joint: gear.hub, j: DVec3::X }], held)?;
        Ok(Self {
            gear: Gear { heading, axle, ..gear },
            stations,
            order,
            cell: length / count,
            plate: run.plate,
            hub,
            brake: 0.0,
            drag: 0.0,
            drum: None,
            teeth: None,
            speed: 0.0,
            links: None,
            turn: 1.0,
        })
    }

    /// Puts each station's rows on the deck it stands over, `decks` in the stations' order, where they are not there
    /// already; the frame's and the sprocket's own shapes and a deck's leave each other alone meanwhile. False if the
    /// world refused a row.
    pub(super) fn stand_on(&mut self, world: &mut World, decks: impl Iterator<Item = Option<BodyId>>) -> bool {
        let gear = self.gear;
        let (Some(frame), Some(sprocket)) = (world.pose(gear.frame), world.pose(gear.sprocket)) else { return false };
        let under = |t: &Self| t.stations.iter().filter_map(|s| s.on).collect::<Vec<_>>();
        let before = under(self);
        let mut ok = true;
        for (station, on) in self.stations.iter_mut().zip(decks) {
            // A deck taken out of the world took the rows on it along.
            if on == station.on && (on.is_none() || world.external_row_rate(station.rows[0]).is_some()) {
                continue;
            }
            for row in station.rows {
                world.remove_external_row(row);
            }
            station.on = on;
            match station_rows(world, &gear, (frame.transform_point(station.local), sprocket.position), on) {
                Ok(rows) => station.rows = rows,
                Err(_) => ok = false,
            }
        }
        let after = under(self);
        for body in [gear.frame, gear.sprocket] {
            for &deck in before.iter().filter(|b| !after.contains(b)) {
                world.allow_contacts(body, deck);
            }
            for &deck in after.iter().filter(|b| !before.contains(b)) {
                world.ignore_contacts(body, deck);
            }
        }
        ok
    }

    /// The same track on links: `tension` is its ground run's static tension (`tracks.md` §3.2), and between two rollers
    /// that is all that carries it, as the full-detail chain's (`super::chain`) and the NTVPM's (Wong 2008, §4.3). Each
    /// roller then presses the soil through the shoe under it and the little the tension spreads beside it
    /// (`super::ground`), and the soil under a shoe is let go between one roller and the next, so that each roller
    /// shears it afresh (Wong 2008, ch. 2, repetitive shear loading: on reloading the shear displacement that
    /// mobilises the strength is as on fresh soil). Without it the run bears evenly, Wong's track under uniform
    /// pressure (2008, §4.1).
    #[must_use]
    pub fn on_links(mut self, tension: Newtons) -> Self {
        self.links = Some(tension.value().max(0.0)).filter(|t| t.is_finite());
        self
    }

    /// Sets the travel brake's torque on the sprocket from the next step on: it holds the sprocket on its hinge up to
    /// it, and slips at it.
    pub fn set_brake(&mut self, torque: NewtonMeters) {
        self.brake = torque.value().abs();
        if !self.brake.is_finite() {
            self.brake = 0.0;
        }
    }

    /// Drives the track by friction on `drum` from the next step on, or by its sprocket's teeth again with none. Past what
    /// the drum passes ([`Drum::limit`]) the band slips on it, and so the track pulls no harder.
    pub fn set_drum(&mut self, drum: Option<Drum>) {
        self.drum = drum;
    }

    /// The most its chain takes from its sprocket's teeth from the next step on ([`super::Guides::teeth`]): pulled harder, it
    /// skips over them. `None` for teeth that never let go.
    pub fn set_teeth(&mut self, most: Option<Newtons>) {
        self.teeth = most.map(|n| n.value().max(0.0));
    }

    /// The most what drives it passes to it: its drum or its sprocket's teeth.
    pub(super) fn passes(&self) -> Option<f64> {
        let drum = self.drum.map(|d| d.limit().value());
        [drum, self.teeth].into_iter().flatten().reduce(f64::min)
    }

    /// Whether its band slipped on its drum, or its chain skipped on its teeth, over the last step: the ground pushed it as
    /// hard as they pass.
    #[must_use]
    pub fn slips(&self) -> bool {
        self.passes().is_some_and(|most| self.push().abs() >= 0.999 * most)
    }

    /// What the ground pushed it with along its run over the last step.
    pub(super) fn push(&self) -> f64 {
        self.stations.iter().map(|s| s.state.force[0]).sum()
    }

    /// Sets what its worn running gear drags on the belt from the next step on ([`super::Guides::drag`]), over the sound
    /// one's internal resistance.
    pub fn set_drag(&mut self, drag: Newtons) {
        self.drag = if drag.value().is_finite() { drag.value().max(0.0) } else { 0.0 };
    }

    /// The gear.
    #[must_use]
    pub const fn gear(&self) -> &Gear {
        &self.gear
    }

    /// The ground's normal force on each station over the last step.
    #[must_use]
    pub fn loads(&self) -> Vec<Newtons> {
        self.stations.iter().map(|s| Newtons::new(s.state.load)).collect()
    }

    /// The ground's force on each station along and across the track over the last step.
    #[must_use]
    pub fn forces(&self) -> Vec<[Newtons; 2]> {
        self.stations.iter().map(|s| s.state.force.map(Newtons::new)).collect()
    }

    /// The belt's speed over the frame over the last step, forward positive: the sprocket's turn over its pitch radius.
    #[must_use]
    pub const fn belt_speed(&self) -> kn_units::MetersPerSecond {
        kn_units::MetersPerSecond::new(self.speed)
    }
}
