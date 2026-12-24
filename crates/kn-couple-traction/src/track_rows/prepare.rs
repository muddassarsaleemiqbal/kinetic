//! Setting a track's rows for the coming step from its ground and its last state.

use core::f64::consts::PI;

use kn_math::DVec3;
use kn_physics::{ExternalKind, RowSide, World};
use kn_track::running::bekker_internal;
use kn_track::shoe::Plate;
use kn_units::{MetersPerSecond, Newtons};

use kn_terrain_contact::SurfaceClass;
use kn_terrain_soil::Elastic;

use super::crawler::{IDLE_NORMAL, IDLE_SERIES, State, Station, Track};
use super::soil::{Shear, sheared};
use crate::decks::Sides;
use crate::{Road, RoadPoint};

/// A series row's terms that carry nothing.
const IDLE_SHEAR: Shear = Shear { stiffness: 0.0, tread: 0.0, cap: 0.0 };

/// A station footprint's stiffness on the ground's elastic half-space, normal and tangential, N/m: a rigid flat punch
/// of radius `a`, the circle of the footprint's `area`. Normal `2 a E / (1 − ν²)` (Johnson, *Contact Mechanics*, 1985,
/// §3.8); tangential with no slip `8 a G / (2 − ν)`, `G = E / (2 (1 + ν))` (Mindlin 1949; Johnson 1985, §7.2).
pub(super) fn punch(road: &RoadPoint, area: f64) -> [f64; 2] {
    let (young, nu) = (road.young.value(), road.poisson);
    let a = libm::sqrt(area.max(0.0) / PI);
    let shear = young / (2.0 * (1.0 + nu));
    [2.0 * a * young / (1.0 - nu * nu), 8.0 * a * shear / (2.0 - nu)]
}

/// A station footprint's normal stiffness on soil of elasticity `e`, N/m: [`punch`]'s, at the soil's modulus.
pub(super) fn soil_punch(road: &RoadPoint, e: Elastic, area: f64) -> f64 {
    punch(&RoadPoint { young: e.young, poisson: e.poisson, ..*road }, area)[0]
}

/// A flat punch of `area`'s normal stiffness on soil of elasticity `e`, N/m ([`punch`]).
pub(super) fn flat_punch(e: Elastic, area: f64) -> f64 {
    let nu = e.poisson;
    2.0 * libm::sqrt(area.max(0.0) / PI) * e.young.value() / (1.0 - nu * nu)
}

/// Standard gravity (CGPM 1901), to read a soil's density from its unit weight.
const GRAVITY: f64 = 9.806_65;

/// A station footprint's radiation damping into soil, normal and tangential, N s/m: the waves a rigid circular footing
/// of radius `a` sends into the elastic half-space under it. Along its normal Lysmer's analog
/// `c = 3.4 a² √(G ρ) / (1 − ν)` (Lysmer & Richart, *J. Soil Mech. Found. Div.* 92, 1966), whose spring
/// `4 G a / (1 − ν)` is [`punch`]'s normal; sliding, Hall's analog `c = 18.4 (1 − ν) a² √(G ρ) / (7 − 8 ν)` (Hall 1967;
/// both in Richart, Hall & Woods, *Vibrations of Soils and Foundations*, 1970). Nil off soil, whose density the
/// road does not give.
fn radiation(road: &RoadPoint, area: f64) -> [f64; 2] {
    let Some(soil) = road.soil else { return [0.0; 2] };
    let (young, nu) = (road.young.value(), road.poisson);
    let density = soil.unit_weight.value() / GRAVITY;
    let shear = young / (2.0 * (1.0 + nu));
    let wave = (area.max(0.0) / PI) * libm::sqrt((shear * density).max(0.0));
    [3.4 * wave / (1.0 - nu), 18.4 * (1.0 - nu) * wave / (7.0 - 8.0 * nu)]
        .map(|c| if c.is_finite() { c.max(0.0) } else { 0.0 })
}

/// What a station stands on for the coming step: the road under it and, on the terrain's soil, the soil's plastic
/// support.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Footing {
    pub road: RoadPoint,
    pub soil: Option<Yield>,
}

/// The soil's support under a station on the terrain's ground (`super::ground`): elastic, where the soil's elastic
/// constants are cited, or rigid, until it yields at `cap` newtons, with `stroke` metres of soil left over the bedrock,
/// the station's edge `sunk` metres under the virgin ground. The same constants damp the waves its shoes' shear sends
/// into the soil.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Yield {
    pub cap: f64,
    pub stroke: f64,
    pub sunk: f64,
    pub elastic: Option<Elastic>,
}

/// The waves' damping at a footprint of `area` on `footing`, normal and tangential ([`radiation`]): on the terrain's
/// soil they go into the soil, at its own elasticity, where it is cited.
fn waves(footing: &Footing, area: f64) -> [f64; 2] {
    let g = footing.road;
    match footing.soil {
        Some(y) => {
            y.elastic.map_or([0.0; 2], |e| radiation(&RoadPoint { young: e.young, poisson: e.poisson, ..g }, area))
        }
        None => radiation(&g, area),
    }
}

/// The normal row of shoes of `area` standing `gap` over their `footing`, or of a `share` of them. On the terrain's
/// soil the shoes press it elastically, at its own elasticity, until it yields; where its elasticity is not cited they
/// stand rigid until it yields (`super::ground`). Elsewhere they press the surface elastically.
pub(super) fn normal_law(footing: &Footing, area: f64, gap: f64, share: f64) -> ExternalKind {
    let g = footing.road;
    let damping = waves(footing, area)[0] * share;
    let pressed = |stiffness: f64, most: f64| ExternalKind::Compliant {
        stiffness: stiffness * share,
        damping,
        position: gap,
        least: 0.0,
        most,
    };
    match footing.soil {
        None => pressed(punch(&g, area)[0], f64::INFINITY),
        Some(y) => match y.elastic {
            Some(e) => pressed(soil_punch(&g, e, area), y.cap.max(0.0) * share),
            None => ExternalKind::Crush { gap, cap: y.cap.max(0.0) * share, stroke: y.stroke.max(0.0) },
        },
    }
}

/// The along and across rows of shoes of `plate` over `cell` metres, their state `state`, standing `gap` over their
/// `footing`. On soil the shoes shear it (`soil`); on a rigid surface they hold by its elasticity up to the shoes'
/// Coulomb coefficient on the reference surface, scaled as a tyre's by the surface's grip.
///
/// Shoes clear of their ground touch nothing to shear: the soil's cohesion grips only the face it touches
/// (Mohr–Coulomb over the contact area, Janosi & Hanamoto 1961). Held at its cohesion with no load on it, a station
/// hanging over its ground slid at its cap and crept its whole frame down a slope with it. Shoes that dig stand clear of the floor they
/// have just thrown out from under them, by as much as they come down on it in the step: those that bore a load are on their ground.
pub(super) fn shear_laws(plate: &Plate, cell: f64, state: &State, footing: &Footing, gap: f64) -> [ExternalKind; 2] {
    let g = footing.road;
    let area = cell * plate.width.value();
    // The shoes' shear spring is the soil's, so the waves its motion sends into the ground damp it.
    let damping = waves(footing, area)[1];
    let sunk = footing.soil.map_or_else(|| (-gap).max(0.0), |y| y.sunk.max(0.0));
    let shear = if gap > 0.0 && state.load <= 0.0 {
        [IDLE_SHEAR; 2]
    } else {
        g.soil.filter(|s| s.class != SurfaceClass::Rigid).map_or_else(
            || {
                let cap = plate.rigid_friction.max(0.0) * g.grip.max(0.0) * state.load;
                [Shear { stiffness: punch(&g, area)[1], tread: 0.0, cap }; 2]
            },
            |s| sheared(plate, cell, &s, state, (state.load, plate.grouser.value() + sunk)),
        )
    };
    let [along, across] = shear;
    let series = |Shear { stiffness, tread, cap }: Shear, deflection: f64| ExternalKind::Series {
        stiffness,
        damping,
        deflection,
        tread,
        drift: 0.0,
        cap,
    };
    [series(along, state.bend[0]), series(across, state.bend[1])]
}

impl Track {
    /// Sets the rows for the coming step from `road` under each station: a station with no ground under it idle.
    /// False where the frame or sprocket is gone or the world refused a row.
    pub fn prepare(&mut self, world: &mut World, road: &impl Road) -> bool {
        let Some(frame) = world.pose(self.gear.frame) else { return false };
        let grounds: Vec<Option<Footing>> = self
            .stations
            .iter()
            .map(|s| road.under(frame.transform_point(s.local)).map(|road| Footing { road, soil: None }))
            .collect();
        self.prepare_on(world, &grounds)
    }

    /// Sets the rows for the coming step from each station's footing, `grounds` in the stations' order.
    pub(super) fn prepare_on(&mut self, world: &mut World, grounds: &[Option<Footing>]) -> bool {
        let Some(frame) = world.pose(self.gear.frame) else { return false };
        let Some(sprocket) = world.pose(self.gear.sprocket) else { return false };
        let decks = grounds.iter().map(|g| g.and_then(|f| f.road.on));
        if !self.stand_on(world, decks) {
            return false;
        }
        let r = self.gear.radius.value();
        let h = world.settings().step.value();
        let carried = self.stations.iter().map(|s| s.state.load).sum::<f64>();
        let sound = bekker_internal(Newtons::new(carried), MetersPerSecond::new(self.speed)).value();
        let resist = (sound + self.drag) * r;
        let held = ExternalKind::Bounded { cap: self.brake + resist, slope: 0.0, rate: 0.0 };
        let mut ok = world.set_external_row(self.hub, held);
        self.renew(h);
        let heading = frame.rotation * self.gear.heading;
        let axle = sprocket.rotation * self.gear.axle;
        for k in 0..self.stations.len() {
            let Some(station) = self.stations.get(k).copied() else { continue };
            let point = frame.transform_point(station.local);
            let ground = grounds.get(k).copied().flatten().and_then(|f| {
                let n = f.road.normal.try_normalize()?;
                let forward = (heading - n * n.dot(heading)).try_normalize()?;
                Some((f, [n, forward, forward.cross(n)]))
            });
            let Some((footing, frame_at)) = ground else {
                ok &= idle(world, &station);
                continue;
            };
            // The along row's spin term turns the sprocket so its belt runs rearward under a forward roll.
            self.turn = if axle.dot(frame_at[2]) >= 0.0 { 1.0 } else { -1.0 };
            let spin = axle * (self.turn * r);
            let belt =
                RowSide::Body { body: self.gear.sprocket, force: DVec3::ZERO, point: sprocket.position, moment: spin };
            ok &= self.stand(world, &station, (point, frame_at), &footing, (belt, spin));
        }
        ok
    }

    /// Sets one station's rows on its footing: at `point`, the ground's normal, the track's forward and its across
    /// `frame_at`, the belt's side of the along row `belt` with its spin term.
    fn stand(
        &self,
        world: &mut World,
        station: &Station,
        (point, [n, forward, across]): (DVec3, [DVec3; 3]),
        footing: &Footing,
        (belt, spin): (RowSide, DVec3),
    ) -> bool {
        // On a deck each row gives back what it gives the track, at the shoe (`crate::decks`).
        let at = |force: DVec3, moment: DVec3, second: Option<RowSide>| {
            let own = RowSide::Body { body: self.gear.frame, force, point, moment };
            Sides::new((own, second), station.on, (force, point, DVec3::ZERO))
        };
        let gap = (point - footing.road.point).dot(n);
        let area = self.cell * self.plate.width.value();
        let [along, sideways] = shear_laws(&self.plate, self.cell, &station.state, footing, gap);
        let along = self.driven(along, station.state.force[0]);
        let [r_normal, r_along, r_across] = station.rows;
        world.set_external_row_sides(r_normal, at(n, DVec3::ZERO, None).all())
            && world.set_external_row_sides(r_along, at(forward, -spin, Some(belt)).all())
            && world.set_external_row_sides(r_across, at(across, DVec3::ZERO, None).all())
            && world.set_external_row(r_normal, normal_law(footing, area, gap, 1.0))
            && world.set_external_row(r_along, along)
            && world.set_external_row(r_across, sideways)
    }
}

impl Track {
    /// A station's along row, held so that the stations together push no harder than what drives the track passes to it
    /// ([`Track::passes`]): to its push of the last step, `force`, and an even share of what that left over, or was too much. What the
    /// shoes just laid down do not take up yet goes so to those further back.
    fn driven(&self, along: ExternalKind, force: f64) -> ExternalKind {
        let Some(passes) = self.passes() else { return along };
        let count = f64::from(u32::try_from(self.stations.len()).unwrap_or(u32::MAX)).max(1.0);
        let most = (force.abs() + (passes - self.push().abs()) / count).max(0.0);
        match along {
            ExternalKind::Series { stiffness, damping, deflection, tread, drift, cap } => {
                ExternalKind::Series { stiffness, damping, deflection, tread, drift, cap: cap.min(most) }
            }
            other => other,
        }
    }

    /// Brings fresh shoes under the stations as the belt runs over a step `h`: each shoe touches down unsheared at the
    /// front of the run (rear, running backward) and carries its shear and sheared travel rearward with the belt
    /// (`kn_track::shoe::Belt`; Janosi & Hanamoto 1961, the shear `j = i x` grown along the run). A station's shoes are
    /// its cell's, so in a step the belt runs `s` a share `s / l` of them comes from the cell ahead, upwind.
    fn renew(&mut self, h: f64) {
        let share = (self.speed.abs() * h / self.cell).clamp(0.0, 1.0);
        if share.is_nan() || share <= 0.0 {
            return;
        }
        let mut order = self.order.clone();
        if self.speed < 0.0 {
            order.reverse();
        }
        // From the run's tail to its head, so each cell takes its upwind neighbour's shear from before the step.
        for at in (0..order.len()).rev() {
            let ahead = at.checked_sub(1).and_then(|a| order.get(a)).and_then(|&k| self.stations.get(k));
            // On links the soil is let go between two rollers and sheared afresh under the next.
            let ahead = ahead.filter(|_| self.links.is_none());
            let fresh = ahead.map_or(([0.0; 2], 0.0), |s| (s.state.bend, s.state.travel));
            if let Some(station) = order.get(at).and_then(|&k| self.stations.get_mut(k)) {
                let state = &mut station.state;
                let bend = state.bend;
                state.bend = [bend[0] + (fresh.0[0] - bend[0]) * share, bend[1] + (fresh.0[1] - bend[1]) * share];
                state.travel += (fresh.1 - state.travel) * share;
            }
        }
    }
}

/// A station with nothing under it: no force, and its shoes forget their shear.
fn idle(world: &mut World, station: &Station) -> bool {
    let [r_normal, r_along, r_across] = station.rows;
    world.set_external_row(r_normal, IDLE_NORMAL)
        && world.set_external_row(r_along, IDLE_SERIES)
        && world.set_external_row(r_across, IDLE_SERIES)
}
