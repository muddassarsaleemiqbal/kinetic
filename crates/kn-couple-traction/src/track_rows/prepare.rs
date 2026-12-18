//! Setting a track's rows for the coming step from its ground and its last state.

use core::f64::consts::PI;

use kn_math::DVec3;
use kn_physics::{ExternalKind, RowSide, World};
use kn_track::running::bekker_internal;
use kn_units::{MetersPerSecond, Newtons};

use kn_terrain_contact::SurfaceClass;
use kn_terrain_soil::Elastic;

use super::crawler::{IDLE_NORMAL, IDLE_SERIES, Station, Track};
use super::soil::{Shear, sheared};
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
        let r = self.gear.radius.value();
        let h = world.settings().step.value();
        let carried = self.stations.iter().map(|s| s.state.load).sum::<f64>();
        let resist = bekker_internal(Newtons::new(carried), MetersPerSecond::new(self.speed)).value() * r;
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
        let g = footing.road;
        let area = self.cell * self.plate.width.value();
        let friction = self.plate.rigid_friction.max(0.0);
        let [normal_k, tangent_k] = punch(&g, area);
        // On the terrain's soil the waves go into the soil, at its own elasticity, where it is cited.
        let [normal_c, tangent_c] = match footing.soil {
            Some(y) => {
                y.elastic.map_or([0.0; 2], |e| radiation(&RoadPoint { young: e.young, poisson: e.poisson, ..g }, area))
            }
            None => radiation(&g, area),
        };
        let at = |force: DVec3, moment: DVec3| RowSide::Body { body: self.gear.frame, force, point, moment };
        let gap = (point - g.point).dot(n);
        // On the terrain's soil the shoes press it elastically, at its own elasticity, until it yields; where its
        // elasticity is not cited they stand rigid until it yields (`super::ground`). Elsewhere they press the surface
        // elastically.
        let pressed = |stiffness: f64, most: f64| ExternalKind::Compliant {
            stiffness,
            damping: normal_c,
            position: gap,
            least: 0.0,
            most,
        };
        let normal = match footing.soil {
            None => pressed(normal_k, f64::INFINITY),
            Some(y) => match y.elastic {
                Some(e) => pressed(soil_punch(&g, e, area), y.cap.max(0.0)),
                None => ExternalKind::Crush { gap, cap: y.cap.max(0.0), stroke: y.stroke.max(0.0) },
            },
        };
        // On soil the shoes shear it (`soil`); on a rigid surface they hold by its elasticity up to the shoes'
        // Coulomb coefficient on the reference surface, scaled as a tyre's by the surface's grip.
        let sunk = footing.soil.map_or_else(|| (-gap).max(0.0), |y| y.sunk.max(0.0));
        // A station clear of its ground touches nothing to shear: the soil's cohesion grips only the face it touches
        // (Mohr–Coulomb over the contact area, Janosi & Hanamoto 1961). Held at its cohesion with no load on it, a
        // station hanging over its ground slid at its cap and crept its whole frame down a slope with it.
        let shear = if gap > 0.0 {
            [IDLE_SHEAR; 2]
        } else {
            g.soil.filter(|s| s.class != SurfaceClass::Rigid).map_or_else(
                || {
                    let cap = friction * g.grip.max(0.0) * station.state.load;
                    [Shear { stiffness: tangent_k, tread: 0.0, cap }; 2]
                },
                |s| {
                    let edge = self.plate.grouser.value() + sunk;
                    sheared(&self.plate, self.cell, &s, &station.state, (station.state.load, edge))
                },
            )
        };
        let series = |i: usize| {
            let Shear { stiffness, tread, cap } = shear.get(i).copied().unwrap_or(IDLE_SHEAR);
            // The shoes' shear spring is the soil's, so the waves its motion sends into the ground damp it.
            ExternalKind::Series {
                stiffness,
                damping: tangent_c,
                deflection: station.state.bend.get(i).copied().unwrap_or(0.0),
                tread,
                drift: 0.0,
                cap,
            }
        };
        let [r_normal, r_along, r_across] = station.rows;
        world.set_external_row_sides(r_normal, &[at(n, DVec3::ZERO)])
            && world.set_external_row_sides(r_along, &[at(forward, -spin), belt])
            && world.set_external_row_sides(r_across, &[at(across, DVec3::ZERO)])
            && world.set_external_row(r_normal, normal)
            && world.set_external_row(r_along, series(0))
            && world.set_external_row(r_across, series(1))
    }
}

impl Track {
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
