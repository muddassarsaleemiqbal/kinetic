//! A 20 t crawler excavator worked as a real one is (plan 1.19): the 4.5 L diesel on its governor turns a load-sensing
//! pump; its operator's levers open the bank's sections; the oil pushes the boom's, the stick's and the bucket's rams
//! and turns the house's and the tracks' motors. Nothing else moves it: T1's excavator, whose bucket plan 1.10 held on
//! ideal drives until this machine existed, digs the same trench with it ([`scene`]).
//!
//! - `geometry`: the arm's pins, its rams' lengths and levers, and the joint angles that reach a point.
//! - `build`: its bodies and joints, the rams and the bucket's four-bar linkage closing their loops.
//! - `oil`: its pump, its bank and its rams and motors.
//! - `operator`: the hand on its levers.
//! - `machine`: all of it together, as the trench's carrier.
//! - `look`: what a drawing shows of it.
//! - `breaker`: it with a hydraulic breaker in its bucket's place, breaking stones ([`pecker`]).
//! - `grapple`: it with a sorting grapple there, laying stones in a row ([`grabber`]); `hung`: what the two share.

mod breaker;
mod build;
pub(super) mod geometry;
mod grapple;
mod hung;
mod look;
mod machine;
mod oil;
mod operator;
mod pins;
#[cfg(test)]
mod tests;

pub use build::{Bodies, Frame};
pub use machine::{Hands, Reading};

pub use super::oil_tank::Site as Left;

use breaker::Pecker;
use grapple::Grabber;
pub(crate) use machine::{Gauge, digger};
use std::sync::PoisonError;

use kn_math::DVec3;
use kn_physics::{Settings, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_world::MacroMap;

use crate::terrain::trench::{ground, pit};
use crate::terrain::{Machine, Site};

/// Trenches apart at scale `k`, m: T1's.
const SPACING: f64 = 12.0;

/// T1 dug by real excavators.
pub struct Scene {
    /// The site: the world, the terrain and the diggers.
    pub site: Site,
    /// The diggers' cabs.
    pub cabs: Cabs,
}

/// The diggers' cabs: what their instruments show, and their levers.
#[derive(Clone, Default)]
pub struct Cabs {
    gauges: Vec<Gauge>,
    frames: Vec<Frame>,
}

impl Scene {
    /// `k` diggers, each in its own trench, 12 m apart; `None` where one cannot be built.
    #[must_use]
    pub fn new(k: u32) -> Option<Self> {
        let mut world = World::new(Settings::default());
        let lines: Vec<f64> = (0..k.max(1)).map(|j| SPACING * f64::from(j)).collect();
        let map = ground();
        let mut terrain = Terrain::new(map.clone());
        pit(&mut terrain, &lines);
        let (mut machines, mut gauges, mut frames) = (Vec::<Box<dyn Machine>>::new(), Vec::new(), Vec::new());
        for (id, line) in (1u32..).zip(&lines) {
            let (dig, gauge, frame) = digger(&mut world, &map, (id, *line))?;
            machines.push(Box::new(dig));
            gauges.push(gauge);
            frames.push(frame);
        }
        let site = Site::new(world, terrain, Weather::default(), machines);
        Some(Self { site, cabs: Cabs { gauges, frames } })
    }
}

/// A digger with a breaker, numbered `id`, standing where T1's stands on its trench along `line` of `map`; and its cab.
pub(crate) fn pecker(world: &mut World, map: &MacroMap, at: (u32, f64)) -> Option<(Box<dyn Machine>, Cabs)> {
    let (pecker, gauge, frame) = Pecker::new(world, map, at)?;
    Some((Box::new(pecker), Cabs { gauges: vec![gauge], frames: vec![frame] }))
}

/// A digger with a grapple, as [`pecker`]; it lays what stones it finds in a row along x from `row`.
pub(crate) fn grabber(
    world: &mut World,
    map: &MacroMap,
    at: (u32, f64),
    row: DVec3,
) -> Option<(Box<dyn Machine>, Cabs)> {
    let (grabber, gauge, frame) = Grabber::new(world, map, at, row)?;
    Some((Box::new(grabber), Cabs { gauges: vec![gauge], frames: vec![frame] }))
}

impl Cabs {
    /// These and those of `more`, after them.
    pub(crate) fn with(mut self, more: Self) -> Self {
        self.gauges.extend(more.gauges);
        self.frames.extend(more.frames);
        self
    }

    /// Each digger's instruments after the last step.
    #[must_use]
    pub fn readings(&self) -> Vec<Reading> {
        self.gauges.iter().map(|g| g.lock().unwrap_or_else(PoisonError::into_inner).reading.clone()).collect()
    }

    /// Digger `k`'s levers put in a person's `hands`, or given back to its operator with `None`.
    pub fn take(&self, k: usize, hands: Option<Hands>) {
        if let Some(g) = self.gauges.get(k) {
            g.lock().unwrap_or_else(PoisonError::into_inner).hands = hands;
        }
    }

    /// Leaves digger `k` at `site` over a weekend: its oil is as cold or as warm as that makes it, and its engine has been started again and warmed.
    pub fn leave(&self, k: usize, site: Left) {
        if let Some(g) = self.gauges.get(k) {
            g.lock().unwrap_or_else(PoisonError::into_inner).left = Some(site);
        }
    }

    /// Works digger `k` a season of 2,500 h with sand on its centre joint, the one its tracks' oil goes down through, and no grease in its arm's pins.
    pub fn season(&self, k: usize) {
        if let Some(g) = self.gauges.get(k) {
            g.lock().unwrap_or_else(PoisonError::into_inner).season = true;
        }
    }

    /// Works digger `k`'s slewing ring `turns` turns of a loaded house, to set a used machine up.
    pub fn wear_ring(&self, k: usize, turns: f64) {
        if let Some(g) = self.gauges.get(k) {
            g.lock().unwrap_or_else(PoisonError::into_inner).worn = turns;
        }
    }

    /// Whether a person has digger `k`'s levers.
    #[must_use]
    pub fn taken(&self, k: usize) -> bool {
        self.gauges.get(k).is_some_and(|g| g.lock().unwrap_or_else(PoisonError::into_inner).hands.is_some())
    }

    /// Each digger's bodies and joints.
    #[must_use]
    pub fn frames(&self) -> &[Frame] {
        &self.frames
    }
}

/// [`Scene`]'s site at scale `k`; the bare ground if the world refused a digger.
#[must_use]
pub fn scene(k: u32) -> Site {
    Scene::new(k).map_or_else(
        || Site::new(World::new(Settings::default()), Terrain::new(ground()), Weather::default(), Vec::new()),
        |s| s.site,
    )
}
