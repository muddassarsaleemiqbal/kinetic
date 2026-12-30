//! Each scene built at a scale.

use kn_math::DVec3;

use super::cab::Cab;
use super::deck::{Deck, Motion, Rider};
use kn_physics::{BodyDesc, Material, Pose, Shape};

use super::lane::{HALF_WIDTH, Lane, LaneKind};
use super::site::{Observer, PLAYED};
use super::town;
use super::tram::Tram;
use super::{PersonKind, Site, SiteError, Walker};

/// P1's and P5's lanes, ten to a block: level twice, carrying a crate twice, mud, snow, a 5° and a 10° ramp, and stairs
/// twice.
const SITE_LANES: [LaneKind; 10] = [
    LaneKind::Level,
    LaneKind::Carrying,
    LaneKind::Mud,
    LaneKind::Ramp(5.0),
    LaneKind::Stairs,
    LaneKind::Level,
    LaneKind::Carrying,
    LaneKind::Snow,
    LaneKind::Ramp(10.0),
    LaneKind::Stairs,
];

/// The decks' and cabs' pitch across, m: a 6 m deck and a gap.
const DECK_PITCH: f64 = 8.0;

/// How far off the crowd's middle its tram's street runs, m: across the site's outer walkways and the town's rings.
const STREET: f64 = 25.0;

/// The lanes' pitch across, m.
const PITCH: f64 = 2.0 * HALF_WIDTH + 0.4;

impl PersonKind {
    /// The scene at `scale` (1, 2, 4 or 8 times ×1's people).
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub fn build(self, scale: u32) -> Result<Site, SiteError> {
        let k = scale.max(1);
        let mut site = Site::new();
        match self.whole() {
            Self::Site | Self::SitePlayed => walkers(&mut site, &SITE_LANES, 100 * k, 0.0)?,
            Self::Platforms | Self::PlatformsPlayed => {
                riders(&mut site, k, 0.0, Motion::Truck)?;
                site.storm();
            }
            Self::Cabs => cabs(&mut site, 50 * k, 0.0)?,
            Self::Crowd => {
                let floor = BodyDesc::fixed(
                    Shape::cuboid(DVec3::new(1_200.0, 1.0, 1_200.0)),
                    Material { friction: 0.7, ..Material::CONCRETE },
                    Pose::at(DVec3::NEG_Y * 0.5),
                );
                site.world_mut().add_body(&floor).map_err(|_| SiteError)?;
                let swing = Observer::Swinging { amplitude: 150.0, period: 200.0 };
                site.set_crowd(town::crowd(DVec3::ZERO, k, 100, town::ACTIVE), swing);
                let tram = Tram::new(site.world_mut(), STREET)?;
                site.add_tram(tram);
            }
            Self::Everything | Self::EverythingPlayed => {
                // The crowd's town 1 km off the site, its levels reckoned from the town's centre.
                let town = DVec3::new(0.0, 0.0, -1_000.0);
                site.set_crowd(town::crowd(town, k, 0, town::DISTANT), Observer::At(town));
                walkers(&mut site, &SITE_LANES, 50 * k, 0.0)?;
                waders(&mut site, 10 * k, -200.0)?;
                riders(&mut site, k, 400.0, Motion::TruckCalm)?;
                site.storm();
                cabs(&mut site, 20 * k, 600.0)?;
            }
        }
        if self != self.whole() {
            // From the middle of the workers, a little way up their lanes, or of the decks.
            let middle = match self {
                Self::PlatformsPlayed => 10.0 * DECK_PITCH * f64::from(k),
                Self::SitePlayed => 50.0 * PITCH * f64::from(k),
                _ => 25.0 * PITCH * f64::from(k),
            };
            site.see_by(PLAYED, Observer::At(DVec3::new(5.0, 0.0, middle)));
        }
        Ok(site)
    }
}

/// `n` workers on `lanes` in turn from `z0` across, each lane built, their starts staggered a tenth of a second
/// apart.
fn walkers(site: &mut Site, lanes: &[LaneKind], n: u32, z0: f64) -> Result<(), SiteError> {
    let count = u32::try_from(lanes.len()).unwrap_or(1).max(1);
    for i in 0..n {
        let kind = lanes.get(usize::try_from(i % count).unwrap_or(0)).copied().unwrap_or(LaneKind::Level);
        let lane = Lane { kind, start: 0.0, z: z0 + PITCH * f64::from(i), floor: 0.0 };
        lane.build(site.world_mut()).map_err(|_| SiteError)?;
        let g = group(site);
        let walker = Walker::new(site.world_mut(), lane, g, 24 * (i % 10))?;
        site.add_walker(walker);
    }
    Ok(())
}

/// `n` waders in a river 0.6 m deep flowing at 0.5 m/s against them, from `z0` across: every other one wades up it, the
/// rest stand in it (PER-07 (b)'s stance).
fn waders(site: &mut Site, n: u32, z0: f64) -> Result<(), SiteError> {
    for i in 0..n {
        let (kind, wait) = if i % 2 == 0 { (LaneKind::River, 24 * (i % 10)) } else { (LaneKind::Ford, u32::MAX / 2) };
        let lane = Lane { kind, start: 0.0, z: z0 + PITCH * f64::from(i), floor: 0.0 };
        lane.build(site.world_mut()).map_err(|_| SiteError)?;
        let g = group(site);
        let walker = Walker::new(site.world_mut(), lane, g, wait)?;
        site.add_walker(walker);
    }
    Ok(())
}

/// A collision group of its own for the next person.
fn group(site: &Site) -> u32 {
    1 + u32::try_from(site.world().bodies().count()).unwrap_or(0)
}

/// P2's riders at scale `k`, from `z0` across: 8 on truck beds driven by `truck` (those facing along hold a rail; half
/// side-on with the feet 0.30 m apart, or on the beds driven at ±3 m/s² facing back), 6 on crane walkways swaying across
/// them (at a rail, half facing back), 3 on heaving boat decks and 3 on pitching ones; each on a deck of their own.
fn riders(site: &mut Site, k: u32, z0: f64, truck: Motion) -> Result<(), SiteError> {
    let mut row = 0_u32;
    for _ in 0..k {
        for (motion, count) in [(truck, 8_u32), (Motion::Sway, 6), (Motion::Heave, 3), (Motion::Pitch, 3)] {
            for i in 0..count {
                let centre = DVec3::new(0.0, 0.0, z0 + DECK_PITCH * f64::from(row));
                row += 1;
                let deck = Deck::new(site.world_mut(), centre, 1.0, motion)?;
                site.add_deck(deck);
                // On the hard-driven beds the other half face back: side-on nobody stands 3 m/s² (§636).
                // On the walkways all hold the rail, into the wind or with it at their backs: nobody stands free in gusts of 20 m/s (§1198).
                let back = i % 2 == 1 && matches!(motion, Motion::Truck | Motion::Sway);
                let side_on = i % 2 == 1 && !back;
                let facing = if back {
                    DVec3::NEG_X
                } else if side_on {
                    DVec3::Z
                } else {
                    DVec3::X
                };
                let wide = side_on && motion == truck;
                let g = group(site);
                let rider = Rider::new(site.world_mut(), deck, DVec3::ZERO, facing, wide, g)?;
                site.add_rider(rider);
            }
        }
    }
    Ok(())
}

/// `n` cabs from `z0` across, each with its seated operator.
fn cabs(site: &mut Site, n: u32, z0: f64) -> Result<(), SiteError> {
    for i in 0..n {
        let centre = DVec3::new(0.0, 0.0, z0 + DECK_PITCH * f64::from(i));
        let g = group(site);
        let cab = Cab::new(site.world_mut(), centre, g)?;
        site.add_cab(cab);
    }
    Ok(())
}
