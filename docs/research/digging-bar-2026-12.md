# The digging bar: what players now expect (December 2026)

**Clean room.** This note uses only public descriptions: a store page, user reviews and press coverage of a recently released earthmoving game. It records behaviours players praise, as feel targets for Kinetic's terrain phase. It copies nothing: no code, data, assets, formulas or names. Every model we build comes from textbooks and papers, as `prevalidate-terrain-digging.md` already does.

## What players praise, as behaviour targets for Kinetic (each must come from real physics)

1. **Dirt is moved, never deleted.** Soil piles ahead of a blade, spills past its edges and travels with the push.
   - Ours: the dozer's carried pile as real terrain cells (correction 11 in the pre-validation), plus exact mass conservation.
2. **The ground answers the machine.**
   - Soft ground ruts under truck traffic and sags under heavy machines.
   - A loaded truck can tip over near an edge.
   - Ours: the elastoplastic soil contact row (correction 7), and bearing-capacity and edge failure (`terrain.md` has bearing capacity; verify edge collapse under a wheel near a cut face).
3. **Layers and materials.** Sand behaves differently from clay; there are rock layers, dipping seams, and set density and moisture.
   - Ours: up to 8 layers over bedrock, a per-cell fill layer (correction 4), and moisture-dependent strength.
4. **Moisture and water.**
   - Moisture changes grip and how dirt moves.
   - Water flows, and rain makes creeks and puddles that follow the ground you dug.
   - Rivers reroute when you dam or cut them.
5. **Rocks and trees** interact with dirt and machines: drill a rock to hook it, blast rock, crush trees and brush.
6. **Persistence:** the whole site is one simulation, and everything stays.
7. **A real production chain:** tow stuck trucks with a chain, blast, crush to gravel, spread, compact, build a road.
8. **Machine guidance:** survey pegs, design levels, grade-following and automatic blade control. Real operators said it matched their own machines.
9. **The physics is fun in itself.**

## What players criticise (our chance to do better)

- **Shallow economy and progression,** and repetition. Ours: the career design: contracts, economy, workshop.
- **Large maps crash.** Ours: streaming that is deterministic and bounded (pre-validation correction 13).
- **High hardware needs.** Its stated minimum on Mac is an M2 Pro. Ours must hold 60 fps on the M4 with far more simulated: hydraulics, engines and electrics.
- **Wishlist:**
  - bigger production machines;
  - graders and water carts;
  - production tracking in bank cubic metres and tonnes;
  - a hand shovel for tight spots;
  - importing design surfaces;
  - modding.

## Gaps in Kinetic's designs (checked against `docs/design/`, 2026-12-12)

| Behaviour | Status in our designs | Action |
|---|---|---|
| Rain and run-off **eroding dug ground at run time** (creeks following your cuts, rivers rerouting) | Erosion exists only in the world bake (`world.md` geomorph). `air-water-hydro.md` §2 owns surface water, but there is no run-time sediment transport. | **Add** run-time shallow-water run-off with sediment erosion and deposition on deformed patches (e.g. hydraulic erosion after Mei, Decaudin & Hu 2007; Exner sediment equation), budgeted and deterministic. |
| **Rocks embedded in soil** as bodies: dug out, hooked, drilled, blasted | Bedrock floor only, plus blasting in `damage-wear-structure.md`. No boulders in soil. | **Add** boulders as rigid bodies seeded in soil layers, which the bucket meets as hard contacts, can be lifted with chains, and drilled and blasted. |
| A **truck tipping at an edge** (edge failure under load) | Bearing capacity is in `terrain.md`. Edge or slope failure under a wheel is not verified. | **Add an acceptance test:** a loaded truck near a fresh cut face; the face fails by a slope-stability check (e.g. Bishop's method or Culmann's wedge), and the truck tips. |
| **Trees and brush crushed** by machines | Vegetation is in the world design. Crushing is not checked. | Check `world-buildings-vegetation.md`. Trees need real stems that break under load (wood strength) and root plates. |
| **Hand shovel** on foot | Missing. | Add to the person and tools design: a hand shovel using the same cut and fill model. |
| **Machine guidance** | `computers` and `career` mention surveying. In Kinetic it can be **player-built** (sensors plus computers plus hydraulics), a unique strength. | Make sure the parts exist: GNSS or laser receivers, tilt and angle sensors, and a design-surface data format for screens and computers. |
| **Production tracking in BCM and tonnes** | `career-contracts.md` has bank volume. | Keep, and show swell (bank against loose) and compaction honestly. |

## Sources (public)
- Steam store page: https://store.steampowered.com/app/5275590/Dirt_Town/
- Steam user reviews: https://steamcommunity.com/app/5275590/reviews/?browsefilter=toprated
- GameRant coverage: https://gamerant.com/steam-best-new-sandbox-games-dirt-town-dec/
- Univers Simu coverage: https://en.univers-simu.com/news/dirt-town-avis-steam-acces-anticipe-235257/
