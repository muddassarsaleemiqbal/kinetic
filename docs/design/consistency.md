# Consistency: one cross-check of every design

This file is the result of reading all 72 design documents against each other, against `docs/PLAN.md` (including the
owner's answers in §25) and `docs/decisions.md`, and against `crates/kn-guard/layers.txt`. Where two designs disagreed,
the conflict was fixed in place in the design files. This file records the result: one crate table, one seam table, the
shared budgets and their split, the phase scheme, every conflict and how it was resolved, what still needs measuring
when the code is written, and the decisions that belong to the owner.

**Rule of precedence.** The plan and the owner's decisions come first. After them comes this file, then each master
design, then its sub-files. When a design says something this file contradicts, this file governs until the design is
corrected.

---

## 1. Crates and layers

### 1.1 Names (one name per thing)

| Thing | The one name | Names it replaced |
| --- | --- | --- |
| Air and water group | `airwater` (group), `kn-couple-air-water` | `fluid` (clashed with `kn-net-fluid`), `kn-couple-fluid` |
| Pneumatics | `kn-net-fluid`, its gas domain | `kn-net-pneumatic` (never existed) |
| Machines | `kn-engine`, `kn-electric-machine`, `kn-drivetrain`, `kn-storage` | "`kn-machines`" (an umbrella that does not exist) |
| The person's camera | `kn-camera` (game 31, PLAN §19.2) | `kn-person-camera` |
| Real-world limits | `kn-limits` (foundation 1); `kn_physics::limits` re-exports it | person crates importing `kn_physics::limits` (they may not depend on physics) |
| The forge | `kn-forge` (tool 40), "the game's command line" | `kinetic-forge` |
| Rotor and surface icing | `kn-aero-surface`, `kn-aero-rotor` | `kn-aero` |
| Water | `kn-water-surface` (open water), terrain's `puddle_depth_mm`, weather's road film | `kn-water` (kept only as a diagram shorthand in `weather.md` §2) |
| Alignment primitives | `kn-align` (foundation 3), shared by `kn-world-road` and `kn-rail-network` | two copies |

### 1.2 Groups: the one set of `layers.txt` lines

Every master design now points here instead of carrying its own `couple`/`stress`/`game`/`app`/`tool` lines (15 masters
had 15 different versions of them).

```text
group foundation uses
group physics    uses foundation
group networks   uses foundation
group terrain    uses foundation
group traction   uses foundation terrain
group machines   uses foundation
group airwater   uses foundation
group damage     uses foundation physics            # kn-fatigue/kn-fault read kn-structure members
group weather    uses foundation
group person     uses foundation
group lod        uses foundation physics networks   # reduces the solvers' own state
group view       uses foundation                    # Bevy-free presentation logic (kn-ui-core, kn-flow-*)
group build      uses foundation view               # Readout from kn-ui-core in headless diagnostics
group world      uses foundation terrain traction build   # kn-family for building parts
group script     uses foundation
group computers  uses foundation script
group career     uses foundation
group sound      uses foundation
group couple     uses foundation physics networks terrain traction machines airwater damage weather person lod view build world script computers career
group stress     uses foundation physics networks terrain traction machines airwater damage weather person lod view build world script computers career couple
group game       uses foundation physics networks terrain traction machines airwater damage weather person lod view build world script computers career sound couple stress bevy
group app        uses foundation physics networks terrain traction machines airwater damage weather person lod view build world script computers career sound couple stress game bevy
group tool       uses foundation physics networks terrain traction machines airwater damage weather person lod view build world script computers career sound couple stress
```

Only `game` and `app` use Bevy. `tool` uses every Bevy-free group, so the forge, the CLIs and `kn-listen` run headless.

### 1.3 Ranks inside `couple`, `stress` and `tool`

| Rank | Crates | Why |
| --- | --- | --- |
| couple 20 | `kn-couple` | built; the generic port coupler |
| couple 21 | `kn-couple-terrain`, `-traction`, `-machines`, `-air-water`, `-damage`, `-weather`, `-person`, `-world`, `-computers` | one domain each; they never depend on each other (cross-domain values pass through `kn-couple-lod`'s schedule) |
| couple 22 | `kn-couple-lod` | the **one 240 Hz step driver**: it owns the schedule that each design had drawn for itself (machines §4, air-water §4, terrain §6, traction §5, person §4, computers §5) and runs the domain couples in that order |
| couple 24 | `kn-couple-flow`, `kn-couple-build`, `kn-world-validate` | observe or compile across domains |
| couple 25 | `kn-family-validate` | uses `kn-couple-build` |
| couple 26 | `kn-couple-career` | reads everything the world simulates |
| stress 27 | `kn-stress` | **moves from 21 to 27** when the first rank-21 couple lands, so it stays above every couple crate |
| tool 39 | `kn-listen` | used by `kn-play` (40) |
| tool 40 | `kn-play`, `kn-guard`, `kn-forge`, `kn-build-cli`, `kn-world-cli`, `kn-career-cli`, `kn-visual-check` | CLIs moved here from `app` (an `app` crate may not be used by a tool, and they need no Bevy) |

Labs sit above what they test: `kn-lab-body`, `kn-lab-parts` and `kn-lab-render` at game 33, `kn-lab-career` at 35, the
rest at 32. `kn-map-ui` (33) knows nothing of the career; `kn-career-ui` (34) adds job pins as a layer.

### 1.4 Dependencies that pointed upward (fixed)

| Was | Now |
| --- | --- |
| `PatchQuery`/`PatchCommit` carried `BodyId` (terrain may not name physics) | an opaque `ContactOwner` the coupler maps (`terrain.md` §6) |
| `PersonBody.links: [BodyId; 15]` | links indexed by number; handles live in `kn-couple-person`'s binding (`person-body-balance.md` §1.3) |
| `kn-structure` (physics 11) called `World::set_mass` and spawned bodies | it computes the split as data; `kn-physics::World` (14) applies it (`damage-wear-structure.md`) |
| `AtmoQuery.terrain_y` could be NaN, "look up Macro LOD" | always filled by the caller's coupler (`air-water-atmosphere.md`) |
| The rudder read `kn-hydro`'s slipstream (two rank-11 crates) | `kn-couple-air-water` passes it in (`air-water-hydro.md`) |
| Weather read `kn-atmo`, `ShelterBox` and terrain elevation | `kn-couple-weather` passes them in (`weather.md`, `weather-precip.md`, `weather-radiation.md`) |
| `kn-couple-traction` listed only `kn-net-core` | adds `kn-net-heat` (brake heat) and `kn-net-fluid` (brake pipe) |
| The person crates used `kn_physics::limits` | they use `kn-limits` |

### 1.5 The crate table

Every crate named by a design or already built, with its group and rank as corrected. "Lower ranks of *g*" means the
crates below it in its own group; the groups it may use are in §1.2.

| Crate | Group | Rank | Owner design | Depends on |
| --- | --- | --- | --- | --- |
| `kn-agent` | foundation | 0 | (built) | — |
| `kn-units` | foundation | 0 | (built) | — |
| `kn-limits` | foundation | 1 | [`builder.md`](builder.md) | kn-units |
| `kn-math` | foundation | 1 | (built) | kn-units |
| `kn-geom` | foundation | 2 | (built) | kn-math |
| `kn-screen-cmd` | foundation | 2 | [`computers.md`](computers.md) | kn-units |
| `kn-sparse` | foundation | 2 | (built) | kn-math |
| `kn-align` | foundation | 3 | [`world.md`](world.md) | kn-geom |
| `kn-mesh` | foundation | 3 | [`builder.md`](builder.md) | kn-geom |
| `kn-nodegen` | foundation | 3 | [`computers.md`](computers.md) | kn-math |
| `kn-screen-raster` | foundation | 3 | [`computers.md`](computers.md) | kn-screen-cmd, kn-geom |
| `kn-body` | physics | 10 | (built) | foundation |
| `kn-contact` | physics | 11 | (built) | kn-body |
| `kn-structure` | physics | 11 | (built); damage-wear-structure.md | kn-body |
| `kn-articulation` | physics | 12 | (built) | kn-body, kn-contact |
| `kn-constraint` | physics | 13 | (built); `ExternalRow` | kn-articulation |
| `kn-physics` | physics | 14 | (built); applies re-splits | all physics |
| `kn-bus` | networks | 10 | [`computers.md`](computers.md) | kn-net-core |
| `kn-net-core` | networks | 10 | (built); `NortonEquivalent` | foundation |
| `kn-net-protection` | networks | 10 | (built) | foundation |
| `kn-net-heat` | networks | 11 | (built) | kn-net-core |
| `kn-net-ac` | networks | 12 | (built) | kn-net-core, kn-net-heat |
| `kn-net-dc` | networks | 12 | (built) | kn-net-core, kn-net-heat |
| `kn-net-fluid` | networks | 12 | (built); hydraulic and gas domains | kn-net-core, kn-net-heat |
| `kn-net` | networks | 13 | (built) | all networks |
| `kn-terrain-soil` | terrain | 10 | [`terrain.md`](terrain.md) | lower ranks of terrain; foundation |
| `kn-terrain-contact` | terrain | 11 | [`terrain.md`](terrain.md) | lower ranks of terrain; foundation |
| `kn-terrain-tool` | terrain | 11 | [`terrain.md`](terrain.md) | lower ranks of terrain; foundation |
| `kn-terrain-world` | terrain | 12 | [`terrain.md`](terrain.md) | lower ranks of terrain; foundation |
| `kn-terrain` | terrain | 13 | [`terrain.md`](terrain.md) | lower ranks of terrain; foundation |
| `kn-rail-network` | traction | 10 | [`tyres-tracks-rail.md`](tyres-tracks-rail.md) | kn-align |
| `kn-rail` | traction | 12 | [`tyres-tracks-rail.md`](tyres-tracks-rail.md) | kn-rail-network |
| `kn-track` | traction | 12 | [`tyres-tracks-rail.md`](tyres-tracks-rail.md) | kn-terrain-contact |
| `kn-tyre` | traction | 12 | [`tyres-tracks-rail.md`](tyres-tracks-rail.md) | kn-terrain-contact |
| `kn-drivetrain` | machines | 12 | [`machines.md`](machines.md) | lower ranks of machines; foundation |
| `kn-electric-machine` | machines | 12 | [`machines.md`](machines.md) | lower ranks of machines; foundation |
| `kn-engine` | machines | 12 | [`machines.md`](machines.md) | lower ranks of machines; foundation |
| `kn-storage` | machines | 12 | [`machines.md`](machines.md) | lower ranks of machines; foundation |
| `kn-atmo` | airwater | 10 | [`air-water.md`](air-water.md) | lower ranks of airwater; foundation |
| `kn-water-surface` | airwater | 10 | [`air-water.md`](air-water.md) | lower ranks of airwater; foundation |
| `kn-aero-duct` | airwater | 11 | [`air-water.md`](air-water.md) | lower ranks of airwater; foundation |
| `kn-aero-rotor` | airwater | 11 | [`air-water.md`](air-water.md) | lower ranks of airwater; foundation |
| `kn-aero-surface` | airwater | 11 | [`air-water.md`](air-water.md) | lower ranks of airwater; foundation |
| `kn-flood` | airwater | 11 | [`air-water.md`](air-water.md) | lower ranks of airwater; foundation |
| `kn-hydro` | airwater | 11 | [`air-water.md`](air-water.md) | lower ranks of airwater; foundation |
| `kn-corrosion` | damage | 12 | [`damage-wear.md`](damage-wear.md) | lower ranks of damage; foundation, physics |
| `kn-fatigue` | damage | 12 | [`damage-wear.md`](damage-wear.md) | lower ranks of damage; foundation, physics |
| `kn-fire` | damage | 12 | [`damage-wear.md`](damage-wear.md) | lower ranks of damage; foundation, physics |
| `kn-impact` | damage | 12 | [`damage-wear.md`](damage-wear.md) | lower ranks of damage; foundation, physics |
| `kn-wear` | damage | 12 | [`damage-wear.md`](damage-wear.md) | lower ranks of damage; foundation, physics |
| `kn-fault` | damage | 13 | [`damage-wear.md`](damage-wear.md) | lower ranks of damage; foundation, physics |
| `kn-weather-synoptic` | weather | 10 | [`weather.md`](weather.md) | lower ranks of weather; foundation |
| `kn-weather-lightning` | weather | 11 | [`weather.md`](weather.md) | lower ranks of weather; foundation |
| `kn-weather-radiation` | weather | 11 | [`weather.md`](weather.md) | lower ranks of weather; foundation |
| `kn-weather-surface` | weather | 11 | [`weather.md`](weather.md) | kn-weather-synoptic (atmo values passed in) |
| `kn-weather` | weather | 12 | [`weather.md`](weather.md) | lower ranks of weather; foundation |
| `kn-person-body` | person | 10 | [`person.md`](person.md) | kn-limits |
| `kn-person-balance` | person | 11 | [`person.md`](person.md) | lower ranks of person; foundation |
| `kn-person-crowd` | person | 11 | [`person.md`](person.md) | lower ranks of person; foundation |
| `kn-person-interact` | person | 11 | [`person.md`](person.md) | lower ranks of person; foundation |
| `kn-person-motion` | person | 11 | [`person.md`](person.md) | lower ranks of person; foundation |
| `kn-person-physio` | person | 11 | [`person.md`](person.md) | lower ranks of person; foundation |
| `kn-person` | person | 12 | [`person.md`](person.md) | lower ranks of person; foundation |
| `kn-lod-core` | lod | 15 | [`lod.md`](lod.md) | lower ranks of lod; foundation, physics, networks |
| `kn-lod-mech` | lod | 16 | [`lod.md`](lod.md) | kn-physics |
| `kn-lod-net` | lod | 16 | [`lod.md`](lod.md) | kn-net-core (`NortonEquivalent`) |
| `kn-lod-systems` | lod | 16 | [`lod.md`](lod.md) | lower ranks of lod; foundation, physics, networks |
| `kn-lod-manager` | lod | 17 | [`lod.md`](lod.md) | lower lod ranks |
| `kn-flow-map` | view | 10 | [`flow-view.md`](flow-view.md) | lower ranks of view; foundation |
| `kn-input-map` | view | 10 | [`interface.md`](interface.md) | lower ranks of view; foundation |
| `kn-ui-core` | view | 10 | [`interface.md`](interface.md) | lower ranks of view; foundation |
| `kn-flow-trace` | view | 11 | [`flow-view.md`](flow-view.md) | lower ranks of view; foundation |
| `kn-schematic` | view | 11 | [`flow-view.md`](flow-view.md) | lower ranks of view; foundation |
| `kn-material` | build | 10 | [`builder.md`](builder.md) | lower ranks of build; foundation, view |
| `kn-standards` | build | 10 | [`builder.md`](builder.md) | lower ranks of build; foundation, view |
| `kn-family-core` | build | 11 | [`builder.md`](builder.md) | lower ranks of build; foundation, view |
| `kn-style` | build | 11 | [`builder.md`](builder.md) | lower ranks of build; foundation, view |
| `kn-meshgen` | build | 12 | [`builder.md`](builder.md) | lower ranks of build; foundation, view |
| `kn-surface` | build | 12 | [`builder.md`](builder.md) | lower ranks of build; foundation, view |
| `kn-family` | build | 13 | [`builder.md`](builder.md) | kn-family-core, kn-meshgen, kn-limits |
| `kn-route` | build | 14 | [`builder.md`](builder.md) | lower ranks of build; foundation, view |
| `kn-assembly` | build | 15 | [`builder.md`](builder.md) | lower ranks of build; foundation, view |
| `kn-kit` | build | 16 | [`builder.md`](builder.md) | lower ranks of build; foundation, view |
| `kn-assembly-file` | build | 17 | [`builder.md`](builder.md) | lower ranks of build; foundation, view |
| `kn-build` | build | 18 | [`builder.md`](builder.md) | lower ranks of build; foundation, view |
| `kn-tree` | world | 10 | [`world-buildings-vegetation.md`](world-buildings-vegetation.md) §2.4 | foundation |
| `kn-world-core` | world | 10 | [`world.md`](world.md) | lower ranks of world; foundation, terrain, traction, build |
| `kn-world-geomorph` | world | 11 | [`world.md`](world.md) | lower ranks of world; foundation, terrain, traction, build |
| `kn-world-road` | world | 11 | [`world.md`](world.md) | kn-align, kn-world-core |
| `kn-world-junction` | world | 12 | [`world.md`](world.md) | lower ranks of world; foundation, terrain, traction, build |
| `kn-world-earthwork` | world | 13 | [`world.md`](world.md) | lower ranks of world; foundation, terrain, traction, build |
| `kn-world-building` | world | 14 | [`world.md`](world.md) | lower ranks of world; foundation, terrain, traction, build |
| `kn-world-veg` | world | 14 | [`world.md`](world.md) | lower ranks of world; foundation, terrain, traction, build |
| `kn-world-places` | world | 15 | [`world.md`](world.md) | lower ranks of world; foundation, terrain, traction, build |
| `kn-world-route` | world | 15 | [`world.md`](world.md) | lower ranks of world; foundation, terrain, traction, build |
| `kn-world-utility` | world | 15 | [`world.md`](world.md) | lower ranks of world; foundation, terrain, traction, build |
| `kn-world-bake` | world | 16 | [`world.md`](world.md) | lower ranks of world; foundation, terrain, traction, build |
| `kn-world` | world | 17 | [`world.md`](world.md) | lower world ranks |
| `kn-luau` | script | 10 | [`computers.md`](computers.md) | foundation (+ mlua; an audited `unsafe` boundary crate, §6 and the rebuild's `CLAUDE.md` rule 4) |
| `kn-computer-hw` | computers | 10 | [`computers.md`](computers.md) | foundation |
| `kn-computer` | computers | 11 | [`computers.md`](computers.md) | kn-computer-hw, kn-luau |
| `kn-career-core` | career | 10 | [`career.md`](career.md) | lower ranks of career; foundation |
| `kn-contract` | career | 11 | [`career.md`](career.md) | lower ranks of career; foundation |
| `kn-econ` | career | 11 | [`career.md`](career.md) | lower ranks of career; foundation |
| `kn-licence` | career | 11 | [`career.md`](career.md) | lower ranks of career; foundation |
| `kn-company` | career | 12 | [`career.md`](career.md) | lower ranks of career; foundation |
| `kn-career` | career | 13 | [`career.md`](career.md) | lower ranks of career; foundation |
| `kn-career-sim` | career | 14 | [`career.md`](career.md) | lower ranks of career; foundation |
| `kn-dsp` | sound | 10 | [`sound.md`](sound.md) | lower ranks of sound; foundation |
| `kn-sound-analysis` | sound | 11 | [`sound.md`](sound.md) | lower ranks of sound; foundation |
| `kn-sound-contact` | sound | 12 | [`sound.md`](sound.md) | lower ranks of sound; foundation |
| `kn-sound-engine` | sound | 12 | [`sound.md`](sound.md) | lower ranks of sound; foundation |
| `kn-sound-machine` | sound | 12 | [`sound.md`](sound.md) | lower ranks of sound; foundation |
| `kn-sound-space` | sound | 12 | [`sound.md`](sound.md) | lower ranks of sound; foundation |
| `kn-sound-world` | sound | 12 | [`sound.md`](sound.md) | lower ranks of sound; foundation |
| `kn-sound-mix` | sound | 13 | [`sound.md`](sound.md) | lower ranks of sound; foundation |
| `kn-sound` | sound | 14 | [`sound.md`](sound.md) | lower ranks of sound; foundation |
| `kn-couple` | couple | 20 | (built) | kn-physics, kn-net |
| `kn-couple-air-water` | couple | 21 | [`air-water.md`](air-water.md) | kn-couple, airwater, terrain, weather |
| `kn-couple-computers` | couple | 21 | [`computers.md`](computers.md) | kn-couple, computers, kn-net-dc, kn-bus |
| `kn-couple-damage` | couple | 21 | [`damage-wear.md`](damage-wear.md) | kn-couple, damage, kn-structure |
| `kn-couple-machines` | couple | 21 | [`machines.md`](machines.md) | kn-couple, machines, kn-net-* |
| `kn-couple-person` | couple | 21 | [`person.md`](person.md) | kn-couple, person, terrain, airwater |
| `kn-couple-terrain` | couple | 21 | [`terrain.md`](terrain.md) | kn-couple, terrain, weather, airwater (water depth) |
| `kn-couple-traction` | couple | 21 | [`tyres-tracks-rail.md`](tyres-tracks-rail.md) | kn-couple, traction, terrain, kn-net-core, kn-net-heat, kn-net-fluid |
| `kn-couple-tree` | couple | 21 | [`world-buildings-vegetation.md`](world-buildings-vegetation.md) §2.4 | kn-tree, kn-physics |
| `kn-couple-weather` | couple | 21 | [`weather.md`](weather.md) | kn-couple, weather, kn-atmo, terrain |
| `kn-couple-world` | couple | 21 | [`world.md`](world.md) | kn-couple, world |
| `kn-couple-lod` | couple | 22 | [`lod.md`](lod.md) | every rank-21 couple, lod |
| `kn-couple-build` | couple | 24 | [`builder.md`](builder.md) | kn-couple-lod, build |
| `kn-couple-flow` | couple | 24 | [`flow-view.md`](flow-view.md) | kn-couple-lod, view |
| `kn-world-validate` | couple | 24 | [`world.md`](world.md) | kn-couple-world, world |
| `kn-family-validate` | couple | 25 | [`builder.md`](builder.md) | kn-couple-build, build |
| `kn-couple-career` | couple | 26 | [`career.md`](career.md) | kn-couple-lod, career, world |
| `kn-stress` | stress | 27 | (built; moves from 21 to 27, §1.3) | every couple crate |
| `kn-ui` | game | 29 | [`interface.md`](interface.md) | kn-ui-core, bevy |
| `kn-agent-host` | game | 30 | (built) | kn-agent, bevy |
| `kn-audio-host` | game | 30 | [`sound.md`](sound.md) | lower ranks of game; anything below, bevy |
| `kn-render-core` | game | 30 | [`rendering.md`](rendering.md) | lower ranks of game; anything below, bevy |
| `kn-shell` | game | 30 | (built) | bevy |
| `kn-camera` | game | 31 | [`person.md`](person.md) | kn-couple-person, bevy |
| `kn-code-editor` | game | 31 | [`computers.md`](computers.md) | lower ranks of game; anything below, bevy |
| `kn-flowview` | game | 31 | [`flow-view.md`](flow-view.md) | kn-couple-flow, view, bevy |
| `kn-hud` | game | 31 | [`interface.md`](interface.md) | lower ranks of game; anything below, bevy |
| `kn-node-editor` | game | 31 | [`computers.md`](computers.md) | lower ranks of game; anything below, bevy |
| `kn-render-atmosphere` | game | 31 | [`rendering.md`](rendering.md) | lower ranks of game; anything below, bevy |
| `kn-render-geometry` | game | 31 | [`rendering.md`](rendering.md) | lower ranks of game; anything below, bevy |
| `kn-render-lighting` | game | 31 | [`rendering.md`](rendering.md) | lower ranks of game; anything below, bevy |
| `kn-render-material` | game | 31 | [`rendering.md`](rendering.md) | lower ranks of game; anything below, bevy |
| `kn-render-post` | game | 31 | [`rendering.md`](rendering.md) | lower ranks of game; anything below, bevy |
| `kn-render-water` | game | 31 | [`rendering.md`](rendering.md) | lower ranks of game; anything below, bevy |
| `kn-screen-render` | game | 31 | [`computers.md`](computers.md) | lower ranks of game; anything below, bevy |
| `kn-builder` | game | 32 | [`builder.md`](builder.md) | kn-build, kn-couple-build, kn-ui |
| `kn-lab-*` | game | 32 | (built) | their solver crates, kn-shell |
| `kn-lab-air-water` | game | 32 | [`air-water.md`](air-water.md) | lower ranks of game; anything below, bevy |
| `kn-lab-computers` | game | 32 | [`computers.md`](computers.md) | lower ranks of game; anything below, bevy |
| `kn-lab-damage` | game | 32 | [`damage-wear.md`](damage-wear.md) | lower ranks of game; anything below, bevy |
| `kn-lab-lod` | game | 32 | [`lod.md`](lod.md) | lower ranks of game; anything below, bevy |
| `kn-lab-machines` | game | 32 | [`machines.md`](machines.md) | lower ranks of game; anything below, bevy |
| `kn-lab-person` | game | 32 | [`person.md`](person.md) | lower ranks of game; anything below, bevy |
| `kn-lab-sound` | game | 32 | [`sound.md`](sound.md) | lower ranks of game; anything below, bevy |
| `kn-lab-terrain` | game | 32 | [`terrain.md`](terrain.md) | lower ranks of game; anything below, bevy |
| `kn-lab-traction` | game | 32 | [`tyres-tracks-rail.md`](tyres-tracks-rail.md) | lower ranks of game; anything below, bevy |
| `kn-lab-weather` | game | 32 | [`weather.md`](weather.md) | lower ranks of game; anything below, bevy |
| `kn-lab-world` | game | 32 | [`world.md`](world.md) | lower ranks of game; anything below, bevy |
| `kn-render` | game | 32 | [`rendering.md`](rendering.md) | kn-render-* |
| `kn-lab-body` | game | 33 | [`builder.md`](builder.md) | kn-builder |
| `kn-lab-parts` | game | 33 | [`builder.md`](builder.md) | kn-builder |
| `kn-lab-render` | game | 33 | [`rendering.md`](rendering.md) | kn-render |
| `kn-map-ui` | game | 33 | [`interface.md`](interface.md) | kn-world, kn-ui (no career) |
| `kn-menu` | game | 33 | [`interface.md`](interface.md) | lower ranks of game; anything below, bevy |
| `kn-photo` | game | 33 | [`interface.md`](interface.md) | lower ranks of game; anything below, bevy |
| `kn-probe-ui` | game | 33 | [`interface.md`](interface.md) | lower ranks of game; anything below, bevy |
| `kn-world-editor` | game | 33 | [`world.md`](world.md) | lower ranks of game; anything below, bevy |
| `kn-career-ui` | game | 34 | [`career.md`](career.md) | kn-career, kn-map-ui, kn-ui |
| `kn-lab-career` | game | 35 | [`career.md`](career.md) | kn-career-ui |
| `kn-platform-mac` | app | 39 | [`rendering.md`](rendering.md) §6.1 | foundation (+ `objc2-metal-fx`, wgpu HAL interop; the audited `unsafe` boundary for thread QoS, the activity assertion and MetalFX, decided 2026-12-12 by the parent agent) |
| `kinetic` | app | 40 | (built) | everything |
| `kn-listen` | tool | 39 | [`sound.md`](sound.md) | sound |
| `kn-build-cli` | tool | 40 | [`builder.md`](builder.md) | lower ranks of tool; no-Bevy groups |
| `kn-career-cli` | tool | 40 | [`career.md`](career.md) | lower ranks of tool; no-Bevy groups |
| `kn-forge` | tool | 40 | PLAN (the forge); flow-view.md, computers-programming.md | every no-Bevy group |
| `kn-guard` | tool | 40 | (built) | — |
| `kn-play` | tool | 40 | (built) | kn-agent, kn-listen |
| `kn-visual-check` | tool | 40 | [`rendering.md`](rendering.md) | lower ranks of tool; no-Bevy groups |
| `kn-world-cli` | tool | 40 | [`world.md`](world.md) | lower ranks of tool; no-Bevy groups |

---

## 2. Seams and hooks (one definition each)

| Hook | Defined in (crate, design) | Used by | Notes |
| --- | --- | --- | --- |
| `ExternalRow { Bounded, OneWay, Unilateral, Compliant, Crush, Resist }` | `kn-constraint`; `machines.md` §2.1, `terrain.md` §9.2 | drivetrain clutches and freewheels, brakes (traction), soil and track contact, the person's grasps and belts, `kn-impact` crush rows | **All physics hooks land in the physics core at the start of Phase 1c**, because terrain needs them first; `machines.md` 1e.3 now builds on them. **None of the kinds exists in the core yet** (pre-validation 2026-12-12). The API the machines need (`machines.md` §2.1): a **bound settable from the current iterate** (a slipping clutch's cap from the end-of-step slip), a **lash deadband with a side bit** (backlash, saved and hashed), and a **zero-stiffness damper row** (`Compliant` with `k = 0`: torque converters, viscous couplings, wet-clutch drag). Terrain needs a **one-sided** bounded kind (`Bounded` is two-sided; `terrain.md` §6.2 items 1–2): built as `Resist { cap, rate }` (plan 1.10); traction uses a **series friction row** on `Rope`'s `(β, γ)` form with a coupled ellipse bound (`tyres-tracks-rail.md` §4.1–4.2) |
| 6-DOF compliant (bushing) joint | `kn-articulation`; `machines.md` §2.1 | engine and gearbox mounts (`M-MOUNT`), suspension bushes, cab mounts | **done** (2026-12-17, `JointKind::Bushing`, decisions §126): a slide in series with a ball in one link, each axis sprung and damped, with snubbers. Raised at pre-validation (2026-12-12): `kn_articulation::Compliance` covered only hinge, slider and ball, and without the joint a block on mounts is a loop of 9–12 soft rows |
| `BodyDamping` | `kn-physics`; `air-water.md` §2.2 | aero and hydro damping, person's water drag | physics core, start of 1c. Folded into the link's articulated inertia as `h C_sym`, as drive damping is, **never solver rows** (six rows a body would cost about 1.9 µs a body-step); only the symmetric positive part is implicit, the rest goes into `F₀` (`air-water-aero.md` §6.1). Traction does not use it (series rows instead) |
| `set_body_payload(body, mass, com, inertia)` | `kn-physics`; `terrain.md` §6.3 | bucket soil (terrain), floodwater (`kn-flood`), **fuel and tank contents** (`machines.md`, `machines-storage.md`), carried loads, ice accretion | the one hook for carried contents; `set_mass` stays for a body's own mass (and re-splits). It carries a **CoM offset and a full inertia tensor** and **leaves the packed solver resident** (today's `set_mass` takes a diagonal inertia and marks the packed state non-resident, so calling it every step would rebuild the packed solver every step; `terrain.md` §6.3). It applies the **momentum exchange `ṁ (v_in − v)`** as an impulse when the payload changes, since soil, floodwater and fuel enter at their own velocity; otherwise momentum and energy are created (`air-water.md` §2.2). Not in the core yet |
| `set_added_inertia` / `AddedInertia` | `kn-physics`, `kn-articulation`; `air-water.md` §2.2, `air-water-hydro.md` (Cummins) | hulls, submerged bodies, the person wading | physics core, start of 1c. A **general symmetric 6 × 6** added into the link's spatial inertia before the articulated pass and into Ω (today's `Si::rigid(mass, 0, I)` cannot hold a direction-dependent mass). It **never changes `link.mass`**, so gravity (`g · link.mass`) does not weigh the added mass. Not in the core yet |
| `BallDrive` (a ball joint driven toward a moving target, torque-clamped) | `kn-couple-person`; `person.md` §2.2 | the person's ball joints; any multi-axis actuator | **built another way** (`decisions.md` §339): one `ExternalKind::Compliant` row an axis on the ball's coordinates is the same implicit 3 × 3 drive `h K_d + h² K_p`, clamped to a torque, so no core primitive was added |
| Ball-joint limits (swing cone and twist range) | `kn-physics` (`World::set_ball_limits`); `person.md` §2.2 | hitches, ball-jointed linkages; the person's own come from its crate's rows (`decisions.md` §339) | **built** (`decisions.md` §569): one-sided rows the world keeps, not rows in the tree's block; round cones only |
| Kinematic support (a link whose motion is prescribed for one island's solve) | `kn-physics`; `person.md` §2.2, §5 | workers on machines coupled one way (they do not join the machine's island) | **new** |
| Round-box and compound shapes | `kn-geom`; `person.md` §2.2 | the person's torso and soles (heel), and any part that needs them | compounds **built** (`decisions.md` §549: `Parts`, `World::reshape`, `World::split_body`), the round box **built** (`Shape::RoundBox`, §550); the person does not use either yet |
| Self-collision filtering inside one tree | `kn-contact`, `kn-physics`; `person.md` §2.2 | the person (forearm–thigh, hand–torso); articulated machines | **new**: a short pair list, or limits only |
| Per-body push-out cap and per-pair materials | `kn-contact`; `person.md` §2.2 | boot rubber on wet steel or ice; every contact pair | friction by pair and film **built** (`kn_body::Film`, `World::set_film`, `decisions.md` §568), and the push-out cap (`World::set_push_out`, `decisions.md` §570); the person sets both (`decisions.md` §1235) |
| Sleep with drives at rest | `kn-physics`; `person.md` §2.2 | a person standing still, idle machines with held drives | **built** (`decisions.md` §261): a drive or a row set again unchanged changes nothing and wakes nothing; a driven tree sleeps once its points have stayed within the sleep range for the sleep time |
| `PatchQuery` / `PatchSample` / `PatchCommit` | `kn-terrain-contact`; `terrain.md` §6 | tyres, tracks, rail ballast, boots (`kn-person-balance`), tools | `PatchSample` gains `surface_temp: Kelvin` and `deck_velocity` (requested by `tyres-tracks-rail.md` §10 Q2, Q5); its `water_depth` is **composed by `kn-couple-terrain`**, in this order: open water (`Submerged` where `WaterSample` shows it), then `runoff/`'s depth on active patches, then terrain's puddle on soil elsewhere, then weather's Gallaway film on paved cells |
| `WaterSample` | `kn-water-surface`; `air-water-hydro.md` §2 | hydro, flood, engine intakes, person wading, terrain (open water) | **`kn-couple-air-water` samples it at engine intake mouths** and feeds `kn-engine` ingestion (was claimed by both `kn-hydro` and machines) |
| Surface water on active patches (`runoff/`) | `kn-water-surface`; `air-water-hydro.md` §2.2, §2.4 | driven by `kn-couple-terrain`; `PatchSample.water_depth`, tyres (through terrain's cached byte), boots, erosion | **owns the water depth on active fine patches** (about 50 × 50 m around active digs and the player, 30 Hz) and level pools in dug basins; terrain's `puddle_depth_mm` there is only a cache for tyres. Elsewhere terrain owns soil moisture and puddles (decisions §27) |
| `AtmoQuery` → `AtmoSample` (`sample_atmo`) | `kn-atmo`; `air-water-atmosphere.md` §2 | aero, engines (ambient at the intake mouth), weather, sound, person comfort | `terrain_y` always filled by the caller; weather adds its offsets inside `kn-atmo`'s inputs |
| `NortonEquivalent` (the Norton handoff) | `kn-net-core`; `machines.md` §3, `lod-networks.md` §4 | `kn-couple-machines` (machine ↔ grid), `kn-lod-net` `extract_norton_at` | one struct for DC, AC phasor, hydraulic and thermal ports |
| Flow-view running totals (`commit()` counters) | each solver; `flow-view-runtime.md` §2 | `kn-couple-flow` → `kn-flowview` | machines' `FlowViewState` carries the per-machine `PowerBalance` flow view asks for; `kn-lod-systems` snapshots carry per-system aggregate power; flow-view's "utilisation" is `kn-structure`'s member utilisation; `FlowFrame` keys are view-local, mapped by couple |
| `Readout` | `kn-ui-core` (view 10); `interface.md` §9, first defined in `builder-editor.md` §9 | builder, HUD, menus, career, part cards, headless diagnostics | one formatter (ISO 80000-1) |
| `kn-limits` | foundation 1; `builder.md` T11, `decisions.md` 19 | `kn-physics` (re-export), families, person, every validator | real-world ranges only |
| `LightningStrikeEvent` | `kn-weather-lightning`; `weather-precip.md` §4 | AC flashover, `kn-fire` ignition (added), renderer, sound thunder, person knockout (`PLAN.md` §25) | gains `channel_seed: u64` so renderer and sound draw the same channel |
| `PartSurfaceState` | `rendering-materials-geometry.md` §1.1 | damage (`paint_chip`, `rust_frac`, `dust`, `mud`, `soot`, `temp_k`), weather (wetness, snow) | one struct; damage's `heat_tint_K` is its `temp_k` |
| `advance_calendar(dt_secs, env_segments)` | `kn-wear`, `kn-corrosion`; `damage-wear-wear-faults.md` §5.3 | time skips (weather, LOD3, career) | the two-argument form everywhere; `env_segments` is a list of `(duration, rate)` segments integrated by equivalent age, not a mean-rate summary (a mean-rate skip is 2.5 % off over 10 seasonal years; pre-validation 2026-12-12) |
| `CloudFieldTex`, `SurfaceWeatherTex` | weather render snapshot; `weather.md` §6 | renderer clouds, wet roads | `256 × 256` RGBA8 = **256 KiB** each, 1 Hz (was written as 64 KB) |
| Flow-view GPU records | `flow-view-runtime.md` §5 (`GpuConductorStatic`/`Dyn`, 32 B dynamic) | `rendering-atmosphere-effects-flow.md` §6 | replaces the draft's 48 B `FlowConductorGpu` |
| `WorkUnits` | `kn-lod-core`; `lod.md` §3.3 | every simulation cost | the one budget currency: damage's nnz cap and the computers' cycle cost convert into it. **1 WU = 1 P-core µs of work** (decisions §27), priced by a deterministic cost model (counts of links, rows, nodes, instructions) calibrated once from bench busy time, never from measured time in play. The cap, `SIM_BUDGET_WU`, is a saved constant per chip class and quality setting: about **32,000 WU average on the base M4** (8 ms × 4.0 P-units), 48,000 as the worst-frame cap (§3.1). 10,000 WU is 2.5 ms of wall at 4.0 P-units |
| Viscous fan clutch, fan curve, radiator air side | `kn-aero-duct`; `air-water-aero.md` §5.1 | `kn-engine` sees torque on the pulley joint | the intercooler/radiator ε-NTU element is `kn-net-heat`'s (`THM-01`) |
| Snow | weather owns the regional snowpack and flux; terrain owns the local deformable snow layer | `PatchSample.snow_depth` | terrain's layer is fed by weather's flux |
| Salt | weather owns wind-borne sea spray; `kn-water-surface` owns immersion | `kn-corrosion` | |

**Fields one design asked for that the other did not provide (now added):** `PatchSample.surface_temp`,
`PatchSample.deck_velocity`, `LightningStrikeEvent.channel_seed`, per-machine `PowerBalance` in `FlowViewState`,
per-system aggregate power in LOD snapshots, `advance_calendar`'s `env_segments`, the lightning ignition source in
`kn-fire`, and `kn-couple-traction`'s heat and fluid network links.

---

## 3. Budgets

### 3.1 Simulation thread (PLAN §3.1, §17.3: ≤ 8 ms average, ≤ 12 ms worst, no frame over 16.7 ms)

**The basis, stated once** (decisions §27, the parent agent under the owner's delegation, 2026-12-12). Every row is
**in-game wall time** on the simulation thread and its pools, at **one substep at 240 Hz** (four steps a frame),
measured under the **background-load harness**, with about **4.0 P-units** for the simulation (the thread plan,
`rendering.md` §3.5). One divisor converts work to wall everywhere: **a row of *t* ms is *4.0 t* P-core-ms of work**,
so the 8 ms frame is **work ≤ 32 P-ms** and **a serial chain ≤ 6 ms** (worst: 12 ms, work ≤ 48 P-ms, chain ≤ 8 ms).
Every design's wall estimate is restated on that divisor; a design that priced work over 5.1 effective cores (the idle
bench) or 3.2–4.0 P-units now uses 4.0. The gate reports the idle-bench number beside each figure, never instead. The
earlier "work ≤ 40 / 50 P-ms" is dropped.

**Finding.** Each design's own "everything at once" scene (terrain T6, air-water AW6, damage DW6, weather WX5, person
P5, LOD L5) claimed the whole 8.0 / 12.0 ms for itself. Their stated shares, laid over one frame, sum to about **15.1 ms
average** beyond physics and networks: roughly twice the plan's budget. The scenes stay as they are (each tests its
own system at full load); the shared normal frame below is what the game must hold.

| System (in the shared normal frame, G1) | Average (ms) | Work (P-ms) | Worst (ms) |
| --- | ---: | ---: | ---: |
| Physics core (multibody, contacts, structure) | 2.10 | 8.4 | 3.30 |
| Networks (DC, AC, fluid, heat) | 0.80 | 3.2 | 1.30 |
| Terrain (soil, contact patches, tools) | 0.80 | 3.2 | 1.40 |
| Tyres, tracks, rail: the LOD0 wheeled vehicles' tyres plus **one tracked machine's link chain** at full detail | 0.60 | 2.4 | 1.10 |
| Machines (engines, motors, drivetrain, storage) | 0.60 | 2.4 | 1.00 |
| Air and water | 0.60 | 2.4 | 1.10 |
| Surface water and erosion (`kn-water-surface` `runoff/`, active patches only, 30 Hz) | 0.20 | 0.8 | 0.35 |
| Damage and wear | 0.50 | 2.0 | 1.20 |
| Weather (the grid tick spread over the 240 steps of a second) | 0.30 | 1.2 | 0.40 |
| People (the player + 6 workers at full detail, the rest at LOD1/LOD2) | 0.60 | 2.4 | 0.90 |
| LOD manager and transitions | 0.30 | 1.2 | 0.60 |
| Computers | 0.40 | 1.6 | 0.80 |
| Flow-view observer | 0.10 | 0.4 | 0.15 |
| Career | 0.05 | 0.2 | 0.10 |
| Reserve | 0.05 | 0.2 | — |
| **Total** | **8.00** | **32.0** | **12.00** (the rows' worsts sum to 13.70 and never coincide; the frame's worst is capped at 12) |

**The rebalance of 2026-12-12** (decisions §27; `docs/research/design-consistency-check.md` C3, C6, C16) kept the total
at 8.00 ms: weather +0.15 (its grid tick, 26–78 P-ms a second, is 0.11–0.33 ms a frame at 4.0 P-units, spread evenly
over the 240 steps so no frame carries a whole tick; updating only the cells that changed is required to hold 0.30,
`weather.md` §5.2); run-off +0.05 (0.08–0.20 ms at 4.0 P-units before its CFL substeps, which the worst column counts;
it runs only at active patches at 30 Hz, and the patch area is the lever if it grows); traction +0.20 (one tracked
machine's links on rollers, 1.6–4 P-ms, beside the tyres; `tracks.md` §2); physics −0.20 (scene I's weld checks were
placed inside it, and scene I is now a stress scene outside G1); air and water −0.20 (G1 is an inland town or work
site: aero on the LOD0 vehicles and the ocean only where the coast is in view; the 100-boat harbour is AW1, a
standalone scene).

**What G1 holds.** G1 is the one scene shared by `lod.md` L1, `world.md` WD2, `flow-view-runtime.md` FV-M4 and
`interface.md` UI-M5. **`person.md` P3 and scene I (the 100,000-part vehicle) are stress scenes, not G1** (decisions
§27): G1's people are the player plus 6 workers at full detail, the rest at LOD1 and LOD2. **Its vehicles at full
detail are `lod.md` §2's count**, the single source: at most 4 pinned, then by priority within the budget, about 8–12
pickup-class or 5–10 machine-class in a dense scene, more when it is sparse; at most one of them a tracked machine on
its links (the player's when there is one), the others on the analytic belt (LOD1) unless the budget manager has room.
`kn-lod-manager`'s `SIM_BUDGET_WU` (a saved constant per chip class and quality setting, **about 32,000 WU on the base
M4**, 48,000 the worst-frame cap; it was 65,000 calibrated "on 10 cores") enforces the frame's work: fixed loads are
subtracted first, then entities are admitted by priority. A design's standalone scene may use the whole 8 ms; in the
game its system gets the row above. `lod.md` L5's worst was 13.5 ms and is now 12.0.

**Pre-validation (2026-12-12): what the 8 ms means, and how it is measured.**
- **Work and chain, under load.** The 8 / 12 ms rows are in-game wall time on the simulation thread with about
  **4.0 P-units** (the frame's thread plan, `rendering.md` §3.5): **work ≤ 32 P-ms average / 48 worst** (P-ms summed
  over threads, E-core time ×0.4) and **a serial chain ≤ 6 ms average / 8 worst** at the all-core clock (a chain timed
  alone runs about ×1.19 longer in the game). The stress gate measured with the other cores idle, where the simulation
  had about 5.1 P-units; that idle-bench number is still reported, beside the in-game one. Every gate scene runs under
  the **background-load harness** (one P-core thread busy 36 % of each 16.7 ms for the render thread; one
  real-time-like thread at 0.3–0.7 of a P core in 2.67 ms bursts for audio; two background-QoS threads saturating E
  cores for streaming), and the gate passes only with that load running (decisions §27). Without the thread plan the
  simulation has about 3.2 P-units, so its work would have to stay ≤ about 26 P-ms.
- **Audio's real-time load sits outside these rows** but on the same P cluster: up to 1.0 ms a 2.67 ms block in S-M1
  after the voice caps (`sound-runtime.md` §2.3), 0.2 of a P core typical. The background-load harness models it.
- **People.** The row holds the player plus 6 workers at full detail (the parent agent's choice) with the rest at LOD1
  and LOD2: about 0.55–0.6 ms (estimate, `person.md` §5.2). Workers on machines couple one way, so they do not join the
  machine's serial island. The extra 0.15 came from the reserve.
- **Surface water and erosion.** Run-time run-off on active patches only (about 50 × 50 m around active digs and the
  player, 30 Hz, flowing cells only) is 0.32–0.8 P-ms a frame, **0.08–0.20 ms at 4.0 P-units** before its CFL substeps
  (`air-water-hydro.md` §2.4, RO-8). Its row is 0.20 / 0.35 ms after the rebalance; the reserve stays **0.05 ms**, so the
  next new load must displace an existing row, not the reserve. Elsewhere only macro routing runs, dormant when dry.
- **Weather.** The grid tick (26–78 P-ms of work a second) is spread evenly over the 240 steps of each second, 0.11–0.33
  ms a frame at 4.0 P-units; with the changed-cells cache required (`weather.md` §5.2, WTH-20) it holds the 0.30 row.
- **Tyres, tracks and rail.** C1's 400 tyres are about 0.5–1.1 ms of wall time at full detail and one substep
  (1.8–2.3 ms at four substeps), so tyres hold their share only with LOD on and one substep, which is now the basis of
  the whole frame (above); moving the core's default from four substeps to one is a core-round item (decisions §27).
  **One tracked machine's link chain at full detail** (links on rollers, about 0.4–1.0 ms a step of one serial island,
  1.6–4 P-ms a frame; `tracks.md` §2) counts against this row; the vehicles' count at full detail is `lod.md` §2's.
- **Damage and wear.** Scene I's weld checks (0.6–1.8 ms with influence tables) belong to scene I, a stress scene
  outside G1 (decisions §27); in G1, weld checks of the LOD0 vehicles run in the cold pool inside the damage row, and
  fatigue is evaluated off the critical path (`damage-wear-structure.md` §7.2).
- **Computers.** A vehicle's computers are priced in work units from their static cycle caps (instruction counts × the
  cost model), never measured time; above **2,000 WU a frame per vehicle** (2 P-core ms) they tick slower, with a
  warning (§6 (1)). The 0.40 ms row is enforced through `SIM_BUDGET_WU` like every entity's cost: the budget manager's
  walk slows the lowest-priority vehicles' computers first (`computers.md` §7.2).
- **Fleets.** Scenes B and F are standalone; the G1 rows cannot hold 100 vehicles at full detail. Their end-of-Phase-1
  gate is LOD on, a scripted anchor path, the background-load harness, and work, chain and the tier-history hash at 1
  and 10 threads (`lod.md` §5.4).

### 3.2 Main thread (game systems and extraction)

`rendering.md` §3.5 gave game systems ≤ 1.5 ms; the designs' asks summed to 2.0. Now **≤ 2.0 ms average, ≤ 3.0 ms
worst**. The simulation no longer runs on the main thread (pre-validation 2026-12-12; `rendering.md` §3.5): it runs on
its own thread beside the game systems, so the frame's critical path is max(game systems, simulation) + extraction,
not their sum. **Extraction ≤ 0.8 ms is a gate**, held with the 100,000-part vehicle and 1,000 vehicles in view:

| Render extraction | UI | World uptake | Sound adapters | Screens | Flow | Career | Other | Total |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.80 | 0.30 | 0.30 (1.0 worst, when streaming) | 0.15 | 0.20 | 0.05 | 0.05 | 0.15 | **2.00** |

### 3.3 GPU (PLAN §3.1, §17.7: 60 fps at 1080p High on the M4, 14.0 ms cap)

`rendering.md` §3.4's per-pass table governs: **13.10 ms target, 14.0 ms cap**. Other designs' GPU figures are shares
of its rows, not additions. Pre-validation (2026-12-12): the native-resolution sum is taken as about 1.45× optimistic
(≈ 20 ms hot), so High on the base M4 renders from **77–85 % with MetalFX** plus the first four drops (≈ 13.8 ms); the
rows below are read at that internal resolution (`rendering.md` §3.1, §3.4):

| Design's own figure | Its place in `rendering.md` §3.4 |
| --- | --- |
| Weather `≤ 4.3 ms` (sum of first bids) | **≈ 3.05 ms**: sky 0.30, clouds 1.20, cloud shadows 0.10, fog 0.70, precipitation 0.40, wet materials ≈ 0.35 |
| Flow view `≤ 0.80 ms` | row 11 (its sub-caps sum to 0.90; the 0.80 is its internal target) |
| Builder lines, kit illustrations | inside the geometry and overlay rows (builder mode replaces the world's weather and traffic load) |
| Interface HUD `0.15 ms` | inside the UI/post row |
| Ocean and water (`air-water-hydro.md`) | the water row |

### 3.4 Upload ring (8 MB a frame)

| World streaming | Terrain | Screens (computers) | Flow view, `DeformCage`, snapshots | Reserve | Total |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 4.0 MB | 1.6 MB | 1.0 MB (4 MB in scene CS5 alone) | 1.0 MB | 0.4 MB | **8.0 MB** |

`world.md` claimed the whole 8 MB and `computers-hardware.md` 4 MB; both are now their shares.

### 3.5 Memory (PLAN §3.1: under 6 GB at High)

`rendering.md` §3.6 now carries a CPU world-data row (`world.md` asked for 320 MB; no pool held it) and a builder row:

| | Budget | Cap |
| --- | ---: | ---: |
| `rendering.md` §3.6 pools as before | 3.76 GB | — |
| + CPU world data | 0.32 GB | 0.40 GB |
| + Metal pipeline states (pre-validation) | 0.10 GB | 0.30 GB |
| + allocator fragmentation and page rounding (pre-validation) | 0.25 GB | 0.50 GB |
| + save-snapshot transient (double-buffered, not a full copy) | ≤ 0.064 GB | ≤ 0.064 GB |
| + mesh-slab growth transient (zero with pre-sized slabs) | 0 | 0 |
| **Whole process, playing** | **4.08 GB** as first budgeted; **≈ 4.4 GB typical, ≈ 5.5 GB likely worst** with the rows above (estimate) | **5.70 GB** |
| + builder, while building with the world loaded | 1.00 GB | 1.20 GB |
| − distant world rings unloaded while the builder is open (the default; streamed textures, geometry and world data beyond the near rings) | − 0.6 GB (estimate) | — |
| − live VMs other than the edited vehicle's dormant while building | − 0.1 GB (estimate) | — |
| **Whole process, building** | **≈ 5.4 GB typical without the unloading, ≈ 4.7 GB with it; ≈ 5.6 GB likely worst** with the mitigations (estimates; it was written as 5.08 GB, before the playing rows grew) | **5.70 GB** |

**Building fits the cap only with the mitigations on** (decisions §27): incremental autosave (the 0.064 GB
double-buffered snapshot, never a full copy), pre-sized mesh slabs (no growth transient), dormant VMs, and distant
world rings unloaded whenever the builder is open, which is now the default, not a contingency. The likely worst
without them (5.5 + 1.0 = 6.5 GB) would exceed both the 5.70 GB cap and the plan's 6 GB; open item 5.6 measures it.

The CPU game pool (0.60 GB) holds audio 0.16, UI ≈ 0.10, Luau 0.15 and ECS/assets ≈ 0.19. **Live Luau VMs get their
own line in the measurement**: 10,000 live VMs would be 750–800 MB against the 0.15 GB, so live VMs are capped to
computers within LOD1 and the world's grid controllers are dormant blobs (10–20 KiB) at LOD3 (`computers-vm.md` §5,
§9). Pool caps never all
coincide; the process cap governs. `world.md`'s "0.48 GB geometry pool" and "3.9 GB process" were stale (0.55 and 4.08).

### 3.6 Rates

The ladder is 240 / 60 / 30 / 10 / 1 Hz, plus slower closed-form rates. Every rate divides 240 Hz (sound's 120 Hz
director, motion matching's 20 Hz, 8 Hz and 4 Hz are fine). LOD tier rates are maxima: a tier may run a slower
closed-form rate (network LOD3 at 1 Hz, crowds at 1 Hz). Computer tick rates must divide 2.4 × 10⁸ (11, 13 and 14 Hz
do not; `computers-hardware.md` §5 corrected).

---

## 4. Conflicts found and how they were resolved

**Totals by kind: 25 crate names and layering, 20 seams and hooks, 13 budgets, 25 decisions, 12 phasing, 21 sources,
1 clean room: 117 in all.** Each was fixed in the named file(s); the few that are conventions with no single site to
edit (flow keys, `WorkUnits` conversion) are settled by §2 and §3.

### 4.1 Crate names and layering (25)

- `fluid` group clashed with `kn-net-fluid`: now `airwater`; `kn-couple-fluid` → `kn-couple-air-water` (air-water ×3,
  damage-wear).
- Nine domain couples all at couple 20, kn-couple's own rank: now 21; `kn-couple-lod` 22, observers 24–26 (§1.3).
- `kn-stress` at 21 would collide with the domain couples: moves to 27.
- `lod` group placed in couple by some designs and as its own group by others: its own group using physics and networks,
  ranks 15–17.
- Four CLIs (`kn-world-cli`, `kn-build-cli`, `kn-career-cli`, `kn-listen`) in `app`: moved to `tool`.
- `kn-lab-career`, `kn-map-ui`, `kn-photo` at or below the ranks of crates they use: raised.
- `kn-map-ui` depended on the career: no longer.
- 15 masters with 15 different `couple`/`stress`/`game`/`app`/`tool` lines: one set, §1.2.
- `build` needed `view` for `Readout`; `world` needed `build` for `kn-family`: added.
- Names: `kn-machines`, `kn-person-camera`, `kinetic-forge`, `kn-net-pneumatic` (×2), `kn-aero`, `kn-water` "(Layer 3)",
  `kn_physics::limits` in person crates (§1.1).
- Upward dependencies, eight of them (§1.4).

### 4.2 Seams and hooks (20)

- Physics hooks scheduled in machines 1e.3, but terrain (1c) needs them: start of 1c.
- Fuel mass by `set_mass` (machines, machines-storage): `set_body_payload`.
- Engine ambient "from weather": `sample_atmo` at the intake.
- Intake water owned by both `kn-hydro` and machines: `kn-couple-air-water`.
- Fan clutch and intercooler modelled in both machines-engines and air-water-aero: ownership split (§2).
- `surface_temp`, `deck_velocity` missing from `PatchSample`: added.
- `water_depth` built three ways (terrain, weather, air-water): composed once by `kn-couple-terrain`; terrain's stale
  "confirm whether" question removed.
- Snow and salt each claimed twice: split (§2).
- `NortonEquivalent` defined in two places: `kn-net-core`.
- Flow view asked for per-machine power balance and per-system aggregate power, which nobody provided: added.
- `Readout` cited to `builder.md` §4.1 while `interface.md` moves it to `kn-ui-core`: `kn-ui-core`.
- `LightningStrikeEvent` lacked a channel seed: added.
- `advance_calendar` had one argument in the master, two in the sub-file: two.
- `heat_tint_K` vs `PartSurfaceState.temp_k`: `temp_k`.
- `CloudFieldTex`/`SurfaceWeatherTex` stated as 64 KB (they are 256 KiB) in weather and rendering: corrected, and
  weather's snapshot memory with them (12 → 13 MB).
- `FlowConductorGpu` 48 B vs the runtime's 32 B records: the runtime's.
- Two budget currencies (damage nnz, computer cycles) beside `WorkUnits`: converted into `WorkUnits`.
- Flow view's `Stress::utilisation` (does not exist): `kn-structure` member utilisation.
- `kn-couple-traction` missing heat and fluid network links: added.
- Flow keys mapped by whom: by couple; keys are view-local.

### 4.3 Budgets (13)

- Six standalone scenes each claiming the full simulation budget (15.1 ms when laid together): the shared G1 split (§3.1).
- `lod.md` L5 worst 13.5 ms: 12.0.
- `computers.md` S3 "≤ 8 ms" read as a frame share: that scene alone; 0.40 / 0.80 ms in the shared frame.
- Main-thread game systems 1.5 ms against 2.0 asked: 2.0 / 3.0 (§3.2).
- Weather GPU 4.3 ms against rendering's 3.05 ms: rendering's (§3.3); "Bruneton/Hillaire" → Bevy's Hillaire LUTs.
- World upload 8 MB (the whole ring), computers 4 MB: shares (§3.4).
- World CPU data with no memory pool; world citing a 0.48 GB pool and a 3.9 GB process: row added, numbers corrected.
- Builder memory with the world loaded had no row: added (5.08 GB building).
- `air-water-hydro.md` cited a 4.0 ms water budget: AW1's 3.5 ms.
- Computer tick rates 11, 13, 14 Hz claimed to be whole units: corrected.
- The damage design's 16 deforming vehicles within 80 m vs LOD's LOD0 count (now `lod.md` §2's: at most 4 pinned,
  then about 8–12 pickup-class or 5–10 machine-class in a dense scene; it was 24 within 120 m): a sub-cap inside LOD's,
  which in G1 never binds, since LOD0 is the smaller set.
- Person LOD bands differed between `person-body-balance.md` (25/80/300 m, 64 B) and `lod-systems.md` (40/150/600 m,
  16 B): the person design's. `lod.md` §3.3's LOD2 band from about 70 m is the vehicles' (by pixel error); people keep
  their own 80 m.
- Weather snapshot memory: 13 MB (with the 256 KiB textures).

### 4.4 Decisions (25)

- **Saves and backward compatibility** (builder, career, interface-screens, computers-vm ×2, person): PLAN §13.1 governs:
  formats change freely until the Phase 3 Pickup slice; from then, saves and vehicle files are versioned and upgraded
  automatically; a Luau heap image from another VM version warm-restarts while the save itself loads; the mod interface
  is stable at release. The stale "CLAUDE.md direction 3" (the old game's rule) is gone.
- **Glass rendering:** `flow-view-glass.md`'s composited ghost layer, clear frosted glass by default and dark smoked as a
  setting (owner, PLAN §25); `rendering-atmosphere-effects-flow.md` §5.1 now points to it.
- **Typefaces:** one SIL-OFL neo-grotesque family (`builder.md` Q1), IBM Plex as the default pick
  (`interface-visual.md`); `builder-design-language.md`'s stale "owner choice" lines for Q1, Q2 and Q4 updated.
- **The `view` group:** one group, `view uses foundation`, Bevy-free; `build` uses it for `Readout`.
- **Surface water:** decided in `air-water.md` §9.2; composition in §2 above.
- **Stress-check ownership:** `kn-structure` computes member utilisation and splits; `kn-physics` applies them;
  `kn-fatigue`/`kn-fault` (damage) read it; flow view shows it; `kn-stress` remains the core stress gate's harness.
- **LOD rates for computers:** computers keep their own VMs at slower tick rates (no coalesced VMs; `lod.md`'s index
  line corrected); their cost converts to `WorkUnits`.
- Road markings: a road-shader channel (`world.md` T6), not decals (`rendering-materials-geometry.md` ×2).
- Tree impostors: rendering's ≈ 90–140 m range, not world's 2–8 km ring.
- Terrain deformation saving: terrain's region deltas hold every dig including dug roads; world's tile deltas hold
  objects.
- Lightning added as an ignition source; hail damage left open (§5).
- `DeformCage` beyond 80 m: dormant on disk, as decided (damage decision 5), not "kept in RAM".
- `lod.md`'s "awaiting owner decision" text and `lod-systems.md`'s "sub-agent" artefact removed.
- Stale "computers.md (being written)" (career, career-progression).
- PLAN §25 applied to: sound Q3 (music: an original dramatic score plus a quiet ambient adaptive score **in the world**,
  replacing "no music in the world"), world (one large island refines "a coast with islands"), weather Q1–Q4 (realistic
  storms, seed-driven career weather with a mild cap, real lightning, a short adjustable year), person Q1–Q3 (clinic on
  severe accidents, grip assist on, first person), flow view Q1. `weather-synoptic.md`'s day-of-year now maps the short
  year's season phase.

### 4.5 Phasing (12)

PLAN §10 phase 1 is sub-lettered once, in the order the core is built (§17.7's gates sit at the ends of phases 1, 2, 3):

| 1a, 1b | 1c | 1d | 1e | 1f | 1g | 1h | 1i | 1j |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| core (step 1, built) | terrain | tyres, tracks, rail | machines | air and water | damage and wear | weather | person | LOD |

Five designs had claimed the same letters (machines and air-water both 1e, air-water and damage 1f, damage and weather
1g, weather and person 1h, person and LOD 1i); every reference was renumbered (69 sites). Also fixed: the physics hooks'
phase; validation's three phase labels; `sound.md` "Phases 2–5" → 2–7; the README's statuses, including the flow view's
F-core in phase 1 (PLAN §14.5, §17.6); catalogue notation "Phase 2 A" (phase 2, priority A) confirmed valid; machines'
gas turbine "Phase 7B" written as catalogue priority B in phase 7.

### 4.6 Sources (21)

`tyres-tracks-rail.md` decisions entries (17 → 7; "2, 10 and 17" → "2, 4 and 7"); Senatore & Sandu DOI (`j.jterram` →
`j.jterra`, ×2); IEEE 485 K_T at 0 °C (1.30 → ≈ 1.40, 71.4 Ah); the 15-minute breakaway rule (FMVSS 121 → 49 CFR
§393.43(d), ×3 sites); Perez & Fossen (MIC 29(1), 1–19); Catto's Solver2D (a 2024 blog post); Orbison et al. (CMAME
33(1–3)); Lin et al. (IJSS 39(1)); EN 1993-1-8 α_v and the bolt's shear-off (52.60 → 43.84 kN); Bolton (eq. 15 → 22,
×2); Cormen (ch. 24 → ch. 22, 4th ed.); Bringhurst (§8.1 → §3.1.1); Nielsen (1993, Academic Press, ×2 files); Campbell's
*Complete Casting Handbook*; CLAUDE.md rule numbers (×3, to the rebuild's numbering); "Bruneton/Hillaire" → Hillaire.

### 4.7 Clean room (1)

`sound.md` named two other games in its clean-room line: now "any other game". No personal names, emails or local user
paths were found (the `~/Documents/Kinetic/` paths are the game's own folders).

### 4.8 Noted, not changed

Scene ids collide across designs (weather W1–W5 and world W1–W6; computers S1–S6 and the stress scenes; career CA vs
CA0 steps; traction C1–C4). Cite them with their file (`weather.md` W4). If a renaming is wanted: WX, WD, CS, CM, TC.
Several designs call their internal stages "Phase N" as well; read those as stages inside their sub-phase.

---

## 5. Open items that need measurement when the code exists

1. The G1 split (§3.1): measure each row on the M4 in the shared frame (`just forge run g1`, `decisions.md` §531);
   move the reserve where it is needed.
2. Island-parallel constraint solving (`person.md` P1, `decisions.md` §18): the person and LOD budgets assume it,
   **with the thread plan of `docs/research/prevalidate-frame-budget.md` §1.3** (`rendering.md` §3.5).
3. `kn-couple-lod`'s schedule cost and order: the domain couples' ordering has to be proved deterministic and fast.
4. Weather's GPU share (3.05 ms) against its first bids (4.3 ms): measure clouds and fog at 1080p High.
5. The flow view's 32 B records and impostor vs generated tubes (`flow-view-runtime.md` F0 decides).
6. Builder memory with the world loaded (≈ 5.4 GB typical, ≈ 5.6 GB worst with the mitigations, §3.5): measure on a
   100,000-part vehicle, with and without the distant rings unloaded.
7. World streaming at 4 MB a frame of upload: confirm hitch-free at highway speed.
8. ~~Hail damage: whether `kn-impact` takes hail, and at what rate.~~ It does, stone by stone (decisions §599).
9. `PatchSample.water_depth` composition cost in `kn-couple-terrain`.
10. Computers' static cost model: instruction counts to work units, calibrated once from C0's bench (the builder warns
    above 2,000 WU a frame a vehicle).
11. The core's default substeps: one at 240 Hz wherever the accuracy tests hold (decisions §27), and each row
    re-measured at it.

---

## 6. Decisions (settled)

**Settled by the parent agent on 2026-12-11** (the owner said "do whatever you think is best"):
(1) a vehicle whose computers' static cost is above **2,000 WU a frame** (2 P-core ms of work, from the cost model's
instruction counts, never measured time; restated 2026-12-12) shows a warning and its computers tick slower,
deterministically, never silently; the stress lab's S1 runs with the threshold raised to its own static cost, so the
scene measures the core at full rate (`computers.md` §7.2); (2) distant world rings unload while the builder is open,
**now the default** (§3.5; restated 2026-12-12); (3) `kn-luau` is one audited `unsafe` boundary crate, as PLAN 6.4
intends, listed in the rebuild's `CLAUDE.md`; (4) the 10,000 mass ratio stands (a technical choice, recorded in
decisions §19; Spikes R, A-250 and A-1000 passed it); (5) scene ids stay as they are, always written with their
design's prefix when cited across designs.

**Settled by the parent agent on 2026-12-12, under the owner's delegation of every game decision** (decisions §27):
- the simulation budget is in-game wall time under the background-load harness, work ≤ 32 P-ms plus a serial chain
  ≤ 6 ms, one substep at 240 Hz the basis, 1 WU = 1 P-core µs (§3.1);
- scene A is two tiers, A ≤ 2 ms and A-monster ≤ 5 ms a frame (PLAN §17.3);
- **`kn-platform-mac`** is an audited `unsafe` boundary crate for thread QoS, the activity assertion and MetalFX
  (§1.5; `rendering.md` §6.1), listed in the rebuild's `CLAUDE.md` with `kn-luau`; streaming and the sound director run
  at background QoS, the only class macOS keeps on efficiency cores;
- the G1 rebalance, the run-off seam, P3 and scene I as stress scenes, the LOD0 count from `lod.md`, tracks' links in
  the traction row, and memory while building (§2, §3.1, §3.5);
- the visual target by chip (`rendering.md`), the four fidelity additions (`docs/fidelity.md`), real track links at
  full detail, Blender for hand-made part assets only.

The questions this section used to ask (unlimited computers, memory while building, the `kn-luau` exception, the mass
ratio, scene ids) are all answered by the lists above. Everything else the designs asked was answered by the owner in
PLAN §25, taken as each design recommended, or decided by the parent agent under the owner's delegation.

---

## Pre-validation (2026-12-12)

Corrections from the pre-validation reports, applied to this file only where they change a budget, crate or seam row:
the simulation budget restated as busy work ≤ 40 / 50 P-ms and a serial chain ≤ 6 / 8 ms, measured under the
background-load harness with the budgets unchanged, the 8 ms wall figure assuming 4.0 P-units, audio's real-time load
named (§3.1; `prevalidate-frame-budget.md` item 8); the people row at about 0.6 ms for the player plus 6 workers at full
detail, taken from the reserve (§3.1; `prevalidate-person.md` item 7); B and F defined as standalone fleet gates with LOD
on (§3.1; `prevalidate-lod.md` item 24); `SIM_BUDGET_WU` a saved constant of about 50,000 (§3.1, §2); extraction ≤ 0.8 ms
as a gate and the simulation off the main thread (§3.2; items 9 and 1); the GPU rows read at MetalFX's internal
resolution (§3.3); memory rows for pipelines, fragmentation, the save snapshot, slab growth and live VMs (§3.5; items 7
and 18); `advance_calendar` takes `(duration, rate)` segments (§2; `prevalidate-damage-wear.md` item 16); the
`kn-platform-mac` boundary crate (§1.5); the thread plan named in open item 2 (§5; item 10). The owner-decision list in
§6 was settled later the same day (below).

Cross-cutting follow-up (2026-12-12), the items the per-design passes left to this file: the `ExternalRow` API the
machines need (an iterate-dependent bound, a lash deadband with a side bit, a zero-stiffness damper row), terrain's
one-sided kind and traction's series friction row, and the new 6-DOF bushing joint (§2; `prevalidate-machines.md`
corrections 15–16); `BodyDamping` folded into the articulated inertia, `AddedInertia` as a general 6 × 6 link inertia
that leaves `link.mass` alone, and `set_body_payload` with the momentum exchange `ṁ (v_in − v)`, a CoM offset, a full
inertia and the packed solver left resident (§2; `prevalidate-air-water-weather.md` corrections 2 and 20,
`prevalidate-terrain-digging.md` correction 9); the person's core primitives from `person.md` §2.2 as seam rows (§2);
the surface water and erosion row, 0.15 / 0.30 ms, from the reserve, now 0.05 ms (§3.1;
`prevalidate-air-water-weather.md` correction 23); the condition on the tyres, tracks and rail row, LOD on and one
substep (§3.1; `prevalidate-tyres-tracks.md` correction 26). All figures are the reports' estimates.

Consistency pass (2026-12-12), from `docs/research/design-consistency-check.md` and the parent agent's decisions
(`docs/decisions.md` §27): one basis for every budget row (in-game wall time under the background-load harness, one
substep at 240 Hz, 4.0 P-units, work ≤ 32 P-ms and chain ≤ 6 ms; C2, C12), work units as P-core µs with
`SIM_BUDGET_WU` ≈ 32,000 (C1), the G1 rows rebalanced within 8.00 ms with a work column (C3, C6, C16), P3 and scene I
outside G1 (C5, C16), the LOD0 count cited from `lod.md` (C4, S1), the run-off seam row and `water_depth`'s order (C13),
the computers' threshold in work units (C10), memory while building with the mitigations as defaults (C7), person and
vehicle LOD bands told apart (N3), and §6 settled with `kn-platform-mac` recorded (S7).
