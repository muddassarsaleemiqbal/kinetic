# Builder: the editor

Domain specification for the builder as the player uses it: the document it edits, placement on a grid and freely,
snapping to standard interfaces, stretch and shape handles, interference, symmetry, arrays, copy and paste, undo and
redo, sub-assemblies, the catalogue browser and part card, auto-sizing and companions for the easy start, bench
testing, the diagnostics view, the flow view hook, the engineering tools, and the agent player using it through the
same inputs. Part of the builder design; the master is [`builder.md`](builder.md). Plan sections 6.2, 12.2, 13.3,
14.3, 18.1a, 22.2, 22.5, 24.

Crates: `kn-assembly` (the document, edits, snapping, interference, sizing; headless, group `build`),
`kn-couple-build` (compiling a document into a live simulation, diagnostics back-traces), and `kn-builder` (the Bevy
interface, group `game`).

---

## 1. The document

The builder edits one **assembly**: a vehicle, a structure or a sub-assembly, which are the same kind of object
(catalogue "The levels of assembly").

```rust
pub struct Assembly {
    pub parts: BTreeMap<PartId, PartRecord>,        // sorted by stable id: deterministic iteration
    pub connections: BTreeMap<ConnId, Connection>,  // explicit port-to-port mates
    pub routes: BTreeMap<PartId, RouteDef>,         // builder-routing.md §2
    pub bodies: Vec<BodySurface>,                   // builder-body.md §1
    pub tree: AssemblyTree,                         // sub-assembly nesting, open interfaces
    pub links: Vec<Link>,                           // mirror and array links (§6)
    pub programs: Vec<ProgramRef>,                  // in-game computer programs, one file each (plan 6.4)
    pub meta: AssemblyMeta,                         // name, description, thumbnail, required mods
    next_id: u64,                                   // monotonic; ids are never reused
}

pub struct PartRecord {
    pub id: PartId,                 // u64, stable for the part's life, the key of its saved world state
    pub family: FamilyRef,          // family id + content hash
    pub values: ParamValues,        // quantised (builder-families.md §4)
    pub transform: Transform,       // position in integer micrometres, rotation as a canonical unit quaternion
    pub node: NodeId,               // its place in the sub-assembly tree
    pub inserts: Vec<(SocketId, PartId)>,
    pub finish: FinishRef,          // paint, decals
    pub label: Option<String>,
}

pub struct Connection {
    pub a: PortRef,                 // (PartId, port role such as "bellhousing" or "mount[2]")
    pub b: PortRef,
    pub fastening: Fastening,       // bolt class and size from the interface, weld, bond, clamp...
}
```

- **Design, not state.** The document holds the design. Runtime state (wear, damage, charge, fluid levels, bolt
  preload drift) belongs to the world save, keyed by `PartId` (`damage-wear.md` §3.6).
- **Ports are referenced by role,** not by index, so a family regenerating with more ports (another cylinder) keeps the
  other connections.
- **Positions in integer micrometres** in the assembly's root frame make saved files exact and transforms comparable
  without tolerance arithmetic; a rotation is normalised and canonicalised (`w ≥ 0`) on commit.

## 2. Placement

Plan 12.2: free placement at any angle with snapping, grids from 1 mm to 1 m.

- **Port snapping first** (§3): dragging a part looks for compatible ports in reach before anything else, because that
  is how real parts go together.
- **Surface placement:** the part's base sits on a face under the cursor, aligned to its normal, with a choice of twist
  in angle steps.
- **Grids** of 1 mm to 1 m, global or local to a reference part's frame, with the grid drawn only near the cursor.
- **Free placement** with angle snaps of 1°, 5°, 15°, 45° and 90°, axis and plane constraints, and alignment guides
  drawn from nearby edges, axes and ports as they come into line (snap-dragging, Bier 1990).
- **Numeric entry:** any move, rotation or parameter can be typed exactly; typing is ordinary keyboard input.
- **Measure:** distances, angles and clearances between any two features, shown as dimensions in the scene.
- **Career limits:** in career mode the workshop's bay bounds where parts may go, and each placement shows its cost
  (plan 12.2); in the sandbox there is no limit.

## 3. Snapping to standard interfaces

The connection standard (`connections.md`) decides what may join; the builder makes joining them effortless.

1. **Candidates:** while a part is dragged, each of its ports is tested against open ports within reach (24 pixels on
   screen and `max(50 mm, 0.2 ×` the part's size`)` in the world), found through a bounding-volume hierarchy of open
   ports and visited in stable-id order.
2. **Compatibility:** `mates(p, q)` returns `Ok` or a `Refusal` with its reason, by the mating table (`connections.md`
   §7): type, size, gender and standard. Ratings never refuse; they are diagnostics (§12).
3. **Alignment:** for a compatible pair, the transform that puts the two port frames face to face (normals opposed,
   origins coincident) with the clocking snapped to the nearest step the interface allows (a bolt circle's `360°/n`,
   a spline's tooth pitch, a free rotation for a round spigot).
4. **Choice:** the candidate with the least screen distance plus a small rotation penalty wins; the others are shown
   faintly so the player can cycle to them with one key.
5. **Secondary mates:** after the primary snap, every other pair of ports that now lies within the mating tolerance
   (0.1 mm, 0.5°) mates too (a gearbox's bell housing and its rear mount). Near misses (within 5 mm or 5°) are reported
   with the distance ("rear mount 3.2 mm low"), with an offer to close them by adjusting a stretchable parameter of
   either part (a 1-D root find on that parameter, as for handles, §4).
6. **Fit between:** a stretchable part dropped between two ports (a beam between two brackets, a shaft between a
   gearbox and an axle) solves its length or angle to mate both.
7. **Refusal on the cursor:** incompatible ports in reach are drawn greyed with their reason: "M10 flange on an M12
   pattern", "JIC 37° nut on an ORFS face", "12 V class plug in a 400 V socket" (`connections.md` §1). An adapter part
   that would make the mate is offered when one exists (adapters are parts).
8. **Fasteners appear at once:** the moment a mate forms, its bolts, seals, terminals or clamps are generated and drawn.

**Face-region ports** (a beam's flanges, a plate's face, a frame rail's web) accept an interface anywhere on the region
within its edge-distance rules; the connection then generates the holes on both parts.

## 4. Stretch and shape handles

Plan 18.2: drag handles, draw outlines, dial in values. A part is never scaled; handles change parameters.

- **Declared by the family** (`HandleDecl`, [`builder-families.md` §2](builder-families.md#2-data-layout)): a linear
  handle along an axis, a planar or radial handle, an angular handle, a count stepper, outline vertex and tangent
  handles, each bound to a parameter with a mapping from the handle's motion to the parameter's value.
- **The anchored side stays put:** the side of the part that is mated stays where it is, and the free side moves; a part
  mated on both sides offers only handles that keep both mates (or breaks the mate it would move, with a warning).
- **Live regeneration:** during a drag the worker regenerates the part at preview detail; the frame thread draws the
  last finished preview, so dragging never waits on generation (typically one frame behind at most). On release the
  part regenerates at full detail and its key enters the cache.
- **Limits:** a drag stops at a constraint boundary and the cursor says why, with the numbers
  ([`builder-families.md` §6](builder-families.md#6-validity-real-limits)).
- **Snapping on handles:** to standard series values where snapping is offered (tick marks along the handle show
  them), to touching a face, to reaching a port.
- **Readouts:** dimensions appear beside the handle in the engineering layer, or in the game layer while a modifier key
  is held (§9).
- **Counts step:** a handle bound to a count (cylinders, fins, cells) steps in whole units and regenerates; ports keep
  their roles ([`builder-families.md` §12](builder-families.md#12-edge-cases)).

## 5. Interference and attachment

- **Overlap is refused:** on commit, the moved parts are tested against their neighbours through the collision pieces'
  hierarchy; a penetration over 0.05 mm is refused unless the two parts are mated at a port that declares nesting (a
  hose over a spigot, a gasket between flanges). The overlapping region is highlighted.
- **During a drag**, overlap is shown in red but not refused, so a part can pass through others on its way.
- **Everything is attached:** every part must reach the root through structural connections (bolts, welds, clamps,
  mounts, bonds, hinges, pins). A part that does not is flagged "loose: will fall off" and is allowed only as cargo,
  which is placed through the load tools, not the builder.
- **Rigid groups** form from welded and bolted connections by union-find, as `kn-stress` scene I already does
  (`decisions.md` §17), and re-split incrementally on edits (measured at 0.08 ms on the 100,000-part scene).

## 6. Symmetry, arrays, copy and paste

- **Mirror:** a mirror plane (the vehicle's centre plane by default) with three modes: off, mirror-linked (placing or
  editing a part places or edits its mirror twin) and mirror-once (a one-off unlinked copy). Mirroring follows each
  family's `MirrorRule` ([`builder-families.md` §10](builder-families.md#10-mirroring-and-chirality)): chiral parts flip
  their handedness parameter; threads, fasteners, text and keying never mirror. Routes between mirrored ports are
  mirrored and re-resolved. Parts on the plane are their own twins.
- **Arrays:** linear, circular and along-a-curve arrays, linked so the count and spacing stay editable.
- **Copy and paste:** copies the selected parts with their internal connections and routes; connections to parts
  outside the selection are dropped and listed. The pasted group follows the cursor and snaps by its primary port. Paste
  works across vehicles. The clipboard holds the selection in the vehicle file's text form (§ [`builder.md` §5](builder.md#5-saves-sharing-and-mods)),
  so a group can be pasted into a message and back into another player's builder.
- **Large pastes** (10,000 parts) are applied as one transaction but generated and uploaded over several frames; the
  pasted parts show as proxies until ready.

## 7. Undo and redo

Plan 22.2: undo for everything.

- **An operation log.** Every change is an `Edit` (add, remove, set parameters, set transform, connect, disconnect, set
  route, body operations, tree operations, link operations...) that records its inverse when applied (the command
  pattern; Gamma et al. 1994). A drag, a paste or a sub-assembly swap is one transaction of many edits.
- **Checkpoints** every 256 transactions or 32 MB of log; the history is capped at 256 MB, dropping the oldest. Redo is
  linear: a new edit after an undo discards the redo branch.
- **Derived data is not in the log.** Meshes, routes' resolved paths after an auto-route, compiled simulations and
  diagnostics are recomputed from the document; their cache keys make an undo instant, because the old keys are still
  cached.
- **Replay is exact.** Applying a session's log to its starting document reproduces the final document byte for byte
  (`BLD-33`). The builder's "export build history" (an ordinary menu action) writes the log, which the agent player
  attaches to issues so a developer can replay exactly what happened.
- **Persistent collections are not used** for the document, because the common Rust ones are MPL-licensed, which
  `deny.toml` forbids; the log with checkpoints gives the same undo depth.

## 8. Sub-assemblies

Plan 6.2, 18.1a: save, reuse, swap; a front corner, a cab, a battery box, a cooling pack.

- **A sub-assembly is an assembly with open interfaces:** named ports it exposes ("bellhousing", "mount_left",
  "harness_main") and one **primary interface** that defines how it is placed. It is saved as its own file
  ([`builder.md` §5](builder.md#5-saves-sharing-and-mods)).
- **Placing one embeds a copy** with its provenance (the source's id and content hash), so a vehicle is self-contained
  and never changes because a library file changed. **Update from library** is an explicit action that shows what
  would change.
- **Nesting:** sub-assemblies nest; selecting a part shows its parent; a sub-assembly can be opened in place (the rest
  dimmed), edited and closed.
- **Swap:** the builder lists library sub-assemblies whose open interfaces match the placed one's (same names, codes,
  sizes and genders), places the chosen one by its primary interface, re-mates the secondary interfaces that fall within
  tolerance and lists the rest, and the diagnostics report the consequences ("new gearbox rated 450 N·m behind a
  600 N·m engine: weakest link"). This is how a bigger engine, another gearbox or another bucket goes in
  (plan 18.1a, the swap checks of `coverage.md`).
- **The library:** the 114 standard sub-assemblies (catalogue "Sub-assemblies"), the player's own, and mods'. Ready-
  builts are made of the same sub-assemblies (plan 6.2).
- **Kits:** any sub-assembly can become a build kit, delivered as loose parts with a generated step-by-step manual
  ([`builder-kits.md`](builder-kits.md)).

## 9. The catalogue browser and the part card

- **Browser:** families organised by system (the catalogue's categories), with search by plain words and synonyms
  ("light", "lamp", "headlight" all find `lamp`), plain-name presets first, a live turntable preview, and drag into the
  scene. Ranking is deterministic.
- **The part card, game layer:** the part's plain name and preset ("truck battery"), what it fits or does ("fits a
  pickup engine"), its status ("working", "not connected", "too thin for the winch — use the thicker one?"), its
  options and inserts in plain words ("long-life bulb: lasts longer, a little dimmer"), and its price in career mode.
- **The part card, engineering layer** (the setting, or the card's details button): every parameter with its unit and
  range, every derived value, ratings, the standards it follows with their sources, the datasheet details fields
  (catalogue "Two layers"), curves (a pump's flow against pressure), the model's stated accuracy (`validation.md` §5),
  and its bill-of-materials line.
- **Typed readouts:** every piece of text the builder shows is built through a `Readout` value tagged with its layer
  (`Game` or `Engineering`) and whether the player asked for it; this is what the first-hour audit checks
  ([`builder.md` §4](builder.md#4-two-layers-and-the-easy-start)).

## 10. Auto-sizing and companions

Plan 22.5 and 24: a new player picks "engine, 150 kW" or just "pickup engine", and the right parts follow.

- **Sizing recipes** are family data: given what the player asked for (a plain class such as "pickup", or a target the
  player typed such as 150 kW), the family's recipe searches its presets and continuous parameters for the lightest or
  nearest-preset solution that satisfies its constraints. For `engine_piston`: the use class sets a BMEP and a rated
  speed, the swept volume follows from `P = p_me V_s n / 2` (four-stroke), the cylinder count from the class's
  displacement per cylinder, and bore and stroke from its stroke-to-bore ratio, then the limits of
  [`builder-families.md` §7.3](builder-families.md#73-an-engine-by-bore-stroke-cylinders-and-layout) are checked.
- **Companions** are the family's `needs`, each with its own recipe and sources:
  - starter: cranking torque from the swept volume, compression and oil viscosity at the cold-start temperature
    (`machines-engines.md` cold start);
  - battery: cold cranking current from the starter's draw at −18 °C (EN 50342-1, SAE J537);
  - alternator: the vehicle's electrical load plus a margin;
  - cooling pack: heat rejection from brake power by fuel and aspiration;
  - fuel tank: from a range target; air filter: from the engine's air flow; exhaust: from gas flow; mounts: from mass
    and torque; and on to the gearbox, shafts and cables (sized as in [`builder-routing.md` §10](builder-routing.md#10-sizing-from-the-load)).
- **The result is a proposed sub-assembly** ("engine pack, pickup") with its ports mated and its lines auto-routed,
  shown as a ghost; one click places it. Everything stays editable afterwards, and nothing is hidden: it is ordinary
  parts.
- **Make it work:** for an incomplete build, the diagnostics list what is missing ("no starter", "nothing charges the
  battery") and offer the sized companion.
- **Friendly by default:** the game layer shows "fits" and "works"; the engineering layer shows each recipe's numbers
  and sources on request.

## 11. Bench testing in the builder

Plan 6.2: drive, lift and run on the bench without leaving the builder, with every network shown live.

- **Compile:** `kn-couple-build` lowers the assembly into solver handles (bodies and rigid groups, joints, ratio
  couplings, network nodes and elements, machine specs), the graph compiler of `machines.md` §2.3. A pickup compiles in
  `≤ 100 ms`; an edit recompiles only what changed (`≤ 5 ms` for a typical edit); a 100,000-part vehicle compiles in the
  background in `≤ 2 s` and is taken up without a hitch (`lod.md`'s deterministic uptake).
- **Bench modes**, each with the same simulation code as the world:
  1. **Power:** networks live, bodies held — switch circuits, run pumps, watch flows;
  2. **On a stand:** the vehicle held by a test stand (a world family anchored to the workshop floor); engines run,
     shafts, PTOs and pumps turn;
  3. **Rolling road or dyno:** driven wheels on rollers with a load;
  4. **Work test:** cranes lift and excavators dig test loads in the bay;
  5. **Drive out:** leave the bay into the world.
- **Editing while testing:** wiring and plumbing edits apply live in power mode (a topology change refactors the network
  deterministically); structural edits pause the bench, recompile and restart it from the design's fill state.
- **Scripted bench tests** (engineering layer; plan 24.2): a load step, a fault, a duty cycle, with plots, CSV export
  and saved results.

## 12. The diagnostics view

Plan 12.2 and 14.3: a live view that shows why something does not work, with the same visuals as the flow view.

- **Severities:** errors (the build cannot compile: overlaps, unmated required ports, refused values), warnings (it
  will fail or underperform: a link rated below its source, an undersized cable, a taut hose at full travel, an
  unsupported flange, a failed flex span, a closure that collides on its swing) and hints (an unwired input does
  nothing; a loose part).
- **Weakest link:** for every chain, the lowest rating in it is shown against what feeds it, before the first test
  drive (`connections.md` §1).
- **"Why doesn't this work?":** select a lamp, a wheel or a cylinder and the builder traces the energy chain backwards,
  domain by domain, through the compiled graph — the same chain the flow view lights for "following the energy"
  (plan 14.4a) — to the first broken element: an open fuse, an unwired input, a switch off, a closed valve, an empty
  tank, a flat battery, a slipping clutch, a missing shaft. The chain lights up, the break pulses, and a plain hint with
  a fix is shown.
- **Static and live:** before the bench runs, the trace uses connectivity and ratings; on the bench, the solvers' live
  values.

## 13. The flow view and point-and-read in the builder

- **The builder supplies the geometry the flow view draws** (`kn-flowview`, plan 14.4a): route segments keyed by
  network element, shaft bodies with their ratio couplings, tank and chamber volumes, valve passages. So pulses and
  particles always travel inside their own cable or hose.
- **Point and read:** hovering a cable, hose, shaft or port shows its live values (V, A, W; bar, L/min, °C; rpm,
  N·m) in the engineering layer, and a plain status ("working", "no power", "hot") in the game layer.

## 14. Engineering tools in the builder

For the opt-in layer (plan 24.2):
- **Schematics** drawn from the assembly in IEC 60617 (electrical) and ISO 1219 (fluid power) symbols, laid out by
  layered graph drawing (Sugiyama, Tagawa and Toda 1981) with orthogonal connectors; editing the schematic edits the
  build and the reverse.
- **Lists:** a bill of materials with ratings, a cable schedule, a hose and fitting list, tube bend tables, a fastener
  list with torques.
- **Exports:** CSV, SVG and PDF.

## 15. The agent player in the builder

The agent player uses the builder exactly as a person does: it sees rendered frames and presses keys and the mouse
(plan R20, 13.3). The builder is designed so that this works:
- **Everything reachable by visible controls** and a documented, rebindable key map (plan 12.3); a command palette finds
  any action by name.
- **Every state visible when selected:** the part card, the diagnostics list and, in the engineering layer, the handle
  readouts show everything the builder holds about a selection, so what the agent verifies is what a player can see.
- **Precise input:** numeric fields accept typed values, so exact builds do not depend on pixel-perfect dragging.
- **Reproducible views:** frame-selection and standard-view shortcuts give repeatable camera framings for screenshots.
- **No wall-clock behaviour:** tooltips and hover states appear after a fixed number of frames, animations run by
  frame count, so a session replays the same way.
- **Builder lab tasks** for the agent: build a frame from beams; stretch a window on a curved body; route a harness and
  hide it; build the Pickup's chassis, engine, driveline and body by hand (the Phase 2 exit); swap a gearbox pack; start
  the engine on the stand; find a planted fault with the diagnostics view; exercise every family through its handles in
  the parts lab.
- **Issues** carry the build stamp, the steps, the frames and the exported build history (§7).

## 16. Interface style

Plan 22.2: clean and premium, direct manipulation, clear handles, undo for everything, nothing hidden behind text.
- **Direct manipulation** (Shneiderman 1983): parts are moved, stretched and joined by hand in the scene; panels
  support, never replace, the scene.
- **Targets sized for the hand:** handle hit areas at least 24 pixels at 1080p (Fitts 1954), hover states on every
  handle, the active handle's axis drawn.
- **Progressive disclosure:** the engineering layer's depth opens on request (Nielsen 1994), never by default.
- **Calm motion:** transitions of 150 to 250 ms, counted in frames; no modal dialog for a common action.
- **One typeface, one icon set** shared with the parts' labels and screens
  ([`builder-design-language.md` §5](builder-design-language.md#5-labels-markings-typeface-and-icons)).

## 17. Edge cases

| Case | Behaviour |
| --- | --- |
| No compatible port in reach | Falls back to surface or grid placement |
| Generation lags a drag (a heavy engine) | The last preview or a bounding proxy is drawn; the frame never waits |
| A part with connections is deleted | Its connections are removed and listed; routes left without an end are drawn red; one undo restores all |
| A mirror-linked twin is edited directly | Edits both; breaking the link is explicit |
| A paste needs a family the vehicle lacks (a mod) | The paste places what it can and names the missing families |
| A sub-assembly swap leaves interfaces unmatched | The swap completes; the unmatched interfaces are listed for the player |
| The bench is running when a structural edit is made | The bench pauses, recompiles and restarts from the fill state |
| A career workshop is too small for the build | Parts outside the bay are refused with the bay's limit shown |

## 18. Validation cases

| ID | Case | Pass |
| --- | --- | --- |
| `BLD-31` | Snapping: every compatible pair type mates from random approach poses with zero gap; every incompatible pair refuses with the right reason | exact frames (`≤ 1 µm`, `≤ 1 µrad`); 100 % correct reasons |
| `BLD-32` | Interference: the overlap test against exact convex distance on random part pairs | no missed overlap over 0.05 mm; no false refusal under 0.04 mm |
| `BLD-33` | Undo, redo and replay: random sessions of 10,000 edits | undo-all returns the starting document byte-identical; replay reproduces the end byte-identical |
| `BLD-34` | Sub-assembly swaps: the swap checks in `coverage.md` (engine, gearbox pack, bucket, corner) as scripted builds | every swap mates through its interfaces and reports the stated consequences |
| `BLD-35` | Auto-sizing companions for three engines (a 75 kW car, the Pickup's 205 kW diesel, a 400 kW crane diesel) | starter, battery, alternator and cooling sized as the hand calculations on their design sheets |
| `BLD-36` | Diagnostics: 20 faults planted in a Pickup (open fuse, missing earth strap, reversed hose, closed valve, unwired input...) | each traced to its first broken element |

## 19. References

- Bier, E. A. "Snap-dragging in three dimensions." *Symposium on Interactive 3D Graphics*, 1990.
- Shneiderman, B. "Direct manipulation: a step beyond programming languages." *IEEE Computer* 16(8), 1983.
- Fitts, P. M. "The information capacity of the human motor system in controlling the amplitude of movement." *Journal
  of Experimental Psychology* 47(6), 1954.
- Nielsen, J. *Usability Engineering.* Morgan Kaufmann, 1994 (progressive disclosure).
- Gamma, E., Helm, R., Johnson, R., Vlissides, J. *Design Patterns.* Addison-Wesley, 1994 (command pattern).
- Sugiyama, K., Tagawa, S., Toda, M. "Methods for visual understanding of hierarchical system structures." *IEEE
  Transactions on Systems, Man, and Cybernetics* 11(2), 1981.
- EN 50342-1 and SAE J537 (starter batteries); IEC 60617; ISO 1219-1.
