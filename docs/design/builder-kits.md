# Builder: build kits and their step-by-step manuals

Domain specification for build kits: a ready sub-assembly delivered as its loose parts with a manual the player flips
through while building it. Each step shows the next part, where it goes and why, checks that it is placed and connected
right, and the kit ends working on the bench. Part of the builder design; the master is [`builder.md`](builder.md).
Plan sections 22.5 and 24.3 (owner, 2026-12-11, commit `6427cea`; an idea seen in another building game and taken only
as an idea: our kits, manuals and look are our own).

Crates: `kn-kit` (the kit data, the manual generator, step checks; headless, group `build`) and the manual's interface
in `kn-builder`'s `kit/` feature folder. Kits are made of the same sub-assemblies as everything else
([`builder-editor.md` §8](builder-editor.md#8-sub-assemblies)).

---

## 1. What a kit is

- **A target:** a sub-assembly, the finished design, with its open interfaces (a lamp and relay on a board; a starter
  circuit on a test frame; a hydraulic cylinder rig; an air-brake circuit; a genset with its load bank).
- **A start:** the fixture it is built on (a test board, a workbench, a test stand, a vehicle in the bay) and any parts
  already in place (the board, the frame, the vehicle).
- **The loose parts:** the target's modules, delivered as a parts tray in the builder or a crate in the workshop.
- **A manual,** generated from the target's own data (§3), with optional author notes (§8).
- **Goal checks:** the bench tests that prove the kit works (§5).
- **What it unlocks:** a guided lesson (plan 24.3), a career reward, or nothing (a player's own kit).

Kits stay true to the catalogue because the manual is never written by hand from scratch: it is derived from the
sub-assembly, so a part that changes in the catalogue changes in its manual.

## 2. Data model

```rust
pub struct KitDef {
    pub id: KitId,
    pub name: TextKey,                    // plain words: "Lamp and relay"
    pub summary: TextKey,                 // one sentence on what it teaches or builds
    pub level: KitLevel,                  // First steps, Workshop, Advanced, Expert
    pub target: SubAssemblyRef,           // the finished design, by content hash
    pub fixture: Option<FixtureRef>,      // where it is built (a world family: board, bench, stand, bay)
    pub preplaced: Vec<PartId>,           // target parts already in place at the start
    pub overrides: Vec<StepOverride>,     // author edits to the generated manual (§8), validated
    pub goals: Vec<GoalCheck>,            // §5
    pub lesson: Option<LessonRef>,        // plan 24.3: explain-mode prompts and lesson text
    pub reward: Option<RewardRef>,        // career
}

pub struct Step {                          // generated, cached by the target's content hash
    pub index: u16,
    pub chapter: ChapterId,               // from the sub-assembly tree ("Power side", "Control side")
    pub actions: Vec<Action>,             // one to three: place a module, route a line, a procedure
    pub needs: Vec<StepIndex>,            // precedence (§3.2): which steps must be done first
    pub view: ViewSpec,                   // the illustration's camera and what is ghosted (§6)
    pub instruction: TextKey,             // one sentence: "Fit the relay to the board."
    pub why: TextKey,                     // one sentence: "It lets the small switch control the lamp's big current."
    pub tools: Vec<ToolFamilyRef>,        // derived from the actions' fastenings (spanner across flats, crimper)
    pub checks: Vec<StepCheck>,           // §4
}

pub enum Action {
    Place { part: PartId, primary: PortRef },          // the module, mated at its primary port; its fasteners follow
    Route { line: PartId },                            // a cable, hose or tube between its two port roles
    Procedure { kind: ProcedureKind, at: PartId },     // fill, bleed, set a relief valve, torque, charge, label
}
```

The kit file stores the `KitDef` and the target; the step list is derived and cached, never the source of truth.

## 3. How the manual is generated and ordered

### 3.1 Assembly by disassembly

The build order is found the way assembly planners find it: by taking the finished assembly apart (Homem de Mello and
Sanderson 1991; Wilson and Latombe 1994). Starting from the complete target, the generator repeatedly removes a part
that can come off, and the reverse of that removal order is a build order that is guaranteed to be physically possible.
A part can come off when:
- **it is free to move:** it can be withdrawn along its primary port's normal (and, if blocked, along the few other
  directions its family allows) without its swept collision pieces touching any part still present — a non-directional
  blocking test restricted to the mating directions;
- **its tool can reach:** every fastener of its connections has the tool's access volume clear (a spanner's swing, a
  socket's extension, a crimper's jaws), from the fastener set's tool data;
- **its lines are gone:** a module is removed only after the cables and hoses on it, so in the build they come after both
  their ends;
- **domain rules allow it**, from real practice: on the way back in, a battery's negative is connected last (and
  disconnected first); fluids are filled and bled only after every joint of their circuit is made; a relief valve is set
  after the circuit is filled; a high-voltage connector is mated only with the system isolated.

If no part can come off at some point (a captive part, two parts that must go in together), the generator reports the
group, and the author marks it as delivered pre-assembled or as one combined step (§8). The validator refuses a kit
that cannot be ordered.

### 3.2 Choosing among the possible orders

Many orders are possible; the manual should read the way a good printed manual does (Agrawala et al. 2003):
- **Structure first, then components, then lines, then procedures, then tests,** within each chapter.
- **Chapters follow the sub-assembly tree** ("Mount the board", "Power side", "Control side", "Test"), so the player
  builds one functional group at a time.
- **Locality:** among the parts that may go next, prefer the one closest to the previous step's part, so the view moves
  little.
- **Grouping:** identical actions on identical parts in one place form one step with a count ("Fit the four lamps").
- **Short steps:** at most three actions per step; a lamp and relay runs to about 12 steps, a starter circuit about 20,
  a genset with its load bank about 80 to 120 in a dozen chapters.
- **Deterministic:** a topological sort of the precedence graph with these priorities and ties broken by stable part
  id, so the same kit always gives the same manual on every machine.

### 3.3 Instruction and "why" text

- **Instructions** come from templates keyed by the action and the part's role ("Fit the {part} to the {parent}",
  "Run a {line} from the {port A} to the {port B}"), with port roles named as the part names them (terminal 30, port P).
- **"Why" lines** come from the part's role in the compiled circuit (the graph of `kn-couple-build`), with role
  templates in each family's data ("A fuse protects the cable from overheating"; "The relay lets the small switch
  current control the lamp's big current"; "The check valve holds the load when the pump stops"). The author may
  replace any line (§8).
- **Plain words in the game layer;** in the engineering layer each "why" can open the numbers and the equation behind
  it, using the explain mode of plan 24.3 ("The relay coil draws 0.15 A at 12 V; the lamp draws 4.6 A").
- **Localised** through the game's text system; author text stays in the author's language.

## 4. Step checks

Each step has checks derived from the target, evaluated after every edit (≤ 0.2 ms per step):
- **Placed:** a part of the target's family and preset is present and mated to the same port roles as in the target.
  Checks are by connection, not by position, so a part that is mated right is right wherever the fixture sits. An
  author may allow equivalents (any bulb of the same category, any cable of the same size or larger).
- **Connected:** every connection the step makes exists, with its fastening; on foot, a bolted joint's torque comes
  from the person's spanner (`person-motion-interaction.md`'s real-port hand tools).
- **Routed:** a line joins the same two port roles, of the target's class and of the same size or larger.
- **Procedure done:** a fluid level within its band, no air left in a bled circuit, a relief valve set within its
  tolerance, a battery charged, read from the bench's live values.

Feedback is immediate and specific:
- a tick on the step when its checks pass, and the manual offers the next page;
- a mismatch named from the port roles: "The red cable goes to the relay's terminal 30, not 87";
- **the player is never blocked.** Everything is real: a kit may be wired wrong, and the bench will show what that does
  (a blown fuse, a cylinder that will not move). The manual simply does not tick that step, and the diagnostics view
  ([`builder-editor.md` §12](builder-editor.md#12-the-diagnostics-view)) explains.
- **Out of order is fine** when precedence allows: the manual tracks the set of completed steps, not a cursor.

## 5. The goal: working on the bench

The last chapter runs the kit on the bench, with the same simulation as the world
([`builder-editor.md` §11](builder-editor.md#11-bench-testing-in-the-builder)). Goal checks are chosen by the author
from templates bound to parts of the target, or written as a bench script:
- "the lamp lights when the switch is on" (the lamp's current within its band at the battery's voltage);
- "the starter cranks the engine" (crank speed above the engine's minimum cranking speed);
- "the cylinder extends fully and holds" (full stroke within a time, no drift over a minute);
- "the reservoirs reach cut-out pressure and the brakes apply" (air-brake kit);
- "the set carries each load-bank step within its band" (ISO 8528-5 performance class for a genset kit).

When every goal passes, the kit is complete: the lesson is marked done, the career reward is granted, and the finished
sub-assembly is the player's to keep, edit and reuse.

## 6. The manual: a booklet you flip through

The manual's look follows the clean premium interface (plan 22.2): it reads like a well-made printed manual, but every
picture is live.
- **A page per step:** a large step number; the illustration; one instruction line; one "why" line; a strip of the loose
  parts the step uses (highlighted in the parts tray at the same time); a strip of the tools it needs; the check state.
- **Live illustrations, never images:** each page renders the kit's real current state from the step's chosen viewpoint
  at reduced resolution, with the next part ghosted at its place, an arrow along its insertion direction, and callouts
  naming parts and port roles. The viewpoint is chosen to show the new part's mating ports with the least occlusion and
  the least change from the previous page's view (Agrawala et al. 2003); assemblies that hide the new part use an
  exploded or cutaway view of the parts around it (Li, Agrawala, Curless and Salesin 2008).
- **Flipping:** page turns animate over about 200 ms (counted in frames); keys, the mouse wheel over the manual, and a
  chapter bar for jumping; the manual can be docked at the side, floated or opened full page.
- **"Show me":** clicking the illustration flies the builder's camera to the same view in the scene, with the same ghost
  and arrow drawn there.
- **On foot:** in the workshop, the same manual is a booklet the person holds and pages through with their hands; its
  pages show the same live pictures.
- **Readable at a glance:** one typeface and icon set, the highlights in the flow view's colour-blind-safe palette, text
  sizes that follow the game's accessibility setting.
- **No unrequested numbers:** in the game layer, the manual uses plain names; names that contain a size (a "12 V
  battery", a "13 mm spanner") are names, not readouts ([`builder.md` §4](builder.md#4-two-layers-and-the-easy-start)).

## 7. The agent player builds kits through the same inputs

The agent player sees only the screen and uses only keys and the mouse (plan R20). For a kit it:
- reads the manual's page from the rendered frame: the step number, the instruction, the ghosted part and the
  highlighted part in the tray;
- drags that part from the tray into the scene and lets it snap, or uses "show me" and places it there;
- routes the step's lines, runs its procedures, and watches the tick appear;
- flips the page with the keys, and at the end runs the bench and watches the goals pass;
- files anything that blocks a player: a ghost that points to the wrong place, a check that does not tick when the part
  is right, an illustration that hides the part, a "why" line that is wrong, an order that cannot be built.

Separately, the kit validator (`BLD-37`) proves each shipped kit headlessly by following its own steps with the
document's edit operations. That is a data check in CI, not the agent player, and not a side door into the game.

## 8. Authoring and sharing

- **Make a kit** from any sub-assembly in the builder: choose the fixture and the parts already in place, choose goal
  checks from the templates (or write a bench script), and the manual is generated at once.
- **Edit the manual:** reorder steps (the generator refuses an order that breaks precedence, and says which part is in
  the way), merge or split steps, mark groups as delivered pre-assembled, replace instruction and "why" lines, add notes
  and callouts. Overrides are stored against stable part ids and port roles.
- **Play it** before sharing: the author builds the kit from its manual like a player.
- **Saved as a kit file** ([`builder.md` §5](builder.md#5-saves-sharing-and-mods)) holding the target sub-assembly and
  the `KitDef`; shared as a file like vehicles and sub-assemblies; mods can ship kits and lessons.
- **Staying true:** when a family in the target changes (its content hash), the manual regenerates; overrides that no
  longer apply are listed for the author, and a shared kit whose target no longer validates is refused with the reason.
- **Shipped kits** cover the lessons of plan 24.3 and the first steps of plan 22.5: lamp and relay (Ohm's law and a
  relay latch), horn, charging circuit, starter-motor circuit, direct-on-line and star-delta motor starters, hydraulic
  cylinder rig, log splitter, load-sensing circuit, compressor with receiver and an air-line drop, air-brake circuit with
  bleeding, off-grid solar set, small generating set with its load bank, synchronising two sets.

## 9. Budgets

| Operation | Budget |
| --- | --- |
| Generate a manual for a 300-part kit | `≤ 0.5 s` in the background |
| Generate a manual for a 2,000-part kit (a 250 kVA set with its load bank and cables) | `≤ 5 s` in the background |
| Evaluate all step checks after an edit | `≤ 0.2 ms` per step, only steps touched by the edit |
| Draw the manual's live illustration | `≤ 1.5 ms` GPU at High, only while the manual is open (a second view at reduced resolution) |
| Kit progress in a save | a bit set of completed steps and the kit's id |

## 10. Edge cases

| Case | Behaviour |
| --- | --- |
| The player uses a compatible but different part | Ticks if the author allows equivalents; otherwise the step stays open and names the difference |
| The player adds parts the kit does not have | Allowed; the manual ignores them unless they block a later step, which it says |
| The catalogue changes during a build | The kit keeps its cached manual until the build finishes, then regenerates |
| A part cannot be removed in the disassembly | The generator names the group; the author marks it pre-assembled or combined |
| A tool the player does not own (career) | Listed on the kit's cover page before the build starts |
| Undo goes back across a step | The step's tick clears; the manual returns to that page |
| A wrongly wired kit damages a part on the bench | The damage is real; the kit can be repaired or its spare parts bought, as anywhere in the game |

## 11. Validation cases

| ID | Case | Pass |
| --- | --- | --- |
| `BLD-37` | Every shipped kit, followed headlessly from its start by its own steps: each step's checks fail before and pass after its actions, every insertion is collision-free, and the goals pass on the bench | zero failures |
| `BLD-38` | Manual generation is deterministic: every shipped kit's step list on 1 and 10 threads | identical |
| `BLD-39` | The agent player builds five shipped kits from their manuals through the screen and inputs only (Gate) | every kit completes; zero open blocking issues |

## 12. References

- Agrawala, M., Phan, D., Heiser, J., Haymaker, J., Klingner, J., Hanrahan, P., Tversky, B. "Designing effective
  step-by-step assembly instructions." *ACM Transactions on Graphics* 22(3), SIGGRAPH 2003.
- Li, W., Agrawala, M., Curless, B., Salesin, D. "Automated generation of interactive 3D exploded view diagrams." *ACM
  Transactions on Graphics* 27(3), SIGGRAPH 2008.
- Homem de Mello, L. S., Sanderson, A. C. "Representations of mechanical assembly sequences." *IEEE Transactions on
  Robotics and Automation* 7(2), 1991.
- Wilson, R. H., Latombe, J.-C. "Geometric reasoning about mechanical assembly." *Artificial Intelligence* 71(2), 1994.
- ISO 8528-5 (generating set performance classes).
