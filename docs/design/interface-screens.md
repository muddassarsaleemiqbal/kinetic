# Interface: screens, the HUD, loading and the first run

Part of the [interface design](interface.md). Every screen the player meets, how they connect with no dead ends, the
small HUD and when it shows, boot and loading inside the plan's budgets (menu under 5 s, world under 15 s, §22.4), and
the first run from launching the app to driving the Pickup on the first contract within minutes (§22.5). Crates:
`kn-menu`, `kn-hud`, `kn-map-ui`, `kn-photo`; career content in `kn-career-ui` (`career.md` §7). Every screen is built
from `kn-ui` components ([`interface-visual.md`](interface-visual.md) §8).

---

## 1. The screen graph

Screens are nodes of one graph held as data in `kn-ui-core`; Back is an edge on every node, and a CI check proves that
every screen is reachable, every screen can reach the main menu and Quit, and no screen is a trap (`UI-05`).

```text
Launch ─► Splash ─┬─► (first launch) Welcome card ─┬─► Loading ─► World: the career's first contract
                  │                                ├─► Sandbox setup ─► Loading ─► World
                  │                                └─► Settings
                  ├─► (after a crash) Recovery card ─► Loading ─► World  |  Main menu
                  └─► Main menu
                        ├─ Continue ───────────────────────────────► Loading ─► World
                        ├─ New game ─► Setup: Career | Sandbox | Lessons ─► Loading ─► World
                        ├─ Load ─► Save browser ─────────────────────► Loading ─► World
                        ├─ Labs (owner builds during development) ───► Loading ─► Lab
                        ├─ Settings ─► Display and graphics | Controls | Audio | Accessibility | Assists and hints | Gameplay
                        ├─ Manual
                        ├─ Credits and licences
                        └─ Quit

World ── Esc ─► Pause ─┬─ Resume
                       ├─ Save | Load (save browser)
                       ├─ Settings
                       ├─ Manual
                       ├─ Photo mode
                       ├─ Main menu (autosaves first)
                       └─ Quit (autosaves first)
World ── keys ─► Phone (glance, or full screen when stopped) ─► Contracts | Messages | Map | Fleet | Bank | Camera
World ── keys ─► Map (full screen) | Flow view lenses | Photo mode | Builder (in an owned bay, or anywhere in sandbox)
```

**Rules:**
- **One back stack.** `Esc` closes the topmost thing first (a tooltip, a popover, a panel, the phone, a full-screen
  view); with nothing open in the world it opens pause; in pause it resumes. `Esc` cannot be rebound
  (`interface-input-engineering.md` §2.3).
- **No modal stacks.** At most one dialog at a time, only for irreversible actions (overwrite a save, sell a machine),
  with the safe choice focused.
- **Quit is never trapped.** `⌘Q` autosaves and quits from anywhere, waiting only for a save already being written
  (with a "Saving…" line), never asking "are you sure" (autosave makes it safe; Apple HIG, *Quitting*).
- **Every transition is the `long` or `medium` motion** (`interface-visual.md` §5); input goes to the destination at
  once.

---

## 2. The HUD

The world shows almost everything (`interface.md` §3). The HUD is a **closed list** of elements, each with the reason
the world cannot show it; adding one needs a design change, not a commit.

| Element | Why the world cannot show it | Shows when | Hides when | Place |
| --- | --- | --- | --- | --- |
| **Aim dot** | Marks the point a person is looking at with the mouse captured | First person, mouse in look mode | Cursor mode, photo mode, clean screen | Centre; 4-point dot, a 16-point ring over an interactive part |
| **Control label** | Names what the hand is about to touch | The aim rests 12 frames on a control or item | The aim leaves it; after use, it fades over 9 frames | Beside the aim dot, right and below |
| **Goal line** | The game's own objective (career, lessons) | A goal starts or changes; a hint is active; the player presses the goal key | 10 s after a change when no hint is active (it stays during guided steps) | Top left, `subhead`, 1–3 lines |
| **Hint list** | A start procedure or a fix, step by step (plan §12.3) | A hint starts (the start hint when entering a cab with hints on; a diagnostic hint the player asked for) | Its steps are done, or the player dismisses it | Anchored to the windscreen edge in the cab (`career.md` §2.1); beside the object on foot |
| **Hint marker** | Points to the real control or part a hint step needs | With its step | With its step | A soft ring on the part in the world; an edge arrow when it is off screen |
| **Control tips** | Teaches the keys the first time an action is possible | First time per profile that an action is available (walking, entering a cab, the phone) | After the action is used, or 3 tips seen | Bottom left, keycaps and a few words |
| **Notifications** | Events the player is not looking at (a contract update, an autosave, a remote alarm read on the phone) | The event | After their reading time (below); hovered ones wait | Top right, at most 3 stacked |
| **Captions** | Sounds the player may not hear (`sound-runtime.md` §4.3) | Captions on and a captioned sound plays | 1.5 s after the sound ends | Bottom centre, above the repeater |
| **Instrument repeater** | Outside cameras hide the gauges (`interface.md` §3; owner Q3) | The assist is on and the camera is outside the cab | First person; photo mode; clean screen | Bottom left, a slim strip |
| **Point-and-read tag** | Values on what the cursor is over (plan §14.3; `flow-view.md` §3.2) | Hover in the flow view, the builder, or with a tool | Hover ends | Beside the cursor |
| **Performance overlay** | Asked for (`F3`) | `F3` | `F3` | Top left; the goal line moves below it |
| **Build stamp** | The agent player's and owner's reports need the build on every frame (plan §13.3) | Always, except in photo captures | Photo captures | Bottom right, `micro`, `text-3` |

**Reading time** for a notification: the longer of 4 s and 2 s + 0.3 s a word, times the accessibility multiplier
(1× to 3×), counted in frames (Game Accessibility Guidelines: "allow text to be paused and resumed", "give enough time").
Bursts fold: five similar notifications become one line ("5 contract updates"), and a storm's outage burst becomes
one summary (`interface.md` §12, UI-M4). Every notification is kept in the phone's Messages.

**A clean screen** key hides all of the HUD except captions and safety warnings; photo mode hides everything.

**Layout sketch at 1920 × 1080 points:**

```text
┌───────────────────────────────────────────────────────────────────────────────────────┐
│ Goal: Collect the farm's tipping trailer                          ┌─ notification ──┐   │
│                                                                   └─────────────────┘   │
│        ┌ Start the engine ─────────┐                                                    │
│        │ ✓ Key to ON               │  (anchored to the windscreen edge)                 │
│        │ › Wait for the glow lamp  │                                                    │
│        │   Turn the key to START   │                                                    │
│        └───────────────────────────┘          ◦  Ignition switch · scroll to turn      │
│                                                                                         │
│                                                                                         │
│                              [ Relief valve blowing, left ]                             │
│ ▸ W A S D  walk                                                         build 1a2b3c4   │
└───────────────────────────────────────────────────────────────────────────────────────┘
```

Nothing in the central 40 % except the aim dot, its label and transient prompts (`UI-07`).

---

## 3. Screens

### 3.1 The main menu

- **Background:** a still of the place where the player last was, captured at the last save, with a slow drift
  (0.5 % a second, none with reduce motion); on the first launch, a shipped still of the career's base rendered by the
  game itself. Never a live world: it would cost the 5 s budget and the GPU (`interface.md` §7.2).
- **Content:** the wordmark; **Continue** as the primary action, with the save's place, game time and a thumbnail;
  then New game, Load, Labs (owner builds during development), Settings, Manual, Credits, Quit. Keyboard: arrows and
  `Enter`; `Esc` does nothing here except close a submenu.
- **Prefetch:** while the menu is up, the last save's header and the terrain tiles nearest its player position are
  read at low priority on a worker (within the machine's job cap), cancelled the moment the player picks anything
  else, so Continue usually loads well inside 15 s.

### 3.2 New game

| Mode | What is asked | What is filled in |
| --- | --- | --- |
| **Career** | The start (`career.md` §14.2 Q1: the small start by default, the others if the owner chooses them); the company name, prefilled with a generated name and editable later on the office computer | The region, the base, the season (spring), hints on, engineering details off |
| **Sandbox** | The place to start (a map with the places; the default is the workshop yard), season, time of day, weather; the ready-built to take out (the seven ready-builts, `CLAUDE.md`), with its variants (for example manual or automatic gearbox, a real assist device) | Unlimited parts, build anywhere (plan §12.2) |
| **Lessons** (Phase 6) | The lesson, from a list grouped by system (`flow-view-energy-engineering.md` §2.3; `computers-programming.md` §8) | Everything the lesson needs |

One screen, three tabs, a preview on the right (the start place's still and one plain line about the mode), and one
primary button. No difficulty setting: the game is real by default, and assists and hints are settings, not a level.

### 3.3 Load and save

- **The save browser:** a grid of save cards (thumbnail, company or sandbox name, place, game date and time, play time,
  the real date) with autosaves grouped under their save; sort by date; type to find. `Enter` loads.
- **Saving:** quick save `⌘S` and autosave are written in the background without a hitch (plan §22.4); a "Saved" toast
  confirms. A failure (disk full) says so plainly with what to do.
- **Deleting** moves a save to Recently deleted, restorable for 30 days of real time (the one wall-clock use here; it
  never touches the simulation).
- **Old saves:** saves are versioned from the Pickup slice on (`PLAN.md` §13.1: formats change freely until the Phase 3 Pickup slice; after it, saves and vehicle files carry a version and are upgraded automatically). Before that slice, a save the build cannot open shows "Made by an older build" with both build
  stamps, never a crash.

### 3.4 Settings

Fast, clear and complete, with every setting explained and a preview where it helps (plan §22.2).

**Every page has** a search field (`⌘F` finds any setting by words and synonyms), rows of label + control + one-line
explanation, **Restore defaults** for the page, and changes that apply **live** (no Apply button). Display mode changes
keep a 15-second "Keep these settings?" countdown (900 frames) that reverts if not confirmed (Apple HIG; Game
Accessibility Guidelines). In the engineering layer each row gains a technical line.

| Page | Settings |
| --- | --- |
| **Display and graphics** | Quality: Low, Medium, High, Ultra (`rendering.md` §2.1), detected at first run (High on the owner's M4), "Custom" when a row differs; window mode (windowed, native full screen), display, frame-rate limit, render scale; then the per-subsystem rows (shadows, global illumination, clouds, fog, ocean, smoke) each with its effect on speed as Small, Medium or Large. **Preview:** the paused world re-rendered once at the new setting on the right half (one frame, then frozen again); engineering layer adds `rendering.md` §2.1's GPU estimate per tier and the measured frame time |
| **Controls** | Bindings by context with search and conflict handling; mouse sensitivity for looking, for the hands on controls and for the builder; invert vertical look; mouse steering on or off (`person-physiology-camera.md` §2.3); hold or toggle for each held action; profiles; import and export of binding files (`interface-input-engineering.md` §1–§2) |
| **Audio** | Output (speakers, headphones, the Mac's speaker) with a test tone (never in silent runs); volumes: overall, engines and machines, world, interface, phone and voices; loudness range (Night, Standard, Wide); soften harsh sounds; mono; latency offset for Bluetooth headphones (`sound.md`, `sound-runtime.md` §4.3) |
| **Accessibility** | Text size, UI scale, contrast (standard, high), colour vision, reduce motion, photosensitivity limiter (`flow-view.md` §10.2 Q2), camera comfort (head movement, field of view, motion blur: `person-physiology-camera.md` §2), captions (on, size, background, direction), notification reading time, hold-to-toggle for all held actions. **Preview:** text and palette samples beside the controls |
| **Assists and hints** | Start hints (on, brief, off); goal line (always, on change); control tips; interaction labels; instrument repeater (owner Q3); diagnostic hints in plain words. A line explains that assists such as an automatic gearbox, autopilot or hover-hold are real devices chosen with the vehicle or fitted in the builder (plan §12.3), not settings |
| **Gameplay** | Engineering details (off by default, plan §24); units per quantity (`interface-input-engineering.md` §7.3); autosave interval; theme (dark, light, follow the system); language (`interface.md` §13.3 Q4) |

### 3.5 Pause

Pause stops the simulation in every mode (`interface.md` §13.2 T7) and freezes the world to a blurred still. It shows
the place, the game time and the autosave state, and the actions in §1. Main menu and Quit autosave first.

### 3.6 The phone and full-screen presentations

The phone is a hand-held item and the contract board (`career.md` T12); the interface gives it its shell.
- **One implementation, two presentations.** Each phone app (Contracts, Messages, Map, Fleet, Bank, Camera) is a
  `kn-ui` layout. In the hand it is rendered into the phone screen's texture and lit as a real screen; **expanded** (a
  key, or the expand button on the phone) the same layout fills the window at comfortable density.
- **Taking it out** moves the person's hand to it (`person-motion-interaction.md`), so on foot the world goes on.
  **While driving** the phone stays at glance size; with a phone holder part in the cab it shows hands-free (navigation
  and the goal), and full screen opens only when the vehicle is stopped, as a passenger, or from pause. Real time keeps
  running while the phone is open.
- **Navigation is on the phone or a sat-nav part,** never a HUD arrow: a waypoint set on the map shows its guidance on
  the phone in its holder (the ready-builts have one).
- **The office computer** shows the same apps on a large screen, plus the ledger and the engineering views
  (`career.md` §7).
- **Battery and signal are real** (`interface.md` §3); a flat phone leaves the office computer and the pause menu's
  save and settings working, so it is never a dead end.

### 3.7 The map

- **Content** from the world bake (`world.md`): terrain shading, water, roads by class, rail, places and their names,
  buildings at close zoom; layers: owned property, contract pins, fleet, fuel and service places, known outages (from
  messages and contracts), the forecast (from the weather service, `weather.md`), and the player's position (the
  phone's GPS).
- **No magic on the map:** a fleet vehicle shows where it was last seen, with when, unless it has a tracker or modem
  part sending its position (`computers-hardware.md` §7); an outage appears when someone reports it, not when the
  solver knows it.
- **Interaction:** drag to pan, wheel or pinch to zoom (a trackpad is a mouse here, `interface-input-engineering.md`
  §4.4), click a pin for its card, right-click to set a waypoint; keys for zoom and centring; a search field for places.
- **Presentations:** the phone's map app, full screen (key `M` by default), the office computer, and in pause (where
  the world is paused). The 128 km map streams its tiles like the world (Phase 4).

### 3.8 Fleet

A list of the company's vehicles and machines: kind icon, name, where (last seen, in words: "at the base", "seen this
morning near the quarry"), condition in plain words ("due a service soon"), fuel only if known (seen, or sent by a
modem part). Actions: show on the map, pay to move it between owned places (plan §12.3), open in the builder when it is
in a bay, rename, sell (through the ledger). The engineering layer adds hour meters, wear states and service history.

### 3.9 The contracts board

On the phone and the office computer; content from `kn-career-ui` (`career.md` §5). The interface gives: offer cards
(customer, one plain goal line, place, when it is due, the pay), a detail view with the goal and a map, Accept and
Decline, the contracts in hand with progress in words ("about half done"), and history. The engineering layer shows the
measures and margins (`career.md` §5).

### 3.10 The workshop

Entering an owned bay with the builder opens the builder (`builder-editor.md`) inside the bay's limits, shown in plain
words ("fits a vehicle up to a large pickup"; the engineering layer gives the dimensions). The bay's own screen lists
what is in the bay, kits on the shelf, parts on order and the bench; the parts counter and orders use the same list and
card components as the builder's browser.

### 3.11 Photo mode

From pause or a key; the simulation is paused (the scene is frozen at one step).
- **Camera:** free flight within 250 m of the player (so streaming holds), roll, a level, and look-at on click.
- **Lens and exposure** (numbers the player asked for, so not counted by the first-hour rule): focal length (14 to 400
  mm equivalent), aperture and focus distance for depth of field (Ultra), exposure compensation and manual EV
  (`rendering.md` §3.2), shutter angle for motion blur from the frozen frame's motion vectors, white balance and one of
  a few grades.
- **Composition aids:** thirds and golden-section grids, a level, a frame of the chosen aspect ratio.
- **Time of day and weather** only in sandbox (in career they are the world's state).
- **Capture:** Ultra with 2× supersampling (`rendering.md` §2.1), saved as PNG with place and game time in its
  metadata to `~/Documents/Kinetic/Photos`, without the HUD or the build stamp. A "Show in Finder" button.

### 3.12 The manual

One reader for the whole game's documentation, in the light theme by default because it reads like paper:
- **Contents:** getting started; a page for every part family, generated from its data, with live figures rendered
  from presets (plan §22.5); systems explained (electrical, hydraulic, pneumatic, PTO, plan §23); controls, generated
  from the current bindings so it is always right; the stated accuracy of each model (`validation.md` §5); the honesty
  statement (plan §24.4).
- **Navigation:** search, back and forward, a contents tree, bookmarks, cross-links; opened from pause, a part card's
  Manual button, a hint's "Learn more", or a key.
- **Two layers:** game-layer pages in plain words; the engineering layer adds datasheet fields, equations and standards.
- **The booklet** of a kit uses the same page components (`builder-kits.md` §6).

### 3.13 Credits and licences

Credits by role, then **Licences**: the font licence (SIL OFL 1.1, as its terms require it to travel with the fonts)
and every dependency's licence and notice, generated at build time from Cargo metadata by `cargo-about` (MIT OR
Apache-2.0), plus the assets licence (`ASSETS-LICENSE.md`, plan §11.9). A test fails the build if a dependency lacks
an entry.

### 3.14 Recovery and errors

- **After a crash** (plan §22.4), the next launch shows a recovery card: what happened in one line, the last
  autosave's place and time, **Continue from the autosave** and **Show the report**. The report stays on the Mac; the
  game sends nothing anywhere.
- **Errors in screens** are a line under the control or a toast, in plain words with what to do; never a stack of
  dialogs, never a code alone (the engineering layer adds the code).
- **A fault contained in a system** (plan §22.4) is a notification ("The trailer's lights stopped responding and were
  restarted"), logged with its report.

---

## 4. The first run

From launching the app to driving the Pickup on a guided first job within minutes (plan §22.5), asking only what
cannot be guessed. The path is `interface.md` §13.3 Q2's option (a), one welcome card then straight into the first
contract, decided as recommended.

### 4.1 The welcome card

On the first launch only, over the main menu's background:

| Question | Control | Default |
| --- | --- | --- |
| How do you listen? | Speakers · Headphones · The Mac's speaker, each with a short test tone when chosen (`sound-space-mix.md` §5.2: macOS cannot tell us reliably) | Speakers |
| Text size | Standard · Large, previewed live on the card | From the system's text size |
| What first? | **Start your company** (primary, focused) · Sandbox · Settings | Start your company |

And one line: "Everything else can be changed any time in Settings." `Enter` starts. Language follows the system when
it is a shipped language (English until the owner chooses others), so it is not asked. Reduce motion, contrast and the
theme follow the system's settings silently.

### 4.2 What is not asked

| Not asked | Why | Where it is instead |
| --- | --- | --- |
| Difficulty | Real by default; assists are devices and hints are settings (plan §12.3) | Assists and hints page |
| Graphics quality | Detected (High on the owner's M4) | Display and graphics page |
| Key bindings | The defaults work; control tips teach them in play | Controls page |
| A name or company name | Generated, editable later | The office computer |
| Engineering details | Off for everyone at first (plan §24) | Gameplay page; each card's details button |
| Units | From the system's region (metric, or US customary for regions that use it) | Gameplay page |
| An account, telemetry, terms | There is no account and nothing is sent (`career.md` §6.3) | — |

### 4.3 From launch to driving

| Step | Interface | Budget |
| --- | --- | --- |
| Launch to menu (welcome card visible) | Splash with the wordmark and stamp in the first frame; fonts, strings, settings and bindings loaded; menu roots pre-built | ≤ 5 s (plan §22.4) |
| Welcome card | Three questions, defaults chosen | The player's time; one `Enter` if they accept the defaults |
| Loading the career's opening | Real, weighted progress (§5.2); the base's still, its name and "spring, 07:30" | ≤ 15 s |
| In the office: the phone rings | The ring is diegetic; the control label says "Phone · click to answer" with the mouse icon; control tips for walking and looking appear | — |
| Walk to the Pickup, open the door, sit | Aim dot and labels; the door is a real door (`person-motion-interaction.md`) | — |
| Start the engine | The start hint at the windscreen edge, steps ticking from the real switch positions and lamps, markers on the key and the glow lamp | — |
| Drive off | Goal line: "Collect the farm's tipping trailer"; navigation on the phone in its holder | First drive under power within 5 minutes of launch for a player following the hints |

### 4.4 The guided first contract

The content is the career's (`career.md` §2.1); the interface's part in each step:
- **Start an engine:** the start hint, markers, control labels; nothing else on screen.
- **Drive and tow:** the goal line, the phone's navigation, the trailer in the mirror (real mirrors); a control tip the
  first time the hitch can be worked.
- **Fix a fault:** the hint ("No power at the lamp: check the plug"); the multimeter's own display in the hand (a real
  screen); the manual's "Learn more".
- **Wire a lamp:** the kit's booklet, docked or held (`builder-kits.md` §6).
- **Plumb a hose:** the bench's own gauge; the hint.
- **Get paid, choose:** a notification, the phone's Contracts app with two offers; prices are not unasked numbers
  (`builder.md` §4.1).

### 4.5 The first-hour test (the interface's side)

The agent player runs the scripted first hour (`BLD-40`, `CAR-30`) on a fresh profile at 1080p with defaults; the
interface adds these measures:
- time from launch to the menu, to the world, and to the first drive under power;
- the first-hour counter at zero across HUD, menus, phone, builder and career (`UI-12`);
- **stuck moments:** any span over 60 s with no visible next step (no goal, no hint, no progress) is filed as an issue;
- dead ends: none (`UI-05` in play);
- HUD coverage and centre clearance (`UI-07`); legibility of every screenshot by the UI audit (`UI-03`);
- no frame over 16.7 ms on any screen change (`UI-09`).

The owner plays the same hour and signs it off at the Phase 3 gate (plan §22.6). A session with a person new to the
game is worth more than any measure; one is welcome whenever it can be arranged, but it is never a gate, since the
agent cannot arrange it (decided under the owner's delegation, 2026-12-12).

---

## 5. Boot and loading

### 5.1 Boot to the menu in under 5 seconds

| Stage | Work | Budget (cold, owner's Mac) |
| --- | --- | --- |
| Process start to the first frame | Window opens; splash (wordmark, stamp) drawn | ≤ 0.8 s |
| Interface data | Font files, string table, settings, bindings, icon atlas; glyph pre-warm on a worker | ≤ 0.25 s |
| Menu ready | Menu roots pre-built (≤ 100 ms); background still decoded on a worker | ≤ 0.3 s |
| Background work that does not block the menu | Render pipelines from the manifest (`rendering.md` §3.3), the last save's prefetch (§3.1) | Continues behind the menu |
| **Total to an interactive menu** | | **≤ 5 s, measured (`UI-10`)** |

The menu never waits for the world's pipelines; a world load that would need a pipeline still compiling waits for it
and says so (§5.2).

### 5.2 Into the world in under 15 seconds, with real progress

A load is a **plan of stages**, each counting its own real work units:

| Stage | Unit | Plain words on screen |
| --- | --- | --- |
| Read the save | Bytes | "Opening your save" |
| Pipelines still compiling | Pipelines | "Preparing graphics (first start after an update)" |
| World tiles near the player | Tiles | "Laying out the land" |
| Build caches for vehicles and buildings | Parts | "Assembling the vehicles" |
| Networks and machines compiled | Elements | "Connecting the systems" |
| First steps to settle contacts | Steps | "Settling" |

- **Progress** is the sum of completed units, each stage weighted by its measured cost per unit from the last loads on
  this Mac (kept with the settings, not the save), with defaults from the gate benchmarks for the first load. The bar
  only moves forward.
- **Honest when slow:** a stage taking more than twice its estimate shows what it is waiting for; there is never a
  spinner without a message for more than 1 s (`UI-10`).
- **Cancel** returns to the menu cleanly at any stage.
- **The look:** the destination's still (the save's thumbnail, or the start place's still for a new game), the place
  name, the game time and weather in words, one thin progress line at the bottom and the stage's plain words. No walls
  of tips; at most one line from the manual about where the player is going.
- **Cost:** the loading screen itself takes ≤ 0.2 ms of the main thread a frame; the load runs on workers within the
  job cap.

### 5.3 The world appears without a hitch

When the load completes, the loading screen cross-fades to the world over the `long` motion while the first rendered
frames warm the temporal effects; input is accepted at once. The first simulated step after a load is the same whatever
the load took (`interface.md` §7.3).

---

## 6. References

- Apple. *Human Interface Guidelines* (macOS: menus, settings, quitting, full screen). developer.apple.com.
- Game Accessibility Guidelines (2012–): text presentation, timing, captions, controls. gameaccessibilityguidelines.com.
- W3C (2023). *WCAG 2.2*: 2.2.1 Timing Adjustable, 2.4.3 Focus Order, 3.2.3 Consistent Navigation, 3.3.1 Error
  Identification.
- Nielsen, J. (1993). *Usability Engineering*, ch. 5 (response times: 0.1 s, 1 s, 10 s). Academic Press.
- Myers, B. A. (1985). The importance of percent-done progress indicators for computer-human interfaces. *Proc. CHI
  '85*, 11–17.
- Harrison, C., Amento, B., Kuznetsov, S., & Bell, R. (2007). Rethinking the progress bar. *Proc. UIST '07*, 115–118.
- `cargo-about` (MIT OR Apache-2.0), for the licence screen.
- `docs/PLAN.md` §§12.3, 13.1, 22.2, 22.4, 22.5; `career.md` §§2.1, 5, 7; `sound-space-mix.md` §5.2;
  `rendering.md` §§2.1, 3.2, 3.3.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`): the first-run path and the playtest recorded as decided under the owner's delegation (the check's §5 item 17).
