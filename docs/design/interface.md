# The interface: design

Master architecture for Kinetic's interface: the menus, the HUD, the in-world screens' shared style, settings, the
first run, the engineering layer's tools and input, in a **clean, premium** style (plan [`docs/PLAN.md`](../PLAN.md)
§22.2), with the world shown in the world wherever it can be (plan §12.3, §14), and every screen driven by the agent
player through the same keys and mouse a person uses (plan §13.3, R20). It covers plan sections 12.3, 14, 22 in full
(22.2 the interface, 22.4 fast and smooth, 22.5 easy start) and 24 (two layers).

To keep every document focused and under 800 lines, the specifications live beside this master:

| Document | Scope | Key methods chosen |
| --- | --- | --- |
| **[`interface-visual.md`](interface-visual.md)** | The visual system and the component library (`kn-ui-core`, `kn-ui`) | Concrete rules for "clean, premium": one OFL superfamily with tabular figures (IBM Plex Sans, Sans Condensed and Mono as the default pick, chosen at a type specimen review); a 4-point grid and a 1.2 type scale (Bringhurst); OKLab colour tokens for dark and light, contrast by WCAG 2.2 and ISO 15008; semantic colours from IEC 60073 and ISO 3864; motion tokens in frames with a reduce-motion mode; our own icon set drawn to ISO 7000 / IEC 60417 / ISO 2575 meanings; three densities; one component library for menus, HUD, builder, part cards, manual and editors; the still-shot and owner review |
| **[`interface-screens.md`](interface-screens.md)** | Every screen and the flows between them; loading; the first run (`kn-menu`, `kn-hud`, `kn-map-ui`, `kn-photo`) | A screen graph checked for dead ends; the HUD as a small set of elements with show and hide rules; the phone and the office computer as presentations of the same screens; settings that apply live with a preview; load screens with real, weighted progress inside the 5 s and 15 s budgets; the first run that asks three things and lands in the career's first contract |
| **[`interface-input-engineering.md`](interface-input-engineering.md)** | Input and the engineering layer's tools (`kn-input-map`, `kn-ui`, `kn-probe-ui`) | A context-stacked action map, fully rebindable, with conflict detection over contexts that can be active together; operating the cab's real controls with the mouse (aim, click, drag along the control's travel, scroll by detents); tooltips and undo where they make sense; readouts formatted to ISO 80000-1 and the SI Brochure; probes, plots with min–max decimation, schematic and explain panes, exports through an in-game file browser |

**Hardware target:** Apple M4 Mac mini, High at 60 fps at 1080p (`16.7 ms` frame), also a Retina display at scale
factor 2; process memory well under 6 GB (plan §12.4, `rendering.md` §2).

**Clean-room rule:** every rule, ratio and threshold here comes from public standards, guidelines, textbooks and
papers, cited where used. No layout, icon, name, colour scheme or screen flow is taken from any other game. Fonts are
under the SIL Open Font Licence and code dependencies are permissive (MIT, Apache-2.0, BSD, ISC, Zlib); no GPL, LGPL,
AGPL or MPL.

---

## 1. Goals and the owner's words

The owner (plan §22): the first game's *"menus, HUD and screens: weak"*; they chose a **clean, premium** style. And
§22.2: *"like a modern premium car or a top simulator: a minimal HUD, clear type, smooth animation, and everything
readable at a glance. One typeface and one icon set, shared with the parts' labels and screens."* The first-hour
rule (§24): *"a new player finishes the first hour without meeting a number they did not ask for."*

What we can see in the rebuild's own code today, and avoid: every lab draws its HUD by hand with its own colour
constants and a 14 px default font (`kn-lab-physics/src/menu.rs`, `kn-lab-networks/src/hud.rs`), text sits on
translucent black boxes over the scene, keys are listed as text, and nothing is shared. That was right for labs; it
is not an interface.

### 1.1 Already decided, not reopened

| Topic | Decision (source) |
| --- | --- |
| Controls | Keyboard and mouse only at launch, fully rebindable; no gamepad, wheel or joystick (plan §12.3) |
| Main view | First person in the cab with the hands on the real controls; chase and orbit outside; free camera for building and photos; cameras placed on vehicles shown on their screens (plan §12.3) |
| Realism | Real by default; optional assists are real devices where possible; on-screen hints for start procedures; all can be switched off (plan §12.3) |
| Typeface | One SIL-OFL neo-grotesque family with tabular figures, shared by the interface, the parts' labels and screens (`builder.md` §12.2 Q1, taken as recommended) |
| System colours | Real colours in the world; system colours only in the flow and diagnostics views (`builder.md` §12.2 Q2) |
| Screens on machines | A `screen` part shows only what its computer draws, through a `draw` command list (`computers-hardware.md` §8) |
| The phone | The player carries a phone; it is a hand-held item and the contract board, with the office computer and the map (`career.md` §2.1, T12) |
| Flow view | One key cycles lenses; point-and-read on hover; probes, schematic and explain (`flow-view.md` §3.2) |
| Interface sounds | One small synthesised family, quiet, no hover sound; in-vehicle screen beeps come from their buzzer part (`sound-runtime.md` §4.2) |
| Captions | For important sounds, with direction (`sound-runtime.md` §4.3) |
| Budgets | Menu in under 5 s, world in under 15 s, no frame over 16.7 ms on spawn or screen change (plan §22.4) |

### 1.2 Goals

| # | Goal | True by construction because | Proved by |
| --- | --- | --- | --- |
| I1 | One look everywhere | Every screen, panel, card and HUD element is built from `kn-ui` components reading `kn-ui-core` tokens; no crate sets a colour, size or font directly (a lint-style check in `kn-guard`) | `UI-01`, contact-sheet review |
| I2 | The world first, the HUD last | The HUD has a closed list of elements (`interface-screens.md` §2), each with a reason the world cannot show it, and rules for when it hides | `UI-07`, owner review |
| I3 | Readable at a glance at 1080p and on Retina | Minimum sizes and contrast as tokens; text on the 3D scene always on a scrim; native-resolution text | `UI-02`, `UI-03` |
| I4 | Never a dead end | Screens are nodes of one graph with Back on every node; the graph is checked | `UI-05` |
| I5 | Never a hitch | Screens pre-built or spawned within 2 ms; the world frozen to a still behind full menus; glyphs pre-warmed | `UI-09`, `UI-10` |
| I6 | No unasked numbers in the first hour | Every number goes through the typed `Readout` (`kn-ui-core`, §9) | `UI-12` (with `BLD-40`, `CAR-30`) |
| I7 | Everything rebindable, conflicts handled | One action map; conflicts computed over contexts that can be active together | `UI-06` |
| I8 | The agent player can do anything a player can | Every control reachable by visible pointer targets and by keyboard focus; no hidden hotkey bypasses a screen; no side door | `UI-11` |
| I9 | Deterministic | UI logic is a function of input events, frame count and the simulation's published snapshot; no wall clock | `UI-08` |
| I10 | Accessible | WCAG 2.2 AA contrast and target sizes, the Game Accessibility Guidelines' basic and intermediate items, VoiceOver for menus | `UI-04`, `UI-14` |

---

## 2. Principles, in one page

The concrete rules are in [`interface-visual.md`](interface-visual.md); these are the ideas behind them.

1. **The world is the interface.** A gauge in the cab, a lamp on a panel, a screen a computer draws, the meter in the
   hand, the booklet on the bench and the phone are where information lives. The HUD carries only what the world
   cannot: what the game itself needs to tell (a goal, a hint, a caption, a prompt), never a second copy of an
   instrument by default (§3).
2. **Quiet by default, deep on request.** Progressive disclosure (Nielsen 1993): the game layer shows plain words; the
   engineering layer opens per card or by a setting (plan §24). Nothing is hidden that matters for safety.
3. **One system.** One typeface, one icon set, one palette, one motion language, one component library, shared by
   menus, HUD, builder, part cards, the manual, the code editor and the screens' widgets (plan §22.2, §18.4a).
4. **Direct and immediate.** Direct manipulation (Shneiderman 1983); a response on the next frame to every input
   (Card, Robertson and Mackinlay 1991: 0.1 s feels instant); no modal dialog for a common action.
5. **Calm motion that explains.** Motion shows where something came from and went; 100 to 250 ms; never decoration,
   never blocking input (Material Design 3 motion guidance; Apple HIG, *Motion*).
6. **Honest.** Progress bars measure real work; numbers are the solvers' values with their units and stated accuracy;
   a control that does nothing is a bug.
7. **Mac-native where it helps.** `⌘Q`, `⌘,` for settings, `⌘Z`/`⇧⌘Z`, native full screen, the system's text size
   and reduce-motion preferences as first-run defaults (Apple HIG, *macOS*); no native modal dialogs, because the agent
   player cannot see or drive them (§7.5). **Play defaults to fullscreen, direct-to-display** (an unscaled, opaque
   `CAMetalLayer` the compositor can hand straight to the display): about 16 ms less input-to-photon latency than
   windowed and no compositor GPU cost (≈ 0.5 ms), per the whole-frame pre-validation (`rendering.md` §3.3). Windowed
   remains a setting; agent runs keep their unfocused window on a second display and assert the playing activity so
   App Nap never slows them (`rendering.md` §3.3).

---

## 3. Diegetic first

Information is shown where a person would find it in reality (Endsley 1995 on situation awareness: keep the operator's
eyes on the task; Wickens and Carswell 1995, the proximity compatibility principle: show information near what it is
about).

| Information | Where it lives | HUD role |
| --- | --- | --- |
| Speed, revs, temperatures, pressures, fuel, warnings | The vehicle's own gauges, tell-tales and screens, drawn at the sensor's simulated value (`builder-design-language.md` §10); tell-tales follow ISO 2575 | None by default. The **instrument repeater** assist (below) |
| Machine state (crane load moment, excavator bucket) | The machine's own display, drawn by its computer (`computers-hardware.md` §8) | None |
| Cameras placed on vehicles | The vehicle's screens (`computers-hardware.md` §8.4) | None |
| Contracts, messages, map, fleet | The phone in the hand; the office computer; full-screen when asked (`interface-screens.md` §3.6) | A one-line goal (§2 there) |
| How to build a kit | The kit's booklet, in the builder or held on foot (`builder-kits.md` §6) | None |
| Electrical and hydraulic values | The meter, clamp meter and gauges in the hand or on the bench; point-and-read in the flow view (`flow-view.md`) | Point-and-read tag beside the cursor |
| Start procedure | The real controls | A hint list at the windscreen edge (`career.md` §2.1) |
| Sounds the player may not hear | — | Captions (`sound-runtime.md` §4.3) |

**The instrument repeater** is the one place a HUD shows vehicle values, and only under the no-magic rule (plan §14.1):
it repeats what the vehicle's own instruments show, from the same sensor parts. A vehicle with no speed sensor shows no
speed; a dead instrument cluster empties the repeater too. It is an assist (plan §12.3), shown only in outside cameras
(chase, orbit), because in the cab the gauges are in view. It is on by default in outside cameras (§13.3 Q3, decided as
recommended).

**The phone** (career T12) is a catalogue item in the hand with a real screen drawn through the same command-list path
as any screen, so it lights, reflects and washes out in sun like one. Its screens are `kn-ui` layouts rendered into the
phone's texture; the same layouts open full screen when the player wants room (a key, or "expand" on the phone). One
implementation, two presentations (`interface-screens.md` §3.6). Its battery is real: it charges from a vehicle's USB
socket part or the office charger; a flat phone shows nothing, and the office computer still works. A low-battery
warning comes from the phone itself.

---

## 4. Seams with other designs

| Design | The interface gives | The interface takes |
| --- | --- | --- |
| **Builder** (`builder*.md`) | `kn-ui` components (panels, part card shell, browser lists, handles' readout tags, command palette, booklet page layout), tokens, keycaps, tooltips, the action map | The builder's tools, gizmos and content; the `Readout` type and its counter (`builder.md` §4.1, `builder-editor.md` §9), which moves into `kn-ui-core` so menus and HUD use the same one (§9) |
| **Computers** (`computers*.md`) | The design tokens and the "equipment" style for `kn-screen-cmd`'s widgets (`dial`, `bar`, `trend`, `alarm_list`); the text primitives the code editor, debugger and logic analyser are built from | `kn-screen-raster` (the CPU vector canvas) to rasterise our icons to bitmaps and the MSDF atlas |
| **Flow view** (`flow-view*.md`) | Lens chooser, legend, point-and-read tag, probe panel, schematic and explain panes as `kn-ui` panels; `kn-flow-map`'s CVD-safe palette is the interface's semantic palette | `kn-flow-map` palettes, `kn-schematic` vector output, the explain typesetting |
| **Career** (`career*.md`) | The phone and office computer shells, list/card/plot components, goal line, notifications | Contract, ledger and fleet content (`kn-career-ui` owns it) |
| **Rendering** (`rendering*.md`) | The UI pass after tone mapping; the blurred still behind full menus; the auto-exposure histogram is read for the HUD's adaptive scrim | Tiers and their GPU estimates for the graphics settings page; the pipeline manifest's compile progress for the loading screen; photo mode's camera and post controls |
| **Sound** (`sound*.md`) | UI events (confirm, back, toggle, error, notify, detent) to the interface bus; caption display | Caption text and direction; the output type setting's test tone |
| **Person and camera** (`person*.md`) | Aim dot, control highlight and its label; mouse sensitivity and comfort settings | Hand IK onto controls, mouse-look and mouse-steering feel (`person-physiology-camera.md` §2.3) |
| **World** (`world*.md`) | Map canvas, layers UI | Map tiles and labels from the world bake; place names |
| **Kits** (`builder-kits.md`) | Booklet page components, page-turn motion | Kit steps, live illustrations |
| **Agent player** (`docs/agent-player.md`) | Deterministic layouts at a fixed window size; keyboard focus everywhere; the UI audit tool (§10) | Input only; screenshots out |

---

## 5. Two layers

Plan §24: one simulation, two ways to show it. The interface makes the layer a property of every piece of text.

| Aspect | Game layer (default) | Engineering layer (setting "Engineering details", or a card's details button) |
| --- | --- | --- |
| Part card, contract card, fleet entry | Plain name, what it does, status in words, price in career | Every parameter and derived value with units, ratings, standards, stated accuracy |
| Hover on a cable, hose or shaft | Plain words ("carrying power to the winch") | Values: V, A, W; bar, L/min, °C; rpm and N·m (plan §14.3) |
| Hints | A short line with a fix | The calculation behind it |
| Graphs, probes, schematics, exports | Not offered | Offered (`interface-input-engineering.md` §7–§11) |
| Settings | Every setting in plain words, with a preview | Adds technical detail lines (render passes, frame cost estimates, buffer sizes) |
| Performance overlay | `F3` shows frame rate and frame time (it was asked for) | Adds per-system budget lines, the simulation's busy work (P-ms) and serial chain, missed vblanks, and a **latency readout** (the frame pipeline's estimated input-to-photon delay, checked against `rendering.md` `FB-05`'s measurement) |

Every string the interface draws is either fixed copy from the string table, a name, or a `Readout` (§9 and
`interface-input-engineering.md` §7). The first-hour counter counts unasked engineering readouts across menus, HUD,
builder and career alike.

---

## 6. Technology: the UI stack on Bevy 0.20

### 6.1 What Bevy 0.20.1 provides, checked in its source

- **`bevy_ui`**: retained UI as ECS entities, flexbox and CSS grid layout through `taffy` 0.14 (MIT), pixel-rounded
  layout, `UiMaterial` for custom shaders, picking through `bevy_picking` (which the agent host already drives against
  its offscreen image, `docs/decisions.md` §8).
- **`bevy_text`**: shaping and layout by `parley` 0.11 (Apache-2.0 OR MIT), with font fallback and bidirectional text;
  glyphs rasterised by `swash` into per-size atlases with subpixel-offset bins and a hinting option
  (`FontHinting`, `FontSmoothing`); text editing and a text-input path (`text_edit.rs`).
- **`bevy_ui_widgets`**: unstyled, externally-controlled widgets (button, checkbox, radio, slider, scroll area,
  scrollbar, tabs, menu, popover, dialog, modal, list, text input) that emit `Activate` and `ValueChange` events.
- **`bevy_input_focus`**: keyboard focus and tab navigation.
- **`bevy_a11y` + AccessKit** 0.24 (MIT OR Apache-2.0): accessibility nodes for UI entities, exposed to VoiceOver on
  macOS through `accesskit_macos`.
- **`bevy_feathers`**: a styled widget set for Bevy's own editor, with tokens and themes (MIT OR Apache-2.0).

### 6.2 Options compared

| Option | Licence | Look and control | Text quality | Accessibility | Cost in frame | Agent input path | Verdict |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **`bevy_ui` + `bevy_ui_widgets` + our `kn-ui`** | MIT/Apache | Full control of every pixel through our components and `UiMaterial`s | `parley` shaping, `swash` hinted raster at device pixels: crisp at 1× and 2× | AccessKit nodes built in | Retained: work only on change; `taffy` incremental layout | Already proven: picking against the offscreen image | **Chosen** |
| `bevy_egui` / `egui` | MIT/Apache | Immediate mode, fast to build tools; the look is a tool's and hard to make premium; animation is awkward | Own rasteriser; simpler shaping | AccessKit supported | Re-tessellates every frame: about 0.3–1 ms for dense panels | Works through Bevy input | Not shipped: two looks in one game; acceptable only in throwaway debug builds |
| A custom retained layer on our own renderer | Ours | Total | We would still use `parley` and `swash` | We would rebuild AccessKit wiring | Whatever we make | Ours to build | Months of work for what `bevy_ui` already gives |
| `bevy_feathers` as our widget set | MIT/Apache | Bevy editor's look; its tokens are a good reference | As `bevy_ui` | As `bevy_ui` | As `bevy_ui` | As `bevy_ui` | Not used as the look; read as a reference for token plumbing |
| Slint, Noesis, HTML-based middleware | GPL/royalty or proprietary | — | — | — | — | — | Fail the licence rule |
| RmlUi, Dear ImGui through FFI | MIT, but C++ | — | — | — | — | — | Need `unsafe` FFI and a second renderer; no |

### 6.3 The decision

**`bevy_ui` with `bevy_ui_widgets` for behaviour, and our own component library `kn-ui` for the look**, with these
pieces built by us:
- **Tokens and components** (`interface-visual.md` §8): the only way any crate makes UI.
- **`UiMaterial` shaders:** the backdrop (blurred still or live scrim), plots (anti-aliased polylines from ring
  buffers), the focus ring, icons from the atlas with tint, the UI gauge, the map canvas.
- **Virtualised lists and tables:** only visible rows exist as entities, recycled while scrolling (the builder's
  100,000-part list, save lists, the parts browser).
- **The text editor surface** for the code editor (`computers-programming.md` §2): a `parley` layout per visible line
  with our own caret, selection, folding and highlighting, built on `bevy_text`'s editing primitives.
- **No egui in the shipped game.** One look.

### 6.4 Crisp text at 1080p and on Retina

- **Native resolution, always.** The UI pass draws at the window's physical resolution after the 3D image is upscaled
  and tone mapped, so a reduced render scale (rendering's Low tier at 75 %) never blurs text.
- **Pixel snapping.** Layout is rounded to physical pixels (taffy's rounding); text baselines and 1-point rules snap to
  whole device pixels; hairlines are 1 device pixel, never 0.5 logical points at scale 1.
- **Hinting by scale.** At scale factor 1 (the owner's 1080p display) glyphs are rasterised with hinting on, which
  sharpens stems at 11–15 px; at scale 2 hinting is off and outlines are kept true (as macOS itself does).
- **Contrast in blending.** Light text on dark backgrounds blended in linear light looks thin; the text shader applies a
  small, measured stem-darkening and gamma adjustment, tuned on the type specimen at both scales (`interface-visual.md`
  §2.5).
- **Pre-warmed glyphs.** At boot, every text style's glyphs for the active string table's character set (Latin,
  digits, unit symbols, arrows) are rasterised into the atlas for the current scale factor on a worker; a glyph
  that is missing later is rasterised within a 0.2 ms-a-frame slice, never blocking.
- **World text is a different path.** Labels on parts, gauge faces and flow-view tags are MSDF in the world
  (`builder-design-language.md` §5, `rendering-materials-geometry.md` §2.1), sized by camera distance; screens are
  rasterised textures (`computers-hardware.md` §8.2). All three use the same font files.

### 6.5 Localisation readiness

- **Strings by id**, in Project Fluent files (`fluent-bundle`, Apache-2.0 OR MIT): plurals and gender by CLDR rules,
  no sentence built by concatenation, translators' comments beside each message.
- **Numbers, dates and units** are formatted by our own deterministic formatter with locale tables (decimal and
  grouping separators, date order) taken from Unicode CLDR data (Unicode licence, permissive) and checked in
  (`interface-input-engineering.md` §7.2).
- **Layout tolerates expansion:** components size to their content; no fixed-width label; a 40 % longer
  **pseudo-locale** (accented, bracketed) is a setting the UI audit and the agent player use to find truncation.
- **Scripts:** `parley` shapes complex scripts and bidirectional text; the font family has companion families for
  other scripts, loaded only when that language is chosen. Mirroring layouts for right-to-left languages is designed
  for (start and end, not left and right, in every component) but not tested until a right-to-left language is
  chosen.
- **Input methods:** text fields accept macOS input-method composition through winit's IME events (for Chinese,
  Japanese and Korean) when such a language is added.
- **Launch languages:** English only at release, built ready for translation, decided again at Phase 7 (§13.3 Q4).

---

## 7. Budgets, stutter, determinism and the agent player

### 7.1 Budgets (owner's Mac, release build, 1080p)

| Situation | Main thread | Render thread | GPU | Notes |
| --- | --- | --- | --- | --- |
| Driving, HUD only | `≤ 0.3 ms` average, `≤ 0.6 ms` worst | `≤ 0.2 ms` | `≤ 0.15 ms` | Inside the main thread's game systems, 2.0 ms average and 3.0 ms worst, where the UI's share is 0.30 ms (`consistency.md` §3.2), and `rendering.md` §3.4's 0.85 ms post-and-UI GPU row |
| Flow view with 32 point-and-read tags and 8 probe plots | `≤ 0.8 ms` | `≤ 0.4 ms` | `≤ 0.35 ms` | Plots at 60 Hz redraw from decimated buffers |
| Builder panels open (part card, browser, diagnostics) | `≤ 1.0 ms` | `≤ 0.5 ms` | `≤ 0.4 ms` | Inside `builder.md` §6.2 |
| A full menu over the paused world | `≤ 2.0 ms` | `≤ 1.0 ms` | `≤ 1.5 ms` | The world is not rendered: a blurred still of its last frame is the background (§7.2) |
| Opening any screen | First visible change on the next frame | — | — | No frame over `16.7 ms` |
| Fullscreen direct-to-display (play default) | — | — | saves ≈ `0.5 ms` of compositor work | About −16 ms of latency against windowed (`rendering.md` §3.3) |
| Memory | — | — | — | `≤ 96 MB`: glyph atlases for both scale factors, icon atlas, menu backgrounds, cached layouts |

### 7.2 No stutter when opening screens

- **Pre-built roots.** Menus, pause, settings and the HUD are spawned once at boot, hidden; opening one toggles
  visibility and plays its motion. Screens with heavy content (save list with thumbnails, parts browser) spawn their
  frame at once and fill rows over the next frames, within 2 ms a frame, behind a skeleton of the final layout, so
  nothing jumps.
- **The world freezes behind full menus.** Opening pause, settings, the full-screen map from pause, or the main menu
  over a loaded world captures the last frame, blurs it once (a dual-filter blur at half resolution, about 0.3 ms
  once), and stops rendering the 3D scene while the menu is up (the simulation is paused too, §7.3). The GPU drops
  to the menu's own cost, the fans stay quiet, and the menu is perfectly smooth. Graphics settings changes re-render
  a preview on demand (`interface-screens.md` §3.4).
- **Thumbnails** decode on a worker; images upload within the frame's upload slice (`rendering.md` §3.3).
- **Glyphs and pipelines** are pre-warmed (§6.4; the UI's few pipelines are in the rendering manifest).

### 7.3 Determinism of UI-driven inputs

- **UI logic is a pure function** of input events, the frame count and the simulation's published read model. No
  `Instant::now`, no wall clock, no random numbers. Tooltips, hover delays and animations count frames, as the builder
  and kits already do (`builder-editor.md` §15).
- **The UI never writes simulation state.** It emits **intents** (press this control by hand, save, sleep until
  07:00, buy this part, accept this contract) into an ordered queue the simulation consumes at its next fixed-step
  boundary, the same queue the person's `PersonInput` uses (`person-physiology-camera.md` §2.4). The same input log
  gives the same intents at the same steps, so the same game.
- **Pause is a simulation state**, set by an intent at a step boundary; time skips are intents with their target time.
- **Loading** is the one place where real time varies (disk and worker speed). The world becomes interactive only
  when the load completes, and the first simulated step after it is the same whatever the load took, so a replay
  stays exact; the agent player waits by looking (the loading screen gives way to the world), not by a frame count.

### 7.4 The agent player drives every screen the same way

- **Through input only.** Every screen is operated by the pointer and the keyboard events the agent host injects
  (`docs/agent-player.md`). There is no command, hotkey or launch flag that opens a screen, changes a setting or
  completes a step without the screen a person would use; launch flags exist only for the agent's own window and
  silence.
- **Everything reachable both ways:** every control is a visible pointer target of at least 24 × 24 points, and is in
  the keyboard focus order; menus are fully operable by keyboard alone and by mouse alone (text entry aside).
- **Stable layouts.** Agent runs use a fixed window size (1920 × 1080 at scale 1, and 1920 × 1080 points at scale 2
  for Retina runs), so a control's position is the same every run; layouts never depend on timing.
- **Typing** is key events: `kn-play` expands a string into key presses through the same path (a convenience in the
  tool, not a new protocol command).
- **No reading the accessibility tree.** AccessKit exposes UI state to VoiceOver; the agent player must never read it,
  because that would be a state read. The UI audit tool (§10) may, because it is a check, like the kit validator, not
  a player.

### 7.5 No native dialogs

Save and export locations, file pickers and confirmations are in-game screens (`interface-input-engineering.md`
§11). A native macOS dialog would take the input focus away from the game window, which the agent player never
activates and cannot see in its offscreen image, and its look would break the one style.

---

## 8. Accessibility

The baseline follows WCAG 2.2 level AA where it applies to a game's 2D interface, the Game Accessibility Guidelines'
basic and intermediate items, and Apple's macOS accessibility guidance. Details are in each sub-document; the summary:

| Need | What the interface does | Where |
| --- | --- | --- |
| Vision: size | Text size setting (90 % to 200 %) separate from UI scale (80 % to 150 %); defaults from the system's text size | `interface-visual.md` §2.4 |
| Vision: contrast | AA contrast everywhere by token; a High-contrast mode (AAA for text, opaque panels, heavier rules) | `interface-visual.md` §3 |
| Vision: colour | Never colour alone: shape, icon, text or pattern carries every state; colour-vision modes shared with the flow view (`flow-view.md` §10.2 Q4) | `interface-visual.md` §3.4 |
| Vision: screen reader | VoiceOver reads menus, settings, dialogs and the manual through AccessKit; the 3D world is not narrated | §6.1, `interface-screens.md` §3 |
| Motion | Reduce motion (cross-fades only; defaults from the system preference); camera comfort settings (`person-physiology-camera.md`); the photosensitivity limiter (`flow-view.md` §10.2 Q2) | `interface-visual.md` §5 |
| Hearing | Captions with direction and a background box; a visual cue for every warning (`sound-runtime.md` §4.3) | `interface-screens.md` §2 |
| Motor | Every action rebindable; hold or toggle for every held action; no rapid repeated presses required; adjustable mouse sensitivity per context; no time limit in menus | `interface-input-engineering.md` §1–§3 |
| Cognitive | Plain words; one goal at a time in the first hour; hints that wait; the manual one key away | `interface-screens.md` §4 |

---

## 9. Crate boundaries (`crates/kn-guard/layers.txt`, `PLAN.md` §19.2)

Bevy-free presentation logic goes into the `view` group that `flow-view.md` §7 proposes (it uses only the foundation);
whichever design is built first adds the group, the other adds rows. The Bevy crates are in `game`.

```text
# Additions to crates/kn-guard/layers.txt
group view uses foundation                          # as in flow-view.md §7
# couple, stress, game, app and tool: one set of group lines for every design, in consistency.md §1.2

# crate          GROUP   RANK
kn-ui-core       view    10
kn-input-map     view    10
kn-ui            game    29
kn-hud           game    31
kn-menu          game    33
kn-probe-ui      game    33
kn-map-ui        game    33
kn-photo         game    33
```

| Crate | Purpose |
| --- | --- |
| `kn-ui-core` | Design tokens (type scale, spacing, radii, colours in OKLab with contrast checks, motion curves), the `Readout` type and its formatter (units, significant figures, locale separators), the first-hour counter, Fluent string loading and pseudo-localisation, the screen graph and its dead-end check, the load-progress model. No Bevy; property-tested (contrast never below its floor, formatting round-trips, graph reachability) |
| `kn-input-map` | Actions, contexts and their compatibility, bindings (primary and secondary, chords, hold, toggle, double tap), conflict detection, profiles, the text format for binding files. No Bevy |
| `kn-ui` | The Bevy component library on `bevy_ui` and `bevy_ui_widgets`: theme resource, text styles, every component, `UiMaterial`s (backdrop, plot, focus ring, icon, gauge), virtualised lists, tooltips, the keycap, the command palette, AccessKit roles, UI sound events. Rank 29, below `kn-shell` (30), so the shell's overlay and stamp use it |
| `kn-hud` | The HUD's closed set of elements and their show and hide rules; aim dot and control highlight label; hints; captions; notifications; the instrument repeater |
| `kn-menu` | Main menu, first run, new game, load and save, settings, pause, manual reader, credits and licences, loading screen |
| `kn-probe-ui` | The engineering layer's probe panel, plots, scope and logic-analyser views, data logger, export screens; uses `kn-flow-map` and `kn-schematic` from the `view` group |
| `kn-map-ui` | The map canvas, its layer and pin interface, waypoints, the fleet list; it knows nothing of the career: `kn-career-ui` (rank 34, above it) adds the job pins as a layer |
| `kn-photo` | Photo mode on the rendering facade (`kn-render`, rank 32) |

Changes to existing designs this implies, to be recorded in `docs/decisions.md` when built:
- **`Readout` moves to `kn-ui-core`.** `builder-editor.md` §9 defines it for the builder; the career, HUD and menus
  need the same type for the same first-hour count, so it lives in the shared, Bevy-free crate.
- **`kn-hud` exists again.** `docs/decisions.md` §9 said "no `kn-hud`: each lab's HUD is its own". That stays true for
  labs; the game's HUD (Phase 3) is a crate, and labs restyle onto `kn-ui` (Phase U0).
- **`kn-career-ui` (rank 34)** builds on `kn-ui`, `kn-hud` and `kn-map-ui`; `kn-builder` (32) builds on `kn-ui`.

No crate here needs `unsafe`. A macOS boundary call would be needed only to read the keyboard layout's key labels
before keys are pressed (`interface-input-engineering.md` §2.4); we avoid it.

---

## 10. Validation summary

Few tests, where they pay (plan R7): Bevy-free logic is unit- and property-tested in CI; the rest is checked by the UI
audit tool and the agent player at gates. Cases:

| ID | Case | Where | Pass |
| --- | --- | --- | --- |
| `UI-01` | No crate outside `kn-ui` constructs a `Node` style colour, font size or font (a `kn-guard` source scan for `TextFont`, `TextColor`, `BackgroundColor` outside `kn-ui` and labs' allowlist, shrinking to empty) | CI | zero hits outside the allowlist |
| `UI-02` | Token contrast: every text token on every surface token, dark and light and high contrast, meets its floor (4.5:1 body, 3:1 large and non-text, 7:1 in high contrast) | CI, property test in `kn-ui-core` | all pairs pass |
| `UI-03` | UI audit, legibility: on every screen at 1080p and Retina, at text sizes 100 % and 200 % and in the pseudo-locale, no text is clipped or truncated without an ellipsis and tooltip, no text below its minimum, measured contrast of each text run against the pixels actually behind it ≥ its floor | Gate (`kinetic --ui-audit`, silent) | zero findings |
| `UI-04` | UI audit, structure: every interactive element has an accessible name and role, is in the focus order, has a visible focus ring not obscured (WCAG 2.4.11), and a target ≥ 24 × 24 points (WCAG 2.5.8) | Gate | zero findings |
| `UI-05` | The screen graph: every screen reachable from the main menu and from pause where relevant; every screen has Back; from every screen the main menu and Quit are reachable | CI (`kn-ui-core`) | graph check passes |
| `UI-06` | Bindings: the default map has no conflict in any set of compatible contexts; a randomised rebind sequence never leaves an action unbound without warning or a conflict unreported | CI, property test in `kn-input-map` | passes |
| `UI-07` | HUD restraint: in a 10-minute agent drive in the cab with defaults, HUD pixels cover ≤ 2 % of the frame on average and nothing in the central 40 % except the aim dot and transient prompts | Gate (agent, screenshots) | met |
| `UI-08` | Replay: an agent session through menus, settings, a contract acceptance and a save, replayed from its input log, produces identical intents at identical steps and identical screenshots | Gate | identical |
| `UI-09` | Open every screen in turn, in play and over a loaded Town scene: no frame over 16.7 ms; first visible change on the next frame | Gate (agent, frame-time log) | met |
| `UI-10` | Boot and load: menu interactive ≤ 5 s, world interactive ≤ 15 s, warm and cold (first launch after install), progress monotonic and never idle for more than 1 s without a stage message | Gate | met |
| `UI-11` | The agent's UI walk: every screen visited and every control operated by mouse, then again by keyboard only, screenshots filed per screen in dark, light and high contrast | Gate | no blocking issue |
| `UI-12` | First-hour count across HUD, menus, phone and builder: zero unasked numbers (shared with `BLD-40` and `CAR-30`) | Gate | zero |
| `UI-13` | Readout formatting: unit symbols and spacing per ISO 80000-1 and the SI Brochure, significant figures, prefix hysteresis, locale separators; parse-back of every formatted value within half a last digit | CI (`kn-ui-core`) | passes |
| `UI-14` | VoiceOver walk of main menu, settings and pause by a scripted check of the AccessKit tree (the audit tool, not the agent player) | Gate | every element named, order matches the visual order |
| `UI-15` | Owner review of the contact sheet (every screen, both themes) and the motion reel at the Phase 3 gate | Gate | owner signs off |

---

## 11. Phased plan

| Step | Phase | What | Exit |
| --- | --- | --- | --- |
| **U0: the system** | Start of Phase 2, after the core stress gate (plan §17.1), before builder step 2b | `kn-ui-core` tokens and contrast test; `kn-ui` with text styles, button, toggle, slider, panel, tooltip, keycap; the type specimen screen (`--lab ui`); the overlay, stamp and lab HUDs restyled onto it | `UI-01` allowlist created, `UI-02` passes; specimen reviewed by the owner (choice of family confirmed, §13.2 T2) |
| **U1: builder interface** | Phase 2 (with `builder.md` 2b–2g) | Lists and virtualised tables, dockable panels, part card shell, search field, command palette, booklet page layout, plots for the bench, the text editor surface; `kn-input-map` with the rebinding screen; `Readout` in `kn-ui-core`; the UI audit tool | `UI-03`, `UI-04`, `UI-06`, `UI-13` for the builder's panels |
| **U2: the vertical slice** | Phase 3 | Main menu, first run, new game (career, sandbox), load and save, settings (graphics tiers, controls, audio, accessibility, assists and hints, gameplay), pause, loading screen with real progress, manual reader, credits and licences; `kn-hud` (aim dot and highlight, goal line, hints, notifications, captions, instrument repeater); the phone shell with one offer (with `career.md` CA0); a minimal map of the 16 km region; probes, plots, explain and export for the workshop bench (plan §24.5) | All cases through `UI-15`; the first hour signed off by the owner (plan §22.6) |
| **U3: world at scale** | Phase 4 | The map at 128 km with streamed tiles, weather layer, fleet list with last-known positions | `UI-09` on the large map; map opens in one frame |
| **U4: gameplay** | Phase 6 | Contracts board and office computer in full (with `kn-career-ui`), workshop management, photo mode, replays browser, lessons screens | `UI-11` over the new screens |
| **U5: release** | Phase 7 | Launch languages (if any beyond English), full accessibility review, VoiceOver pass, polish | Release criteria with the owner |

---

## 12. Monster scenes

| Scene | What | Budget |
| --- | --- | --- |
| UI-M1 | The builder's part list on the 100,000-part vehicle: scroll top to bottom by wheel and by dragging the bar, filter by typing | No frame over 16.7 ms; list ≤ 0.5 ms main-thread a frame |
| UI-M2 | 64 probes logging at 240 Hz for an hour, 8 plots visible, zoomed out to the full hour | Plots ≤ 0.35 ms GPU; memory ≤ 64 MB for the log at full rate (`interface-input-engineering.md` §8.2) |
| UI-M3 | The map at 128 km, zoomed from the region to a street, with 200 fleet and contract pins | Pan and zoom with no frame over 16.7 ms |
| UI-M4 | A burst of 500 notifications in one second (a grid collapse in a storm) | Queue folds them into one summary; no frame over budget |
| UI-M5 | Every screen opened and closed in turn over the Town scene with 100 vehicles | `UI-09` holds |
| UI-M6 | Changing the graphics tier from Low to Ultra and back in the settings page over a paused world | No frame over 16.7 ms in the menu; pipelines come from the manifest |

---

## 13. Risks, technical choices and open questions

### 13.1 Risks

| Risk | Effect | Mitigation |
| --- | --- | --- |
| `bevy_ui`'s API changes between Bevy versions | Rework at each upgrade | Bevy is pinned (plan §11.1); every screen goes through `kn-ui`, so an upgrade touches one crate |
| Bevy's glyph atlas is not crisp enough at 1080p with light-on-dark text | The interface looks soft, against plan §22.2 | The specimen review in U0 measures it first; stem darkening and hinting are tunable; worst case a `kn-ui` text path that rasterises with `swash` directly while keeping `parley` layout |
| Premium is a judgment the agent cannot make | Ships "correct but plain" | The owner reviews contact sheets and the motion reel at U0, U2 and each later gate; the agent checks rules, the owner judges taste |
| Too many entities in large panels | Frame cost grows with content | Virtualised lists; plots as one material each; budgets in UI-M1 and UI-M2 |
| Key labels on non-US keyboard layouts | The settings show `KeyZ` labels that do not match an AZERTY key | Bind by physical key; label from the logical key recorded when the player presses it to bind; first-run detection on the first key presses (`interface-input-engineering.md` §2.4) |
| The phone is too small for heavy work | Players struggle with contracts and fleet | Every phone screen expands full screen; the office computer is a large screen |
| First-launch shader compilation exceeds 5 s | Breaks plan §22.4 on first launch | The menu does not wait for world pipelines (`rendering.md` §3.3); the world load waits and says so honestly |
| The first-hour script drifts as career content changes | The first-hour test fails late | The test runs at every gate from U2; the career owns the script, the interface owns the counter |

### 13.2 Technical choices (decided here)

| # | Choice | Why |
| --- | --- | --- |
| T1 | `bevy_ui` + `bevy_ui_widgets` with our own `kn-ui` component library; `UiMaterial`s for the special pieces; no egui in the shipped game | One look; retained and cheap; text and accessibility from Bevy; already proven with the agent host (§6) |
| T2 | The typeface: **IBM Plex Sans, Plex Sans Condensed and Plex Mono** (SIL OFL 1.1, Reserved Font Name "Plex") as the default pick, shipped as unmodified font files; Inter with a separate mono and Roboto Flex with Roboto Mono are the alternates on the specimen | One superfamily covers the interface, condensed stencils and plates (`builder.md` Q1's "condensed and bold cuts"), and the code editor's monospace; tabular figures; companion families for other scripts. Confirmed or switched at the U0 specimen review (`interface-visual.md` §2.1) |
| T3 | Our own icon set in a small path format, rasterised by `kn-screen-raster` and into the MSDF atlas; meanings from ISO 7000, IEC 60417, ISO 2575 and ISO 6405 where a standard symbol exists | One rasteriser for screens and icons; clean room; real equipment symbols where they exist |
| T4 | UI text and tokens in display-referred sRGB after tone mapping; in-world screens scene-referred | The interface never changes brightness with auto exposure; screens behave like real backlit screens |
| T5 | Animations and delays counted in frames; no wall clock in UI logic | Deterministic replays (§7.3) |
| T6 | The UI emits intents consumed at fixed-step boundaries | One input path for players and the agent (§7.3) |
| T7 | Pause pauses the simulation in every mode; full menus freeze the 3D render to a blurred still | Single player (plan §11.4); smooth menus and low power |
| T8 | No native dialogs; an in-game file browser over the game's folders, with "Show in Finder" | The agent can drive it; one style (§7.5) |
| T9 | Fluent for strings; our own deterministic number and unit formatter with CLDR separator tables | Permissive, deterministic, testable |
| T10 | The screen graph is data in `kn-ui-core`, checked in CI for reachability and Back | No dead ends by construction |
| T11 | The UI audit tool (`kinetic --ui-audit`, silent) checks contrast against real pixels, clipping, sizes, focus and names | Catches what screenshots alone miss; a check, not a player |
| T12 | Units: SI by default with per-quantity choices (bar or kPa or psi; °C or °F; km/h or mph; L or US gal), the default set derived from the system region at first run | Makers worldwide (plan §24); one formatter |

### 13.3 Questions (decided)

All four are decided as recommended, under the owner's delegation (2026-12-11): graphite night with a blue accent and a
light theme available; first launch is one welcome card then straight into the first contract; the instrument repeater
is on by default in outside cameras; English only at release, built ready for translation, decided again at Phase 7.
The original questions follow.


Not reopened: keyboard and mouse only, fully rebindable; the cab view as the main view; vehicle cameras on screens;
real by default with assists and hints; one OFL neo-grotesque typeface; real colours in the world; the phone as the
contract board.

1. **Q1, the overall visual mood** of menus and panels.
   - (a) **Graphite night:** dark warm-grey surfaces, white type, one cool accent (a clear signal blue), like a premium
     car's cabin at night; a light theme available;
   - (b) **Engineering paper:** light, off-white surfaces with dark type and fine rules, like a technical manual; a dark
     theme available;
   - (c) **Graphite with a warm accent** (a soft amber), the most "machine" feeling, at the cost of amber also meaning
     caution, so caution would move to a different hue treatment.

   *Recommendation:* (a). Dark surfaces sit best over a 3D world and at night, keep attention on the scene, and leave
   amber and red free to mean caution and danger as they do on real equipment (IEC 60073). The manual and booklet use
   the light theme by default, because they read like paper.
2. **Q2, the very first launch.**
   - (a) A single welcome card (three questions, `interface-screens.md` §4.1), then straight into the career's first
     contract at the base; sandbox and lessons one click away on the same card;
   - (b) The main menu first, where the player chooses career, sandbox or lessons;
   - (c) A short separate tutorial before the career.

   *Recommendation:* (a): it is plan §22.5's "minutes to fun", and the career's first hour (`career.md` §2.1) already
   is the tutorial, taught by doing.
3. **Q3, the instrument repeater** (a HUD strip that repeats only what the vehicle's own instruments show, §3).
   - (a) Offered as an assist, on by default in outside cameras only;
   - (b) Offered, off by default everywhere;
   - (c) Not offered: the cab's instruments only.

   *Recommendation:* (a): outside cameras hide the gauges, and the repeater shows nothing a real driver would not
   have; purists switch it off.
4. **Q4, languages at release.**
   - (a) English only until release, with everything built ready for translation (§6.5), and languages chosen after;
   - (b) English plus a first set chosen now (for example German, French, Spanish, Japanese), translated before
     release, which costs money for professional translation;
   - (c) English plus community translations through the mod interface.

   *Recommendation:* (a) now, deciding (b) or (c) at Phase 7; nothing in the design blocks either.

---

## 14. References

Cross-cutting (each sub-document lists its own):
- `docs/PLAN.md` §§12.3, 13.3, 14, 18.4a, 19.2, 22, 24; `docs/agent-player.md`; `docs/decisions.md` §§8, 9.
- Apple. *Human Interface Guidelines* (macOS: layout, typography, colour, motion, accessibility, keyboard).
  developer.apple.com/design/human-interface-guidelines.
- W3C (2023). *Web Content Accessibility Guidelines (WCAG) 2.2*. W3C Recommendation.
- Game Accessibility Guidelines (Ellis, Ford-Williams, Hamilton et al., 2012–). gameaccessibilityguidelines.com.
- Google. *Material Design 3: Motion* (easing and duration). m3.material.io.
- Bringhurst, R. (2012). *The Elements of Typographic Style* (4th ed., v4.0). Hartley & Marks.
- Card, S. K., Robertson, G. G., & Mackinlay, J. D. (1991). The information visualizer, an information workspace.
  *Proc. CHI '91*, 181–186.
- Endsley, M. R. (1995). Toward a theory of situation awareness in dynamic systems. *Human Factors*, 37(1), 32–64.
- Nielsen, J. (1993). *Usability Engineering*. Academic Press.
- Shneiderman, B. (1983). Direct manipulation: a step beyond programming languages. *Computer*, 16(8), 57–69.
- Wickens, C. D., & Carswell, C. M. (1995). The proximity compatibility principle. *Human Factors*, 37(3), 473–494.
- ISO 2575:2021 *Road vehicles — Symbols for controls, indicators and tell-tales*.
- IEC 60073:2002 *Basic and safety principles for man-machine interface, marking and identification — Coding
  principles for indicators and actuators*.
- ISO 15008:2017 *Road vehicles — Ergonomic aspects of transport information and control systems — Specifications
  and test procedures for in-vehicle visual presentation*.
- Project Fluent (Mozilla), `fluent-rs` (Apache-2.0 OR MIT); Unicode CLDR.
- Bevy 0.20.1 source: `bevy_ui`, `bevy_text`, `bevy_ui_widgets`, `bevy_input_focus`, `bevy_a11y`, `bevy_feathers`;
  `taffy` 0.14, `parley` 0.11, `swash` 0.2, AccessKit 0.24.

---

## Pre-validation (2026-12-12)

Correction from `docs/research/prevalidate-frame-budget.md` (§8.3, item 20), applied here: play defaults to a
fullscreen, direct-to-display mode (about −16 ms of latency, no compositor GPU cost), with windowed as a setting
(§2, §7.1), and the `F3` overlay's engineering layer gains a latency readout beside the simulation's busy work, chain
and missed vblanks (§5). The UI budgets themselves were not changed by the pre-validation.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md` S2, the check's §5 item 17): the HUD's main-thread
cost sits inside the 2.0 / 3.0 ms game systems with the UI's 0.30 ms share (`consistency.md` §3.2); §13.3's questions
recorded as decided as recommended, under the owner's delegation.
