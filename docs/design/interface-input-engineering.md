# Interface: input and the engineering layer's tools

Part of the [interface design](interface.md). Keyboard and mouse only at launch, fully rebindable (plan §12.3): the
action map, rebinding and conflicts, operating the cab's real controls with the mouse, focus, tooltips and undo; then the
opt-in engineering layer (plan §24): values with units, probes, plots, the schematic and explain panes, instruments and
benches, and exports. Crates: `kn-input-map` (no Bevy), `kn-ui-core` (`Readout`, formatter), `kn-ui`, `kn-probe-ui`.

---

## 1. The action map

- **Actions, not keys.** Every input the game reacts to is a named action (`drive.throttle`, `cab.horn`,
  `ui.back`, `flow.lens_next`, `builder.undo`), declared once in `kn-input-map` with its kind: a button (press),
  a held button (with hold or toggle as a per-action setting), an axis built from two keys with a rate (the rates of
  steering, pedals and levers belong to `person-physiology-camera.md` §2.3), the wheel, or the mouse's motion.
- **Contexts** group actions: Menu, On foot, Seated (with a sub-context per vehicle class: road, tracked, rotorcraft,
  fixed wing, boat, rail, crane cab, excavator cab), Builder, Flow view, Photo, Text entry, Phone. Contexts **stack**
  (Flow view over Seated over the base), and each declares which contexts it may be active with.
- **Bindings:** a primary and a secondary binding per action; a binding is a physical key with modifiers (`⇧ ⌃ ⌥ ⌘`), a
  mouse button, or the wheel up or down; double-tap as an option for buttons.
- **The default map** is a data file (`assets/input/default.ron`) built from the defaults the other designs choose
  (walking and driving in `person-physiology-camera.md` §2.3, the flow view's lenses in `flow-view.md` §3.2, the
  builder's tools in `builder-editor.md`) plus the interface's own:

| Action | Default | Context |
| --- | --- | --- |
| Back, close, pause | `Esc` (reserved, §2.3) | All |
| Settings | `⌘,` | All |
| Quit (autosaves) | `⌘Q` (reserved) | All |
| Quick save | `⌘S` | World |
| Manual | `F1` | All |
| Clean screen | `F2` | World |
| Performance overlay | `F3` | All |
| Photo mode | `F12` | World |
| Map | `M` | World |
| Phone | `Tab` | World |
| Show the goal | `G` | World |
| Cursor mode (free the pointer in first person) | hold `⌥` (toggle available) | On foot, Seated |
| Command palette | `⌘K` | Builder, engineering panels |
| Undo, redo | `⌘Z`, `⇧⌘Z` | Builder, text, settings pages, photo mode |

`UI-06` proves the assembled default map has no conflict in any set of contexts that can be active together.

---

## 2. Rebinding and conflicts

### 2.1 The controls page

Actions are listed by context with search by words ("horn", "lights", "boom"), each row showing its primary and
secondary keycaps. Clicking a keycap (or `Enter` on it) starts **capture**: "Press a key or button… (`Esc` to cancel,
`⌫` to clear)". The next press becomes the binding. Hold or toggle, and double-tap, are chosen on the row.

### 2.2 Conflicts

- **Computed, not guessed.** Two bindings conflict when they are equal and their actions' contexts can be active
  together. The same key in contexts that never coexist (`W` in Menu and in Seated) is not a conflict.
- **Shadowing is declared.** An upper context may intentionally take a key from a lower one while it is active (the flow
  view's `C` for cutaway over walking's crouch); the page shows it as a note ("While the flow view is on, `C` cuts away
  instead of crouching"). **Safety actions** (brake, emergency stop, leave the vehicle, horn) can never be shadowed;
  a binding that would shadow one is refused with the reason.
- **Resolving on capture:** a conflicting capture shows both actions inline: "Also used by *Horn* (Seated). **Swap**
  · **Replace** · **Cancel**". Replace leaves the other action unbound, which the page then flags in the `caution`
  style until it is bound again or the player confirms it should stay unbound.
- **Undo** reverses the last rebind; **Restore defaults** works per context or for all.

### 2.3 Reserved keys

`Esc` (back and pause) cannot be rebound, so the player can always get out (WCAG 2.1.2, no keyboard trap); `⌘Q`, `⌘H`,
`⌘M`, `⌘Tab` and `⌘Space` belong to macOS and are never bound by the game (Apple HIG, *Keyboard shortcuts*). Every
other key, including `F3`, is rebindable.

### 2.4 Keyboard layouts and key labels

Bindings are stored by **physical key** (Bevy's `KeyCode`), so the walking cluster stays under the left hand on any
layout. The keycap shows the **label** the player's layout prints on that key:
- the label is learned from the logical key whenever the key is pressed (during capture, or in play), and stored with
  the profile;
- until a key has been seen, labels come from a layout table chosen in the controls page (US, UK, German, French AZERTY,
  Spanish, Nordic, Swiss), defaulting from the system locale;
- reading the layout directly from macOS would need an `unsafe` boundary call; this design avoids it. If a layout
  proves wrong often, a small audited macOS boundary crate is the fallback, added only with the owner's approval.

### 2.5 Profiles and files

Binding profiles (default, left-handed with the arrow cluster, and the player's own) are text files in
`~/Documents/Kinetic/Controls/`, versioned by the binding schema, importable and exportable through the in-game file
browser (§11) and shareable.

---

## 3. Hands on the controls with the mouse

The main view is first person in the cab with the hands on the real controls (plan §12.3). The mouse works like a gaze
and a hand (`person-physiology-camera.md` §2.3; `person-motion-interaction.md` §2.2):

| Mode | How it works |
| --- | --- |
| **Look** (default in first person) | The mouse turns the head (raw, no acceleration); the aim dot marks the gaze point. Resting the dot on a control for 12 frames shows its label. |
| **Cursor** (hold `⌥`, or toggle) | The head holds still and a pointer appears, for dense panels and screens. Everything below works the same with the pointer instead of the dot. |
| **Click** | Presses what is under the dot or pointer: a push button stays pressed while the mouse button is held (a finger on it); a toggle flips; a latching button latches by its own mechanism; a guarded switch takes one click to lift the guard and one to flip; a touch screen receives a touch at that point (`computers-hardware.md` §8.4). |
| **Drag** | Moves a proportional control along its own travel: the control's motion axis (from its internal coordinate, `builder-families.md` §6) is projected to the screen, and the drag's component along it, divided by the projected length of the full travel, sets the hand's target. A rotary control turns with a drag around its projected centre, or with a vertical drag when it faces the camera edge-on. While dragging, the head holds still and the pointer hides. |
| **Scroll** | One detent per wheel line on a detented control (rotary switches, the ignition key); 2 % of travel per line on a continuous one (a throttle lever, a dimmer). `⇧` gives fine control (a quarter of the step). |
| **Release** | The control does what its mechanism does: a friction lever stays, a sprung joystick returns, a dead-man pedal lifts (`builder-design-language.md` §10). The interface never holds a control in place on its own. |

- **The hand does it.** Every click, drag and scroll becomes a target for the hand's IK and the control's damped drive
  (`builder.md` T12), so the hand is seen moving and the control's state is the simulated one; a control out of reach
  says "Out of reach" in its label (the person must lean or stand, a real limit).
- **Keys for the controls that are driven continuously:** steering, pedals, gears, a crane's or excavator's joysticks
  are bound to keys with real rates; the joystick pattern (for example the ISO and SAE excavator patterns, ISO 10968) is
  a property of the machine's own pilot plumbing and its pattern-change valve, never a setting.
- **Mouse steering** (plan §22.3) is a setting in the controls page; its feel belongs to `person-physiology-camera.md`.
- **Sensitivity** is separate for looking, for the hands on controls, and for the builder's camera.

---

## 4. Pointer, keyboard and focus in menus

### 4.1 Keyboard alone and mouse alone

Every menu and panel is fully operable with the keyboard alone (WCAG 2.1.1) and with the mouse alone (text entry
aside). Focus moves with `Tab` and `⇧Tab` in reading order and with the arrows inside a group; `Enter` activates,
`Space` toggles; the focus ring (the accent, 2 points, outside the control) is always visible on keyboard focus and is
never covered (WCAG 2.4.7, 2.4.11). The mouse hover and the keyboard focus are separate, as on macOS.

### 4.2 Tooltips

- Appear after the pointer rests 30 frames on a control, or 30 frames after keyboard focus lands on it; once one has
  shown, the next appears after 6 frames if the pointer moves to another within 30 frames (Apple HIG, *Help tags*).
- Contain the name, one plain line of what it does, and its binding as a keycap; the engineering layer may add values.
- Never cover the thing they describe; dismissible with `Esc`, hoverable so the pointer can move onto them, and they
  stay while hovered (WCAG 1.4.13).
- Counted in frames, so the agent player's sessions replay identically (`interface.md` §7.3).

### 4.3 The command palette

`⌘K` in the builder and the engineering panels opens a search over every action available in the current contexts, by
name and synonyms, showing each one's keycap; `Enter` runs it. It is a finder, not a side door: it runs the same action a
key or button would (`builder-editor.md` §15).

### 4.4 Trackpads

Plan §12.3's "keyboard and mouse" includes a Mac trackpad used as a mouse: two-finger scrolling arrives as pixel deltas
and is converted to lines for detented controls (with a threshold so a light touch does not click a rotary switch);
pinch zooms the map and the builder's camera (Bevy's gesture events); a force click is a click. No gesture is required
for anything.

---

## 5. Undo, where it makes sense

| Where | Undo | How |
| --- | --- | --- |
| The builder | Everything | The operation log with exact replay (`builder-editor.md` §7) |
| Text fields, the code editor | Everything | Per field, `⌘Z` and `⇧⌘Z` |
| Settings pages | Each change; page reset | `⌘Z` on the page; Restore defaults; display changes revert unless kept |
| Key bindings | The last rebinds | `⌘Z` on the controls page; Restore defaults |
| Photo mode | Camera and lens changes | `⌘Z` steps back through the edits |
| Saves and files | Deletion | Recently deleted, restorable for 30 days |
| The map | Waypoints | `⌘Z` removes the last |
| **The world** | **No undo** | The world is real and runs in real time (plan §12.3); a crash, a wrong cut or a blown fuse is undone by repair, as in reality. Sandbox may later offer replays (plan §10, Phase 6), never a rewind of the career |

---

## 6. Text entry

Text fields, search fields and the code editor take text through Bevy's text input from keyboard events, with
macOS input-method composition through winit's IME events when a language needs it (`interface.md` §6.5). Standard Mac
editing keys work (`⌥←` by word, `⌘←` to line start, `⌘A`, `⌘C`, `⌘V`, `⌘X`). The agent player types through key events
(`interface.md` §7.4).

---

## 7. Values and units: the `Readout`

### 7.1 The type

Every number the interface shows is a `Readout` in `kn-ui-core` (moved from the builder, `interface.md` §9): built from
a `kn-units` quantity (CLAUDE.md rule 6), never a bare `f64`, and tagged with:
- its **layer** (`Game` or `Engineering`) and whether the player **asked** for it (the first-hour counter, plan §24);
- its **source** (a sensor part, a solver value through the flow view's observer, an estimate) so the tooltip can say
  where it comes from;
- its **stated accuracy** where the model states one (`validation.md` §5), which limits the digits shown (§7.4).

### 7.2 Formatting

After ISO 80000-1:2022 and the SI Brochure (BIPM 2019, §5.4):
- a narrow no-break space between number and unit (`12.4 V`), unit symbols upright and never pluralised, `°C` with the
  space, `°` for angles without it; the true minus sign; `×` and `·` in compound units (`N·m`);
- prefixes chosen from a set allowed per quantity (V: mV, V, kV; A: mA, A, kA; W: W, kW, MW; Ω: mΩ, Ω, kΩ, MΩ), switching
  up at 1,000 and down at 900 so a value near a boundary does not flicker;
- three significant figures by default, four in a detail view; never more digits than the stated accuracy supports
  (a value good to 1 % shows at most three significant figures), so the display never claims false precision;
- digit grouping and the decimal sign from the locale (CLDR data checked into a table); in the engineering layer, groups
  of three separated by a narrow space (ISO 80000-1);
- a value that cannot be read (a sensor fault, a not-a-number) shows `—` with the reason in its tooltip, never a
  number;
- formatting is deterministic and round-trips: a parsed value lies within half a last digit of the original (`UI-13`).

### 7.3 Unit preferences

SI by default, with choices per quantity, the default set taken from the system region at first run (US customary for
the regions that use it), changeable on the Gameplay page:

| Quantity | Choices (default first) |
| --- | --- |
| Pressure (fluid power, tyres) | bar · kPa · MPa · psi |
| Temperature | °C · °F · K |
| Speed | km/h · mph · m/s · kn |
| Flow | L/min · m³/h · US gal/min |
| Volume | L · US gal · imp gal |
| Torque | N·m · lbf·ft |
| Power | kW · hp (mechanical) |
| Mass | kg and t · lb |
| Length | m and mm · ft and in |
| Electrical quantities | Always SI (V, A, W, Ω, Hz, F, H) |

Instruments in the world are graduated in what their part says (an aircraft's airspeed indicator in knots, a pressure
gauge with a dual bar and psi face); they are parts, not readouts.

### 7.4 Readable values

- Displayed numbers refresh about four times a second with the mean over the interval, as digital meters do; a plot of
  the same probe shows every step (§8).
- Tabular figures, right-aligned in columns on the decimal sign.
- Limits show beside values in the engineering layer as a thin bar from the part's rating (a cable's ampacity, a
  hose's working pressure), in `caution` past 80 % and `danger` past 100 %, always with an icon and words.

---

## 8. Probes and plots

### 8.1 Probes

- **Dropped** with `⌥`-click on a cable, hose, shaft or port in the flow view (`flow-view.md` §3.2), or by clipping a
  hand instrument's leads to a port (`person-motion-interaction.md` §3.4). A probe is a point and a quantity (voltage,
  current, pressure, flow, temperature, speed, torque).
- **The probe panel** (docked, collapsible) lists probes: an automatic name from the part and port ("Boom cylinder,
  rod side, pressure"), the value, minimum and maximum since reset, a sparkline, and buttons to plot, rename, reset and
  remove. Up to 64 probes. In the world each probe has a small tag (MSDF, `flow-view-glass.md`).
- **Display only.** Probes read through the flow view's observer (`kn-couple-flow`); they show what an instrument
  would and never change the simulation. The agent player sees them only on screen.
- Probe sets are kept with the vehicle's file, so an engineering setup survives a reload.

### 8.2 Logging

Every probe logs into memory at the simulation step (240 Hz): the last 60 s at full rate, and the whole session at
10 Hz as minimum, maximum and mean. Sixty-four probes for an hour need about 4 MB plus 28 MB (UI-M2). For a full-rate
record of a long run the player starts the **data logger**, which streams to a file (§11) instead of memory.

### 8.3 Plots

- **Kinds:** time plots (several traces on a shared simulation-time axis), XY plots (a pump's flow against pressure with
  its operating point moving on the datasheet curve), the oscilloscope and the logic analyser of
  `computers-programming.md` §5, and bar meters.
- **Interaction:** wheel over an axis zooms it, drag pans, double-click autoscales, two cursors give Δt and Δvalue, a
  log axis on request; the legend toggles traces.
- **Honest drawing:** each pixel column draws the minimum and maximum of the samples under it (Jugel et al. 2014), so a
  spike is never hidden by thinning; ticks at "nice" numbers (Heckbert 1990); light gridlines at major ticks only, no
  3D, no decoration (Tufte 2001).
- **Colours** from `kn-flow-map`'s colour-blind-safe palette, with a line style per trace as well, so traces stay
  distinct without colour (`interface-visual.md` §3.4).
- **Cost:** one `UiMaterial` draw per plot from the decimated buffers; 8 plots within `interface.md` §7.1's flow-view
  line.

---

## 9. The schematic and explain panes

- **Schematic mode** (`S` in the flow view, engineering layer): the circuit drawn by `kn-schematic` in IEC 60617 or
  ISO 1219 symbols (`flow-view.md` §7) in a pane beside the 3D view or full screen; selection syncs both ways (click a
  symbol, the part lights in the world; click a part, its symbol is selected); pan and zoom; live values on the
  symbols' terminals in the engineering layer. Editing the schematic edits the build (plan §24.2), through the
  builder's operations.
- **Explain mode** (`E` on a hovered part, `flow-view.md` §3.2): a panel beside the part with, in the game layer, one
  plain sentence of what it does now ("The relief valve is open: the pump is pushing more than the boom can take"),
  and, in the engineering layer, the equation it follows typeset with its live values substituted
  (`flow-view-energy-engineering.md`), its stated accuracy and a link to its manual page.

---

## 10. Instruments, benches and reports

- **Hand instruments** (multimeter, clamp meter, pressure gauge, oscilloscope) are parts with their own screens and
  dials (plan §24.2); the interface draws nothing over them.
- **The bench** (`builder-editor.md` §11; plan §24.2 test benches): a panel with the test's steps (a load step, a fault,
  a duty cycle), live plots, and result lines in plain words with pass or fail icons; the engineering layer adds the
  measured values against their limits.
- **Reports** gather a bench run or a career deliverable (`career.md` §5) into a document: title, setup, plots, results,
  stated accuracy and the honesty statement (plan §24.4), exported as PDF.

---

## 11. Exports and the in-game file browser

- **One folder:** `~/Documents/Kinetic/` with `Saves`, `Vehicles`, `Kits`, `Controls`, `Photos`, `Exports`, `Logs`.
- **The file browser** is an in-game screen (`interface.md` §7.5): the game's folders with thumbnails and details,
  new folder, rename, delete to Recently deleted, and for imports read-only browsing of the home folder's Desktop,
  Documents and Downloads. **Show in Finder** reveals a file with the system's `open -R` command.
- **Exports** (plan §24.2): logged signals as CSV (simulation time in seconds, SI values, a header with units and the
  build stamp); schematics as SVG or PDF; the bill of materials as CSV; reports as PDF; logic-analyser traces as VCD
  (`computers-programming.md` §9.2). Every export names its file by what it is and the game date, and says where it went
  in a toast with Show in Finder.
- **Determinism:** an export of the same session is byte-identical (no wall-clock time inside the file; the real date
  appears only in the file's own metadata).

---

## 12. Never in the way

- The engineering layer's panels exist only when the layer is on or a details button was pressed; nothing opens by
  itself.
- Panels are docked, collapsible and remembered per context; they never take keyboard focus from driving: in first
  person the mouse keeps looking until the player enters cursor mode.
- No engineering panel is modal; `Esc` closes the topmost.
- In the game layer none of §7.3's choices, §8, §9's schematic, §10's values or §11's exports appear; the first-hour
  counter proves it (`UI-12`).

---

## 13. References

- ISO 80000-1:2022 *Quantities and units — Part 1: General*.
- BIPM (2019). *The International System of Units (SI Brochure)*, 9th ed., §5.4.
- W3C (2023). *WCAG 2.2*: 1.4.13 Content on Hover or Focus, 2.1.1 Keyboard, 2.1.2 No Keyboard Trap, 2.4.3 Focus Order,
  2.4.7 Focus Visible, 2.4.11 Focus Not Obscured.
- Apple. *Human Interface Guidelines*: Keyboards and keyboard shortcuts, Pointing devices, Help tags (tooltips).
- Game Accessibility Guidelines (2012–): "allow controls to be remapped", "avoid repeated inputs", "include an option to
  adjust the sensitivity of controls". gameaccessibilityguidelines.com.
- Heckbert, P. S. (1990). Nice numbers for graph labels. In A. Glassner (Ed.), *Graphics Gems* (pp. 61–63). Academic
  Press.
- Jugel, U., Jerzak, Z., Hackenbroich, G., & Markl, V. (2014). M4: a visualization-oriented time series data
  aggregation. *Proc. VLDB Endowment*, 7(10), 797–808.
- Tufte, E. R. (2001). *The Visual Display of Quantitative Information* (2nd ed.). Graphics Press.
- ISO 10968:2020 *Earth-moving machinery — Operator's controls*.
- Fitts, P. M. (1954). The information capacity of the human motor system in controlling the amplitude of movement.
  *Journal of Experimental Psychology*, 47(6), 381–391.
- Unicode CLDR (number and date formats); IEC 60617; ISO 1219-1:2012.
