# Interface: the visual system and the component library

Part of the [interface design](interface.md). What "clean, premium" (plan §22.2) means as rules a component can be
checked against: type, grid and spacing, colour, motion, icons, density, light and dark, the one component library
every screen, panel, card and HUD element is built from, and how the look is reviewed. Crates: `kn-ui-core` (tokens,
no Bevy) and `kn-ui` (components on `bevy_ui`).

**What "clean, premium" means here**, in one list (each line is a rule below):
1. One typeface, set well: a strict scale, generous line spacing, tabular figures for every changing number.
2. Few, quiet surfaces: dark or light neutrals, one accent, colour reserved for meaning.
3. Space as structure: a 4-point grid, alignment to it everywhere, more space between groups than within them.
4. Hairline precision: 1-device-pixel rules, pixel-snapped edges, crisp text at 1080p and on Retina.
5. Motion that explains and settles quickly; nothing bounces, nothing waits.
6. Icons drawn as one family, used with words, never instead of them where a word is clearer.
7. Restraint: fewer elements, fewer borders, fewer boxes; nothing on screen without a reason.

---

## 1. Units, scale and the target display

- **The point.** All sizes are in **points**: 1 point is 1 logical pixel, so 1 device pixel on the owner's 1080p
  display (scale factor 1) and 2 on a Retina display (scale factor 2), as on macOS (Apple HIG, *Layout*).
- **UI scale** (80 % to 150 %) multiplies every size; **text size** (90 % to 200 %) multiplies text and the rows that
  hold it, and layouts reflow. Both default from the system at first run (`interface-screens.md` §4.1).
- **Viewing assumption** for the minimum sizes: a 24-inch 1080p display at about 60 cm (pixel pitch about 0.277 mm).
  At that distance 16-point body text has a cap height of about 3.1 mm, about 17.5 arcminutes; ISO 9241-303 asks for
  at least 16 and prefers 20 to 22 for reading, which the "Large" text size (125 %) gives.

---

## 2. Typography

### 2.1 The family

The typeface category is decided (`builder.md` §12.2 Q1: one SIL-OFL neo-grotesque family with tabular figures, with
condensed and bold cuts for stencils and plates). The family itself is a technical choice, confirmed on a **type
specimen** rendered in the game at U0 (`interface.md` §11):

| Candidate | Licence | Sans / condensed / mono | Tabular figures | Other scripts | Notes |
| --- | --- | --- | --- | --- | --- |
| **IBM Plex Sans + Sans Condensed + Mono** (default pick) | SIL OFL 1.1, Reserved Font Name "Plex" | All three in one superfamily, static weights | Yes (`tnum`) | Companion families for many scripts | Engineered, industrial character that suits machines and schematics; the reserved name means we ship the font files unmodified (no subsetting under the same name) |
| Inter + a separate OFL mono | SIL OFL 1.1 | Sans and display optical size; no condensed cut | Yes | Latin, Greek, Cyrillic | Very neutral and modern; stencils would need another family, breaking "one family" |
| Roboto Flex + Roboto Mono | SIL OFL 1.1 | Width axis gives condensed; optical size and grade axes | Yes | Latin, Greek, Cyrillic | Grade could balance weight between light and dark themes without reflow; depends on variable-font support in `bevy_text` |

**Selection criteria on the specimen**, measured, then the owner's eye: legibility at 13 and 16 points at scale 1 with
hinting (stems not blurred, `1 l I` and `0 O` distinct); the unit symbols and signs we need (`° µ Ω ² ³ · − ± × ≤ ≥ →
⌘ ⇧ ⌥`, the true minus U+2212 and the narrow no-break space U+202F); tabular figures with the same width in every
weight used; the condensed cut legible on a 40 mm rating plate; the mono distinguishing `0O`, `1lI`, `{}`, `()`.

The monospace cut is used for code, logs and hex values only (`computers-programming.md` §2). Everything else uses the
sans.

### 2.2 The type scale

A ratio of about 1.2 (a minor third), rounded to whole points, after Bringhurst's advice to choose a scale and keep to it
(Bringhurst 2012, §3.1.1):

| Token | Size / line height (pt) | Weight | Use |
| --- | --- | --- | --- |
| `hero` | 48 / 56 | SemiBold | Main menu title, the welcome card |
| `display` | 34 / 40 | SemiBold | Screen titles in menus |
| `heading` | 28 / 34 | SemiBold | Section headings in menus and the manual |
| `title` | 23 / 28 | Medium | Panel and card titles |
| `subhead` | 19 / 26 | Medium | Group labels, the goal line |
| `body` | 16 / 23 | Regular | Default text, settings explanations, manual prose |
| `body-compact` | 14 / 20 | Regular | Dense panels (builder, engineering tables) |
| `label` | 13 / 18 | Medium | Field labels, column headers, keycaps, tooltips' secondary line |
| `micro` | 12 / 16 | Medium | The build stamp, axis tick labels; never a value the player must read |

Rules:
- **Line length** for reading text (manual, explanations) is 45 to 75 characters, 66 ideal (Bringhurst §2.1.2): the
  manual column is at most 34 em wide.
- **Line spacing** 1.4 to 1.45 for body text, 1.15 to 1.2 for headings.
- **Weights:** Regular, Medium and SemiBold; Bold only in stencils and plates; light weights never below `heading`.
- **Capitals** are rare: short section labels may be set in capitals with 5 % tracking (Bringhurst §3.2.2); no
  sentence in capitals.
- **Figures:** tabular lining figures (`tnum`) for every number that changes or sits in a column (readouts, timers,
  prices in lists); proportional figures in prose.
- **Numbers and units:** a narrow no-break space between a number and its unit, the true minus sign, `×` not `x`
  (ISO 80000-1; `interface-input-engineering.md` §7).
- **Truncation:** an ellipsis at the end, the full text in a tooltip; names of parts and places truncate in the middle
  when their end distinguishes them ("Hydraulic hose … left boom").

### 2.3 Hierarchy without boxes

Hierarchy comes first from size and weight, then from space, then from tone (`text-1`, `text-2`, `text-3`), and only
last from rules and surfaces. A settings page is a column of rows separated by space and hairlines, not a stack of
bordered boxes.

### 2.4 Sizes the player controls

Text size 90 % to 200 % in 5 steps (90, 100, 125, 150, 200); every component's height follows its text, so nothing
clips; panels that would exceed the window scroll. The HUD's text follows the same setting, and captions have their own
size (`sound-runtime.md` §4.3). The first run offers "Standard" and "Large" (`interface-screens.md` §4.1).

### 2.5 Rendering

Text is drawn at native resolution after tone mapping, pixel-snapped, hinted at scale 1 and unhinted at scale 2, with a
small measured stem darkening for light text on dark surfaces (`interface.md` §6.4). The specimen screen shows every
token at both scales, light and dark, so the tuning is judged on the real renderer.

---

## 3. Colour

### 3.1 Tokens in OKLab

Colours are defined in OKLCH (Ottosson 2020), so steps of lightness look even and a hue keeps its lightness when
chroma changes; `kn-ui-core` converts to sRGB and checks every text and non-text pair's WCAG contrast ratio in a
property test (`UI-02`). The values below are for the recommended "graphite night" mood (`interface.md` §13.3 Q1);
another mood changes the numbers, not the tokens.

| Token | Dark theme (OKLCH) | Light theme (OKLCH) | Use |
| --- | --- | --- | --- |
| `bg` | 0.16 0.006 60 | 0.975 0.004 60 | Window background behind menus |
| `surface-1` | 0.20 0.006 60 | 1.00 0 0 | Panels, cards |
| `surface-2` | 0.24 0.006 60 | 0.955 0.004 60 | Raised controls, rows on hover |
| `surface-3` | 0.29 0.006 60 | 0.92 0.004 60 | Pressed, selected rows |
| `rule` | 0.34 0.006 60 | 0.86 0.004 60 | Hairlines, dividers |
| `text-1` | 0.96 0.004 60 | 0.20 0.006 60 | Primary text |
| `text-2` | 0.78 0.006 60 | 0.40 0.006 60 | Secondary text |
| `text-3` | 0.64 0.006 60 | 0.53 0.006 60 | Tertiary text, placeholders, disabled labels |
| `accent` | 0.70 0.13 245 | 0.52 0.15 250 | Selection, focus, the primary button, links |
| `on-accent` | 0.16 0.006 60 | 1.00 0 0 | Text on the accent |

Contrast floors (WCAG 2.2: 1.4.3 text 4.5:1, large text 3:1; 1.4.11 non-text 3:1): with the values above, `text-1` on
`surface-2` is about 14:1, `text-2` about 8:1 and `text-3` about 4.6:1; `accent` against `surface-1` is above 3:1 for
non-text and above 4.5:1 as text. The test fails the build if any pair falls below its floor.

### 3.2 Semantic colours

Meanings follow the coding of real equipment, so the interface agrees with the world's tell-tales and lamps (IEC 60073;
ISO 3864-1 for safety colours; ISO 2575 for vehicle tell-tales):

| Token | Meaning | Dark theme (OKLCH) | Always paired with |
| --- | --- | --- | --- |
| `danger` | Danger, a fault that stops work, an irreversible action | 0.66 0.19 25 | A filled triangle or octagon icon and a word |
| `caution` | Abnormal, needs attention soon | 0.82 0.15 85 | A triangle outline icon and a word |
| `normal` | Working, passed, ready | 0.75 0.15 150 | A tick icon and a word |
| `info` | Neutral information | `text-2` | An "i" icon |

The accent is the interface's own colour for selection and focus and never means a state. In the engineering layer,
plots and probes use `kn-flow-map`'s colour-blind-safe categorical palette (`flow-view.md`), so a trace has the same
colour in the flow view and in its plot.

### 3.3 Surfaces over the 3D world

- **Never bare text on the scene.** HUD text sits on a scrim (`surface-1` at 78 % opacity) whose opacity rises to 92 %
  when the auto-exposure histogram says the scene behind is bright (snow, sky, white walls), so contrast holds in any
  light (`rendering.md` §3.2). The UI audit measures it against the real pixels (`UI-03`).
- **Behind full menus**, the world's last frame, blurred once and dimmed 40 %, is the background (`interface.md` §7.2).
- **No live blur in play** by default: it costs GPU every frame for little gain; Ultra may enable it for the HUD's
  scrims.
- **Display-referred.** The interface is drawn after tone mapping, so auto exposure never changes its brightness; a
  paper-white of about 200 cd/m² is assumed if an extended-dynamic-range path is ever enabled.

### 3.4 Colour is never alone

Every state carried by colour is also carried by shape, icon, text or pattern (WCAG 1.4.1; Game Accessibility
Guidelines: "ensure no essential information is conveyed by a colour alone"). The colour-vision setting (protan,
deutan, tritan, achromatic) adjusts the semantic and plot palettes using the same simulation as the flow view
(Machado, Oliveira and Fernandes 2009), shared through `kn-flow-map`. A high-contrast mode raises text to 7:1, makes
panels opaque, thickens rules to 2 points and the focus ring to 3.

---

## 4. Space, grid and shape

- **Base unit 4 points.** Spacing tokens: 2, 4, 8, 12, 16, 24, 32, 48, 64. Everything aligns to the 4-point grid; text
  baselines to it in reading layouts.
- **Grouping by proximity** (Gestalt; Wertheimer 1923): space inside a group is at most half the space between groups
  (8 inside, 16 to 24 between, 32 to 48 between sections).
- **Menus** use a 12-column grid with 24-point gutters, content at most 1,440 points wide, centred, 64-point margins at
  1920 points; the main menu and settings use two zones: navigation (3 columns) and content (up to 7), leaving the
  right side for a preview where one helps (`interface-screens.md` §3.4).
- **HUD safe margins** 24 points from the window edge; nothing in the central 40 % of the frame except the aim dot and
  transient prompts (`UI-07`).
- **Shape:** corner radius 4 for controls, 8 for cards, 12 for panels and sheets, full rounding for status pills;
  concentric radii (an inner radius is the outer minus the padding). Rules are 1 device pixel.
- **Elevation** by tone, not shadow: a raised surface is one step lighter in dark, one step darker in light. Floating
  panels (popovers, the command palette) have one soft shadow (8-point offset, 24-point blur, 30 % black) and a
  1-device-pixel inner highlight at the top in dark mode.

---

## 5. Motion

Motion explains change: where a panel came from, which row was removed, what a toggle did (Material Design 3, *Motion*;
Apple HIG, *Motion*). It is counted in frames at 60 a second (`interface.md` §7.3).

| Token | Frames (ms at 60 fps) | Easing | Use |
| --- | --- | --- | --- |
| `micro` | 6 (100) | standard | Hover, press, focus ring, colour changes |
| `short` | 9 (150) | standard | Toggles, tooltips in and out, checkmarks |
| `medium` | 14 (233) | emphasized decelerate in, accelerate out (exits 10 frames) | Panels, sheets, popovers, the phone expanding |
| `long` | 20 (333) | emphasized decelerate | Screen-to-screen transitions, the welcome card |
| `page` | 12 (200) | standard | Booklet and manual page turns (`builder-kits.md` §6) |

- **Curves** (cubic Bézier control points, after Material Design 3): standard `(0.2, 0, 0, 1)`; emphasized decelerate
  `(0.05, 0.7, 0.1, 1)`; emphasized accelerate `(0.3, 0, 0.8, 0.15)`. Dragged things follow the pointer exactly and
  settle with a critically damped spring of 10 frames.
- **Interruptible:** every animation retargets from its current value; input is never blocked by an animation and goes
  to the destination screen at once.
- **Restraint:** no bounce, no overshoot, no looping decoration; at most one moving element competes for attention.
- **Reduce motion** (defaults from the system preference): movement becomes a 6-frame cross-fade; no parallax, no slow
  drift on the menu background; numbers change instantly rather than counting up.
- **Numbers do not animate in the engineering layer**: a readout shows the value, not a tween towards it.

---

## 6. Icons

- **One set, ours.** About 220 icons at launch, drawn on a 24-unit grid with a 20-unit live area, 1.5-unit strokes,
  round caps and joins, 1-unit corner radius; a filled variant marks a selected state. Optical sizes at 16 (simplified)
  and 24; 20 and 32 scale from 24. Stored as a small path format (move, line, cubic, arc) in text files, rasterised by
  `kn-screen-raster` for the interface and screens and into the MSDF atlas for the world (`interface.md` §13.2 T3).
- **Standard meanings, our drawing.** Where a standard registers a symbol for the meaning, the icon follows that
  standard's meaning and recognisable form, drawn in our style, and the registry reference is recorded with the icon:
  ISO 2575 for vehicle tell-tales, ISO 7000 and IEC 60417 for equipment, ISO 6405 for earth-moving machinery,
  ISO 1219 and IEC 60617 shapes for hydraulic and electrical parts in the browser. No icon is taken from another game
  or icon set.
- **With words.** In menus and panels an icon accompanies a label; icon-only buttons are allowed only for universal
  actions (close, back, search, more) and always have a tooltip and an accessible name.
- **Consistent metaphors:** one icon per concept across the game (the same "fuse" in the browser, diagnostics, the
  manual and the flow-view legend).

---

## 7. Density

| Density | Row / control height | Text | Where |
| --- | --- | --- | --- |
| Comfortable | 44 / 36 | `body` | Menus, settings, first run, pause, the phone full screen |
| Regular | 32 / 28 | `body` or `body-compact` | Builder panels, part card, map side panel, manual |
| Compact | 24 / 24 | `body-compact`, `label` | Engineering tables, probe lists, logic analyser, code editor gutter |

Compact never goes below a 24 × 24-point target (WCAG 2.5.8). The engineering layer may use compact density; the game
layer never does.

---

## 8. The component library (`kn-ui`)

One library for menus, HUD, builder, part cards, the manual, the booklet and the editors. Every component has: its
states (rest, hover, pressed, focused, selected, disabled, error), its densities, an AccessKit role and name, keyboard
behaviour, its UI sound event (`sound-runtime.md` §4.2), and its motion tokens. Behaviour comes from
`bevy_ui_widgets` where a widget exists; the look is ours.

| Group | Components |
| --- | --- |
| Text | Text styles (§2.2), rich text (inline bold, keycaps, icons, links), `Readout` view (value, unit, layer tag), equation view (from `flow-view-energy-engineering.md`'s typesetting) |
| Actions | Button (primary, secondary, quiet, danger), icon button, segmented control, menu and menu item, command palette, keycap (draws a binding with the layout's label) |
| Input | Toggle switch, checkbox, radio group, slider (with detents and a typed field), stepper, select (popover list), text field, search field (with synonyms from the catalogue for the builder), key-capture field, colour swatch picker (the paint palette, `builder-design-language.md` §4.3) |
| Containers | Panel (docked left or right, floating, collapsible), sheet (slides from an edge), card (part, save, contract, fleet, kit), tabs, scroll area with our scrollbar, split view, popover, dialog (rare; only for irreversible actions), skeleton (placeholder rows while content fills) |
| Collections | Virtualised list and table (sortable columns, keyboard navigation, type-to-find), tree (for sub-assemblies and the manual's contents), grid of thumbnails (saves, photos) |
| Feedback | Toast (notification), inline status pill, progress bar (determinate only; an indeterminate state is allowed for under a second), tooltip, empty state (one line and one action), error line under a field |
| Data | Sparkline, plot (time, XY, log axes, cursors), UI gauge (engineering layer only), legend, bar meter |
| Manual | Page layout (headings, prose, lists, tables, figures as live renders, equations, cross-links), booklet page (`builder-kits.md` §6) |
| HUD | Aim dot, control highlight label, goal line, hint list, caption line, notification stack, instrument repeater strip (`interface-screens.md` §2) |
| Editors | Text editor surface (lines, caret, selection, folding, gutter, highlighting) for `computers-programming.md` §2; file browser (`interface-input-engineering.md` §11) |
| Equipment style | Tokens and drawing rules for `kn-screen-cmd`'s widgets (`dial`, `bar`, `trend`, `alarm_list`), §9 |

**Rules for everyone using it:**
- No crate outside `kn-ui` sets a colour, a font, a font size, a corner radius or a spacing value; they pick tokens and
  components (`UI-01`).
- A screen is a composition of components on the grid; a new need becomes a new component in `kn-ui`, reviewed once,
  not a one-off.
- Every component has a page in the `--lab ui` gallery, in all states, both themes, both scales and the pseudo-locale;
  the gallery is the review surface for the agent player and the owner.

---

## 9. The equipment style for in-world screens

Screens on machines are real equipment, drawn by their computers (`computers-hardware.md` §8). The interface gives
them a style that looks premium when a player makes a quick screen, and stays legible in the cab:
- **Black ground, emissive content**: backlit screens read best with light content on black at night and in shade;
  the renderer adds reflections and sun washout (`computers-hardware.md` §8.2).
- **Sizes from the eye, not pixels**: `kn-screen-cmd`'s widgets choose text height from the screen's physical size and
  the seat's eye point so that characters subtend about 20 arcminutes, and at least 16 (ISO 15008:2017). At 0.7 m that
  is a cap height of about 4 mm. The builder warns when a program draws smaller text for a screen's viewing distance.
- **Indicator colours** as on real equipment (IEC 60073; ISO 2575 for tell-tales on vehicle screens).
- **The same font files and icon set** as the interface, through the same rasteriser.
- **Not the interface**: a screen's content belongs to its program; the interface never draws over it, and its beeps
  come from its buzzer part (`sound-runtime.md` §4.2).

---

## 10. Review: how the look is checked

| Check | By | When |
| --- | --- | --- |
| Token tests: contrast pairs, scale monotonic, spacing on the grid | CI (`UI-02`) | Every change to `kn-ui-core` |
| The `--lab ui` gallery: every component in every state | Agent player screenshots; owner | U0, then when a component changes |
| UI audit on every screen: contrast against real pixels, clipping, minimum sizes, focus, names, targets | `kinetic --ui-audit` (silent, scratch home) | Each gate (`UI-03`, `UI-04`) |
| Contact sheet: every screen at 1080p, dark and light, in one image per area | Generated by the audit tool | Each gate, sent to the owner |
| Motion reel: each transition captured frame by frame and assembled into a short clip | Agent player capture | U0 and U2 |
| Still-shot detectors for the interface: text flicker between frames, layout jumps (an element moving with no animation), z-order errors | `kn-visual-check` (`rendering.md` §3.7) on the agent's frames | Each gate |
| Owner sign-off | Owner | U0 (specimen and gallery), U2 (the slice), each later gate (`UI-15`) |

Defects are filed with the `ui` label: the build stamp, the screen, the screenshot, the token or component at fault,
expected and actual. Like the builder's `visual` workflow (`builder-design-language.md` §14), a fix to a component fixes
every screen that uses it, and the gallery screenshot proves it.

---

## 11. References

- Apple. *Human Interface Guidelines*: Layout, Typography, Color, Dark Mode, Motion, SF Symbols (as a model of icon
  rules, not a source of icons). developer.apple.com/design/human-interface-guidelines.
- Bringhurst, R. (2012). *The Elements of Typographic Style* (4th ed., v4.0). Hartley & Marks.
- Google. *Material Design 3*: Motion (easing and duration tokens), Color system. m3.material.io.
- W3C (2023). *WCAG 2.2*: 1.4.1 Use of Color, 1.4.3 Contrast (Minimum), 1.4.6 Contrast (Enhanced), 1.4.11 Non-text
  Contrast, 1.4.12 Text Spacing, 2.4.7 Focus Visible, 2.4.11 Focus Not Obscured, 2.5.8 Target Size (Minimum).
- Game Accessibility Guidelines (2012–). gameaccessibilityguidelines.com.
- Ottosson, B. (2020). *A perceptual color space for image processing* (OKLab).
- Machado, G. M., Oliveira, M. M., & Fernandes, L. A. F. (2009). A physiologically-based model for simulation of color
  vision deficiency. *IEEE TVCG*, 15(6), 1291–1298.
- Wertheimer, M. (1923). Untersuchungen zur Lehre von der Gestalt II. *Psychologische Forschung*, 4, 301–350.
- ISO 9241-303:2011 *Ergonomics of human-system interaction — Requirements for electronic visual displays*.
- ISO 15008:2017 *Road vehicles — In-vehicle visual presentation*.
- ISO 2575:2021; ISO 7000 and IEC 60417 (graphical symbols for use on equipment); ISO 6405-1:2017 (earth-moving
  machinery symbols); ISO 1219-1:2012; IEC 60617.
- IEC 60073:2002 (coding of indicators and actuators); ISO 3864-1:2011 (safety colours and signs).
- ISO 80000-1:2022 *Quantities and units — General*.
- SIL Open Font License 1.1; IBM Plex (github.com/IBM/plex), Inter (rsms.me/inter), Roboto Flex (Google Fonts).
