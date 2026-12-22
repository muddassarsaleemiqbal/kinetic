# Look: light, colour, cameras and the interface

Part of the [look design](look.md). Lighting methods stand in [`rendering-lighting.md`](rendering-lighting.md),
exposure and tone in [`rendering.md`](rendering.md) §3.2, cab and on-foot cameras in
[`person-physiology-camera.md`](person-physiology-camera.md), the interface's look in
[`interface-visual.md`](interface-visual.md). How to read a part: [`look-sky-water.md`](look-sky-water.md), top. Costs
are estimates until step 2.02.

---

## 1. Light

### 1.1 Bounced light

- **Look.** Shade is full of colour: blue from the sky, warm from the yard, green under trees. A room with one door is
  bright by the door and falls off softly. Nothing glows without a reason and no corner is flat grey.
- **How.** Three rings of light probes traced on the M4's ray hardware (designed), with fine contact shade on top.
  Added: a **sky-visibility value baked into every part and building piece**, since probes 1.5 m apart cannot know the
  inside of an engine bay. It is cheap, steady, and keeps deep gaps dark.
- **Steadiness.** Probes change slowly. A lamp switched on lights the room at once by its direct light, and the bounce
  follows within 0.25 s. Probe updates never run in a visible order across a wall.
- **Good enough when.** Within 20 % of the path-traced reference (`rendering.md` §2.2). No light through a closed 2 mm
  panel. BS-07.

### 1.2 Shadows

- **Look.** Sharp where a thing touches, soft where it is far; the sun through leaves makes round, overlapping discs.
- **How.** As designed. `look-stability.md` MS-17 and MS-18 are the rules that made the difference in the first game.
- **Good enough when.** Penumbra within the stated tolerance. A low sun on a white wall is clean on the still test, the
  exact view that failed worst.

### 1.3 Reflections

- **Look.** Wet roads that hold lamps as long, broken streaks; a bonnet with the real sky and tree line sliding over
  it; chrome with the yard in it, not a blur.
- **How.** Screen-space reflections over local and sky probes (designed). Added: the **vehicle you are in or looking
  at** gets a small reflection cube of its own, one face a frame. **Mirrors** are true views at half rate and reduced
  detail, only when in sight, with the same depth and stability rules as the main view.
- **Cost.** SSR row (0.60 ms). The vehicle's cube about 0.15 ms and a mirror 0.5 to 0.8 ms, paid from the spare the cap
  leaves; the mirror drops to a quarter rate first.
- **Good enough when.** No edge where the screen-space part ends. A lorry in the mirror is where the solver has it.

### 1.4 Night

- **Look.** Really dark, and beautiful. Pools of light with colour: old orange sodium in the lanes, white LED on the
  new road, green-white in the workshop, a blue television behind a curtain. Headlamps carve the road and end. Under a
  full moon you can walk without a torch.
- **How.** Every lamp is a circuit's lamp with its real power, colour and beam (designed). Added: in very low light
  colours fade and shift slightly to blue, as eyes do, after published models of night vision. The eye adapts quickly
  to light and slowly to dark.
- **Good enough when.** BS-04, and the new BS-17: moonlit farm, power cut, the lit town beyond.

---

## 2. Exposure and colour

- **Look.** Film-like but quiet. Skies keep their colour next to the sun. Shade is open and has detail. Blacks are
  dark, not crushed. Nothing is tinted teal or orange.
- **How.** Real units from the sun to a gauge's needle, one automatic exposure, one tone curve (AgX), and one grade
  for the whole game. Added:
  1. **Weather and hour change the light, never the grade.** The only graded differences allowed are the flow view and
     the menus.
  2. **A palette table** for the island by region and season (sea, stone, field, wood, roof, road), measured from
     our boards. Materials are checked against it, so an asset from one source cannot look foreign beside another.
  3. **Albedo limits**: no natural surface darker than 0.03 or brighter than 0.85 except fresh snow. Wrong albedo is the
     commonest reason bounced light looks false.
  4. **Wide colour and high brightness** on displays that have them, as an option at 7.03a. The look is judged on an
     ordinary 1080p display first.
- **Good enough when.** A colour chart in noon sun reads back within ΔE 3 after exposure. Beauty shots in grey still
  read: subject, ground and sky separate.

---

## 3. The path-traced reference, and photo mode

- **What changed.** `rendering.md` recorded Bevy's Solari as "not verified on Metal". Bevy 0.20's release notes
  now say it runs on macOS through Metal, without a denoiser there, and without point, spot or area lights yet; it does
  light from the sun, the sky and glowing meshes. Apple's own denoising upscaler (MetalFX, macOS 26) works on the Apple9
  GPU family and later, so on M3 and M4.
- **Decision.** Two uses, neither in the 60 fps frame:
  1. **The ruler.** A still path-traced picture of our own scene, gathered over many frames, is the reference for
     bounced light, god rays, paint and glass. We measure against it instead of guessing. Our lamps are drawn as
     glowing lenses, so the missing lamp types do not block it.
  2. **Photo mode's best quality.** The same tracer, gathered while the world is paused, so no denoiser is needed for a
     still.
- **Then, maybe.** Solari with MetalFX's denoiser as a live setting on M4 Pro and Max. Tried at 4.02b, taken only if
  it is clean on the flicker test.
- **Risk.** Solari is experimental and we pin Bevy. If it fails on the M4 (**spike SP-7**, step 2.02b), the ruler
  becomes a small CPU path tracer in the tool crate, slower but enough for stills.
- **Photo mode** keeps `interface-screens.md` §3.11's design. Added: lens length, real aperture and focus, shutter for
  motion blur, tilt, a rule-of-thirds and horizon guide, sun position shown (moved only in sandbox), hidden people,
  and a still up to 8K built from tiles. Flicker-free is easy here, so the bar is the reference photograph.

### Frames made between frames

MetalFX can also make in-between frames on the M4 (it needs at least 30 real ones a second). **Decision:** not in High.
It adds delay, invents pictures between two true ones, and our promise is a picture that is right. It is offered as a
separate setting, "Cinematic", Ultra at 30 with made frames to 60, if 2.02b shows it steady; the settings screen says
plainly that half the frames are made.

---

## 4. Cameras

- **In the cab.** As designed: real seat, real movement, steady eyes. Look: the designed 80° view, near things in focus, and the
  cab's own light. Dirt and rain are on the windscreen (`look-machines-people.md` §1.3), never on the "lens".
- **Outside.** The chase camera has mass: it lags, settles and leans in a little under load, and never cuts through a
  wall or the ground. It looks slightly up at big machines and level at small ones. At speed the view does not
  stretch; the road's own detail and motion blur carry it.
- **Motion blur** at half the frame's time, on by default at a low strength, and off in one switch.
- **Depth of field** only in photo mode, replays, binoculars and menus. In play the player's eyes choose the focus.
- **Replays.** A replay is the simulation run again (`UI-08`), so any camera can film it:
  1. *Mounted*: bonnet, wheel, hook block, bucket, wingtip, keel, engine bay, inside the exhaust stack's view.
  2. *Placed*: a tripod by the road with a long lens that pans and hunts slightly as an operator does.
  3. *Moving*: a drone path, a car alongside, a slow crane.
  4. **An editor's hand**: with one key the game cuts a replay itself, by simple rules from film: show the place, then
     the machine, then the detail that matters (the wheel that slipped, the hose that burst), hold each at least three
     seconds, never cross the line of travel, cut on action. The event log already knows the moments.
  5. Slow motion is true: the solver has 240 steps a second, so quarter speed needs no made-up movement.
- **Good enough when.** A one-minute automatic replay of a bogged truck being winched out is something the owner would
  send to a friend.

---

## 5. The interface as part of the look

`interface-visual.md` governs. Four additions so that it belongs to the same picture:
1. **The menu is a real place**: the player's own workshop at the present hour and weather, drawn by the game, with a
   slow camera. It is also the loading screen, so the game opens on something alive.
2. **Text over the world** keeps its contrast from noon snow to a black lane by dimming what is behind it, softly and
   steadily, and never by flicker-prone per-pixel tricks.
3. **The map** looks like a fine printed walking map, with relief shade, contours and tide lines from the real data.
4. **Every effect on screen is explainable**: no vignette on low health, no screen shake for drama, no edge blur at
   speed. If the picture changes, something in the world did it.

**Good enough when** the first ten seconds after launch already look like the best thing in the game, and are ready
within the 5 s menu budget (FB-08).

---

## 6. References

- [*Bevy 0.20*](https://bevy.org/news/bevy-0-20/) release notes (Solari on macOS; read 2026-12-21).
- Apple (2025). [*Go further with Metal 4 games*](https://developer.apple.com/videos/play/wwdc2025/211/). WWDC25 (denoised upscaling, frame interpolation and their limits).
- Apple, [*Metal Feature Set Tables*](https://developer.apple.com/metal/feature-sets) (M3 and M4 are Apple9; MetalFX denoised upscaling from Apple9,
  frame interpolation from Apple5; read through a stored copy of 2026-12-21).
- Apple Developer Forums, [thread 819276](https://origin-devforums.apple.com/forums/thread/819276): the Metal 4 form of the denoising scaler crashed on one Apple9
  device while the older form worked. We use the older form.
- Durand, F., and Dorsey, J. (2000). *Interactive Tone Mapping*. Eurographics Workshop on Rendering (night vision and
  adaptation).
- Lagarde, S., and de Rousiers, C. (2014). *Moving Frostbite to Physically Based Rendering*. SIGGRAPH (real units,
  exposure, albedo ranges).
- [SIGGRAPH Advances 2025](https://advances.realtimerendering.com/s2025/index.html) and [2026](https://advances.realtimerendering.com/s2026/index.html): ray-traced global illumination for an open
  world (Assassin's Creed Shadows), idTech 8's, and radiance caches.
