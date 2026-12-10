# Tracks and undercarriage

A tracked machine runs on placed track links over placed rollers, driven by a placed sprocket and tensioned by a placed
idler and recoil spring (17.6a: a track can come off its idler). Track frames are `girder_fabricated`; travel drives
are `motor_hydraulic` with `gearbox_planetary`.

### `track_chain`: steel track

- **Covers:** sealed and lubricated steel track chains with bolted shoes for excavators, dozers, crawler cranes and
  drills; machines from 1.5 to 90 t; link pitch about 100 to 260 mm.
- **Parameters:** pitch; link height; pin and bush diameters; link count (follows the track's length); shoe width
  (300 to 900 mm); shoe type (single, double or triple grouser, flat, rubber pad, swamp); seal type (dry, greased,
  oil-lubricated).
- **Stretch and snap:** the track's length is free and the link count follows at the real pitch; pitch, link and pin
  sizes snap to series by machine class; shoe width snaps to 50 mm steps.
- **Presets (8):** 20 t excavator (pitch about 190 mm, 49 links, 600 mm triple grouser), 8 t (about 154 mm), 35 t
  (about 216 mm), rubber-pad shoes for road work.
- **Options:** master link (split); rock guards; snow grousers.
- **Interfaces:** links mate with `sprocket` teeth at their pitch and run on `track_roller` treads; shoes `M-BOLT`.
- **Simulation:** each link a body in the solver (reduced to a band model at distance); grousers shear soil by the
  terramechanics model (Wong); pin and bush wear lengthens the pitch and the track climbs the sprocket; tension from
  the recoil unit; a slack track or a side load derails it.
- **Look:** grousers with wear rounding, polished link rails, mud packing between links, master link bolts.
- **Use:** tension checked by sag and adjusted with grease; split at the master link to remove.
- **Vehicles:** EX, DZ.
- **Phase:** 5 A.

### `track_rubber`: rubber track

- **Covers:** continuous rubber tracks with embedded steel cords and cores for compact machines, agricultural tractors
  and carriers; widths 180 to 900 mm.
- **Parameters:** width; pitch; link count; tread pattern; guide lug type.
- **Stretch and snap:** length free, link count at pitch; width snaps to the series.
- **Presets (4):** 300 mm mini-excavator, 450 mm compact loader, 600 mm agricultural.
- **Options:** steel-embedded or friction-drive.
- **Interfaces:** to `sprocket` and `track_roller`.
- **Simulation:** flexible band with tread on the ground model; cords snap from cuts; de-tracks more easily than steel.
- **Look:** moulded tread with mould flash.
- **Use:** tension adjusted with grease.
- **Vehicles:** none of the planned ready-builts; players' compact machines.
- **Phase:** 7 B.

### `sprocket`: drive sprocket

- **Covers:** drive sprockets, one-piece or segmented, bolted to a final drive; 19 to 27 teeth by machine size.
- **Parameters:** pitch (matches its track); tooth count; segment count; bolt pattern; hardness.
- **Stretch and snap:** pitch snaps to its track; tooth count to whole teeth; bolt pattern to the final drive's
  flange.
- **Presets (4):** 20 t excavator 23 teeth, 8 t, 35 t.
- **Options:** segmented for replacement without splitting the track.
- **Interfaces:** `M-BOLT` to `gearbox_planetary` output; teeth mesh with `track_chain`.
- **Simulation:** tooth contact; tooth wear "hooks" the teeth with use and drops the efficiency.
- **Look:** induction-hardened tooth faces, bolts, packed mud.
- **Use:** segments replaced.
- **Vehicles:** EX, DZ.
- **Phase:** 5 A.

### `idler_recoil`: idler and recoil unit

- **Covers:** front idlers with their yoke, recoil spring and grease-cylinder track adjuster.
- **Parameters:** idler diameter; flange type; recoil spring force and travel; grease cylinder bore.
- **Stretch and snap:** diameter snaps to its class; spring force and travel follow the machine class.
- **Presets (3):** 20 t excavator idler and recoil, 8 t, 35 t.
- **Options:** none.
- **Interfaces:** `M-BOLT` and sliding guides in the track frame; idler runs on the track.
- **Simulation:** grease volume sets track tension; the spring recoils when stones jam; the idler's bearing wears.
- **Look:** idler wheel with central flange, grease valve visible through an access hole.
- **Use:** grease pumped in or bled out to set tension (`tools.md` grease gun).
- **Vehicles:** EX, DZ.
- **Phase:** 5 A.

### `track_roller`: track and carrier roller

- **Covers:** bottom (track) rollers, single and double flange, and top (carrier) rollers, oil-filled and sealed for
  life.
- **Parameters:** tread diameter; flange type; shaft mounting; class.
- **Stretch and snap:** sized by machine class.
- **Presets (4):** 20 t bottom single and double flange, 20 t carrier roller.
- **Options:** none.
- **Interfaces:** `M-BOLT` to the track frame; tread on `track_chain` rails.
- **Simulation:** revolute joints with bearing friction; oil seal failure seizes a roller, which then wears flat.
- **Look:** flanged steel rollers, end caps with oil plugs.
- **Use:** checked for leaks and flats.
- **Vehicles:** EX, DZ.
- **Phase:** 5 A.
