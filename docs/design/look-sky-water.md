# Look: sky, weather and water

Part of the [look design](look.md). Techniques already chosen stand in [`rendering-lighting.md`](rendering-lighting.md)
§1 and [`rendering-atmosphere-effects-flow.md`](rendering-atmosphere-effects-flow.md) §1, §2 and §4, and are not
repeated. This document says what each part should look like, adds what those designs lack, and sets the bar.

**How to read a part.** *Look*: what the eye should see. *How*: the technique, and why. *Fed by*: the simulation state
behind it. *Cost*: where its time comes from in `rendering.md` §3.4; figures are estimates until 2.02 measures them.
*Good enough when*: the check. Every part also passes [`look-stability.md`](look-stability.md).

---

## 1. The sky

### 1.1 Air and sun

- **Look.** A sky with depth: pale at the horizon, deep overhead, never one flat blue. After rain the air is hard and
  clear and the mountains look close; in a summer high they fade to blue-grey. At dusk the Earth's own shadow climbs in
  the east as a slate band under a pink one, and the light goes blue before it goes dark.
- **How.** The Hillaire (2020) atmosphere already chosen. Added: ozone kept in at all hours (it makes the twilight
  blue); the sun's disc at its true 0.53° with darker edges, coloured by the air it shines through and squashed near the
  horizon by refraction; haze that depends on humidity, so it thickens towards dawn.
- **Fed by.** `SolarState`, turbidity, haze and humidity from the weather.
- **Cost.** Inside the sky row (0.30 ms).
- **Good enough when.** Horizontal light within 5 % of the weather solver (`rendering.md` §2.2). The sky's colour,
  measured along the sun's vertical at 5 heights of the sun, lies within a colour difference (ΔE 2000) of 5 of a
  published clear-sky model or measurement set for the same turbidity. No banding in a 10-stop stretch of the dusk sky.

### 1.2 Moon, stars and planets

- **Look.** A moon you can read by when full, with its real face, its phase the right way round and the faint
  earthshine in its dark part; orange when low. A black country sky with the Milky Way; over the city, a dome of light
  and a handful of stars.
- **How.** The moon's disc from NASA's colour and height maps ([`assets.md`](assets.md)), lit by the real sun's
  direction. Bright stars as points from a catalogue, held at two pixels and dimmed (MS-19), and the Milky Way as a
  picture, both turned by latitude and time. Venus, Jupiter, Mars and Saturn at their real places from the short series
  in Meeus (*Astronomical Algorithms*), which `kn-weather-radiation` uses for the sun already. Twinkling only below
  30° of height, slow and faint, and masked in the flicker test.
- **Fed by.** The clock, latitude, cloud, and the town's real lamps for the glow over it.
- **Cost.** 0.05 ms in the sky row.
- **Good enough when.** Moon phase and position within 0.5° of a published almanac for ten dates. Under the full moon
  0.1 to 0.3 lux on the ground. With eyes adapted, the ridge line shows against the sky with no lamp near.

### 1.3 The sky's rare days

Small, cheap and remembered. Each appears only when its real cause is there, and never on a schedule:

| Sight | When it shows | How |
| --- | --- | --- |
| Rainbow, and a second fainter one with the dark band between | Rain in front, sun behind, lower than 42° | A colour table by angle from the point opposite the sun (42°, 51°), times the rain along that ray |
| Ring round the sun or moon (22°), sun dogs | Thin high ice cloud | A colour table by angle, times the cirrus amount |
| Coloured glow close round the moon | Thin water cloud | The same, scaled by droplet size |
| White bow in fog | Sun behind, fog in front | The rainbow's table for tiny drops |
| Pillar over a lamp or a low sun | Very cold, still air with ice crystals | A vertical smear in the fog volume |
| Condensation trails | An aircraft of the world's traffic where the air is cold and moist enough (Schmidt–Appleman) | A ribbon that spreads or fades with humidity |

- **Good enough when.** The angles are within 0.5°, and each appears in its weather and no other. **Built** at 3.13b,
  trails at 4.02a.

---

## 2. Clouds

- **Look.** Clouds with bodies: bright crowns, grey-blue bases, thin rims that glow against the sun. Fair-weather
  cumulus sit on a flat, shared base. A front arrives over hours: high streaks, then a veil with a ring round the sun,
  then a grey sheet, then rain hanging in curtains under it. A storm is a wall you see from 40 km and drive towards.
- **How.** The half-resolution march of `rendering-atmosphere-effects-flow.md` §1.1, after Schneider and Vos and
  Hillaire. Added:
  1. **Rain curtains.** Below a raining cloud the same march meets a soft grey density from the weather's rain field,
     slanted by the wind, fading out where the rain dries before it lands. It is the strongest single sign of real
     weather, and nearly free, since the march already passes through.
  2. **Shadows on the land out to the horizon.** The 1024² cloud shadow map covers 16 km. A second one covers 64 km
     coarsely, and the two blend, so the light patches on far hills move with the clouds. The first game's map ended
     at a hard edge that showed as a jump (ADR 0271).
  3. **High cloud as sheets.** Cirrus is drawn as thin layers sheared by their own wind, not marched.
  4. **Flying through them (step 5.17a).** A cloud sheet read from a flat map cannot be flown into. For aircraft,
     near clouds switch to a small voxel grid round the camera, after Guerrilla's Nubis Evolved (2022) and Nubis Cubed
     (2023). It is built with the first aircraft, not before.
- **Steady by design.** The history lets go slowly, a quarter of the way a frame, with the blend near 0.03. Those are
  the settings the first game ended on after four tries (ADR 0268, 0272).
- **Fed by.** `CloudFieldTex`, layer heights and winds from the weather. The renderer never invents a cloud: the shade
  on a solar panel and the cloud above it are the same cloud.
- **Cost.** 1.20 ms, first in line to be reduced (§3.4). Curtains and the far shadow map add about 0.1 ms.
- **Good enough when.** Covered sky within 5 % of the weather's figure. An hour of approaching front, shown at 60 times
  speed, reads as a front to the owner. Clean on the glide test at golden hour, the condition that failed last.

---

## 3. God rays and light in the air

The owner asked for these by name. They come at three sizes, and one method does not serve all three.

| Size | Where | Method |
| --- | --- | --- |
| **Small**, up to 240 m | Through a workshop door, between trunks, behind a fence, headlamps in fog | The fog volume already designed, lit through the sun's shadow maps |
| **Middle**, 240 m to 1.2 km | A tree line on a misty morning, a crane over a harbour | The long-shaft pass (below), reading the far shadow ring |
| **Large**, 1.2 to 16 km | Beams fanning from a break in the clouds, a ridge's shadow lying across a hazy valley | The long-shaft pass, reading the cloud shadow maps and a map of the terrain's horizon |

- **Look.** Beams that belong to the air: clear in morning mist, faint in dry air, gone after rain has washed it. They
  fan out by perspective, they move when a cloud or a branch moves, and a dark gap is as visible as a bright beam.
- **How: the long-shaft pass (new).** A quarter-resolution march of 32 steps from where the fog volume ends out to
  16 km. Each step asks only "is this point in sun?" of the shadow maps, and adds the haze's scattering if so. It
  replaces that share of the aerial haze, so nothing is counted twice. Published methods make this affordable: sampling
  along lines that meet at the sun (Engelhardt and Dachsbacher 2010) and shadow maps with stored minima and maxima (Chen
  et al. 2011). Ghost of Yōtei's makers describe the same idea: a cloud shadow map that gives rays in the fog far from
  the camera.
- **Not used:** the old screen-space blur from the sun's disc. Its rays vanish when the sun leaves the screen, and they
  go through mountains.
- **Fed by.** Haze, fog and rain from the weather, dust from the work site, the cloud field, the real shadows.
- **Cost.** 0.70 ms for the fog volume as designed; the long pass is estimated at 0.2 to 0.3 ms and is measured at
  2.02a. If it does not fit, it runs at an eighth of the resolution before the fog volume is reduced.
- **Restraint.** Strength comes from the haze and nothing else. There is no "god ray" slider in the game. Photo mode may
  thicken the morning mist, which is weather, not an effect.
- **Good enough when.** A shaft's brightness is within 20 % of the path-traced reference in a test box of fog with one
  window. No seam at 240 m. The beams still stand when the sun is off the screen. BS-01, BS-03 and a new BS-13, sun
  through broken cloud over the bay, are signed off.

---

## 4. Weather you can feel

### 4.1 Rain

- **Look.** Drizzle hangs; a downpour falls in rods and bounces. It darkens dry stone in spots before it covers it.
  Gutters run, eaves drip for minutes afterwards, puddles grow where the ground is low and show the sky. The distance
  goes grey, and the tops of vehicles smoke with spray.
- **How.** As designed (12,000 particles with shelter). Added: streak length is fall speed times the camera's
  exposure; drops are sized from the same drop-size law the sound uses, so what you see and hear agree; splashes are
  placed by surface kind; drip lines come from roof edges and vehicle sills and slow down as the water runs out; wet
  stone, soil and cloth darken because water fills their pores, while metal and glass do not.
- **Fed by.** Rain rate, wind, `SurfaceWeatherTex`, real puddle depth, `ShelterBox`.
- **Good enough when.** No drop falls under a roof. A road goes from dry to shining to dry at the weather solver's pace.
  BS-04 beside street footage.

### 4.2 Snow and ice

- **Look.** Big flakes that wander, or hard small ones that sting sideways. Snow that is soft in relief, blue in shade,
  with sparkles that move with your head. It loads branches and roofs, fills old ruts, blows across the road in low
  snakes, melts first on a warm bonnet and turns to grey slush under wheels.
- **How.** The terrain's own snow depth moves the ground up (`terrain.md`), so a rut is a real rut. Sparkle is a
  steady grain fixed to the snow, not noise on the screen, so it does not flicker. Drifting snow is a thin,
  ground-hugging layer of long particles that starts when the wind passes the threshold in `weather-precip.md`.
  Falling and lying snow use one colour, so the edge between them does not show.
- **Fed by.** Snow depth, wetness, temperature, wind, tyre and boot ruts, each part's `temp_k`.
- **Good enough when.** Tracks match the wheels that made them to 1 cm. BS-05 signed off. The sparkle passes the still
  test with the filter on.

### 4.3 Fog, frost and heat

- **Look.** Valley fog with a flat top, seen from the hill as a white lake. Sea fog that comes in as a bank and swallows
  the crane first at the top. Mist standing on the river at dawn. White frost on the grass that is still there in the
  shade at ten. Air trembling over a hot road and a genset.
- **How.** The designed fog volume, its density broken by noise that drifts with the real wind; past 240 m a height
  field of the fog's top is marched by the long-shaft pass, so a bank has an edge from far away. Frost is a layer in the
  surface material where the weather says hoarfrost.
- **Good enough when.** A dark target at the stated visibility shows a contrast of 0.05 ± 0.01. The bank's edge does
  not swim as the camera moves.

### 4.4 Storms and lightning

- **Look.** The light goes green-grey, the wind arrives before the rain, and leaves and dust run along the road. A
  flash lights the inside of the cloud, then the ground in one hard white, then nothing. Real lightning often strikes
  the same channel three or four times; it stutters.
- **How.** The channel's shape and moment come from the weather. The renderer lights three things from it for as long as
  the return strokes last: the channel, the cloud's inside (as light sources in the march) and the world (a moving light
  with a shadow). Exposure does not chase a flash.
- **Safe.** With the flash limiter on, a flash is one soft rise and fall (`flow-view.md` §10.2 Q2).
- **Good enough when.** Thunder follows at the true delay (`sound-world.md`). The cloud lights from inside, not as a
  white sheet.

### 4.5 Wind

Wind is seen only in what it moves, so one wind field moves everything: grass in waves, leaves turning their pale sides,
flags, smoke, dust, rain's slant, washing lines, loose tarpaulins, cat's-paws on the water, dust off a dry field.
Ubisoft's Atmos and Remedy's Northlight both describe one shared wind as the thing that ties a world together.
**Good enough when** a gust crosses a field, a tree line, a smoke plume and the bay in the right order at the right
speed, in one shot.

---

## 5. The sea

Physics first: the waves drawn are the waves that push the hull (`air-water-hydro.md` §1.2). Everything below keeps
that.

### 5.1 Open water

- **Look.** Weight. Long swell from an old storm crossing a short local chop; each crest thin enough to glow green with
  the sun behind it; dark patches where a gust presses the surface; foam that is torn off a crest, lies in lace and
  is drawn into long streaks down the wind.
- **How.** The three-band spectrum already designed. Added:
  1. **No visible repeat.** The longest shared band repeats every 256 m, which would show from a cliff or an aircraft.
     Beyond 1 km the surface is drawn from two copies turned against each other, fading into a shine that comes from the
     spread of wave slopes alone. A pixel there covers about a metre, so a distant ship still sits right.
  2. **Gusts on the water.** The atmosphere's gust field roughens the smallest band, so cat's-paws run ahead of the wind
     that will rock the crane.
  3. **Foam that lives.** New foam is made where the surface folds (already designed), then carried, stretched and faded
     over a minute or more, and gathered into streaks along the wind when it blows hard.
  4. **Honest colour.** Green coastal water off a rocky shore, brown where a river runs in, from one table of absorption
     and scattering per water type, and lighter where bubbles are beaten in.
- **Fed by.** Wind, fetch, swell, gusts, tide, bubbles, sediment from the river.
- **Cost.** The water row (1.00 ms, cap 1.30). The shoreline and foam below share it. In a shot full of water, that row
  is what is measured.
- **Good enough when.** Hull and water agree to 1 mm (`air-water.md`). Whitecap cover within a factor of two of Monahan
  and Ó Muircheartaigh (1980) at 5, 10 and 15 m/s (about 0.1 %, 1 % and 4 %). The width of the sun's glitter within 15 %
  of Cox and Munk (1954). No repeat found from 300 m up. BS-03 signed off.

### 5.2 The shore

This is where most games' water fails, and where an Atlantic island is judged.

- **Look.** Swell slows over the shelf, stands up, bends until it meets the beach square on, and breaks: spilling down
  its own face on a flat beach, throwing a lip on a steeper one, only surging on rock. It runs up the sand as a thin
  sheet, stops, and drains back, leaving a mirror that dulls as it soaks in and a line of foam and weed. On cliffs it
  booms and throws spray that hangs, then falls as rain.
- **How.**
  1. **A baked shore map** per tile holds depth, distance and the direction waves arrive from after bending over the
     real sea bed.
  2. **In shallow water a second wave shape takes over** from the open sea's: long crested trains that travel along
     the map, shorten and steepen by linear wave theory, and break at the hydro design's own limit (height 0.78 of the
     depth). It is one closed formula, computed the same way on both sides, so a boat in the surf is lifted by the
     wave you see.
  3. **How it breaks** follows the beach's slope against the wave's steepness (the Iribarren number), as in nature.
     Spilling breakers are foam and spray on the same surface. The thrown lip is a separate thin sheet that peels off
     the crest, after Thürey et al. (2007) and the rolling waves Guerrilla showed in 2024.
  4. **Foam as many small floating specks**, moved by the water and drawn into a density map, not a texture that slides.
     A shoreline renderer published on 80.lv runs 300,000 of them on a large laptop GPU; we plan 40,000 at High.
  5. **Sand remembers water.** The last wash's reach darkens and shines, and dries at the weather's pace. Between the
     tides, rock carries weed and barnacles in bands by height.
- **Order.** Items 1, 2, 4 and 5 and spilling breakers come with the slice (3.13d). The thrown lip comes with the boat
  (5.18a), as it needs the most tuning and only surf beaches show it.
- **A known trap.** The first game drew surf as stripes along quay walls. Surf forms only over a shelving bed (ADR
  0267).
- **Good enough when.** Breaking depth within 15 % of the formula for three beaches. A minute of our beach beside a
  minute of a real one, sound on, is judged by the owner. No crack or flash where the two wave shapes meet.

### 5.3 Rivers, lakes and falls

- **Look.** A river that is slack and dark in the pool, wrinkled over the shallows, white over stones, with a smooth
  tongue between them; foam turning in the eddy behind a bridge pier; gravel seen through clear water that bends the
  light. A lake that is a mirror at dawn and is scuffed by noon.
- **How.** Real velocity drives the ripples (designed). Added: standing waves and foam where the flow turns from fast to
  slow, found from the Froude number; a wake behind each stone and pier from its size and the speed; slow upwellings on
  deep, fast water; banks that stay wet to the last flood's height. A fall is a sheet that breaks into strands and drops
  with the height it has fallen, with mist at the foot that catches a rainbow.
- **One surface.** Where river meets lake or sea, the two meshes are cut to one line and share their edge points (MS-5,
  MS-8).
- **Good enough when.** The foam sits where the Froude number says. A leaf put on the water moves at the solver's speed.

### 5.4 Wakes, spray and wading

- **Look.** A bow that parts the water and folds it over; a V that reaches the shore a minute later and rocks the
  dinghy; a pale road of churned water behind the propeller. A lorry in a ford pushes a wave ahead of it, streams at
  every sill as it climbs out and leaves a wet track that dries.
- **How.** The wake map as designed, plus a second channel for churned water that fades over two minutes. Spray leaves
  where the hydro solver reports slam and planing. Dripping comes from the water each part holds.
- **Good enough when.** The V's half-angle is 19.5° at low speed and narrows as Froude theory says. No water is drawn
  inside a dry hull.

### 5.5 Under water

- **Look.** Green dusk that closes in within metres, a bright trembling window straight up, light nets on the sand, silt
  hanging in a torch beam and rising where a boot lands. Quiet.
- **How.** The designed waterline and colour loss. Added: light nets from the same waves above (sharp near the surface,
  soft with depth); floating specks lit by lamps; silt raised by real contact; the torch and the vehicle's lamps in the
  water's own fog volume.
- **Cost.** The water row covers it, since the surface from above and the depth below are never both full screen.
- **Good enough when.** A white plate fades from sight at the depth the water type gives (Secchi depth within 20 %). The
  waterline crosses the screen with no flash.

---

## 6. References

Beyond those in the two rendering documents:
- Bauer, F. (2019). *Creating the Atmospheric World of Red Dead Redemption 2: A Complete and Integrated Solution*.
  [SIGGRAPH Advances 2019](https://advances.realtimerendering.com/s2019/index.htm).
- Schneider, A. (2022, 2023). [*Nubis Evolved*](https://advances.realtimerendering.com/s2022/SIGGRAPH2022-Advances-NubisEvolved-NoVideos.pdf);
  [*Nubis Cubed*](https://advances.realtimerendering.com/s2023/Nubis%20Cubed%20(Advances%202023).pdf).
- Engelhardt, T., and Dachsbacher, C. (2010). [*Epipolar Sampling for Shadows and Crepuscular Rays in Participating Media with Single Scattering*](https://www.doi.org/10.1145/1730804.1730823). I3D.
- Chen, J., Baran, I., Durand, F., and Jarosz, W. (2011). [*Real-Time Volumetric Shadows using 1D Min-Max Mipmaps*](https://cs.dartmouth.edu/wjarosz/publications/chen11realtime.pdf). I3D.
- Sucker Punch (2025). [*Ghost of Yōtei: tech deep dive*](https://blog.playstation.com/?p=411201).
- Ubisoft (2026). [*Inside Anvil*](https://news.ubisoft.com/en-gb/article/6u0kflsdY20YlnZks7rUeG/inside-anvil-the-technology-powering-assassins-creed-shadows); on Atmos, [Wccftech's interview](https://wccftech.com/assassins-creed-shadows-atmos-real-time-weather-simulation-anvil/).
- Thürey, N., Müller-Fischer, M., Schirm, S., and Gross, M. (2007). [*Real-time Breaking Waves for Shallow Water Simulations*](https://matthias-research.github.io/pages/publications/breakingWaves.pdf).
- Lopatin, V. V., Vossers, E., and Malan-Revell, H. (2024). [*Simulation and Representation of Topology-Changing Rolling Waves for Massive Open Ocean Games*](https://doi.org/10.1145/3641233.3664308). SIGGRAPH Talks (title and authors read; the text was not open to us).
- Saalfrank, L. [*Real-Time Shoreline Simulation in a Custom C++ Coastal Renderer*](https://80.lv/articles/real-time-shoreline-simulation-in-custom-c-coastal-renderer). 80.lv.
- Bowles, H. (2019). *Multi-Resolution Ocean Rendering in Crest*. SIGGRAPH Advances.
- Cox, C., and Munk, W. (1954). *Measurement of the Roughness of the Sea Surface from Photographs of the Sun's
  Glitter*. JOSA 44(11).
- Monahan, E. C., and Ó Muircheartaigh, I. (1980). *Optimal Power-Law Description of Oceanic Whitecap Coverage
  Dependence on Wind Speed*. J. Phys. Oceanography 10.
- Battjes, J. A. (1974). *Surf Similarity*. Coastal Engineering Proceedings.
- Schumann, U. (1996). *On Conditions for Contrail Formation from Aircraft Exhausts*. Meteorol. Zeitschrift 5.
- Meeus, J. (1998). *Astronomical Algorithms*, 2nd ed.
- Greenler, R. (1980). *Rainbows, Halos, and Glories*.
