# Terrain landforms, road network, generated junctions and road strata

Domain specification for Kinetic's geomorphological landform synthesis, parametric road spline graph, watertight
generated junctions, road-to-terrain earthworks, and diggable road strata (`kn-world-geomorph`, `kn-world-road`,
`kn-world-junction`, Phase 3–4; master hub in [`world.md`](world.md); plan sections 7, 17.6a, 20.1–20.3, 20.6, 20.8
and 23).

**Clean-room rule:** Every geometric design law, superelevation formula, sight-distance equation, clothoid spiral,
junction fillet, geomorphological erosion law, and pavement-structure layer below comes from published highway
engineering standards and peer-reviewed literature (AASHTO *Green Book* 2018, UK DMRB CD 109 / CD 116 / CD 123,
FGSV RAL / RAA, FHWA NCHRP 672, EN 1317, EN 1340, EN 13201, Braun & Willett 2013, Howard 1994, Whipple & Tucker 1999,
Shewchuk 1996 / 1997, Boersma 1960). Nothing is derived from any other game.

---

## 1. Geomorphological terrain base (`kn-world-geomorph`)

In Kinetic, terrain is never smoothed Perlin noise painted by altitude. Base landforms are generated offline (and
deterministically re-baked per modified region) from a physical geology, tectonics, hydrology, and erosion pipeline
feeding directly into `kn-terrain`'s Macro LOD 0–3 tiles ([`terrain.md` §2.4](terrain.md#24-exact-multi-resolution-data-layout)):

### 1.1 Tectonic uplift, stream-power incision and hillslope diffusion

On a multi-resolution grid (the slice is `16.384 km` = `8,192 × 8,192` cells at 2 m; for the `131.072 km` Phase 4 world the
equation runs globally at 32 m (`4,096²` cells), is refined at 8 m in 4 km tiles with halos, and finished at the 2 m LOD 0
spacing by a local erosion pass per 256 m tile, so the bake never holds a full 2 m grid in memory; `world.md` §7),
elevation $z(x, y, t)$ evolves
via the coupled **detachment-limited stream-power + nonlinear hillslope diffusion equation** (Howard 1994; Whipple &
Tucker 1999; Roering, Kirchner & Dietrich 1999):

```text
∂z/∂t = U(x, y) - K(rock) · A(x, y)^m · S^n + ∇ · [ D(rock) · ∇z / (1 - (|∇z| / S_c)²) ]
```

where:
- $U(x, y)$ is the authored tectonic uplift mask (mountain spine, coastal shelf, flat agricultural valley, plateau,
  harbour basin — designed by the world author as low-res control splines/rasters, never left to blind noise);
- $A(x, y)$ is upstream drainage area ($\text{m}^2$) computed in strictly **$O(N)$ time** via Braun & Willett's (2013)
  Fastscape implicit drainage-stack solver (topological sort from outlet to headwaters on D8 steepest descent with
  deterministic tie-breaking by Morton index, `m = 0.5`, `n = 1.0`);
- $K(\text{rock})$ is lithological erodibility (soft alluvial silt/clay erodes into wide valleys; hard granite/basalt
  forms ridges and quarry rock faces);
- $D(\text{rock})$ is hillslope diffusivity and $S_c = \tan\theta_{\text{repose}}$ is the critical slope threshold
  (Roering et al. 1999), preventing unphysical vertical soil spikes while allowing sharp bedrock escarpments.

**Coastal, fluvial and glacial passes:**
1. **Depression breaching & level lakes (Lindsay 2016):** Endorheic basins fill to their exact spill-point elevation
   $y_{\text{lake}}$, exporting exact `LakeDef` polygons directly to `kn-water-surface` ([`air-water-hydro.md` §2.1](air-water-hydro.md#21-inland-water-bodies))
   so every lake surface is strictly horizontal with zero tilted water planes.
2. **River carving & reach extraction:** Channels exceeding catchment threshold $A > A_{\text{stream}}$ extract directed
   `RiverReach` splines carrying monotonic downhill bed elevation $y_{\text{bed}}(s)$, bankfull width
   $W(s) = k_w Q_{\text{bf}}^{0.5}$ and depth $d(s) = k_d Q_{\text{bf}}^{0.4}$ (Leopold & Maddock 1953 hydraulic
   geometry), Manning roughness $n_M \in [0.025, 0.060]$, and catchment ID for `weather-precip.md` §1.2 Nash unit
   hydrographs. Banks carve smooth trapezoidal/meander cross-sections with gravel bars on inner bends and steeper cut
   banks on outer bends.
3. **Coastal shelf & cliffs:** Below mean sea level ($y = 0$), bathymetry slopes across a realistic continental shelf
   with harbour channels dredged to authored chart depths (e.g., `-10 m` commercial port berths). Where wave-exposed
   headlands meet steep bedrock uplift ($|\nabla z| > 0.85$), the heightfield marks `flags::CLIFF_MESH` and generates
   **explicit rock-cliff static meshes** (extruded stratified joint blocks blended into the heightfield skirt) so steep
   faces never suffer stretched heightmap textures (`PLAN.md` §20.2).
4. **Geological strata assignment:** From lithology, slope, curvature, drainage area, and coastal proximity, each macro
   cell receives one of up to 256 deterministic `Strata` profiles (e.g., valley `Loam 0.6 m → Clay 2.4 m → Gravel 3 m → Bedrock`;
   upland `Peat 0.8 m → Clay 0.5 m → Bedrock`; coastal `Sand 2.5 m → Bedrock`; quarry `CrushedRock 0.3 m → Bedrock`),
   consumed directly by `kn-terrain` terramechanics and excavation (`terrain.md` §2.4).

---

## 2. The road network as a parametric spline graph (`kn-world-road`)

Every drivable road, motorway, street, rural lane, gravel track, driveway, and airfield taxiway belongs to **one
directed-undirected topological graph** `RoadGraph` (`RoadNode`, `RoadEdge`). No road is ever placed as a prefab strip
or manually aligned mesh.

### 2.1 Road classes and public geometric design standards

Parameters follow **AASHTO *A Policy on Geometric Design of Highways and Streets* ("Green Book", 7th ed., 2018)**,
**UK DMRB CD 109 (*Highway Link Design*)** and **FGSV RAA / RAL** (metric SI units throughout):

| Road class | Design speed $V_d$ (km/h) | Lanes (typical) | Lane width $w_L$ (m) | Paved shoulder / kerb (m) | Max grade $G_{\max}$ (%) | Min radius $R_{\min}$ (m) | Max super-elev. $e_{\max}$ (%) | Normal crown $e_{\text{nc}}$ (%) | Stopping sight dist. $\text{SSD}$ (m) | Min crest $K_c$ / sag $K_s$ |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **Motorway** (`Motorway`) | 110–120 | 2+2 divided | 3.65 | 2.50 hard shoulder + 1.0 median | 5.0 | 560–755 | 6.0 | 2.0 | 220–250 | 74–95 / 55–63 |
| **Primary Highway** (`Primary`) | 80–90 | 1+1 (or 2+1) | 3.50 | 1.50 paved + 1.5 verge | 6.5 | 250–335 | 6.0 | 2.0 | 130–160 | 26–39 / 30–38 |
| **Secondary Road** (`Secondary`) | 60–70 | 1+1 | 3.25 | 0.75 sealed + 1.5 verge | 8.0 | 125–185 | 6.0 | 2.5 | 85–105 | 11–17 / 18–23 |
| **Urban Arterial / Street** (`UrbanStreet`) | 40–50 | 1+1 (+ parking/bus) | 3.10–3.25 | 0.125 kerb + 2.0 footpath | 8.0 | 55–90 | 4.0 | 2.5 | 50–65 | 4–7 / 9–13 |
| **Residential Street** (`Residential`) | 30 | 1+1 (shared 5.5 m) | 2.75 | 0.125 kerb + 1.8 footpath | 10.0 | 30 | 2.5 | 2.5 | 35 | 2 / 6 |
| **Rural / Farm Lane** (`RuralLane`) | 40–50 | 1+1 (narrow) or 1 + passing bays | 2.75–3.00 | 0.50 gravel + verge/ditch | 11.0 | 45 | 4.0 | 3.0 | 50 | 4 / 9 |
| **Gravel / Quarry Haul** (`GravelTrack`) | 30–40 | 2-way (6.0–8.0 m quarry) | 3.00–4.00 | 0.50 berm/ditch | 12.0 | 25 (35 quarry) | 4.0 | 4.0 | 35–50 | 2–4 / 6–9 |
| **Forest / Mud Track** (`ForestTrack`) | 15–25 | Single 3.5 m | 3.50 | Unbound verge | 15.0 | 15 | 0.0 | 3.0 | 25 | 1.5 / 3 |
| **Driveway / Yard Access** (`Driveway`) | 15 | 3.5–6.0 m | 3.50 | Dropped kerb / apron | 12.0 | 12 | 0.0 | 2.0 | 20 | 1 / 2 |

### 2.2 Horizontal alignment: straights, circular arcs and Euler clothoids

To match `kn-rail-network` ([`rail.md` §6.1](rail.md#61-topological-graph-and-exact-arc-length-splines)) and real
highway alignment software (ASAM OpenDRIVE 1.7 geometric primitives), every `RoadEdge` horizontal centreline is a
sequence of **exact arc-length parameterised segments** $s \in [0, L]$:
1. **`Line`** (curvature $\kappa(s) = 0$);
2. **`Arc`** (constant curvature $\kappa(s) = 1/R$);
3. **`Clothoid`** (Euler spiral, linear curvature $\kappa(s) = \kappa_0 + (\kappa_1 - \kappa_0)\, s / L_s$, parameter
   $A = \sqrt{L_s / |\kappa_1 - \kappa_0|}$).

**Minimum horizontal radius** (AASHTO Green Book 2018, §3.3 horizontal alignment, point-mass formula; $e$ and $f$ as
fractions, so the table's `6 %` is `0.06`):

```text
R_min = V_d² / (127 · (e_max + f_max(V_d)))
```

with side-friction factor $f_{\max}(V_d)$ from the Green Book's high-speed side-friction table in §3.3 (`0.23` at 40 km/h,
`0.17` at 60 km/h, `0.15` at 70 km/h, `0.14` at 80 km/h, `0.11` at 110 km/h, `0.09` at 120 km/h). The `R_min` column of the
class table above is this formula at the class's `e_max`, rounded up to the next 5 m.

**Clothoid transition spiral length $L_s$** (AASHTO Green Book §3.3 transition design, the Shortt/Barnett rate-of-change-of-lateral-acceleration form; DMRB CD 109
transition curves — lateral jerk comfort $C_J \le 0.3\text{–}0.6\text{ m/s}^3$
and superelevation runoff rate):

```text
L_s >= max( 0.0214 · V_d³ / (R · C_J),   w_rot · n_lanes · |e_full - e_nc| / Δ_max )
```

where $\Delta_{\max}$ is the maximum relative edge gradient (`0.70%` at 40 km/h, `0.55%` at 70 km/h, `0.44%` at 100 km/h,
`0.38%` at 120 km/h; Green Book §3.3 superelevation runoff). Evaluating $(x(s), z(s), \theta(s), \kappa(s))$ on a clothoid uses **deterministic Fresnel integrals
$C(u), S(u)$** evaluated by their power series for small argument and the auxiliary-function rational approximations of Boersma (1960)
(Abramowitz & Stegun §7.3) for large argument, all in `kn_math::det` (`libm`; target absolute error $< 10^{-12}$, checked
by `WLD-01`; `~20 ns`; no platform trig drift).

**Why clothoids matter for feel and validation:** Without clothoids, joining a tangent straight to a circular arc creates
an infinite curvature derivative (instantaneous steering jump and lateral jerk spike), causing both players and
`lod-systems.md` IDM traffic to twitch at curve entry. With clothoids, curvature and superelevation ramp linearly and
smoothly into every curve.

### 2.3 Vertical alignment, sight distance and superelevation twist

- **Vertical profile $y(s)$:** Piecewise grades $g_i$ connected by exact **parabolic vertical curves** of length
  $L_v = K \cdot |g_2 - g_1|$ ($g$ in %), guaranteeing $C^1$ grade continuity and constant vertical acceleration
  $a_v = v^2 / (100 K)$.
- **Stopping Sight Distance ($\text{SSD}$, Green Book §3.2, grade-adjusted form):**
  ```text
  SSD = 0.278 · V_d · t_r + V_d² / (254 · (a_dec / g ± G))
  ```
  with perception-reaction time $t_r = 2.5\text{ s}$ and deceleration $a_{\text{dec}} = 3.4\text{ m/s}^2$. Crest and sag
  curve rates $K_c, K_s$ enforce eye height $h_1 = 1.08\text{ m}$, object height $h_2 = 0.60\text{ m}$ (and headlamp
  height $0.60\text{ m}$, $1^\circ$ upward beam divergence for night driving; Green Book §3.4 crest and sag vertical curves).
- **Superelevation & crown cross-section $y_{\text{cross}}(s, t)$:**
  - On tangents: normal crown drops away from the centreline at $-e_{\text{nc}} |t|$ (for Gallaway drainage,
    `weather-precip.md` §1.1!).
  - Through clothoids: the outer lane rotates smoothly from $-e_{\text{nc}}$ through $0$ (tangent runout) to $+e_{\text{full}}$
    while the inner lane rotates to $-e_{\text{full}}$, pivoting about the centreline (or inner kerb in urban drainage).
  - Exact 3D surface point at station $(s, t)$:
    ```text
    P(s, t) = C(s) + t · R̂(s) + y_cross(s, t) · Ŷ
    ```
    where $\hat{\mathbf{R}}(s)$ is the horizontal right-normal perpendicular to tangent $\hat{\mathbf{T}}(s)$.

### 2.4 Unified cross-section stack (meshes, kerbs, markings, drainage & signs from ONE definition)

Every `RoadEdge` holds a parametric `CrossSectionSpec` (which may widen smoothly over $s$ for bus bays, passing lanes,
turn pockets, and taper merges via cubic Hermite width offsets $w_k(s)$). From this **single data struct**, five outputs
are generated deterministically in lockstep:
1. **Road ribbon & kerb mesh:** Continuous quad-strip mesh across carriageway, gutters, EN 1340 kerb profiles (half-
   battered 125 mm face, dropped 25 mm kerb at driveways and pedestrian crossings!), footpaths, and gravel shoulders —
   sharing exact vertex rings at every station $s_i$ (adaptive spacing $\Delta s = \sqrt{8 R\, \varepsilon}$ for chord error
   $\varepsilon = 3\text{ mm}$, using the smaller of the horizontal and vertical radius, clamped to `0.5–8 m`: `8 m` on
   straights, `~0.6 m` on a `15 m` hairpin).
2. **Collision mesh & `TerrainStrata` stamp:** Exact matching physics surface (for rigid road tyres in `kn-tyre` and
   kerb-mounting 9-sample `PatchQuery` in `terrain.md` §5.1 — a vehicle wheel genuinely climbs a 125 mm kerb!).
3. **Road markings (non-Z-fighting):** Markings (centre lines, edge lines, lane dividers, dashed gaps, stop bars, give-way
   triangles, arrows, zebra crossings) are **baked into a high-resolution world-space marking mask / road-UV shader
   channel** (or vertex-colour/decal UV strip mapped directly onto the road mesh with zero coplanar duplicate geometry),
   completely eliminating decal Z-fighting at all camera distances! Left-hand vs right-hand traffic (`TrafficSide`) flips
   arrow orientations, stop-bar lane placement, give-way lines, and signage sides automatically across the entire world.
4. **Drainage & surface hydrology:** Cross-slope $S(s, t)$ and drainage path length $L_{\text{drain}}$ export directly to
   `kn-weather-surface` ([`weather-precip.md` §1.1](weather-precip.md#11-road-and-hard-surface-water-film-depth-h_w))
   for Gallaway water film depth $h_w$. Urban kerbed edges place cast-iron road gullies at every low sag point and every
   `35–50 m` along grades; rural edges cut trapezoidal roadside drainage ditches (`0.4–0.8 m` deep) with culverts at
   every stream crossing.
5. **Roadside furniture & signage (catalogue families):**
   - Crash barriers (`fence_barrier`, EN 1317 steel W-beam / concrete New Jersey) placed automatically wherever fill
     embankment height $H_{\text{fill}} > 2.5\text{ m}$, steep slope $> 1:2$, bridge approach, or obstacle clearance zone;
   - Street lighting columns (`pole_mast` + `lamp`; columns to EN 40, lighting class and spacing to EN 13201, typically
     `30–40 m`, single-sided, staggered or opposite by road width) wired to
     real 400/230 V street-light feeder cables in `kn-net-ac`;
   - Regulatory, warning, and direction signs (`pole_mast` + `plate_marking` in Kinetic's shared typeface & icons,
     `PLAN.md` §18.4a): speed-limit transitions, sharp-curve chevrons where $V_d$ drops by $\ge 20\text{ km/h}$, give-way/
     stop signs at priority junctions, roundabout entry signs, bridge clearance plates, level-crossing St Andrew's crosses.

---

## 3. Generated junctions as one watertight surface (`kn-world-junction`)

The first game's single worst world defect was roads placed as separate meshes that met with gaps, overlaps, and
flickering Z-fighting (`PLAN.md` §20). Kinetic **never** overlaps two road ribbons at a junction. Every node of degree
$\ge 3$ (or special degree-2 transition such as a level crossing or bridge abutment) generates **one unified, topologically
watertight junction mesh** sharing exact boundary vertices with its incoming road ribbons.

### 3.1 Supported junction types

| Junction type | Geometric rule & public standard | Key generated elements |
| --- | --- | --- |
| **T-junction & N-way crossroads** | AASHTO ch. 9; UK DMRB CD 123 | Swept-path kerb-return fillets ($r_f = 6\text{–}15\text{ m}$ by road class; compound 3-centre curves for heavy articulated/5-axle crane turning!), stop/give-way lines, pedestrian dropped kerbs & tactile paving, optional traffic signal poles on LV AC circuits |
| **Roundabout (single & dual-lane)** | UK DMRB CD 116; FHWA NCHRP 672 | Inscribed Circle Diameter ($\text{ICD} = 28\text{–}60\text{ m}$), circulatory carriageway ($w_c = 6.5\text{–}10.0\text{ m}$ with outward `2%` drainage crossfall), mountable truck apron (`50 mm` bevelled cobble/concrete ring for long semi-trailers & cranes!), flared entry/exit fillets, triangular splitter islands with pedestrian refuges, landscaped central island |
| **Motorway slip roads & interchanges** | AASHTO ch. 10; UK DMRB CD 122 | Tapered acceleration/deceleration lanes (`1:25`–`1:40` taper), painted/kerbed gore nose, continuous split-edge transition (zero overlapped triangles where slip road peels off main carriageway), grade-separated overbridge or underpass |
| **Driveways & yard aprons** | AASHTO ch. 9; site access | Dropped kerb (`125 mm → 25 mm` over `0.9 m` taper), bellmouth fillet (`r = 4–8 m`), continuous footpath crossing across apron without height break |
| **Rail level crossings** | EN 13674-1; `kn-rail-network` (`rail.md` §6) | Road elevation locked to rail top-of-rail plane across crossing width; exact `60–75 mm` flangeway grooves cut cleanly alongside both rails (so rail wheel flanges never clip road mesh and road tyres roll smoothly across!); rubber/concrete deck panels; wired `rail_track` barrier arms, warning lights & bells |
| **Bridges, viaducts & culverts** | AASHTO LRFD; Eurocode 1 | Precast box/I-girder or steel `girder_fabricated` deck carrying exact road cross-section + parapets (`fence_barrier`), concrete abutments & wingwalls embedded into terrain embankments, expansion-joint strips, piers founded on riverbed/bedrock, corrugated-steel/concrete pipe/box culverts under fills (`Ø 0.8–3.0 m`) aligned to `RiverReach` |
| **Tunnels** | AASHTO / PIARC | Concrete portal headwall & wingwalls fitted flush to cut slope; `kn-terrain` macro cells inside footprint marked `flags::TUNNEL_CUTOUT` (disabling heightfield collision/rendering inside portal); arched/box lining with drainage gutters, jet fans & wired LED strip luminaires (`lamp`) |

### 3.2 Exact watertight junction construction algorithm (zero gaps, zero Z-fighting)

For every junction node $N$ with $k \ge 3$ incident road arms sorted counter-clockwise by outgoing azimuth $\alpha_0 < \alpha_1 < \dots < \alpha_{k-1}$:

1. **Arm trim calculation:** For each adjacent arm pair $(i, i+1)$ with outer carriageway edges $E_i^R(s)$ and $E_{i+1}^L(s)$
   and class-required kerb-return fillet radius $r_{i,i+1}$ (checked against the design vehicle's WB-20 / 5-axle crane
   minimum swept turning path!), solve analytically/Newton for the tangent contact stations $(s_i^{\text{trim},R}, s_{i+1}^{\text{trim},L})$
   where the circular (or 3-centre compound) fillet meets both edges tangentially ($C^1$). Each arm $i$ trims cleanly at:
   ```text
   s_i^trim = max( s_i^(trim,L),  s_i^(trim,R),  s_crosswalk_clear )
   ```
   guaranteeing that **no two arm ribbons ever touch or overlap** before the junction boundary.
2. **Closed boundary ring assembly:** Concatenate in strict counter-clockwise order:
   - Arm $i$'s exact trimmed cross-section vertices from left kerb to right kerb (shared 1:1 with the road ribbon's terminal
     vertex ring — identical `f64` coordinates before floating-origin shift → **mathematically zero gap**!);
   - The sampled kerb-return fillet arc from Arm $i$'s right edge to Arm $i+1$'s left edge (including kerb face & outer
     footpath ring).
   (For a roundabout, the outer boundary ring + inner central-island ring form a doubly-connected planar domain.)
3. **Smooth $C^1$ surface elevation field $y_J(x, z)$:**
   Inside the closed junction polygon $\Omega_J$, boundary elevations $y$ and outward normal slopes $\partial y / \partial n$
   are fixed by the exact arm end profiles (which already carry each arm's longitudinal grade and crossfall/superelevation!).
   To produce a smooth, puddle-free, drivable junction deck that matches every arm in **both height ($C^0$) and grade
   ($C^1$)** with zero kinks:
   - Solve the **discrete biharmonic equation** $\Delta^2 y = 0$ on the junction interior mesh (via sparse linear solve on
     `kn-sparse` with Dirichlet $y|_{\partial\Omega}$ and Neumann $\nabla y \cdot \mathbf{n}|_{\partial\Omega}$
     boundary conditions — typically `80–250` interior vertices, `< 0.15 ms` offline/edit time!).
   - Verify minimum surface drainage slope $|\nabla y_J| \ge 0.5\%$ across $\Omega_J$ so junctions never trap flat dead
     pools; if a flat saddle appears on a level 4-way, inject a subtle `1.0%` centre crown bias.
4. **Constrained Delaunay Triangulation (CDT) & shared stitching:**
   Triangulate $\Omega_J$ with Shewchuk-style deterministic CDT (Shewchuk 1996; adaptive exact orientation and in-circle
   predicates after Shewchuk 1997, in `kn-geom`, interior Steiner points on a `~1.5 m` regular lattice for smooth vertical curvature and uniform triangle
   aspect ratio $> 0.35$). Emit kerb-return extruded profiles and sidewalk polygons from the **same outer fillet polyline**.
5. **Result:**
   - Every triangle edge between road ribbon and junction shares exact vertex indices/coordinates → **0.00 mm gap, zero
     T-junctions**.
   - Every point in $(x, z)$ is covered by **at most one surface layer** (no overlapping road strips, no floating marking
     quads) → **structurally impossible to Z-fight**.
   - Lane connectivity curves (`LaneConnector`: Hermite/clothoid paths from incoming lane $a$ to outgoing lane $b$
     projected strictly onto $y_J(x, z)$) export automatically to `lod-systems.md` traffic AI and to the world validator's
     swept-path check!

---

## 4. Fitting terrain to roads: earthworks, walls, bridges and drainage

After `RoadGraph` and all junctions are built, the **Terrain-to-Road Corridor Fitter** modifies the macro heightfield
(`kn-terrain` LOD 0–3 base elevation) deterministically so roads **never float above terrain and terrain never pokes
through a road**:

1. **Corridor footprint & subgrade offset:** Directly under every road ribbon and junction polygon (carriageway + kerbs +
   footpaths + shoulders), macro elevation is set cleanly to the **road subgrade datum** $y_{\text{road}}(x, z) - h_{\text{pave}}$
   (for rigid non-dug roads, the road mesh sits flush on the graded prism; fine-patch queries inside the carriageway read
   the exact analytical road surface elevation + road strata so collision and graphics agree to `< 0.5 mm`!).
2. **Cut-and-fill batter slopes (geotechnical stability):** Extending outward from each shoulder/ditch hinge point $(x_h, y_h)$
   perpendicular to the road until intersecting natural terrain (`daylight` point):
   - **Fill embankments** ($y_h > y_{\text{nat}}$): grade downward at slope $1:m_{\text{fill}}$ (`1:2.0` standard soil fill,
     `1:1.5` crushed rock fill, matching safe angle below repose + factor of safety `FS ≥ 1.5`).
   - **Cut slopes** ($y_h < y_{\text{nat}}$): grade upward at slope $1:m_{\text{cut}}$ determined by local `Strata` rock/soil
     strength (`1:0.25–0.5` hard bedrock with rock-cut benches every `6 m` vertical; `1:1.5` firm clay/loam; `1:2.0` loose
     sand — verified against Culmann $H^*(L)$ so freshly generated road cuts never immediately collapse on world load!).
   - Smooth `2–4 m` parabolic rounding at top of cut and toe of fill eliminates harsh razor-sharp terrain creases.
3. **Automatic structural upgrades when earthworks exceed physical limits:**
   - **Retaining wall:** If the daylight ray hits a property parcel, another road corridor, a railway, a river, or if
     cut/fill height exceeds $H_{\text{wall}} = 4.0\text{ m}$ in urban/constrained corridors, replace the batter slope with
     a generated **concrete/gabion retaining wall** (real thickness, batter `1:10`, coping stone, drainage weep holes,
     footing embedded `1.0 m` below toe) and clamp terrain strictly behind the wall!
   - **Bridge / Viaduct:** Whenever an edge spans a `RiverReach` (or `LakeDef` / `TrackEdge` / lower `RoadEdge`) or
     embankment height exceeds $H_{\text{bridge}} = 10.0\text{ m}$ over a valley, the corridor automatically switches to a
     bridge segment (leaving the valley/river terrain untouched underneath, placing abutments & piers seated into solid
     ground, and registering under-deck `ShelterBox` so rain stays off the underpass!).
   - **Tunnel:** Whenever cut depth exceeds $H_{\text{tunnel}} = 18.0\text{ m}$ through a mountain ridge, the corridor
     switches to a tunnel segment, leaving the mountain summit intact above and cutting only the portal faces.
4. **Cross-corridor priority:** When two roads run parallel near each other (e.g., motorway ramp beside arterial, switchback
   hairpin on a mountain pass), corridor stamps blend by minimum distance-to-hinge with explicit retaining-wall separation
   whenever the two daylight profiles would conflict — zero terrain spikes between parallel roads.

---

## 5. Roads as real terrain strata (`terrain.md` §10.2 Q4)

Per the owner's recorded decision ([`terrain.md` §10.2 Q4](terrain.md#102-open-questions)), paved roads are breakable and
diggable **only inside work sites** (quarries, building sites, roadworks contracts, farms, and player-owned land), while
public roads elsewhere stay intact so the island's road network remains drivable.

Both public and work-site roads share the **exact same multi-layer geotechnical strata model** baked into `kn-terrain`'s
strata palette:

| Road surface type | Layer 1 (Wearing) | Layer 2 (Base) | Layer 3 (Subbase) | Underlying | Diggable outside work site? | Diggable inside `WorkSiteVolume`? |
| --- | --- | --- | --- | --- | --- | --- |
| **Asphalt highway / street** | `Asphalt` 50 mm ($q_u \approx 18\text{ MPa}$, tensile/break threshold for pneumatic breaker or heavy ripper) | `AsphaltBase` 100 mm | `CrushedRock` 250 mm (`κ = 1.0`) | Native compacted subgrade | **No** (`flags::PAVED_PROTECTED`) | **Yes** — breaker/ripper fractures asphalt into rubble/loose `CrushedRock` parcels; excavator digs subbase & utility trench! |
| **Concrete apron / runway / port** | `Concrete` 220 mm ($q_u \approx 30\text{ MPa}$, requires hydraulic breaker or saw-cut) | `CrushedRock` 200 mm | Native subgrade | Bedrock | **No** (`flags::PAVED_PROTECTED`) | **Yes** — pneumatic/hydraulic breaker cracks slab into concrete rubble parcels |
| **Gravel / quarry haul road** | `CrushedRock` 180 mm (`κ = 0.95`) | `Gravel` 150 mm | Native subgrade | Native strata | **Yes** (ruts under heavy overload, gradable & re-compactable by roller!) | **Yes** |
| **Forest / farm mud track** | Native `Loam`/`Clay`/`Peat` (`κ = 0.65`) | Native strata | — | Bedrock | **Yes** (ruts dynamically; shallow ruts `< 5 cm` heal slowly with weather per `terrain.md` §10.2 Q5) | **Yes** |

**Exact collision & rendering hand-off when a work-site road is dug:**
- Outside active fine-patch cuts, the road renders via its clean ribbon/junction mesh with `Asphalt`/`Concrete` PBR layering
  and zero terrain z-fighting.
- The moment a breaker or excavator cuts a `WorkSiteVolume` road cell (`|Δbank_mm| ≥ 5 mm`), the road mesh's shader masks
  out that 0.125 m fine cell (via the same GPU displacement/cutout atlas used by `kn-terrain`, `terrain.md` §10.1 #1) and
  exposes the real fractured asphalt edge + live deformable `kn-terrain` trench underneath — revealing buried `pipeline`s
  and conduits at their true depth! Once backfilled, compacted by roller (`κ ≥ 0.90`), and paved/patched in a roadworks
  contract, the road mask restores cleanly.

---

## 6. Data layouts and solver interfaces (`kn-world-road`)

```rust
/// Compact, deterministic road-graph primitives (strictly f64 world metres, no HashMap).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct RoadNodeId(pub u32);
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct RoadEdgeId(pub u32);

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub enum PlanPrimitive {
    Line { s0: f64, len: f64, x0: f64, z0: f64, theta0: f64 },
    Arc  { s0: f64, len: f64, x0: f64, z0: f64, theta0: f64, kappa: f64 },
    Clothoid { s0: f64, len: f64, x0: f64, z0: f64, theta0: f64, kappa0: f64, kappa1: f64 },
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct VerticalSegment {
    pub s0: f64,
    pub len: f64,
    pub y0: f64,      // elevation at s0 (m)
    pub g0: f64,      // grade dy/ds at s0 (m/m)
    pub g_rate: f64,  // d²y/ds² (0 for tangent grade, (g1 - g0)/len for parabolic curve)
}

/// Read-only O(1) road query output shared by terrain, weather, traffic LOD3, physics and validator.
#[derive(Clone, Copy, Debug)]
pub struct RoadSample {
    pub edge: RoadEdgeId,
    pub s: f64,                 // arc-length station (m)
    pub t: f64,                 // signed lateral offset from centreline (m, +right)
    pub world_pos: [f64; 3],    // exact 64-bit world (x, y, z)
    pub tangent: [f64; 3],      // unit forward vector
    pub normal: [f64; 3],       // unit surface normal (includes crown / superelevation)
    pub curvature: f64,         // horizontal kappa (1/m)
    pub grade: f64,             // longitudinal slope dy/ds
    pub cross_slope: f64,       // lateral drainage slope S (for Gallaway h_w in weather-precip.md)
    pub drain_len_m: f64,       // L_drain (m) for Gallaway h_w
    pub design_speed_mps: f64,  // posted/design speed limit
    pub surface_kind: u8,       // Asphalt | Concrete | Gravel | Dirt | BridgeDeck | LevelCrossing
    pub in_work_site: bool,     // true -> diggable/breakable per terrain.md §10.2 Q4
}
```

**Runtime query cost:** Evaluating `RoadGraph::sample(edge, s, t) -> RoadSample` takes **`~30 ns`** (binary search over
typically 2–8 primitives + closed-form `kn_math::det` Fresnel/trig). Spatial lookup `(x, z) -> Option<RoadSample>` uses
a static deterministic 256 m tile spatial index (`Vec<RoadEdgeId>` per tile, sorted by ID) taking **`~120 ns`**.

---

## 7. Validation cases (`WLD-01` to `WLD-08`) and edge cases

| ID | Validation case | Reference / Standard | Method | Tolerance | Tier |
| --- | --- | --- | --- | --- | --- |
| **WLD-01** | **Clothoid & Fresnel integral accuracy** | Abramowitz & Stegun §7.3; Boersma (1960) | Clothoid end position & heading vs a 100,000-step composite Simpson reference over $u \in [0, 4]$ | Position `≤ 1e-9 m`, heading `≤ 1e-10 rad`, curvature $C^0$ continuous across all joins | **CI** |
| **WLD-02** | **Superelevation & design-speed balance** | AASHTO Green Book 2018 §3.3 (min. radius, side friction) | Generated motorway (`110 km/h`), primary (`80 km/h`), secondary (`60 km/h`) curves: side-friction demand $f = V_d^2/(127 R) - e \le f_{\max}(V_d)$ | Zero violations across 100% of curves; runoff gradient $\le \Delta_{\max}$ | **CI** |
| **WLD-03** | **Stopping sight distance on crests & sags** | AASHTO Green Book 2018 §3.2, §3.4 | Raycast eye (`1.08 m`) to object (`0.60 m`) and headlamp beam along every vertical curve | Visible sight distance $\ge \text{SSD}(V_d)$ on 100% of public roads | **CI** |
| **WLD-04** | **Junction manifold & zero-gap / zero-Z-fight** | Exact topology + CDT (Shewchuk 1996) | Check every T, 4-way, 5-way, roundabout, slip ramp and level crossing: boundary edge pairing, winding, coplanar triangle overlap | Max vertex gap `≤ 0.5 mm`, `0` T-junctions, `0` overlapping coplanar tris (`dot > 0.99`, dist `< 5 mm`), $C^1$ slope match `≤ 0.5°` | **CI** |
| **WLD-05** | **Design-vehicle swept path through junctions** | AASHTO WB-20; 5-axle crane (`PLAN.md` §23.2) | Kinematic Ackermann + trailer swept-path envelope driven through every junction & roundabout lane connector | Zero kerb/island encroachment outside mountable truck apron; overhead clearance `≥ 4.5 m` (`≥ 5.0 m` motorway) | **CI** |
| **WLD-06** | **Road-to-terrain daylight & Culmann stability** | Culmann (1866); `terrain.md` §4.3 | Check all road edges & cut/fill slopes after terrain fitting; run 10 s of `kn-terrain` caving pass | Edge-to-terrain height error `≤ 2 mm`; `0` uncommanded cut-bank collapses; `0` terrain triangles poking above road | **CI** |
| **WLD-07** | **Work-site road breaking vs public protection** | Owner decision (`terrain.md` §10.2 Q4) | Apply pneumatic breaker & excavator bucket on public asphalt vs inside `WorkSiteVolume` | Public road: `0` bank loss (`Δbank = 0`); work-site road: asphalt fractures, exposes subbase, exact integer mass conserved (`Δmass = 0`) | **CI** |
| **WLD-08** | **Geomorphology hydrology & lake flatness** | Braun & Willett (2013); Leopold & Maddock (1953) | Generate 16 × 16 km test region twice (1 vs 10 threads) | Bit-identical heightfield & `RiverReach` hash; every river strictly monotonic downhill ($y_w(s_2) \le y_w(s_1)$); every lake flat within `0.1 mm` | **Gate** |

### 7.1 Edge cases

- **Steep mountain switchbacks (hairpins):** When a mountain road reverses $180^\circ$ on a steep slope, standard lane width
  tightens inside turning tracks; the generator automatically applies **curve widening** $\Delta w = n (R - \sqrt{R^2 - L_{\text{wb}}^2}) + V_d / (9.5 \sqrt{R})$ (mechanical off-tracking plus the classical
  psychological allowance, IRC:73; cross-checked against the Green Book §3.3 traveled-way widening method) and switches the inside/outside slopes to retaining walls when
  adjacent switchback corridors would otherwise overlap.
- **Skewed junctions & acute angles ($< 60^\circ$):** Road grammar forbids public junctions below $60^\circ$ skew (forcing
  a local realignment S-curve into a $75^\circ\text{–}90^\circ$ tee, per Green Book ch. 9 intersection alignment), except explicitly authored
  motorway slip-road tapers where dedicated gore geometry is used.
- **Level crossings on superelevated curves:** A road crossing a canted railway matches the rail plane over the crossing
  width (`±3 m` from track centreline) and transitions smoothly back into its normal crown over `15 m` on either side,
  preventing low-slung trailers from grounding on a humped crossing (checked against `150 mm` belly-clearance profile in
  `WLD-05`!).
- **Tunnels & bridges in weather:** Every tunnel interior and under-bridge roadway registers a `ShelterBox` (`kn-atmo` §3.3)
  so rain, snow and wind stay out of tunnels and bridge decks cool faster to form black ice first (`weather-radiation.md` §3.2).

---

## 8. References

- AASHTO (2018). *A Policy on Geometric Design of Highways and Streets* ("Green Book", 7th ed.). American Association of State Highway and Transportation Officials. ISBN `978-1-56051-676-7`.
- Abramowitz, M., & Stegun, I. A. (1964). *Handbook of Mathematical Functions* (§7.3 Fresnel Integrals). NBS / Dover.
- ASAM (2021). *ASAM OpenDRIVE V1.7.0 Format Specification* (public geometry primitive reference: lines, arcs, spirals).
- Braun, J., & Willett, S. D. (2013). A very efficient $O(n)$, implicit and parallel method to solve the stream power equation governing fluvial incision and landscape evolution. *Geomorphology*, 180–181, 170–179. DOI `10.1016/j.geomorph.2012.10.008`.
- EN 1317-1/-2 (2010). *Road restraint systems — Performance classes, impact test acceptance criteria and test methods for safety barriers*. CEN.
- EN 1340:2003. *Concrete kerb units — Requirements and test methods*. CEN.
- FHWA / NCHRP Report 672 (2010). *Roundabouts: An Informational Guide* (2nd ed.). Transportation Research Board.
- FGSV (2008 / 2012). *Richtlinien für die Anlage von Autobahnen (RAA) & Landstraßen (RAL)*. Forschungsgesellschaft für Straßen- und Verkehrswesen.
- Howard, A. D. (1994). A detachment-limited model of drainage basin evolution. *Water Resources Research*, 30(7), 2261–2285. DOI `10.1029/94WR00757`.
- Leopold, L. B., & Maddock, T. (1953). *The Hydraulic Geometry of Stream Channels and Some Physiographic Implications*. USGS Professional Paper 252.
- Lindsay, J. B. (2016). Efficient hybrid breaching-filling sink removal methods for flow path enforcement in digital elevation models. *Hydrological Processes*, 30(6), 846–857. DOI `10.1002/hyp.10648`.
- Roering, J. J., Kirchner, J. W., & Dietrich, W. E. (1999). Evidence for nonlinear, diffusive sediment transport on hillslopes and implications for landscape morphology. *Water Resources Research*, 35(3), 853–870. DOI `10.1029/1998WR900090`.
- Boersma, J. (1960). Computation of Fresnel integrals. *Mathematics of Computation*, 14(72), 380.
- Indian Roads Congress (1980). *IRC:73 Geometric Design Standards for Rural (Non-Urban) Highways* (curve widening).
- EN 13201-2:2015. *Road lighting — Performance requirements*. CEN.
- Shewchuk, J. R. (1997). Adaptive precision floating-point arithmetic and fast robust geometric predicates. *Discrete & Computational Geometry*, 18(3), 305–363. DOI `10.1007/PL00009321`.
- Shewchuk, J. R. (1996). Triangle: Engineering a 2D quality mesh generator and Delaunay triangulator. *Applied Computational Geometry*, LNCS 1148, 203–222. DOI `10.1007/BFb0014497`.
- UK Highways England / National Highways (2020). *Design Manual for Roads and Bridges (DMRB): CD 109 Highway Link Design; CD 116 Geometric Design of Roundabouts; CD 122 Geometric Design of Grade Separated Junctions; CD 123 Geometric Design of At-Grade Priority and Signal-Controlled Junctions*.
- Whipple, K. X., & Tucker, G. E. (1999). Dynamics of the stream-power river incision model: Implications for height limits of mountain ranges, landscape response timescales, and research needs. *J. Geophysical Research: Solid Earth*, 104(B8), 17661–17674. DOI `10.1029/1999JB900120`.
