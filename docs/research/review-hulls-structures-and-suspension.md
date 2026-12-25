# A fresh review of `kn-hydro`, `kn-structure`, `kn-suspension` and `kn-shell` (quality gate row W3)

Read whole by a session that wrote none of the four (the main build), 2026-12-25, reading the code against the laws it cites. The laws were derived again by hand; the books themselves were not to hand, so a constant marked "as recalled" was compared with memory and not with the printed page.

**`kn-suspension` has no fault. `kn-hydro` had one digit wrong in a table, `kn-structure` a sign that turned brittle members about, and `kn-shell`, which only draws, an engine whose valves were out of step. All are mended with this review.**

## 1. Faults, mended

- **A brittle member that was pulled was judged as one that is pressed**, and the other way round (`kn-structure/src/member.rs`): cast iron and concrete by a factor of three and ten. `docs/decisions.md` §1478; `a_concrete_post_bears_what_a_hanger_of_it_does_not`.
- **The hauler's engine was drawn with four of its six throws in one another's places** (`kn-shell/src/works/body.rs`): four pistons were at their tops 120° from where they fired. The engine that the solver runs has them right (`kn-engine`'s own `ψ = β − φ`). `a_six_fires_each_piston_at_its_top`.
- **A drawn camshaft opened its valves half way down the power stroke**, and a radial's pushrods rose once a turn in place of once in two (`kn-shell/src/works.rs`). Both have the exhaust valve open the furthest 250° after its cylinder fires.

## 2. Notes

- **One of the 47 torque coefficients of the Wageningen B-series** is in doubt, and the code keeps its cited source's value. `kn-hydro/src/propeller/table.rs` has `0.0035895` for `J³ (A_E/A_0) Z` in `K_Q`, which is what the table it cites prints: Roddy, Hess and Faller's NSWCCD-50-TR-2006/004, table A1, whose line reads `-4.98190E-03 1 0 0 2 3.58950E-03 3 0 1 1`, the `K_T` term and the `K_Q` term on one line. I first read it as two digits changed over, from the `0.0035985` I remember in Bernitsas, Ray and Kinley's table (University of Michigan report 237, 1981) and in several open programs, and changed it; reading the cited table itself put that right, and the change is taken back (`docs/decisions.md` §1521). Which of the two tabulations has the 1975 paper's own digit is not settled here: the paper is not to hand. It is worth a tenth of a per cent of a four-bladed screw's torque at `J` = 1, and nothing at all at rest.
- **The whisker spray's drag** (`planing.rs`) says itself that its formula is from memory of the paper. Its area follows from the geometry; its friction's length is read as the spray's mean path, `b / (4 sin 2α cos β)`.
- **The chords of a B-series screw at 0.75 R** (`pitting.rs`) are 2.15 of the area ratio; the series' own table, as recalled, has 2.14 at 0.7 and 1.97 at 0.8, so 2.07 between them. It scales what pits cost, itself an estimate.
- **5083-H116 beside a weld** (`fastening/heated.rs`) falls to plate O's 125 MPa. As recalled, EN 1999-1-1's table 3.2a has 155 for the hardened tempers. Left on the safe side until the table is to hand.
- **A chain drawn taut with none on the bed** is drawn as a straight line; the pull it gives is the catenary's.
- **`Hinge::load`** past the plastic moment with no hardening has no answer (the turn is without end) and gives the elastic one. Its callers give the turn, not the moment.
- **Comment put right:** which of a dipole's potential and its slope the integral in `radiation/across.rs` is.

## 3. What was checked by hand

**`kn-hydro`:**
- *Hydrostatics and drag:* the clipped triangles' force and centre, `Σ (s + d_j) v_j / 4 s`; tetrahedra from an apex on the surface; the integrals of one, two and three linear fields over a triangle (`A/60` by 1, 2 and 6) and the size of one that changes sign; a plate's two sides; friction in a face's own plane.
- *Strip theory:* Lewis's three coefficients and both added masses, half a circle's `½ ρ π R²`; the roll's stream function as odd sines, term by term, and a standing plate's push at `4T/3π`; the spheroid in surge; heave's damping from the waves' energy; the sway dipole with its principal value, its residue and what it
  radiates; the waveless potentials' condition on the surface; Ogilvie's two integrals and the filter that keeps them; its trapezoid step.
- *Resistance:* the ITTC line; every coefficient of Holtrop and Mennen's 1982 regression and the 1984 one for fast hulls, as recalled; a transom; wake and thrust deduction for one screw and for two; Schultz's sand heights; Lackenby; Tuck below the critical speed and the supersonic side above it, with their signs.
- *Planing:* Savitsky's lift, centre, bottom speed and wetted chines; the wedge's volume and centre; the water a half-wet bottom carries, with its moments; Wagner's pressure and its mean, `π²/(2 tan β)`.
- *Propellers:* the 39 and 47 coefficients of the open-water polynomials; the four-quadrant series' form and its seam; the nozzle's scales; Burrill's number at 0.7 R and Taylor's projected area; a stalled blade in a cavity, `2π/(4 + π)`; the ITTC's cost of roughness; momentum theory's jet and its narrowing; Minsaas's loss near the
  surface; a waterjet's pump against its duct, with its suction.
- *The rest:* Kelvin's circles, group speed and the orbits; a foil's mirror, its biplane and its cavitation; the catenary on the bed and off it, both ends' pulls; an anchor's hold; a canopy's drag at the step's end; a gland's leak.

**`kn-structure`:**
- *Sections:* the spandrel of a rounded corner; El Darwish and Johnston's torsion; EN 10219's box; plates on a middle line with their own thickness, their principal axes, plastic moduli, sectorial coordinate, shear centre and warping; a rectangle's torsion and its stress; the interaction of axial force and bending.
- *Buckling:* Euler, Johnson, EN 1993-1-1's curves; the stepped column's equation at the gland; what a kinked strut carries; sideways tipping and its three load shapes; Winter's strips; a shell's lobes (von Mises 1914), its dent (Timoshenko) and the pressure that runs a fold on.
- *Fastenings:* VDI 2230's torque and load factor; EN 1993-1-8's shear, tension and bearing; fillets and seams all round; ASME BTH-1's four limits; the flange's gasket; a nut's creep, its lock and its galling; an impact wrench's blow by its energy.
- *Frames:* the 12 × 12 beam, both bends' signs; the balance by inertia relief; a load spread over nodes; the block Cholesky; mode shapes with the turning's forces; the exact step of an oscillator, and a stiffer one behind it; an impact's stiffness, mass and energy; plastic hinges and shortened struts as imposed strains; a beam cut out of a table, and the bound by which
  a screen passes over the rest.

**`kn-suspension`:** a damper's two chambers and its reservoir both ways, the gap past its piston, its gas, its cavitation and its heat's exact step; the Y25 bogie's axle box; the arm; the hydropneumatic strut; a leaf spring's rate, stress and the friction between its leaves; a tie rod by Euler and Johnson with its hinge; coil, torsion bar and anti-roll
bar; Bergsträsser; set, creep, Goodman and a leaf's life; a gas stay; rotary-valve and electric steering, its pump and the hands on the wheel; bump stops.

**`kn-shell`** (drawing only): what the parts of a machine are drawn by: gear pairs with an idler, a planetary set's ring and planets, a differential's spiders, a bearing's cage, belts round their pulleys, a crawler's shoes round their loop; how a thing that turns fast is blended between two beats; haze through a Gaussian puff; the light's scale.

## 4. What was not

No experiment was repeated. The four-quadrant tables were not read again against the report they come from, beyond the entries the files name as mended. The estimates that the files mark as such belong to row R9.
