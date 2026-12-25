# A fresh review of `kn-tyre` (quality gate row W3)

Static review at 86eee349 by a session that did not write the crate (session 6), reading the code against the
sources it cites. No builds and no runs: a four-hour soak held the machine. Locations are under
`crates/kn-tyre/src/`.

**The brush model is right, and its own two limits check out by hand.** Three notes follow, then what was checked.

## 1. Note — a tyre with no cornering stiffness would lose its longitudinal force too

`brush/law.rs:57–66`. `Brush::psi` gives back `[0, 0]` unless the load, **both** frictions and **both**
stiffnesses are positive, and `Brush::force` returns nothing at all when `ψ = 0`
(`brush/law.rs:72–75`). So a brush described with a cornering stiffness of zero, or a sideways friction of zero,
has no force along the tyre either, though nothing about the longitudinal bristle depends on either.

Nothing ships that way, so this is a trap rather than a fault, of the same kind as the soil crate's zero residual
ratio (`review-terrain-soil.md` §1). The guard would read better per axis: a zero stiffness or friction zeroes
that axis's `ψ` and leaves the other to work.

## 2. Note — the contact half-length is Pacejka's first term with `q_a1 = 1`, and `a` scales the aligning moment

`patch/geometry.rs:1–7` and `tyres.md` §2.2 both give `a = q_a1 √(max(0, r₀ δ − δ²))` with `q_a1 = 1.00` radial.
Two things are worth putting beside that number. The geometric chord of a circle flattened by `δ` is
`√(2 r₀ δ − δ²)`, which is about `√2` longer. And Pacejka's own form in §9.2.2 is a fit with a second term in
`δ / r₀` beside the square root, which is dropped here.

It matters because `a` is the brush's moment arm: the aligning moment is linear in it
(`brush/law.rs:84–86`, `m_adh = C_α σ_y (a/3)(1 − ψ)²(4ψ − 1)`), so the self-aligning torque and the pneumatic
trail carry whatever error `a` has, where the forces do not. Whoever has Pacejka to hand should check `q_a1` and
the dropped term against his published trail for a car tyre; if the fit wants a smaller `q_a1`, the forces stay as
they are and only the torque moves. Until then the number is a design choice, not a measurement, and belongs on
row R9's list.

## 3. Note — the standing-wave factor and its onset are uncited, and they multiply by up to 13

`load/rolling.rs:14,70` and `tyres.md` §2.5: past `v_crit = 1.20 v_rated √(p / p₀)` the rolling resistance is
multiplied by `1 + 12 ((|v| − v_crit) / v_crit)²`. The physics behind the onset is cited (the belt's wave speed
`√(T/ρ)`), but the `1.20 v_rated` approximation to it and the factor 12 are given with no source. At twice the
critical speed the factor is 13, and the heat it makes runs the carcass up to the delamination temperature, so
these two numbers decide whether a tyre survives a sustained overspeed.

They are exactly what gate row R9 asks for: a constant without a source, on one list, with what it moves. Nothing
here says they are wrong; they should be written down as choices and, if anyone finds a measured figure for the
rise past `v_crit`, checked against it.

## What was checked and found right

- **The brush's closed form** (`brush/law.rs:69–100`) against Pacejka 2012 §3.2 and Svendenius 2007 §3.3. The
  normalised slip is `ψ = C σ / (3 μ F_z)` per axis, adhesion `C σ (1 − ψ)²`, sliding
  `(μ_s/μ_0) F_z (3ψ² − 2ψ³) μ û`, and both are cut off at `ψ = 1`. Two limits were worked through by hand and
  come out exactly as the sources give them:
  - isotropic force: `C σ = 3 μ F_z ψ`, so adhesion is `μ F_z (3ψ − 6ψ² + 3ψ³)` and with the sliding part the
    total is `μ F_z (3ψ − 3ψ² + ψ³)`, Pacejka eq. 3.11;
  - isotropic moment: `m_adh + m_sl = μ F_z a (1 − ψ)² (ψ² − ψ) = −μ F_z a ψ (1 − ψ)³`, Pacejka eq. 3.39.
  The sliding friction ratio multiplies the sliding force and the sliding part of the moment and not the adhesion,
  which is right, and the moment is zero in full sliding, which is also right.
- **The breakaway point** (`brush/law.rs:102–107`): `x_t = a (2ψ − 1)`, `−a` in full adhesion and `+a` in full
  sliding, so the adhering length is `2a(1 − ψ)`, as the parabolic pressure gives.
- **The parabolic pressure** (`brush/law.rs:109–`): `q_z = 3 F_z / (4a) (1 − x²/a²)`, whose integral over the
  patch is `F_z` exactly.
- **The rolling radius** (`patch/geometry.rs:31–38`): a third of the deflection for a radial tyre, a half for a
  bias-ply, floored at the rim, as Pacejka §2.2.
- **Rolling resistance** (`load/rolling.rs`) against SAE J2452, Grover 1998 and Wong §1.2: the coefficient goes as
  `(p/p₀)^α_p (F_z/F_z0)^(β_F − 1)`, so the force goes as `F_z^0.92`, as the module says. Gillespie's speed term
  is converted right: `1/(160 mph) = 1/(160 × 0.44704) = 0.013979 s/m`, which is what `GILLESPIE_SPEED` holds. The
  temperature factor `exp(−ln(1.30)/50 × (T_c − 50 °C))` is 1.30 at 0 °C, the 30 % the design asks for, in the
  middle of its own 25 to 35 % band.

## What this review did not cover

`relax/` (the carcass's series row), `gas/` (the cavity, bursting and run-flats), `envelope/`, `castor/`,
`thermal/` and `wet/` were read only far enough to see what they cite, and the crate's tests were not run. The
next reviewer should start with `relax/`, since it is the part the solver leans on every step.
