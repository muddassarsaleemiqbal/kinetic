# Pitt–Peters Dynamic Inflow: Sign Check on $\mathbf{L}(\chi)$

## 1. Verdict

`air-water-aero.md` §4.3 has a **real sign bug** in $L_{13}$: it adopts the positive-$\mathbf{M}$ / $[C_T, -C_L, -C_M]^T$ convention (positive $L_{22}, L_{33}$) while keeping both off-diagonal entries $+a = +\frac{15\pi}{64}\tan(\chi/2)$ from the original $[C_T, +C_L, +C_M]^T$ convention. That mixed matrix is genuinely singular at $\chi \approx 77.69^\circ$ (regularly crossed in forward flight, e.g. $\mu = 0.20, \lambda = 0.04 \Rightarrow \chi \approx 78.7^\circ$). In the design's convention, the off-diagonal entries **must be antisymmetric**: $L_{13} = -a$ and $L_{31} = +a$.

---

## 2. Why the confusion exists (what the sources actually print)

There are **two algebraically identical** conventions in the literature, related by left-multiplying the ODE by $\mathbf{S} = \operatorname{diag}(+1, -1, -1)$:

| Convention | Forcing vector $\mathbf{F}$ | Apparent mass $\mathbf{M}$ | Diagonal of $\mathbf{L}(\chi)$ | Off-diagonals $(L_{13}, L_{31})$ | $\det_{13}(\mathbf{L})$ |
|---|---|---|---|---|---|
| **Original Pitt–Peters** | $[C_T,\; +C_L,\; +C_M]^T$ | $\operatorname{diag}(+M_{11}, -\frac{16}{45\pi}, -\frac{16}{45\pi})$ | $(+\tfrac{1}{2},\; -\tfrac{4}{1+\cos\chi},\; -\tfrac{4\cos\chi}{1+\cos\chi})$ | **Symmetric:** $(+a,\; +a)$ | $-\bigl(\tfrac{2\cos\chi}{1+\cos\chi} + a^2\bigr) < 0$ (never 0) |
| **Positive-$\mathbf{M}$ (design doc)** | $[C_T,\; -C_L,\; -C_M]^T$ | $\operatorname{diag}(+M_{11}, +\frac{16}{45\pi}, +\frac{16}{45\pi})$ | $(+\tfrac{1}{2},\; +\tfrac{4}{1+\cos\chi},\; +\tfrac{4\cos\chi}{1+\cos\chi})$ | **Antisymmetric:** $(-a,\; +a)$ | $+\bigl(\tfrac{2\cos\chi}{1+\cos\chi} + a^2\bigr) > 0$ (never 0) |

Here $a = \frac{15\pi}{64}\tan(\chi/2)$, with $\lambda(r,\psi) = \lambda_0 + \lambda_{1s}\bar{r}\sin\psi + \lambda_{1c}\bar{r}\cos\psi$ ($\psi = 0$ aft) and $\chi = \arctan(\mu/(\lambda_0 - \lambda_c)) \in [0, \pi/2]$.

Switching from $\mathbf{F}_{\text{orig}}$ to $\mathbf{S}\mathbf{F}_{\text{orig}}$ transforms $\mathbf{M} \mapsto \mathbf{S}\mathbf{M}$ and $\mathbf{L}^{-1} \mapsto \mathbf{S}\mathbf{L}^{-1}$, which means **$\mathbf{L} \mapsto \mathbf{L}\mathbf{S}$ (negate columns 2 and 3, not rows 2 and 3)**. Flipping $L_{22}$ and $L_{33}$ to positive without also negating $L_{13}$ breaks the transformation.

### Source-by-source verification

- **Gaonkar & Peters (1986)**, *"A Review of Dynamic Inflow and Its Effect on Experimental Correlations"*, NASA NTRS `19860005823`, pp. 189–191, Eqs. (2b), (4), (6), (9a)–(9b) — **directly verified from PDF.** Peters reproduces the exact Pitt–Peters (1981) model using disk angle of attack $\alpha = \frac{\pi}{2} - \chi$ ($\sin\alpha = \cos\chi$, $\sqrt{\frac{1-\sin\alpha}{1+\sin\alpha}} = \tan\frac{\chi}{2}$) and forcing $[C_T, C_L, C_M]^T$: Eq. (9a) prints **negative** $L_{22}, L_{33}$ and **both positive (symmetric)** $L_{13} = L_{31} = +\frac{15\pi}{64}\sqrt{\frac{1-\sin\alpha}{1+\sin\alpha}}$; Eq. (9b) prints $\mathbf{M} = \operatorname{diag}(\frac{128}{75\pi}, -\frac{16}{45\pi}, -\frac{16}{45\pi})$. On p. 189, Peters explicitly notes: *"Several different definitions of $[L]$ have been used throughout the years. For example, some have used $\langle C_T, -C_L, -C_M \rangle$ on the right-hand side since this avoids negative apparent mass elements."*
- **Chen (1989/1990)**, *"A Survey of Nonuniform Inflow Models for Rotorcraft Flight Dynamics and Control Applications"*, NASA TM-102219 (published *Vertica* 14(2), 1990), pp. 64-21–64-24, Eqs. (13a)–(13b), (17)–(20) — **directly verified from PDF.** Uses $[C_T, C_l, C_m]^T$, $\mathbf{M} = \operatorname{diag}(\frac{8}{3\pi}, -\frac{16}{45\pi}, -\frac{16}{45\pi})$, and $\mathbf{L}$ in Eq. (13b) with $L_{11} = \frac{1}{2v_T}$, $L_{22} = -\frac{4}{v_m(1+\cos\chi)}$, $L_{33} = -\frac{4\cos\chi}{v_m(1+\cos\chi)}$, $L_{13} = +\frac{15\pi}{64 v_m}\tan\frac{\chi}{2}$, $L_{31} = +\frac{15\pi}{64 v_T}\tan\frac{\chi}{2}$. The convention-invariant time-constant matrix $[\tau] = \mathbf{L}\mathbf{M}$ (Eq. 20) therefore has **opposite-sign** off-diagonals $\tau_{13} = -\frac{1}{12 v_m}\tan\frac{\chi}{2}$ and $\tau_{31} = +\frac{5}{8 v_T}\tan\frac{\chi}{2}$.
- **Pitt & Peters (1981)**, *Vertica* 5(1), pp. 21–34 (Table 1) — **not directly inspected** (paywalled; ERF 1980 repository download timed out). Confirmed via Peters' own reproduction in Gaonkar & Peters (1986) Eq. (9a) that the original Table 1 used $[C_T, C_L, C_M]^T$ with negative $L_{22}, L_{33}$ and symmetric $+a, +a$ off-diagonals. Thus `rotor-derisk.md` is right about the required signs for positive $\mathbf{M}$, though attributing the antisymmetric form directly to Pitt & Peters (1981) Table 1 conflates the two conventions.
- **Peters & HaQuang (1988)**, *JAHS* 33(4), pp. 64–68 — **not directly inspected** (paywalled; NTRS `19890032254` has no PDF). Known from secondary sources to adopt the positive-$\mathbf{M}$ / $[C_T, -C_L, -C_M]^T$ convention (hence antisymmetric $L_{13} = -a, L_{31} = +a$) and generalize $\mathbf{L}$ to arbitrary wind azimuth; exact equation numbers and whether it prints $\mathbf{L}$ or $\mathbf{L}^{-1}$ could not be verified directly.
- **Johnson (2013)**, *Rotorcraft Aeromechanics*, Ch. 11, and **Leishman (2006)**, *Principles of Helicopter Aerodynamics*, §10.4 — **not directly inspected** (textbooks unavailable online).

### How other convention changes flip signs

- **Swapping state order** to $(\lambda_0, \lambda_c, \lambda_s)$ moves the coupling from $(1,3)/(3,1)$ to $(1,2)/(2,1)$ and swaps $L_{22} \leftrightarrow L_{33}$.
- **Flipping $\lambda_{1c}$ sign** (e.g., $\psi = 0$ at the nose instead of the tail, or $\lambda_0 - \lambda_{1c}\bar{r}\cos\psi$) negates both row 3 and column 3 of $\mathbf{L}$ (leaving $L_{33}$ unchanged and flipping **both** $L_{13}$ and $L_{31}$).
- **Negating $\chi$** (reversed flight direction) flips $\tan(\chi/2)$ and thus flips **both** $L_{13}$ and $L_{31}$.

---

## 3. Singularity in practice, and $\mathbf{L}$ vs $\mathbf{L}^{-1}$

- **Symmetric form with negative $L_{22}, L_{33}$:** Never singular ($\det_{13} \in [-1, -0.5422]$ for $\chi \in [0, 90^\circ]$).
- **Buggy symmetric form with positive $L_{22}, L_{33}$ (`air-water-aero.md` §4.3):** Singular when $\frac{2\cos\chi}{1+\cos\chi} = \bigl(\frac{15\pi}{64}\tan\frac{\chi}{2}\bigr)^2$, i.e. at **$\chi = 77.686^\circ$**, and negative-determinant above that angle (unstable / NaN in cruise and edgewise flight).
- **$\mathbf{L}$ vs $\mathbf{L}^{-1}$ in implementations:** The ODE $\mathbf{M}\dot{\boldsymbol{\lambda}} + \mathbf{L}_{nl}^{-1}\boldsymbol{\lambda} = \mathbf{F}$ needs $\mathbf{L}_{nl}^{-1} = \mathbf{V}\mathbf{L}(\chi)^{-1}$ (or one can multiply through by $\mathbf{L}_{nl}$ to get $\mathbf{L}_{nl}\mathbf{M}\dot{\boldsymbol{\lambda}} + \boldsymbol{\lambda} = \mathbf{L}_{nl}\mathbf{F}$, avoiding inversion altogether). Because $\mathbf{L}(\chi)$ is block-diagonal ($2\times 2$ plus $1\times 1$), $\mathbf{L}(\chi)^{-1}$ has a trivial exact closed form with strictly positive denominator $\Delta \in [0.5422, 1.0]$; using closed-form $\mathbf{L}(\chi)^{-1}$ directly is standard and unconditional.

---

## 4. Correct matrices for `air-water-aero.md` §4.3's convention

With $\boldsymbol{\lambda} = [\lambda_0, \lambda_{1s}, \lambda_{1c}]^T$, $\lambda(r,\psi) = \lambda_0 + \lambda_{1s}\bar{r}\sin\psi + \lambda_{1c}\bar{r}\cos\psi$ ($\psi = 0$ aft), $\mathbf{M} = \operatorname{diag}\bigl(\frac{128}{75\pi}, \frac{16}{45\pi}, \frac{16}{45\pi}\bigr)$, $\mathbf{V} = \operatorname{diag}(V_T, V_m, V_m)$, and RHS $\mathbf{F} = [C_T,\; -C_{L,\text{aero}},\; -C_{M,\text{aero}}]^T$ (where $-C_{L,\text{aero}}, -C_{M,\text{aero}}$ are positive for $+\sin\psi, +\cos\psi$ blade flap moments):

$$\mathbf{M}\frac{d\boldsymbol{\lambda}}{d\tau} + \mathbf{V}\,\mathbf{L}(\chi)^{-1}\boldsymbol{\lambda} = \begin{pmatrix} C_T \\ -C_{L,\text{aero}} \\ -C_{M,\text{aero}} \end{pmatrix}$$

Let $X = \tan(\chi/2)$ and $a = \frac{15\pi}{64} X$. Then:

$$\mathbf{L}(\chi) = \begin{pmatrix} \frac{1}{2} & 0 & -a \\[4pt] 0 & \frac{4}{1+\cos\chi} & 0 \\[4pt] +a & 0 & \frac{4\cos\chi}{1+\cos\chi} \end{pmatrix} = \begin{pmatrix} \frac{1}{2} & 0 & -a \\[4pt] 0 & 2(1+X^2) & 0 \\[4pt] +a & 0 & 2(1-X^2) \end{pmatrix}$$

and its exact closed-form inverse (with $\Delta = 1 - \bigl(1 - (\frac{15\pi}{64})^2\bigr) X^2 \in [0.5422, 1.0]$ for $\chi \in [0, \pi/2]$) is:

$$\mathbf{L}(\chi)^{-1} = \begin{pmatrix} \frac{2(1-X^2)}{\Delta} & 0 & +\frac{a}{\Delta} \\[6pt] 0 & \frac{1}{2(1+X^2)} & 0 \\[6pt] -\frac{a}{\Delta} & 0 & \frac{1}{2\Delta} \end{pmatrix}$$

**Note on $\mathbf{V}$ order:** From $\mathbf{L}_{nl} = \mathbf{L}(\chi)\mathbf{V}^{-1}$ (Gaonkar & Peters 1986 Eq. 4; Chen 1989/1990 Eq. 13b), the inverse is **$\mathbf{L}_{nl}^{-1} = \mathbf{V}\mathbf{L}(\chi)^{-1}$**, not $\mathbf{L}(\chi)^{-1}\mathbf{V}$ (as written in `rotor-derisk.md` §1.4 step 4; they differ whenever $V_T \ne V_m$).
