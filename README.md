# Finite Element Modelling of Hybrid Laser-Friction Stir Processing of Al 7075-T6 with a Rotating Square Pin Tool

<p align="center">
  <img src="https://img.shields.io/badge/FreeFEM++-Simulation-blue?style=for-the-badge&logo=gnu&logoColor=white"/>
  <img src="https://img.shields.io/badge/Al%207075--T6-Aerospace%20Grade-orange?style=for-the-badge"/>
  <img src="https://img.shields.io/badge/FSP-Laser%20Assisted-red?style=for-the-badge"/>
  <img src="https://img.shields.io/badge/Square%20Pin-Rotating%20Tool-purple?style=for-the-badge"/>
  <img src="https://img.shields.io/badge/ParaView-VTK%20Export-green?style=for-the-badge"/>
  <img src="https://img.shields.io/badge/License-CC%20BY--NC%204.0-lightgrey?style=for-the-badge"/>
</p>

<p align="center">
  A 2D finite element simulation of <b>hybrid laser-assisted Friction Stir Processing (FSP)</b>
  of aerospace-grade Aluminium 7075-T6 using FreeFEM++. Models a rotating square pin tool
  traversing a plate with a leading Gaussian laser pre-heat source. Thermal fields are solved
  adaptively at each frame with angle-dependent frictional boundary conditions and exported as
  a <i>dynamic PVD animation</i> for ParaView visualisation.
</p>

<img width="1008" height="772" alt="fsp laser aa 7075 temp no mesh" src="https://github.com/user-attachments/assets/001a2802-d9a5-422f-820f-a53b704166ee" />

---

## Physics

The simulation solves a steady-state thermal field at each position of the advancing pin,
capturing the combined effect of frictional heating at the tool–workpiece interface and
laser pre-heating ahead of the pin. Key features include:

- Steady-state thermal conduction PDE with Gaussian laser volumetric source
- Rotating square pin modelled as a moving Dirichlet hole with angle-dependent temperature BC
- Frictional asymmetry: leading edge of rotation is hotter (Coulomb-model-inspired)
- Adaptive mesh refinement at square pin corners (high gradient zones)
- Real SI units throughout: metres, Watts, Kelvin
- Heat index field: normalised proximity to solidus — flags melting risk
- Per-frame solidus warning printed to console

---

## Geometry

```
  Plate top view (x = travel direction, y = width):

  y=Ly=0.080m  +------------------------------------------+
               |                                          |
               |   Al 7075-T6 plate  200 mm x 80 mm      |
               |                                          |
               |   [laser]--->[square pin] -->            |
               |   pre-heat      rotating tool            |
               |                                          |
  y=0          +------------------------------------------+
               x=0                                   x=0.200m
           (start)                                   (end)

  Plate : 200 mm x 80 mm
  Pin   : 8 mm x 8 mm square  (half-side R = 4 mm)
  Margin: 15 mm from each end
  Laser leads pin by loffset = 12 mm
```

- Boundary label 1 = bottom edge  (y=0,    Dirichlet: T = Tamb)
- Boundary label 2 = right edge   (x=Lx,   Dirichlet: T = Tamb)
- Boundary label 3 = top edge     (y=Ly,   Dirichlet: T = Tamb)
- Boundary label 4 = left edge    (x=0,    Dirichlet: T = Tamb)
- Boundary label 5 = pin surface  (all 4 sides, angle-dependent Dirichlet)

---

## Process Parameters

| Parameter | Symbol | Value | Unit |
|-----------|--------|-------|------|
| Travel speed | v | 100 | mm/min |
| Rotation speed | omega | 1000 | rpm |
| Pin half-side | R | 4 | mm |
| Laser lead distance | loffset | 12 | mm |
| Laser beam sigma | sig | 3 | mm |
| Laser peak power density | Q0 | 4.5e9 | W/m^3 |
| Rotational asymmetry factor | alphaRot | 0.35 | — |
| Animation frames | Nsteps | 60 | — |
| Rotations over traverse | Nrot | 3 | — |

---

## Material Parameters — Al 7075-T6 (Aerospace Grade)

| Parameter | Symbol | Value | Unit |
|-----------|--------|-------|------|
| Thermal conductivity | kc | 130 | W/(m·K) |
| Density | rho | 2810 | kg/m^3 |
| Specific heat | cp | 960 | J/(kg·K) |
| Thermal expansion | alphaT | 23.6e-6 | 1/K |
| Solidus temperature | Tsol | 750 (477) | K (C) |
| Liquidus temperature | Tliq | 908 (635) | K (C) |
| Pin surface temperature | Tpeak | 723 (450) | K (C) |
| Ambient temperature | Tamb | 298 (25) | K (C) |

FSP target zone: Tpeak = 723 K = 96% of solidus. Material is plasticised
but not melted. HeatIndex = 1.0 at solidus — the code warns if exceeded.

---

## Governing Equations

### Steady-State Thermal PDE

```
-div( kc * grad(T) ) = Qlaser(x,y)    in Omega \ Pin

Qlaser = Q0 * exp( -((x-xl)^2 + (y-yl)^2) / (2*sig^2) )

xl = xc + loffset   (laser centre, clamped inside plate)
yl = yc
```

### Boundary Conditions

```
T = Tamb                                         on labels 1,2,3,4  (plate edges)

T = Tamb + (Tpeak-Tamb)*(1 + alphaRot*cos(theta - phi))
                                                 on label 5  (pin surface)

where:
  theta = atan2(y - yc, x - xc)   [local angle at pin boundary DOF]
  phi   = step * omegaRad * dt    [current rotation angle, rad]
```

### Square Pin Corner Rotation

```
Local corners: c0=(-R,-R), c1=(+R,-R), c2=(+R,+R), c3=(-R,+R)

Rotated by phi:
  xi_rot = xc + xi*cos(phi) - yi*sin(phi)
  yi_rot = yc + xi*sin(phi) + yi*cos(phi)

Four linear border segments: SideA, SideB, SideC, SideD
Traversed clockwise (negative Nside) to define a hole in buildmesh.
```

### Heat Index

```
HeatIndex = (T - Tamb) / (Tsol - Tamb)

  0.0  ->  ambient (298 K, 25 C)
  1.0  ->  solidus (750 K, 477 C)  -- danger threshold
  >1.0 ->  above solidus           -- melting (flagged in console)
```

---

## Numerical Method

| Aspect | Choice |
|--------|--------|
| Spatial discretisation | Finite Element Method (FEM) |
| Element type | P1 (linear nodal) |
| Linear solver | UMFPACK (direct sparse) |
| Adaptive refinement | adaptmesh, err=0.006, nbvx=80000 |
| Mesh per step | Fully rebuilt at each frame (pin moves + rotates) |
| Adaptivity iterations | 3 per frame (Nadapt=3) |
| Pin resolution | 20 nodes per side (Nside=20) |
| hmax | Lx/20 = 10 mm |
| hmin | R/25  = 0.16 mm |

---

## Output Fields

Each `.vtu` frame contains the following fields:

| Field | Description | Units |
|-------|-------------|-------|
| `Temperature_K` | Absolute temperature | K |
| `GradT_Kpm` | Thermal gradient magnitude | K/m |
| `MeshSize` | Local element size (adaptive quality check) | m |
| `PinDist` | Radial distance from pin centre minus R | m |
| `LaserFlux_Wpm3` | Gaussian laser power density at element | W/m^3 |
| `RotAsym` | Rotational asymmetry factor field | — |
| `HeatIndex` | Normalised proximity to solidus | — |

---

## Repository Structure

```
fsp_Al7075/
|
|-- fsp_Al7075_square_rotating.edp    # Main FreeFEM++ simulation script
|-- README.md                         # This file
|
|-- D:\freefem++\fsp_Al7075\          # Output directory (auto-created)
    |-- fsp7075.pvd                   # Master animation (open in ParaView)
    |-- frame000.vtu                  # Frame 0  (pin at start)
    |-- frame001.vtu                  # Frame 1
    |-- ...
    |-- frame059.vtu                  # Frame 59 (pin at end)
```

---

## How to Run

### Requirements

- FreeFEM++ v4.10 or later: https://freefem.org
- ParaView v5.x or later: https://www.paraview.org
- Output directory `D:\freefem++\` must exist before running

### Step 1 — Run the simulation

```bash
FreeFem++ fsp_Al7075_square_rotating.edp
```

The script will:
1. Print all material and process parameters to console
2. Build the initial mesh with circumscribed-circle pin approximation
3. For each of 60 frames: rotate square corners, rebuild mesh, run 3 adaptive solves
4. Save one VTU per frame and append to the master PVD file
5. Print per-frame progress including Tmax and solidus warning if exceeded

Console output example:
```
=========================================
 FSP + Laser  -  Al 7075-T6  Aerospace
-----------------------------------------
 Plate        : 200.0 x 80.0 mm
 Pin half-side: 4.0 mm  (square)
 Travel speed : 100.0 mm/min
 Rotation     : 1000.0 rpm
 Tpeak (pin)  : 723.0 K  (450.0 C)
 Tsol  (Al)   : 750.0 K  (477.0 C)
=========================================
Step 1/60  xc=15.00mm  xl=27.00mm  phi=0.0deg  Tmax=431.2C  nv=4821
Step 2/60  xc=17.97mm  xl=29.97mm  phi=18.6deg Tmax=438.7C  nv=5103
...
Step 60/60 xc=185.0mm  xl=185.0mm  phi=1080deg Tmax=443.1C  nv=4966
```

### Step 2 — Open in ParaView

1. `File > Open` > navigate to `D:\freefem++\fsp_Al7075\`
2. Change Files of type to `All Files (*.*)`
3. Select `fsp7075.pvd` > OK
4. Choose PVD Reader when prompted > OK
5. Click `Apply`
6. Set colour field to `Temperature_K`
7. Click `Rescale to Data Range Over All Timesteps`

### Step 3 — Visualise the FSP thermal field

**Option A — Temperature field with solidus contour**
```
Color by Temperature_K
Filters > Contour > Value = 750  (solidus isoline)
Press Play
-> Watch laser pre-heat zone and pin hot zone travel across plate
-> Red zone near pin must stay below 750 K (solidus)
```

**Option B — Heat index (melting risk map)**
```
Color by HeatIndex
Blue (0.0) = ambient,  Yellow (0.8) = hot,  Red (1.0+) = melting risk
-> Immediately shows whether process window is safe
```

**Option C — Rotating hot spot**
```
Color by RotAsym
-> Watch asymmetric frictional heating rotate with the square pin
-> Leading edge (in rotation direction) always brighter
```

**Option D — Thermal gradient at corners**
```
Color by GradT_Kpm
-> Square pin corners produce sharp gradient spikes each step
-> Higher than circular pin at same R — stress concentration effect
```

**Option E — Adaptive mesh quality**
```
Color by MeshSize
-> Confirm refinement tracks pin corners and laser beam simultaneously
-> Small elements (blue) = fine mesh where gradients are steepest
```

Press `Play` to watch the full traverse animation.

---

## What to Look for in Results

### Temperature Field
The thermal plume is asymmetric: the laser pre-heat creates a warm zone
12 mm ahead of the pin, and the pin itself maintains the FSP plasticisation
zone at ~450 C. The trailing wake cools gradually toward ambient.

### Square vs Circular Pin Effect
The square pin corners generate higher thermal gradients than a circular
pin of equivalent area. The four corners rotate continuously, sweeping
the high-gradient zones around the pin perimeter every 90 degrees of rotation.

### Rotational Asymmetry
The angle-dependent BC means the leading half of the pin (in the rotation
direction) is hotter by up to 35%. This creates a slight thermal asymmetry
in the wake that would affect grain refinement in a real FSP pass.

### HeatIndex Safety Check
All elements should remain below HeatIndex = 1.0. If the console prints
"ABOVE SOLIDUS", reduce Q0 or loffset, or increase travel speed.

---

## Common Errors and Fixes

| Error | Cause | Fix |
|-------|-------|-----|
| `syntax error before token _` | Underscore in identifier | Use camelCase: `thetae` not `theta_e` |
| `buildmesh error: wrong orientation` | Square sides traversed CCW | Use negative Nside: `SideA(-Nside)` |
| All frames identical temperature | `phi` not used in corner rotation | Check `cphi = cos(phi)` is inside loop |
| Tmax > Tsol every frame | Q0 too high or Tpeak too high | Reduce Q0 from 4.5e9 or reduce Tpeak |
| Mesh too coarse at corners | hmin too large | Set `hmin = R/25` in adaptmesh |
| Non-ASCII compile error | UTF-8 symbol in script | Use only 7-bit ASCII characters |

---

## Extending the Model

| Extension | What to change |
|-----------|----------------|
| Different alloy | Update kc, rho, cp, Tsol, Tliq, Tpeak accordingly |
| Circular pin | Replace 4 SideA-D borders with single `border Pin(t=0,2*pi)` |
| Triangular pin | Define 3 border segments; adjust corner rotation to 3 corners |
| Transient model | Add `rho*cp*dt(T)` term; use time-stepping loop |
| Convective cooling | Replace plate edge `on(1,2,3,4)` with Robin BC: `kc*dn(T) + hconv*(T-Tamb)` |
| Different travel speed | Change `vtravel`; `dt` and `dphi` update automatically |
| Higher laser power | Increase Q0; monitor HeatIndex to stay below 1.0 |
| Steel workpiece | kc=50, rho=7850, cp=480, Tsol=1673, Tpeak=1200 |
| NiTi (SMA) workpiece | kc=18, rho=6450, cp=490, Tsol=1583, Tpeak=1100 |

---

## Citation

If you use this code in your research, please cite:

```bibtex
@software{mishra_2026_fsplaser,
  author    = {Mishra, A.},
  title     = {Finite Element Modelling of Hybrid Laser-Friction Stir
               Processing of Al 7075-T6 with a Rotating Square Pin Tool},
  year      = {2026},
  publisher = {Zenodo},
  doi       = {10.5281/zenodo.20213028},
  url       = {https://doi.org/10.5281/zenodo.20213028}
}
```

Plain text citation:

> Mishra, A. (2026). *Finite Element Modelling of Hybrid Laser-Friction Stir Processing of Al 7075-T6 with a Rotating Square Pin Tool*. Zenodo. https://doi.org/10.5281/zenodo.20213028

---

## Author

**akshansh11**
GitHub: https://github.com/akshansh11

---

## License

<p>
<a rel="license" href="http://creativecommons.org/licenses/by-nc/4.0/">
<img alt="Creative Commons Licence" style="border-width:0" src="https://i.creativecommons.org/l/by-nc/4.0/88x31.png"/>
</a>
<br/>
This work is licensed under a
<a rel="license" href="http://creativecommons.org/licenses/by-nc/4.0/">Creative Commons Attribution-NonCommercial 4.0 International License</a>.
</p>

You are free to:

- **Share** — copy and redistribute the material in any medium or format
- **Adapt** — remix, transform, and build upon the material

Under the following terms:

- **Attribution** — You must give appropriate credit to akshansh11 and provide a link to this repository
- **NonCommercial** — You may not use the material for commercial purposes

Copyright 2026 akshansh11. All rights reserved for commercial use.
