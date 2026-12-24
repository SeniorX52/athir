# Propeller data (13 Nov 2026)

The model's propeller numbers come from **APC Propellers' 10x4.5MR** (10 in diameter, 4.5 in pitch, 2 blades,
multirotor). It stands in for the drone's generic "1045" props, whose brand hasn't been checked yet: read the
markings on the hub.

- APC's own performance file `PER3_10x45MR.dat` (not kept here; download it from
  https://www.apcprop.com/files/PER3_10x45MR.dat). It is a simulation (APC, v2022-0915) with one table per rpm and
  forward speed in mph. Static (hover) rows are the V = 0 lines.
- `APC_10x45MR_static.csv`: those static rows, 1000–22000 rpm, with thrust, torque and power in SI units, and
  kT = T/ω², kQ = Q/ω².
- APC's blade geometry file `10x45MR-PERF.PE0` (v2025-1001, not kept here). It comes from the
  archive `PE0-FILES_WEB-202602.zipx` on https://www.apcprop.com/technical-information/file-downloads/ (a plain
  zip file).
- `APC_10x45MR_blade_geometry.csv`: its station table in SI: radius, r/R, chord, quoted pitch, twist and
  thickness ratio at 51 stations.

From the geometry file:

| Item | Value |
|---|---|
| Radius / hub radius | 0.127 m / 8.1 mm (hub transition to 20 mm) |
| Blades | 2 |
| Mass | 14.3 g |
| Moment of inertia about the shaft | 4.4e-5 kg m² (prop only; the A2212 bell adds about 0.4e-5, an estimate) |
| Chord at 0.75 R | about 19 mm, twist about 10.8° |
| Solidity | about 0.097 (projected area 7.62 in² over the disc) |
| Airfoils | Eppler E63 inboard, blending to APC12 (= NACA 4412) from r = 2.85 in to 4.65 in |
| Lowest blade bending frequency | about 9,460 rpm |

The model uses kT = 1.39e-5 N/(rad/s)² and kQ = 2.0e-7 N·m/(rad/s)² (4000–8000 rpm, where the drone flies). On 3S the
A2212 1000KV reaches about 7,200 rpm at its 13 A limit (8 N), and hovers at about 4,930 rpm (3.7 N per motor), so
the rows above about 8000 rpm are out of reach.
