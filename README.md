# tumbling-target-estimator

Before a robotic spacecraft can capture a dead, tumbling satellite, it needs to know how the target is spinning and how its mass is spread out. This project estimates both from camera images alone: the spin and the inertia ratios, with 3σ uncertainty bounds, plus a flag for motions that can't reveal the inertia. It's a classical baseline, built and validated step by step in Python and tested on ESA's defunct Envisat satellite.

## Status
- [x] Torque-free rigid-body simulator: Euler's equations, quaternion kinematics, RK4
- [x] Validation: angular momentum, kinetic energy and orthogonality checks, plus analytic special cases
- [x] Mock target: ESA's Envisat, from published mass properties and its measured spin
- [x] Scenarios A–D (principal-axis spin, intermediate-axis flip, axisymmetric)
- [ ] Estimator: least squares, 3σ bounds, identifiability test
- [ ] Stereo rendering (Blender) and feature-based front end

## Validation
All runs: Envisat [I] (scenario D uses I22 = I33 = 126990.73 kg·m²), |ω| = 0.0466 rad/s, RK4 with Δt ≈ 0.21 s, 10 turns (~22 min).

| Scenario | Setup | Angular momentum drift | Behaviour check |
|---|---|---|---|
| A: general tumble | ω on all three axes | ~2e-7 of \|H\| ≈ 4978 (~1 part in 10^10) | — |
| B: major-axis spin | ω = (0, 0, 0.0466) | ~1e-12 | ω stays constant |
| C: middle-axis flip | 0.1% nudge on b1 and b3 | ~1e-7 of \|H\| ≈ 5816 | ω2 flips at ~392 s and ~1119 s |
| D: axisymmetric | I22 = I33 | ~2e-7 of \|H\| ≈ 5012 | ω1 constant; ω2, ω3 circle every ~290 s |

## Envisat data
**N. Ortiz Gómez & S. J. I. Walker (2015), "Earth's gravity gradient and eddy currents effects on the rotational dynamics of space debris objects: Envisat case study", Advances in Space Research:**
- Principal moments of inertia (Eq. 43)
- Measured spin rate of 2.67 °/s on 25 Sep 2013 (from Kucharski et al., 2014)

**M. Corso (2016), "Modelling, Dynamic Analysis and Robotic Control Strategies for the Deorbiting Operations of the ESA Satellite Envisat", Master's thesis, DLR:**
- Axis directions (Table 2.1)

## References
- Schaub & Junkins: rigid-body kinematics and Eulerian mechanics chapters
- Chapra & Canale, Numerical Methods for Engineers, Ch. 25
