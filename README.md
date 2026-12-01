# tumbling-target-estimator

Camera-only estimation of a tumbling satellite's spin and inertia ratios, with 3σ bounds and a "not enough information" flag. A classical baseline, built and validated step by step in Python.

## Status
- [x] Torque-free rigid-body simulator: Euler's equations, quaternion kinematics, RK4
- [x] Validation: angular momentum, kinetic energy and orthogonality checks, plus analytic special cases
- [x] Mock target: ESA's Envisat, from published mass properties and its measured spin
- [ ] Scenarios B–D (principal-axis spin, intermediate-axis flip, axisymmetric)
- [ ] Estimator: least squares, 3σ bounds, identifiability test
- [ ] Stereo rendering (Blender) and feature-based front end

## Validation
**Scenario A: general tumble (Envisat)**
- Angular momentum drift: ~1e-7 against |H| ≈ 5000 (about 1 part in 10^10)
- Kinetic energy drift: ~1e-11
- C Cᵀ = I to ~1e-17

## Envisat data
**N. Ortiz Gómez & S. J. I. Walker (2015), "Earth's gravity gradient and eddy currents effects on the rotational dynamics of space debris objects: Envisat case study", Advances in Space Research:**
- Principal moments of inertia (Eq. 43)
- Measured spin rate of 2.67 °/s on 25 Sep 2013 (from Kucharski et al., 2014)

**M. Corso (2016), "Modelling, Dynamic Analysis and Robotic Control Strategies for the Deorbiting Operations of the ESA Satellite Envisat", Master's thesis, DLR:**
- Axis directions (Table 2.1)

## References
- Schaub & Junkins: rigid-body kinematics and Eulerian mechanics chapters
- Chapra & Canale, Numerical Methods for Engineers, Ch. 25
