# Tumbling Target Estimator

## Abstract

Before a robotic spacecraft can capture a dead, tumbling satellite, it needs to know how the target is spinning and how its mass is spread out. This project estimates both from camera images alone: the spin and the inertia ratios, with 3σ uncertainty bounds, plus a flag for motions that can't reveal the inertia. It's a classical baseline, built and validated step by step in Python and tested on ESA's defunct Envisat satellite. The simulator conserves angular momentum to about 1 part in 10¹⁰ across four motion cases, and the estimator is in progress.

## Overview

- **Simulator:** torque-free Euler equations, quaternion kinematics and fourth-order Runge–Kutta
- **Target:** Envisat, from published principal moments of inertia and its measured spin rate
- **Scenarios:** general tumble, major-axis spin, intermediate-axis flip and axisymmetric body
- **Estimator (in progress):** least squares over the starting spin, orientation and inertia ratios, with 3σ bounds and an identifiability test

## Validation

Across all four scenarios, angular momentum is conserved to about 1 part in 10¹⁰ or better over 10 turns (≈ 22 min), and each scenario shows its expected behaviour; for example, the intermediate-axis case flips at ≈ 392 s and ≈ 1119 s.

## Envisat data

- N. Ortiz Gómez and S. J. I. Walker (2015), "Earth's gravity gradient and eddy currents effects on the rotational dynamics of space debris objects: Envisat case study," *Advances in Space Research*: principal moments of inertia (Eq. 43) and measured spin rate of 2.67 °/s on 25 Sep 2013 (from Kucharski et al., 2014)
- M. Corso (2016), "Modelling, Dynamic Analysis and Robotic Control Strategies for the Deorbiting Operations of the ESA Satellite Envisat," Master's thesis, DLR: axis directions (Table 2.1)

## References

- H. Schaub and J. L. Junkins, *Analytical Mechanics of Space Systems*: rigid-body kinematics and Eulerian mechanics
- S. C. Chapra and R. P. Canale, *Numerical Methods for Engineers*, Ch. 25
