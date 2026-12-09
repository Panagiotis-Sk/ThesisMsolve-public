# Bayesian Load Identification on a C-channel Beam with Shell Finite Elements

Identifying **unknown loads (magnitudes and positions)** on a thin-walled steel C-channel beam
from a few **strain-gauge measurements**, by combining a **shell finite element model** with
**Bayesian inference (MCMC)**.

Code for my MSc thesis in Computational Mechanics at the National Technical University of Athens (NTUA),
built on the open-source FE framework [MSolve](https://github.com/mgroupntua).

**Tech:** C# · .NET 6 · xUnit · Finite Element Method (8-node shell elements) · Bayesian inference ·
Markov Chain Monte Carlo (Metropolis–Hastings) · ANSYS · ParaView

![C-channel beam FE model](docs/beam_model.png)
*Shell finite element model of the C-channel beam: (a) the two point loads P_L, P_R at positions X_L, X_R;
(b), (c) boundary conditions at the two supports.*

## The problem

Strain sensors are widely used for structural health monitoring, but turning strain readings
back into the loads that caused them is an **inverse problem**. When the load **positions** are also
unknown, strains depend nonlinearly on the unknowns, so simple calibration-matrix methods no longer apply.

This project treats the four unknowns — two load magnitudes **P_L, P_R** and their positions **X_L, X_R** —
as random variables and estimates their **posterior distribution** from measured strains.
Each likelihood evaluation runs the finite element model, and the posterior is sampled with
Metropolis–Hastings. The result is not just a point estimate but a quantified uncertainty
for each load parameter, including correlations between them.

Experimental strain data: Silionis & Anyfantis (2023), *Probabilistic Engineering Mechanics*.

![Beam geometry, sensors and uncertain loads](docs/beam_geometry.png)
*Geometry of the simply supported C-channel beam (dimensions in mm): (a) positions of the two triaxial strain rosettes
and the loading zones LZ1, LZ2; (b) the two point loads, whose magnitudes and positions have uniform priors;
(c) cross-section.*

## My contributions

**Finite element model of the C-channel beam**
- Built the healthy and damaged C-channel beam models with 8-node shell elements, using meshes exported from ANSYS
  (fine, medium and coarse meshes for the convergence study)
- Compared alternative load applications and boundary conditions (MPC variants, loads distributed along the flange)
  to find the model that reproduces the measured strains best; corrected the section centroid and material properties
  against the reference experiment
- Computed the strains at the rosette locations on the outer flange surface, by extrapolating from the Gauss points
  and averaging over the surrounding elements
- Extended the nonlinear Shell8 element to output small (infinitesimal) strains, (F + Fᵀ)/2 − I,
  for post-processing, without changing the weak form
- Added an early-stop option to the load-control nonlinear analyzer

**Bayesian load identification**
- Implemented the parametric FE model of the inverse problem: given (P_L, P_R, X_L, X_R),
  it builds and solves the model and returns the rosette strains
- Set up the Bayesian problem: uniform prior, Gaussian prediction-error model based on the measured
  model error, Gaussian random-walk proposal
- Fixed the Metropolis–Hastings sampler (handling of rejected steps, burn-in, acceptance rate)
  and the uniform prior (zero density outside its bounds)
- Exported the MCMC chain to CSV, together with a run-info file (samples, acceptance rate, settings, run time)

## Results

The inference was run for one experimental load case under four settings: two prediction-error models
(homogeneous and heterogeneous white Gaussian noise) combined with two proposal step sizes (large and small).

All four settings point to the same conclusion: with the available measurements, only the left load magnitude
P_L is clearly informed by the data. Its posterior concentrates around the applied value, while the posteriors
of P_R, X_L and X_R remain close to the uniform prior. The strain rosettes lie on one side of both loads,
so different combinations of load magnitudes and positions produce very similar strains.
The Bayesian approach makes this identifiability limitation visible, which a deterministic point estimate
would hide, and points to sensor placement as the key factor for improving load identification.

![Posterior marginals](docs/posterior_marginals.png)
*Posterior marginals of the four load parameters for one experimental load case
(heterogeneous noise model, large proposal step; the other settings give similar results).
Dashed line: uniform prior; vertical line: applied load.*

## Repository structure

- `tests/MGroup.FEM.Structural.Tests/`
  - `ExampleModels/` – C-channel beam models (e.g. `Shell8CChannelBeamHealthyTwoLoadsExample`, `Shell8CChannelBeamDamagedExample`)
  - `Integration/` – tests that run the FE models
  - `MeshData/` – mesh files exported from ANSYS
- `tests/MGroup.Stochastic.Tests/` – Bayesian updating of the C-channel beam (sampler, FE model wrapper, chain output)
- `src/` – MSolve source code
- `MSolve.Tests.sln` – Visual Studio solution

## How to run

Requirements: Visual Studio 2022, .NET 6.0.

1. Clone the repository and open `MSolve.Tests.sln`.
2. Build the solution.
3. In Test Explorer, run:
   - `Shell8CChannelBeamHealthyRosetteStrainsSuiteSparseTest` – FE analysis of the healthy beam; strains at the rosette locations.
   - `BayesianUpdateCChannelBeamTests` – Bayesian identification of P_L, P_R, X_L, X_R.

The Bayesian test writes the MCMC chain to a CSV file in a `Results` folder, together with a `.txt` file
containing the run settings. The number of samples is set in the test (`GenerateSamples`).

## Thesis

**Structural Load Identification on a C-channel Beam via MCMC Bayesian Updating**
Panagiotis <Surname>, MSc thesis, NTUA, 2026. Supervisor: Prof. Vissarion Papadopoulos.
Link to the thesis: will be added once available.

## Acknowledgements

Built on MSolve, developed by the MGroup computational mechanics lab at NTUA.
Thanks to the members of the lab for their guidance and contributions to the code.
