# CLAUDE.md

## What this is

ABC-DS (Schonger, Kussaba, Chen, Figueredo, Swikir, Billard, Haddadin, "Learning Barrier-Certified Polynomial
Dynamical Systems for Obstacle Avoidance with Robots", ICRA 2024): learns a polynomial dynamical system
`f` from demonstrations (least-squares fit of velocities) together with a polynomial Lyapunov function `V`
(global asymptotic stability) and a polynomial barrier certificate `B` (initial set inside `{B <= 0}`, obstacle /
unsafe set inside `{B > 0}`, `B` cannot increase across its zero level). All conditions are imposed as SOS
constraints; with `V` and `B` free the problem is a BMI. MATLAB code, 2-D only.

## Layout

- `main2.m` - entry point: list of experiments (default robot `two_obstacle`; commented: `box`, LASA shapes with
  circles/ellipses/U-shape obstacles). Each experiment = `fvbsettings(...)` options + optional `pre` stages.
- `run_experiment.m` - loads data (LASA via `datasets/load_LASA_dataset_shape_DS.m` and the
  `datasets/lasahandwritingdataset` submodule (Bitbucket), or robot CSV recordings via
  `recorded_trajectories_to_refdata.m` / `process_recorded_trajectory.m`), builds initial/unsafe sets, runs the
  `pre` stages and the main `fvb` call, writes `output/<timestamp>_{log.txt,result.json,options.json,*.png}`.
- `fvb.m` - the core optimisation (YALMIP `polynomial`, `sos`, `solvesos`): `restrict_to_convex = 0` fixes
  `V = xi'*xi` (convex SDP, any SDP solver); `= 1` makes `f, V, B` and SOS multipliers free (BMI, PENBMI).
  `constraint_version` 1/2/3 selects the barrier Lie-derivative condition (3 = paper, restricted to `B^2 < eps`).
- `RefData.m` (classdef, data container + scaling), `fvbsettings.m` (+ `fvbsettings_schema.txt`), helpers
  (`sdpvar2fun`, `mvfun2str` (Symbolic Toolbox), `file2poly`, `ellipse`, `generateRefData` (ode45 roll-outs)).
- `generate_*.m` - paper figures / video plots / PFV files for the Franka controller.
- `datasets/robot_recordings/{two_obstacle,box}/` - Franka Panda demonstrations (CSV, 1 kHz) +
  `unsafe_set_poly.json` (polynomial obstacle description) + closed-loop recordings.
- `output/` - the authors' results (e.g. `2023-09-28_025714_*` = two_obstacle, PENBMI, 2299 s, mse 0.00584).

## Build / run (upstream)

MATLAB R2023a + Control/Robust Control/Optimization/Signal/Symbolic/Statistics toolboxes, YALMIP, PENBMI
(commercial), MOSEK, Gurobi; then run `main2.m`.

## Docker (replication, GNU Octave, free solvers only)

- `Dockerfile` (`ubuntu:24.04`): Octave 8.4 + `octave-signal`, pinned YALMIP, SeDuMi (MEX built for Octave, needs
  `libopenblas-dev` for `f77blas.h`) and PENLAB (GPLv3 BMI solver from the PENBMI authors, `kocvara/penlab`,
  MEX rebuilt with `mkoctfile --mex`). Third-party patches applied with `sed` in the Dockerfile: YALMIP
  `extras/sdisplay.m` skips an sdpvar held in `ans` (breaks `struct(ans)` under Octave); YALMIP
  `@sdpvar/recovermonoms.m` takes the first of duplicate monomial-table matches; PENLAB `@penlab/penlab.m`
  initialises `allopts` in the constructor (Octave recurses on the property default `penlab.defopts(1)`).
  Runs as non-root user `abcds`; `OPENBLAS_NUM_THREADS=3`.
- `docker/abcds_demo.m` (default CMD; `ABCDS_MODE=check` (default) or `solve`): ports the robot data loading of `run_experiment.m` (Octave has no
  `readtable`/`lowpass`/`datetime`; `lowpass(vels,100,1e3)` -> zero-phase 6th-order Butterworth), then calls the
  upstream `fvb.m` twice exactly as `main2.m` does (pre-stage `restrict_to_convex=0, deg_f=1` with SeDuMi; main
  stage with `options.sdpoptions.solver = 'penlab'` overriding the hard-coded `penbmi`), and checks the result:
  `B > 0` on the unsafe set and `B <= 0` on the initial set (grid), `V > 0`, `Vdot < 0` (grid), ode45 roll-outs
  from the 14 demonstration starts + initial-set centre converge and never enter the obstacle.
  In `solve` mode it calls `fvb.m` as below; the default `check` mode skips the solve and runs the checks on
  the authors' PENBMI result in `output/2023-09-28_025714_result.json` (seconds).
  Prints `[demo] RESULT: PASS|FAIL`, writes `abcds_report.json` to `$ABCDS_OUTPUT` (default: temp dir).
  `ABCDS_MAX_OUTER` / `ABCDS_MAX_INNER` cap PENLAB outer/inner iterations (main2.m: 100 / 250);
  `ABCDS_SCENARIO=box` selects the other robot scene (y-z plane, `epsilon=1e-4`, no pre-stage, as in main2.m).
- Speed: PENLAB in Octave needs ~14 min per outer iteration on 1 core (dense Cholesky + Hessian assembly)
  vs ~23 s for PENBMI in the authors' log, so the paper's 100 outer iterations are not practical here.
- `docker/octave_shims/` - Octave stand-ins for MATLAB built-ins used by `fvb.m`/YALMIP: `append`, `replace`
  (char), `ismembc`, and `mvfun2str` (Symbolic Toolbox in upstream; the shim prints the function handle text).
  The demo `cd`s into its output directory so the shims shadow the upstream `mvfun2str.m`.

```bash
docker build --progress=plain -t osrr/martinschonger__abc-ds:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void --name osrr_abcds osrr/martinschonger__abc-ds:demo
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ABCDS_MODE=solve -e ABCDS_MAX_OUTER=10 \
  osrr/martinschonger__abc-ds:demo
```
