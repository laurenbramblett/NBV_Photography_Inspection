---
venue: ICRA
year: 2025
repo: laurenbramblett__NBV_Photography_Inspection
url: https://github.com/laurenbramblett/NBV_Photography_Inspection
commit: a8cbb44
paper: "Take Your Best Shot: Sampling-Based Planning for Autonomous Photography"
languages: MATLAB (plus MATLAB Coder output in C)
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/octave/{run_one.m,evaluate.m,hybrid_astar.cc,stubs/*.m}, docker/patches/gp_fit.patch
base_image: gnuoctave/octave:9.4.0
gpu_required: "no"
data: none (scenario defined in the scripts)
demo: "both authors' scripts, unmodified, under Octave (proposed method and frontier baseline) for 10 seeds, compared with Fig. 10 of the paper"
run_command: "docker build -t osrr/laurenbramblett__nbv_photography_inspection:demo . && mkdir -p out && chmod 777 out && docker run --rm -v $PWD/out:/out osrr/laurenbramblett__nbv_photography_inspection:demo"
result: partial
result_detail: "Fig. 10 reproduced, PASS on the criterion fixed beforehand: proposed method median 2 photos (paper 2), first photo covers 73.1% (paper about 73%), frontier baseline median 25 photos (paper 26); but in 3 of 10 seeds the proposed method needs 5 or 6 photos or never ends; hybrid A* is our own replacement; the four-sided and 3D simulations and the robot experiments are not in the repository"
fixes: "GNU Octave instead of MATLAB; own hybrid A* with Reeds-Shepp curves instead of the Windows MEX file; stand-ins for rng (same rand stream as MATLAB), round with digits, pdist2, optimoptions; empty drawing and video functions; step limit of 1200"
image_size: 4.29 GB (base image 4.29 GB)
build_minutes: 0.5
work_minutes: 90 (plus about 2.5 h of runs)
date: "2026-12-23"
---

## Summary

The repository holds one experiment of the paper, the comparison of Fig. 10: one side of a house (26 target points), an
unknown T-shaped obstacle, the proposed method and a frontier baseline. Both scripts run **unmodified** in GNU Octave.
In 10 seeds the main numbers of the figure come out: 2 photos against about 25, and 73.1% of the target after the
first photo. The result is `partial` because the path planner is our replacement, the other experiments of
the paper are not in the repository, and 3 of the 10 seeds of the proposed method do not behave as in the paper.

| Quantity | Paper | Here (10 seeds) |
| --- | --- | --- |
| Photos, proposed method | 2 (Fig. 10, Sec. V) | median 2; seeds: 2, never ends (4 photos), 5, 6, 2, 2, 2, 2, 2, 2 |
| Coverage after the first photo | about 73% (read from Fig. 10c) | 73.1% in 8 seeds, 65.4% in 2 |
| Photos, frontier method | 26 (25 in arXiv v1) | median 25, range 21 to 27 as stored; 20 to 26 different ones |
| Final coverage, by each method's own rule | 100%, 100% | 100% in 9/10 (proposed), 100% in 10/10 (frontier) |
| "None" of the frontier photos meets the quality criteria | stated, no number | gamma_s x gamma_d: median 0.001, maximum 0.50 (231 photos); proposed: median 0.92 |
| Distance from the PSO view to the best view | 0.85 +- 0.68 m (four-sided scenario) | first photo 0.75 +- 0.23 m; all photos 2.72 +- 4.26 m, median 1.11 m (this scenario) |
| Time per candidate view | 1.79 ms (arXiv v1, MATLAB) | 3.5 to 4.5 ms (Octave, shared host) |

The distances are not a like-for-like comparison: another scenario, and 40 particles in the code against 20 in the paper.

## Repository

- `targetCoverage_NBV_Proposed.m`, `targetCoverage_withFrontiers.m`, `utils/*.m`: the authors' code. Used as it is.
- `codegenPathPlanner_mex.mexw64`, `codegen/`: MATLAB Coder output for Windows. **Not used.** The files carry the
  MathWorks "Academic License" header, and `codegenPathPlanner_initialize.c:41` checks for a Navigation Toolbox licence.
  Building them without MATLAB would have meant replacing that check, so we did not do it.
- No licence file. One branch (`main`). One issue, closed: #1 "Running" (the proposed script "keeps looping", and
  the baseline goes through the obstacle). The authors could not reproduce it.
- arXiv v2 and the ICRA title differ from the README title; it is the same paper.

What is ours: `docker/octave/hybrid_astar.cc`, written from the published algorithms, `utils/codegenPathPlanner.m` and the
public documentation of `plannerHybridAStar`, with its documented default parameters; the stand-ins in
`docker/octave/stubs/`; the evaluation. We had read parts of the generated C code to judge whether it could be built, before finding the
licence check; no code was copied from it.

## Steps

1. Read the paper (arXiv v1 and v2, text and page images). Fig. 10 matches the scripts: house from y = 35 to 60,
   26 points, so one point is 3.85%, the step height of Fig. 10c.
2. Wrote the pass criterion before the first run:
   - P1: the proposed method ends in at least 8 of 10 runs, with a median of 2 photos.
   - P2: the frontier method ends in at least 8 of 10 runs, with a median of 21 to 26 photos.
   - P3: the proposed method takes fewer photos in every seed where both end.
   - P4: median coverage after the first photo 73% +- 15 points.
   - Limit of 1200 steps, the value commented out in the authors' `while` line. PASS needs all four.
3. Wrote the planner and the stand-ins. `rng(100)` gives the same `rand` values as NumPy's MT19937 for seed 100, the
   generator MATLAB uses. `randn` (initial particle velocities only) differs from MATLAB.
4. Two short trial runs (seed 0). In the first, `round(x,0)` in `mapHybridAStarGrid.m` is an error in Octave; the `try/catch`
   around the planner hid it and the robot drove straight to the goal, then stopped moving after the first photo. That
   looks similar to what issue #1 describes. Fixed with a `round` that takes the number of digits. The second stopped at
   70 steps on purpose. Neither is counted.
5. Full run, 20 simulations, 79 min: PASS.
6. Corrected the evaluator afterwards, for reported values only (none is in the criterion): the quality of each photo is now
   computed with the camera direction really used, not towards the target centre; the "seen" check uses the line of
   sight. P1 to P4 did not change. Evaluated the same 20 runs again.
7. Repeated seed 4 with the final image: identical trajectories for both methods.
8. Tried a minimum noise for the seeds that go wrong (see below): it did not solve them.
9. Tested two repairs of the GP fit, with limits written before the runs (see "Repair of the GP fit").

## Result

```
[demo] photo to best 1 m cell: 2.72 +- 4.26 m, median 1.11 (paper 0.85 +- 0.68, other scenario); score / best score median 0.961, minimum -4.886
[demo] the same for the first photo of each run: 0.75 +- 0.23 m
[demo] quality gamma_s*gamma_d: proposed median 0.924 (min 0.222), frontier median 0.001 (max 0.500)
[demo] P1 proposed ended 9/10, median photos 2 (paper 2): 1
[demo] P2 frontier ended 10/10, median photos 25 (paper 26, accepted 21..26): 1
[demo] P3 fewer photos than the frontier method in 9/9 seeds: 1
[demo] P4 coverage after the first photo, median 73% (paper about 73%, accepted 58..88): 1
[demo] RESULT: PASS
```

Findings about the code:

- **Seeds 1, 2 and 3 of the proposed method.** After two photos the coverage is 96.2% (25 of 26 points) and the method goes
  on taking photos. Seed 2 ends with 5 photos, seed 3 with 6; in seed 1 the coverage falls to 73% and the run never ends.
  Two causes were measured:
  - The fitted noise of the Gaussian process is always 0. `nll_stable.m` fits the hyperparameters on `gp.y_train`, which is
    all zeros and never changes; the photo data are in `gp.y_train_data`. With no noise and almost repeated points the
    matrix becomes ill-conditioned (condition number up to 2e9) and the estimated coverage, which should be in [0, 1], reaches -80.
  - The points that stay below the threshold are at y = 50 to 52, where the stem of the T meets the wall; the target point
    (41, 52) is itself an obstacle cell. Rays that end on the stem are stored with the value 0 close to rays that end on the
    target with the value 1, so the stop rule depends on the interpolation of the GP at this place.
- **Test of a minimum noise of 0.1** in `updateGP.m` (10 seeds): seed 1 then ends with 2 photos, but seeds
  2 and 3 stay at 96% until the step limit. It is not a fix.
- **Score.** Eq. (9) sums the *increase* of coverage; `scoreParticleGP.m` uses the total coverage after the photo
  (`infoGain = sum(gp_particle.mu)/size(gp.mu,1)`), without subtracting the previous one.
- `mapHybridAStarGrid.m` calls `rng(100)` at each planning call, which also resets the random numbers of the PSO. The seed
  therefore acts mainly before the first plan.
- `targetCoverage_withFrontiers.m` stores its last photo twice (lines 282 and 290, same position), so its count is one too high.
- The code uses 40 particles (line 101 of the proposed script), the paper says 20 (Sec. IV-D).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/laurenbramblett__NBV_Photography_Inspection.git
cd laurenbramblett__NBV_Photography_Inspection
docker build -t nbv_photography:demo .
mkdir -p out && chmod 777 out
docker run --rm -v "$PWD/out:/out" nbv_photography:demo               # about 80 min, 10 seeds
docker run --rm -e SEEDS=4 -v "$PWD/out:/out" nbv_photography:demo    # about 5 min, one seed
```

The results are in `out/`: one log and one MAT file for each run, and `photos.csv`.

## Limitations / notes

- MATLAB was not used. Our planner gives other paths than the Navigation Toolbox; Octave's `fminunc` is another
  implementation. Do seeds 1 to 3 go wrong in MATLAB too? Not checked. Issue #1 reports a run that keeps looping, but its
  cause is not known.
- Not in the repository, so not tested: the four-sided simulation (Fig. 8), the 3D simulation (Fig. 9), the Gazebo test
  and the robot experiments. The paper has no storage limit experiment.
- Containers ran with two CPU cores on a shared host: times are indicative.
- No GPU, no training.

## Repair of the GP fit

`nll_stable.m` fits on `gp.y_train`, which stays zero, and the two functions read `theta` in different ways. Eq. (8) to (10) of the paper
fit the length and the signal strength and keep the noise constant: this is the reading of `nll_stable.m`, not that of `posterior.m`.
We tested two repairs with the proposed method, the same 10 seeds and the same step limit. The limits were written before the runs:

- R1: at least 9 of 10 runs end.
- R2: seed 1 ends, seed 2 ends with fewer than 5 photos, seed 3 with fewer than 6.
- R3: seeds 0 and 4 to 9 all end, with a median of 2 photos and never more than 3; median first coverage 68 to 78%.

Repair A changes only `nll_stable.m`: photo data, and `theta` read as in `posterior.m` (signal, noise). Repair B uses the photo data in
`nll_stable.m` and makes `posterior.m` read `theta` as (length, signal), with `gp.noise` as constant noise. We chose B from the equations
of the paper, before we saw the results of A for seeds 1 to 9, and as the only alternative to try. No thresholds were changed.

| Seed | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Photos, released code | 2 | 4, never ends | 5 | 6 | 2 | 2 | 2 | 2 | 2 | 2 |
| Photos, repair A | 2 | 2 | 5 | 32, never ends | 2 | 2 | 2 | 2 | 2 | 2 |
| Photos, repair B | 2 | 2 | 3 | 3 | 2 | 2 | 2 | 2 | 2 | 2 |
| First coverage (%), released code and A | 73.1 | 73.1 | 65.4 | 65.4 | 73.1 | 73.1 | 73.1 | 73.1 | 73.1 | 73.1 |
| First coverage (%), repair B | 69.2 | 69.2 | 61.5 | 61.5 | 69.2 | 69.2 | 69.2 | 69.2 | 69.2 | 69.2 |

| | Runs that end | Range of `gp.mu` | Noise | Limits |
| --- | --- | --- | --- | --- |
| Released code | 9/10 | -80 to 8.1 | always 0 | - |
| Repair A | 9/10 | -3346 to 4714 | median 0, maximum 0.24 (fitted) | R2 not met |
| Repair B | 10/10 | -0.001 to 0.65 | 1 (constant, the value in the script) | all met |

Repair A is consistent but does not help: the fitted noise stays near 0 in most fits (each fit starts from the previous value, and 0 is a
stationary point of the likelihood), so the matrix stays ill-conditioned. Repair B is
in `docker/patches/gp_fit.patch`; the image does not apply it. Limits of this test: only these 10 seeds, with our planner. With B the
estimated coverage of a point that was seen is about 0.3 to 0.65 instead of about 1, so the threshold of 0.9 in `scoreParticleGP.m` is never reached
(the 0.15 of the stop rule is), the fitted length is always at its upper bound of 1, and the first coverage is a little further from the paper
(69% against 73%). The comments at the top of `posterior.m` are not updated by the patch.

To try it, in the tree that contains this file, before `docker build`: `git apply docker/patches/gp_fit.patch`.

## Reviewer note (2026-12-23)

- Result `partial` confirmed: the one experiment of the repository agrees with Fig. 10, but with our own path planner, and the other experiments of the paper are not available.
- Photo counts, first coverage and the end of each run were read again from the result files: proposed 2, 4 (never ends), 5, 6, 2, 2, 2, 2, 2, 2; frontier 20 to 26 different photos; first coverage 73.1 % in 8 seeds and 65.4 % in 2. The criterion was written at 02:42, before the first run, and did not change.
- The licence check in `codegenPathPlanner_initialize.c` was confirmed. Not using those files was the right decision.
- **Why the fitted noise is always 0: two errors in the fit.** (1) `nll_stable.m` uses `gp.y_train`, which is set to zeros once and never changed. (2) The two parameters mean different things in the two functions: `nll_stable.m` calls `kernel(X, X, theta(1), theta(2))`, so `theta(1)` is the length and `theta(2)` the signal strength, with `gp.noise` as noise; `posterior.m` uses `theta(1)` as signal strength, `theta(2)` as noise and `gp.noise` as length. With all targets at zero the fit only makes the determinant small, so it drives the signal strength `theta(2)` to 0, and `posterior.m` reads this as zero noise. Whether correcting both helps was tested afterwards: see "Repair of the GP fit".
- In all 10 seeds the photos of the proposed method see 25 of the 26 target points by our line-of-sight check. This check is stricter than the
  authors' ray test: the missing point is the corner at y = 35, which is just outside the exact 45 degree field of view. With the authors'
  rule (a ray that passes within 1 m of the point, not stopped earlier by an obstacle) and dense rays, all 26 points are seen in every seed.
