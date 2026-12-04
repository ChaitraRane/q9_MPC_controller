# Q9 — Nonlinear MPC for a two-link arm

## Run

Python 3.10+ recommended. From this directory:

```sh
python -m pip install -r requirements-headless.txt
python run_q9.py
```

For a desktop PyBullet replay:

```sh
python -m pip install -r requirements.txt
python run_q9.py --gui --speed 0.5
```

`--show` opens the four-panel Matplotlib plot. `--N`, `--duration`, `--rscale`, `--margin` and `--output` allow reproducible variations (the defaults reproduce Q9: N=20, duration=4 s, Rscale=1, margin=0.001 m). The viewer plays back the independently integrated nonlinear trajectory; it does not substitute Bullet contact/rigid-body dynamics for the specified ODE. The GUI is not tested here because PyBullet is unavailable.

## Controller

Exact mass, Coriolis and gravity terms in `model.py`; both links are 0.5 m. State [q1,q2,dq1,dq2], target admissible inverse-kinematic branch. Multiple shooting with 20 control steps of 0.05 s, each integrated using 5 RK4 steps of 0.01 s. Torque is constant during each control step. Cost is sum of state error weighted by diag(100,100,10,10) and gravity-relative torque weighted by identity, plus terminal error weighted by the DARE solution of the gravity-compensated local model. The state and torque weights match Q4. A 1 s horizon is an engineering choice to anticipate braking and folding, not a claim of minimality. For all predicted substep endpoints, impose wall and floor clearance >= 0.001 m; the measured initial state is constrained to physical clearance >= 0. The buffer is a conservative addition to Q5. No hard terminal equality, joint limits or contact forces. IPOPT solves a local nonlinear optimization; only the first torque is applied, and the shifted previous solution initializes the next NLP. The final clip is a numerical guard, not the safety mechanism.

## Plant and verification

Independent SciPy RK45 integration, relative tolerance 1e-10, absolute tolerance 1e-12, maximum step 1 ms. Check all four geometric coordinates every 1 ms, and refine candidate extrema using roots of their time derivatives with Brent's method on dense output. This is numerical intersample verification, not a formal proof of continuous-time safety under uncertainty. Solver times are wall-clock measurements and may exceed 50 ms; simulated control steps do not wait for optimization. Hard real-time feasibility is not established. Final convergence is numerical, not an exact finite-time rest guarantee.

## Outputs

- `results/q9_mpc.png`: required four-panel figure.
- `results/intersample.png`: zoomed wall-clearance diagnostic.
- `results/metrics.json`: weights, clearances, terminal errors and solve timings.
- `results/trajectory.csv`: dense states and Cartesian positions.
- `results/torques.csv`: applied sample-and-hold torques.
- `results/console.txt`: run log.

`model.py`, `mpc.py`, `run_q9.py`, `plotting.py` and `viewer.py` contain the complete implementation; `assets/two_link.urdf` defines the visual robot. The Q4 baseline remains in its separate project.

## Solid-body robot visualization update

The same two 0.5 m links, fixed shoulder and joint axes now have an industrial-style visual URDF with solid blue housings, metallic motor covers, pedestal and a tool flange. The visual geometry is not part of the ideal zero-thickness assignment collision model; visual housings may overlap the wall or one another, especially with the 0.990 mm minimum clearance in Q9. Collision results refer only to the exact mathematical centerline endpoints. No Bullet physics step or contact response is used.

Replay the saved trajectory without solving the controller again: `python replay.py --gui --speed 0.5`. To generate the updated figure and an optional animated front elevation without Bullet: `python replay.py --gif`. The controller code and saved numerical results have not changed. The GUI requires a desktop environment and PyBullet; it was syntax-checked but not executed in the preparation environment.
