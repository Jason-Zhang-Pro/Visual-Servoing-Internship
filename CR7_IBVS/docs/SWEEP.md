# Live Gazebo PD sweep

Stop other tracking/jog programs and leave the CR7 Gazebo world running and unpaused.
From CR7_IBVS:

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 -m gazebo.sweep
```

The script needs Gazebo transport access. It exits before moving anything if the
world service cannot be discovered. A restricted execution session may report
`error in getifaddrs`; run it in the desktop terminal in that case.

Each trial returns joints to configured HOME and QR_Target to its original pose.
It then tests five 30-s simulation-time plateaus: original target, +2 cm world X,
-2 cm world Y, +1.5 cm world Z, original target. Moving the robot/target is part
of the test; do not publish other commands during the sweep. Each reset has a
wall-time timeout and requires measured HOME convergence.

The search is sequential, not exhaustive across all four gains:
1 baseline; image P=[1,2,3], D=[0,.08,.15] with baseline depth gains;
then depth P=[.2,.4,.6], D=[0,.08,.15] with the provisionally selected image gains;
then three repeats of the selected combined candidate. Other config values stay
fixed. Total: 22 trials, 55 minutes of simulation time plus resets. Wall time
may be longer. `--stage-seconds 45` extends plateau duration. Output folder must
not already exist; use `--output logs/pd_sweep_02` for a second run.

Outputs include per-trial controller.json, tracking.csv, samples.json and
aggregate results.csv, results.json and report.json. original_config.json backs
up the input. Recommended configuration is written separately only if all three
validation repeats pass. default.json is never edited. Interrupted runs retain
completed trial results but are not marked validated. Ctrl+C holds the current
joint targets and stops the bridge; target may remain at the current plateau.

Metrics: time-weighted image RMS, terminal depth error, first 1-s settling
window (RMS<5 px and depth error<1 cm), terminal depth spread, joint-velocity
step RMS, and near-singular time fraction. Score uses normalized terms with
reference scales 5 px, 1 cm depth error, 2 mm depth spread, and .1 rad/s velocity
step; lower is better. Eligibility additionally requires >=95% tracked time,
<2% failed-state time, complete duration and convergence in every plateau tail.
Stage selection is provisional and may use an unconverged result to avoid
blocking depth tuning on the original depth gains; final recommendation is strict.

Limits: depth spread includes PnP noise; joint-velocity increments are a jitter
proxy, not measured motor acceleration. This trajectory tests step recovery,
not a continuously moving target. Ranking is conditional on this grid,
trajectory, solver and filters; it is not a universal or hardware optimum.


## PD versus LQR under matched conditions

Stop other controllers, keep the scene unpaused, then run:

```bash
/usr/bin/python3 -m gazebo.sweep --compare-controllers --output logs/pd_lqr_comparison
```

This is a comparison, not gain tuning. Current fixed gains are retained. Run
three repeats per controller, reversing order on alternate repeats. Each trial
resets the target and HOME, then applies the same five 30-s plateaus. Total is
15 minutes of simulation time plus resets. LQR far-field speed boost is disabled
only in this experiment. Filters, depth target, physical joint limits, world
and offsets are shared; the algorithms still have their own task-level speed
caps and allocation laws, recorded in each controller.json. Thus this compares
the configured controllers, not an isolated change in feedback law.

protocol.json preserves initial conditions, metric definition and source hashes;
target_events.json records target movement times. CSV/JSON preserve raw data and
aggregate mean/std across repeats. Settling uses a common 5 px / 10 mm / 1 s
criterion, not the stricter tracking HOLD threshold. Depth tail spread includes
PnP measurement noise. Failed/nonconvergent trials remain visible; do not claim
that the fastest unsuccessful trial is the best controller. No recommended
config is applied by this mode.

Comparison mode defaults to logs/pd_lqr_comparison and replaces a previous recognized
comparison run in that directory after Gazebo preflight checks. Stop the previous
comparison first. Other sweep outputs retain the no-overwrite policy.
