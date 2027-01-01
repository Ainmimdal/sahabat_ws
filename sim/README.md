# Gallery simulator

Runs the robot's own navigation software (Nav2, AMCL, EKF, operator backend,
launch files, settings) against simulated wheels, gyro, lidar and visitors in
the saved `gallerysq4` map. No robot and no display needed. **Never run it on
the robot**: it publishes the same topics as the hardware.

Needs ROS 2 Humble with Nav2, `numba`, and a built workspace. Where the ZED
packages are missing, `zed_wrapper_stub` stands in for them.

```bash
export ROS_DOMAIN_ID=71
cp -r maps /tmp/maps                          # it may write to the maps
# The robot drives straight-tour; git still selects new-tour.
sed -i 's/^active_set_id:.*/active_set_id: straight-tour/' \
  /tmp/maps/waypoint_sets/gallerysq4/index.yaml
sim/up.sh /tmp/maps /tmp/sim.log &            # start everything
python3 sim/run_trips.py 1-2,5-D --maps /tmp/maps --out trips.jsonl
python3 sim/run_trips.py all --maps /tmp/maps --out trips.jsonl
python3 sim/run_scenarios.py all --maps /tmp/maps --out people.jsonl
```

It runs in real time; all 42 trips take about an hour on one stack. Several
stacks can run side by side on different `ROS_DOMAIN_ID`s if the computer stays
partly idle: an overloaded computer makes the robot look worse than it is.

Distances are measured from the true pose, not from the robot's own estimate.
`gap` is the distance between the robot's edge and the nearest body.

What it does not show: floor grip, low obstacles below the lidar, glass and
dark clothes, real lidar noise, and how the motors behave when their link dies.
