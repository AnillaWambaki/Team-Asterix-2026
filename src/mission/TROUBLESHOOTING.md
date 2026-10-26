# Mission tree: "the robot sits still for a long time before it moves"

The mission node now prints a timeline. Run it, then read the log
(`~/mission_run.log`, or `journalctl -u asterix-robot -f`):

```
[   0.0 s] now   Close hopper (start)  ()
[   0.1 s] now   Classify waste  (waiting (None x0))
[   5.0 s] Classify: waiting 5 s - NOTHING publishes /vision/waste_type. Is vision running ...
[  41.3 s] done  Classify waste (41.2 s)
[  41.3 s] now   To loading station goal  (goal (0.55, 0.11, 0.19))
[  44.4 s] Nav2: 1.83 m to go, driving 3 s, 0 recoveries
[  58.0 s] Nav2: 1.60 m to go, driving 16 s, 2 recoveries  <- Nav2 is running a RECOVERY ...
```

Read the line where the gap is:

| What the log shows during the pause | Cause | Fix |
|---|---|---|
| `Waiting for Nav2 ...: bt_navigator is unconfigured` / `no map -> base_link transform` | Nav2 still starting, or the robot has no pose | wait; set the pose in RViz (2D Pose Estimate); check AMCL / SLAM is running |
| `now   Classify waste` for a long time, `NOTHING publishes /vision/waste_type` | vision isn't running or hasn't loaded its model | `ros2 launch vision vision.launch.py`; `ros2 topic echo /vision/waste_type` |
| `Classify: ... heard N labels, last "none"` | camera sees no waste, or flickers | show the waste to the camera; set `classify_timeout` + `classify_fallback` |
| `now   <place> nav`, then `Nav2: ... N recoveries` rising | Nav2 aborts and runs recoveries: path blocked, or "collision ahead" | see below |
| `now   <place> nav` and no `Nav2:` lines at all | the goal never reached Nav2 / was rejected: Nav2 inactive, wrong action name | `ros2 action list`; `ros2 lifecycle get /bt_navigator` |

## Recoveries (the usual slow-start cause with a saved map)

* The competition tree (`navigate_to_pose_gate_aware.xml`) pauses 1 s, backs up
  0.30 m and waits 5 s each time the path looks blocked. In a room or corridor that
  happens often. Use the lean tree instead:

  ```bash
  ros2 launch mission robot.launch.py nav_bt:=fast
  # or, launching Nav2 on its own:
  ros2 launch navigation nav2_bringup.launch.py map:=$HOME/maps/corridor1.yaml \
    bt_xml:=$(ros2 pkg prefix navigation)/share/navigation/behavior_trees/navigate_to_pose_fast.xml
  ```
  It replans once a second, tries a quick costmap clear first, and gives up after
  four failed attempts instead of dithering for a minute.

* "Collision ahead" / recoveries rising at once usually means a setpoint is too
  close to a wall for the footprint. The footprint in `nav2_params.yaml` is
  0.30 m wide (+-0.15 m), but Nav2's "inscribed radius" is only 0.12 m, so with
  `inflation_radius: 0.10` the planner happily plans 0.15 m from a wall and the
  controller then refuses it. Keep every setpoint and the route between them
  **at least 0.35 m from walls** (0.5 m is comfortable), or raise
  `inflation_radius` (both costmaps) to about 0.30 so the planner stays clear.

## New parameters (all optional - defaults are in the code)

Add to your own params file under `mission_tree: ros__parameters:`

```yaml
    nav2_ready_timeout: 90.0      # s to wait for Nav2 + a map->base_link pose before ticking; 0 = don't wait
    trace: true                   # the timeline above, plus Nav2 distance / recoveries
    classify_ignore_none: true    # 'none' between two identical labels no longer restarts the count
    classify_timeout: 20.0        # s; 0 = wait for ever
    classify_fallback: "plastic"  # carry on with this waste type when classify_timeout runs out; "" = fail
```

## Tests

```bash
python3 -m pytest src/mission/test/test_mission_logic.py -q     # no robot needed
src/mission/test/run_fake_mission.sh                            # whole tree against fake_robot.py
```
