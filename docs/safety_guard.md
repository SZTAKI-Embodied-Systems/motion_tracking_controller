# Safety guard: start check and jump check

`walking_controller` (MotionTrackingController) refuses to start the motion policy while the base state
estimate is not trustworthy, and stops the policy if the estimate jumps while it runs.
Code: `include/motion_tracking_controller/SafetyGuard.h` (the logic, no ROS),
`src/MotionTrackingController.cpp` (wiring), `test/test_safety_guard.cpp` (unit tests).

## Why

The motion policy is anchored once, when it starts: the first frame of the reference motion is placed at the
*estimated* torso position and heading at that moment. After that the policy always sees
"where am I relative to the motion" (`motion_anchor_pos_b`). If the estimate is wrong when the policy starts, and later snaps
to the truth, the policy suddenly sees a huge error and commands violent joint motions.

That happened on 2026-12-10 on a G1 hanging in a gantry:

1. The robot hung for 68 s with everything off (after `B`). The feet carried about 20-30 N each.
2. With unloaded feet the estimator (`LinearKalmanFilter`) gets no contact corrections. It only integrates the IMU, with a
   learned accelerometer bias, so the height estimate drifted to **z = 140 m**.
   Contact corrections only start near 81 N per foot (contact probability = sigmoid((F - 150) / 15)).
3. `R1 + A` started the motion straight from that state (nothing checked it). The motion was anchored at 140 m.
4. 0.14 s later a foot touched the ground hard enough (156 N), contact registered, and the estimate snapped
   140.7 → 0.7 m. The anchor error became 139 m: joint commands up to 32 rad, 31 rad/s, 155 Nm.

Standby does not help here: it holds a joint pose but neither balances nor checks the estimate, and switching
controllers does not reset the estimator. Only a relaunch resets it.

## What it does

When `walking_controller` is activated (`R1 + A` or `ros2 control switch_controllers`):

1. **Hold.** The policy does not start yet. The joints hold the pose they had at activation (policy kp/kd).
2. **Start check.** Every update (50 Hz) all of these must hold:

   | condition | default | parameter (`safety.start.*`) |
   |---|---|---|
   | estimated pelvis height in range | 0.65 – 0.90 m | `min_height`, `max_height` |
   | estimated base speed | < 0.30 m/s | `max_speed` |
   | pelvis tilt from vertical | < 0.35 rad | `max_tilt` |
   | estimate steady (no correction in progress) | step < 0.05 m per update | `max_step` |
   | vertical force on **each** foot (`/wrench_LL_FOOT`, `/wrench_LR_FOOT`) | > 100 N, fresher than 0.10 s | `min_foot_force`, `max_force_age` |

3. **Start** once they all hold for `confirm_time` (0.2 s) without a break. The motion is anchored at that moment
   (policy, commands and observations are reset), so the anchor uses the checked estimate.
4. **Refuse** if that does not happen within `timeout` (1 s). The controller switches itself off and activates
   `safety.fallback_controller` (`standby_controller`; `""` = damping). The log says which condition failed:

   ```
   Safety guard: start refused after 1.00 s: left foot 41.3 N < 100.0 N (feet not loaded?); right foot 42.9 N < 100.0 N (feet not loaded?). Switching to 'standby_controller'
   ```

While the policy runs, every update:

5. **Jump check.** If the estimated position moves more than `safety.run.max_position_step` (0.5 m) in one update,
   or the estimated speed exceeds `safety.run.max_speed` (6 m/s), or the estimate is not finite: the policy
   stops, the joints go to damping (kp = 0, policy kd) and the controller switches itself off (no
   fallback, so everything ends in damping like `B`):

   ```
   Safety guard TRIPPED: position estimate jumped 1.75 m in one update (limit 0.50). Policy stopped, damping only. Restart the launch before the next try.
   ```

The foot force check is the important one: it is what tells "standing" from "hanging". The height and speed
checks catch a drifted estimate. The steadiness check prevents anchoring in the middle of a correction.

### Answers to common questions

- **Does it detect that standby is hanging?** Not while standby runs (standby is closed source). It detects it when
  you press `R1 + A`: the feet are not loaded, the start is refused, and standby comes back. In the replay of the
  incident recording every start attempt during standby (feet at 41/43 N) was refused.
- **Does it reset the estimator?** No. After a refusal or a trip the estimate may still be wrong. **Relaunch**
  before the next try (switching controllers does not reset `state_estimator`).
- **Why 0.5 m for the jump?** Normal foot touchdowns move the estimate by up to about 0.2 m in one update (seen in
  sim while walking; 0.15 m was too tight and stopped a good run). In a closed-loop sim replay the policy
  survived anchor errors up to 1-2 m (3 s horizon); 139 m knocked it over. 0.5 m per 20 ms (25 m/s) is far beyond
  real motion. Every snap in the incident recording was ≥ 0.74 m.

## Parameters

In `config/g1/controllers.yaml` under `walking_controller.ros__parameters.safety` (the values there are the defaults):

```yaml
safety:
  enabled: true
  fallback_controller: "standby_controller"
  foot_wrench_topics: ["/wrench_LL_FOOT", "/wrench_LR_FOOT"]  # left, right
  start: {min_height: 0.65, max_height: 0.90, max_speed: 0.30, max_tilt: 0.35, max_step: 0.05,
          min_foot_force: 100.0, max_force_age: 0.10, confirm_time: 0.20, timeout: 1.00}
  run: {max_position_step: 0.50, max_speed: 6.0}
```

`mujoco.launch.py` has `safety:=true|false|auto`. `auto` (default) turns the guard off when
`start_controller` is `walking_controller`. That start drops the robot at spawn, which the start check would rightly refuse.
`real.launch.py` always uses the config (guard on).

**`min_foot_force` must fit your robot.** In sim a standing G1 shows about 160 N per foot (weight 327 N). On the real
robot the foot forces are estimated from motor torques (`GmObserver`) and are noisier. Measure them before relying on
100 N (see "Testing on the robot").

## Testing

| level | what | where | result (2026-12-18) |
|---|---|---|---|
| unit | 13 tests, incident numbers included | `colcon test --packages-select motion_tracking_controller` | all pass |
| recording | real guard on the incident rosbag, start attempt every 0.5 s and jump check over the whole recording | `ws_docker_mtc/robot_logs/2026-12-10/analysis/guard_replay/` | 166/166 starts refused (incl. `R1 + A` at 89 s); jump check trips at the real snaps (≥ 0.74 m) |
| sim | MuJoCo with a simulated gantry rope | `ws_docker_mtc/sim_test/` | see below |

Sim scenarios (`ws_docker_mtc/sim_test/run_scenarios.sh`):

| | scenario | expected | result |
|---|---|---|---|
| A | stock sim start (walking_controller at spawn, guard off) | motion runs | same trajectory as without the guard when the controller comes up in time (a slow start drops the robot before the controller is active, with or without the guard) |
| B | slack rope, standing; standby → motion | starts, runs, no trip | passed, motion ran to the end, handed over to `walking_controller1` |
| C | tight rope, hanging; standby → motion | refused, back to standby | refused (feet 0.1 N), standby active |
| D | incident path: hanging, everything off 15 s, then motion | refused, back to standby | refused (height 0.91 m, feet 0.2 N), standby active |

Sim cannot show real foot-force noise or real IMU drift (the sim IMU is ideal). The final check is on the robot.

### Testing on the robot

Keep the gantry attached and a hand on `B` for every step.

1. **Refusal, robot hanging.** Rope tight, feet off the ground or barely touching. Launch, standby, `R1 + A`.
   Expected: the pose is held about 1 s, then `start refused ... feet not loaded`, then standby is active again. The policy never
   runs in this step. It tests the wrench topics, the self-switch and the fallback on real hardware.
2. **Measure while standing.** Lower the robot until it stands, rope slack, still in standby. Check
   `ros2 topic echo /wrench_LL_FOOT --field wrench.force.z` (and `LR`) and `/odom`. You want both feet clearly
   above `min_foot_force` and steady, and z about 0.75 m. If they stay below, lower `min_foot_force` (not below
   about 85 N, where the estimator starts correcting).
3. **Real start.** Same setup, `R1 + A`. Expected: `start check passed, starting the motion` after 0.2-0.3 s.
4. After any refusal or trip: **relaunch** before the next try.
