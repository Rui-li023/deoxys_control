## 2026-08-02 23:30 - Camera follow and video-clock synchronization fixed

- The reported camera-follow problem was reproduced in `episode_0009_20260802-231015_test_franka_gello`: the episode/master timeline was 720 frames over 24 s. Right wrist was 30 fps / 24 s, but third view and left wrist were encoded as 15 fps / 48 s. Those videos therefore played at half speed and could not follow robot motion.
- Cameras were not frozen: two snapshots per camera had different hashes, and each MJPEG preview returned about 58 frames in 4 s. The fault was a source/encoder/master FPS mismatch. The saved config had third/left at 15 fps, right at 30 fps, while the recorder incremented every camera slot at 30 fps.
- Reference host comparison confirms its current camera JSON config uses 30 fps for all three devices. Local `/home/ubuntu/dc/collector/data/camera_config.json` now also uses 640x480@30 for all three; the previous binding is backed up at `/tmp/camera_config.pre-follow-fix-20260802-2318.json`.
- Fixed `/home/ubuntu/dc/collector/core/camera.py`: `prepare_recording()` now accepts/stores the episode `recording_fps`, passes it to the encoder, and preserves it across camera recovery. Fixed `/home/ubuntu/dc/collector/core/recorder.py` to pass its master `fps`. Backups: `/tmp/dc-camera.py.pre-master-fps-fix`, `/tmp/dc-recorder.py.pre-master-fps-fix`.
- Verification passed: Python compile; a mocked 15 fps camera created a 30 fps encoder; and a real isolated three-camera recording produced exactly 120 frames, 30 fps, 4.000 s for every MP4, with zero duplicates and zero encode drops. Test output is `/tmp/camera-master-clock-bQNwcg`.
- Web was restarted with the fix and is running at `http://127.0.0.1:9527` in unified exec session `53269`. All three cameras are connected at 640x480@30 and live snapshots work.
- Franka and Hand-E are connected, but GELLO is diagnostic-only because the operator left it at the previous episode pose (`max diff 27 deg`; joint 4 about -117 deg and joint 2 about -22 deg). Move GELLO back near the initial pose (joint 4 about -109 deg, joint 2 about -16 deg), then call `/gello/diagnostic` to auto-recover. No arm action is sent while this check fails.
- Do not use episode 0009 as synchronized training data; its third/left videos retain the old 48 s time base. Future episodes use the fixed 30 fps clock.

## 2026-08-02 23:03 - GELLO arm and gripper verified end to end

- After restarting with the reference-aligned GELLO config, Web connected with `teleop_connected=true`. Starting practice switched the live Franka controller from JPOS to JOINT_IMPEDANCE without a jump or fault.
- Physical arm following is confirmed: GELLO joint 3 moved from about `-9 deg` to `-32 deg` while Franka joint 3 followed from about `0 deg` to `-25 deg`; joint 7 also followed from about `0 deg` to `-22 deg`. Stopping practice returned Franka to `[0,0,0,-90,0,90,0] deg`, with the owned interface still alive and `fault=false`.
- The user then observed that the gripper direction was reversed. Direct comparison with the working remote code showed why: reference `(8,21,-20)` normalizes the GELLO channel as `0=open, 1=closed`, then maps it to `-1=open, +1=close`; the local Hand-E configuration still declared the old convention `1=open, 0=closed`.
- Fixed `/home/ubuntu/dc/collector/franka_config.yaml` and `/home/ubuntu/dc/collector/configs/franka.py` so `gello_open_value=0.0` and `gello_closed_value=1.0`. Python compilation, YAML assertions, and the conversion test (`0 -> Hand-E openness 1`, `1 -> Hand-E openness 0`) pass.
- Restarted and reconnected the Web collector. Two physical squeeze/release cycles were measured through `/robot/live-state`: Hand-E width changed `0.0498 m -> 0.0000 m -> 0.0499 m`, then `0.0499 m -> 0.0000 m -> 0.0500 m`. This verifies the direction fix on hardware. Practice was stopped and Franka returned to the reset pose with no fault.
- Current Web server is intentionally left running at `http://127.0.0.1:9527` in unified exec session `79982`; robot/GELLO/Hand-E are connected and recorder state is `idle`.
- Reference baud correction: the remote `GelloAgent` uses its driver default `57600` (and calibration explicitly uses `57600`). This deployment is currently operating successfully at `1000000` after an earlier EEPROM migration. Do not change baud while debugging the now-working control path without a controlled all-servo migration plan.

## 2026-08-02 22:38 - Align Web GELLO with the verified 10.6.8.56 collector

- User clarified that `10.6.8.56:~/kl_workspace/gello_software` is the known-good implementation baseline and the Web path must be aligned to it, not treated only as general reference.
- Exact remote difference found: the known-good `gello/dynamixel/driver.py::_initialize_hardware()` catches a torque-disable device error and still starts the passive sync-read thread. The Web copy made the same error fatal, so IDs 7/8 hardware-alert responses prevented GELLO from ever producing arm joints.
- The known-good FT6Z5R18 config is: explicit by-id port, baud 57,600, joint signs `[1,-1,1,1,1,1,1]`, base offsets `[pi,0,pi,2*pi,0,0,pi/2]`, gripper `(8,21,-20)`. Deployment YAML/config matches port/signs/base offsets/gripper, but currently remains at the already-migrated 1,000,000 baud; the existing persisted calibration overrides offsets/signs at runtime.
- Deployment changes are backed up at `/tmp/dc-dynamixel-driver.py.pre-reference-align`, `/tmp/dc-franka_config.yaml.pre-reference-align`, and `/tmp/dc-franka-config-model.py.pre-reference-align`. Python syntax and YAML assertions pass.
- Correction to the prior section: the 22:20 failed Web connect accidentally used the old binary `ee46e4ad...` because hash checking raced the build. The actually deployed continuity build is `948389ddeba34a3ae13fd556f5f938f7ad30bd4da8f08fcdea4eccfe8102f166` and its 22:22 Web connect completed the full JPOS reset successfully (HTTP 200); Franka remains connected/healthy.
- The running Web Python process imported the old GELLO driver/config before these changes. Next: clean disconnect/restart Web, reconnect, require `teleop_connected=true`, then validate actual GELLO arm movement before claiming resolution.

## 2026-08-02 22:xx - JPOS discontinuity fix ready for hardware validation

- Offline evaluation of the deployed full reset trajectory shows q7 velocity was about `-0.833 rad/s` at the observed failure pose (`q7 ~= 2.42356`). Returning one held `q_d` frame during a 1 kHz callback lock conflict creates an effective acceleration jump of roughly `833 rad/s^2`; the smooth trajectory itself stays near `1 rad/s^2`. This explains why the slower q7-only recovery survived but the full synchronized reset failed.
- `franka_control_node.cpp` now treats a byte-identical repeated control message as a heartbeat: it resets the no-message counter but does not reacquire/mutate controller/interpolator state. Fixed JPOS reset targets therefore no longer interrupt the real-time trajectory at 50 Hz.
- JPOS `robot.control(...)` now enables libfranka's built-in motion-generator rate limiting (`ControllerMode::kJointImpedance`, `limit_rate=true`) as a second defense for genuinely changing commands.
- `cmake --build build --target franka-interface -j2` and `git diff --check` pass. The current built/deployed `bin/franka-interface` SHA-256 is `ee46e4ad9d90ed318c51e3214b21b5f5be9f1e25b3a575b41ff8f5257ad0449f`.
- Hardware validation is still pending: reconnect through the Web API, confirm the full JPOS reset reaches tolerance and the C++ child remains alive, then switch to JI and test actual GELLO joint movement.

## 2026-08-02 22:xx - JPOS/JI hardware isolation and Web reset result

- Raw idle Franka joint 7 was `3.04342 rad`, above the configured/nominal Panda upper limit `2.8973 rad` by about `0.146 rad`.
- Direct `JOINT_POSITION` recovery of joint 7 only succeeded: q7 moved from `3.043417` to `2.802114 rad` in about 1.1 seconds, and the C++ interface remained healthy after `NO_CONTROL`.
- Direct exact-pose `JOINT_IMPEDANCE` at legal q7 succeeded for 150 commands; maximum measured drift was `0.00048833 rad`, state frames continued advancing, and the interface remained healthy after `NO_CONTROL`.
- Therefore the earlier 40 ms JI failure was caused by starting JI while q7 was outside its legal range. The reference program's `JOINT_POSITION` reset before switching to `JOINT_IMPEDANCE` is required.
- The deployed Web collector was changed to start with `JOINT_POSITION` using `joint-position-controller.yml`, wait for the measured reset pose (12 s timeout, 0.01 rad tolerance), and only then report the robot connected.
- A full Web reset toward `[0, 0, 0, -1.57, 0, 1.57, 0]` failed partway with libfranka errors `joint_motion_generator_velocity_discontinuity` and `joint_motion_generator_acceleration_discontinuity` (success rate 0.99). The Web driver cleaned up the failed owned interface; no robot control process should be active after this failure.
- `/tmp/deoxys-franka-control-exception.csv` contains 50 pre-fault records. In that window the robot's accepted `q_d` is frozen around `[0.165759, -0.142486, -0.128464, -1.76243, -0.006006, 1.70327, 2.42356]`, while the callback command for q7 is already about `0.0258 rad` ahead and keeps advancing. This localizes the remaining problem to the multi-joint smooth JPOS trajectory generator, not GELLO serial input or JI control.
- Current Web server session is unified exec session `48095`, serving `http://127.0.0.1:9527`; cameras opened normally. The next step is to repair/replace the multi-joint JPOS interpolation, rebuild/deploy, reconnect, verify the full reset, then test actual GELLO joint motion through the Web path.





# GELLO Web UI collection diagnostics

Last updated: 2026-08-02 (Asia/Shanghai)

## User workflow and constraint

- Main launcher: `bash /home/ubuntu/dc/collector_desktop_launcher.sh`
- Symptom: Web UI looks normal; GELLO gripper commands work, but GELLO arm joint motion does not move the Franka.
- Robot restarts are approved. Operator is present and will keep the robot workspace safe.
- Reference host: `ubuntu@10.6.8.56`, repository `~/kl_workspace/gello_software`.
- Keep this file current during debugging and update it before every context compaction.

Reference collection commands:

```bash
cd ~/kl_workspace/gello_software
source .venv/bin/activate
python examples/collect_data_gello.py --delay_record
python examples/collect_data_gello_continuous.py --task_name your_task_name --delay_record
```

## Reference implementation findings

- Both reference collectors construct GELLO and `FrankaInterface`, load JOINT_IMPEDANCE config, then reset the robot with JOINT_POSITION before collecting.
- Reference reset target is `[0, 0, 0, -1.57, 0, 1.57, 0]`; timeout is 7 s and tolerance is 1e-3.
- Controller transition includes about one second of NO_CONTROL messages before switching JPOS to JI.
- GELLO sends seven absolute mapped joint positions (`is_delta: false`) and one gripper command (`+1` close, `-1` open).
- Reference policy/control rate is 20 Hz, trajectory rate 500 Hz. Local Web collector currently uses 50 Hz control/policy and 1000 Hz trajectory.
- In the single collector, `--delay_record` delays recording only; robot control remains active before Enter.
- In the continuous collector, the current `--delay_record` flag only changes a printed message. Recording starts automatically after joint displacement exceeds 0.1 rad.
- Reference collectors do not send `termination=True` on normal close.

## Confirmed original deployment faults and fixes

- An independent `auto_arm.sh config/charmander.yml` process subscribed to command port 5555 on `10.6.8.56`, while the Web Python driver bound local 5555 on this host. The UI received local state but its arm commands went to no active local Franka interface.
- An independent gripper supervisor also competed for the same Hand-E USB device.
- Launchers and supervisors were patched to stop conflicting processes and use `/tmp/deoxys-franka-fci.lock` and `/tmp/deoxys-hande-usb.lock`.
- The deployed Python driver now owns and health-checks its interface process, rejects an unverified external state publisher, gates actions on connection health, logs child death, and disconnects idempotently.
- GELLO serial input is healthy and aligned: FTDI `FT6Z5R18`; observed maximum initial mismatch was about 10.1 degrees and the motion gate triggered.
- The Python safety layer now seeds from measured joints and keeps the exact measured pose initially, avoiding a software clamp of q7 from about 3.043 rad to 2.847 rad.

## Remaining Franka control fault

- Current measured idle joints: approximately `[0.231, -0.199, -0.179, -1.837, -0.008, 1.756, 3.043]` rad.
- q7 is about 3.043 rad, 0.146 rad above the nominal Panda limit 2.8973. The reference flow always performs a JPOS reset before entering JI.
- Dedicated robot NIC is healthy: no observed packet errors/drops, about 0.143 ms average ping, 1 Gbit/s full duplex.
- Host has PREEMPT_RT; realtime priority 70 is permitted.
- Minimal libfranka zero-extra-torque control ran for about 2 seconds. Its final `MotionFinished(zero_torques)` transition caused a reflex, so abrupt zero-torque termination is unsafe.
- Deoxys exact-current-pose JI test failed after about 37 ms with `joint_velocity_violation` while `control_command_success_rate` remained 1. This implicates local command-state synchronization, not transport loss.
- C++ subscriber code updated interpolator/controller state at 50 Hz concurrently with the 1 kHz libfranka callback without synchronization. The callback also repeated an interpolator reset, and state estimator initialization omitted estimated joint velocity.

## C++ synchronization patch in progress

Workspace files changed:

- `franka-interface/include/utils/state_estimators/base_state_estimator.h`: initialize `estimated_current_dq_`.
- `franka-interface/include/utils/control_callbacks/torque_callback.h`: protect controller/interpolator state with a shared mutex; capture callback dependencies safely; on a contested update cycle, return the previous desired torque instead of reading partially updated state; remove duplicate reset.
- `franka-interface/src/franka_control_node.cpp`: configure controller state under the same mutex; set `running` only after initialization/reset finishes; pass mutex to torque callbacks; preserve state publishing while idle; join background threads when a libfranka exception occurs.

The exact diff passed `git diff --check`, and `cmake --build build --target franka-interface -j2` completed successfully. Deployment and controlled hold-position validation are still required before GELLO motion testing.

## Live process state at compaction

- Web collector launcher is running under the diagnostic exec session and serves `http://127.0.0.1:9527`.
- Three cameras are connected.
- Robot is disconnected/faulted after diagnostics.
- No standalone `franka-interface`, `auto_arm`, or gripper supervisor should be active.

## Next actions

1. Complete the independent real-time safety review of the synchronization patch.
2. Deploy the new `franka-interface` binary with a backup.
3. Run a bounded exact-pose hold test and confirm the C++ process survives after multiple 50 Hz updates.
4. Add/reference the JPOS reset-before-JI flow if required, especially because q7 is outside the nominal limit.
5. Restart/connect via Web UI, validate a small GELLO arm movement, then verify recording behavior.

## 2026-08-02 synchronization test correction

- Final synchronized JPOS/JI build passed and was deployed to `bin/franka-interface`, SHA-256 `fa7dd9c0098cc5b1787c1148ea50c97594f85791dfdd9bb58ed49fcb866c51c0`.
- Previous deployed binary is backed up at `/tmp/franka-interface.pre-sync-20260802-2125`.
- The Python exact-pose test appeared to send 160 commands with only `5.75e-6 rad` cached-state drift, but the timestamped C++ log is authoritative: JI callback started at `21:28:50.862` and reflexed at `21:28:50.902`, only 40 ms later.
- Python continued sending through a PUB socket and reading its stale state buffer after the C++ process died. Therefore the apparent 3-second hold was not a pass.
- Do not test JPOS reset or GELLO movement yet. Next isolate the first JI trajectory using `q` versus `q_d`, desired interpolation output, and the robot error flags.
