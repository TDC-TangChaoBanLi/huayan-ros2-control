# HY7 ros2_control

The plugin huayan_ros2_control/HuayanHardware owns the ROS lifecycle, interface handles,
unit conventions, position target checks and stop requests. The former HuayanSystem name
is a pluginlib alias. HY7CommanderRos2 owns the primary HRIF connection. HY7FeedbackSession supplies
read-only access on a second BoxID for status monitoring.
Stage the two Linux SDK inputs as described in external/README.md. The default
HUAYAN_SDK_ROOT is external/hy7_cpp_examples inside this package. An explicit
CMake path overrides it. The installed plugin looks beside itself for libHR_Pro.so.
Use the HY7 description README for workspace setup, FA launch and troubleshooting.
The driver never resets, changes speed override or manually releases brakes.

## Automatic enable in position mode

The HY7 real Xacro passes auto_enable=true by default. Activation enables
both arms from FSM 24 or skips GrpEnable when both are ready in FSM 33.
In either case the driver owns disable on shutdown, even for single-arm
control. Use exclusive access. Each instance gets one attempt. Do not auto-restart.

Use hardware_auto_enable:=false only for externally managed operation. The
operator must enable and disable the cabinet separately. ServoJ can still
start on an already enabled robot. Feedback mode never enables or sends
commands. Custom position URDFs must supply auto_enable as true or false.
Missing or invalid values reject initialization before SDK connection.

Configuration verifies the models once per connection (both arms when the
driver owns enable). It reports finite measurements even outside the URDF
range. Both arms must be safe, stationary and in the same state in one complete
sample, either disabled (FSM 24) or enabled and ready (FSM 33).
The selected joints must be in range.
After enable, one matching stationary, ready sample (FSM 33) is sufficient.
Known faults abort the transition. Other intermediate states can only wait
for the target within the existing timeout. Enable is never resent.

Before StartServo, check standby and the selected joint ranges again. After
StartServo, refresh the measured joints and synchronize both the command
interfaces and first point to this sample. Only after successful Servo start
may the refresh report Moving (25) with the motion flag set. Standby with
the motion flag set rejects startup. The first point must be in range.
The driver warns if the refresh and first dispatch take longer than one
cycle. Feedback age alone does not reject the first point.
A fault latches an output inhibit and requests stops. An in-flight SDK call can delay stopping. Lifecycle teardown waits for stationary standby
before requesting disable. Each transition completes on the first valid poll
where both arms agree on the expected state and are safe and stationary.
For a driver-enabled dual-arm session, a left stop accepted followed by a right
stop rejected with 40102 is logged as a warning only after both arms report a safe,
stationary, disabled state. The rejection alone proves nothing.
After a guard fault the next read or write returns ERROR. Lifecycle cleanup retains
the paired stop result until verification instead of resending a lone right stop.
All other stop errors and unconfirmed teardown remain failures.
Each transition polls at 50 ms intervals with a 3 s deadline, excluding potential
blocking within the SDK. Cleanup can delay a terminating controller cycle.
A rejected command, communication loss or process kill can leave both arms enabled.
If disable is unconfirmed, use the independent site safety procedure. Never infer
physical brake engagement from the state code alone.

## Position integration status

The HY7 description defaults to 192.168.0.10. FA accepts hardware_host
as an override. Planning and control share limits independently of the IP.
Use a fresh OCS2_PLANNING_URDF_DIR after changing geometry or limits.
Position mode also requires positive max_velocity (rad/s), max_acceleration (rad/s²)
and max_jerk (rad/s³). At initialization the driver validates the URDF
position bounds and checks the requested velocity against the URDF limit.
Before enabling or starting ServoJ it compares each joint range and motion
limit with the cabinet values read through the SDK. Failed queries, invalid
readings or limits exceeding the cabinet settings reject activation.
During operation the driver publishes finite measured positions even outside
the URDF range. SDK errors, incomplete samples, unsafe states and loss of ready
status still stop position output. The driver checks joint and status age separately in guarded mode. SDK calls can block.

FA plans the trajectory and ros2_control enforces command limits. Keep
enforce_command_limits enabled and use the HY7 Xacro so that URDF velocity
and the velocity compared with the cabinet match. Direct plugin callers
bypass the framework limiter. The driver checks outgoing positions for
finiteness and absolute bounds before sending either arm. It does not enforce
per-step velocity, acceleration, jerk or tracking error. Cabinet following
error protection has not been independently verified.
Invalid samples are rejected before sending either arm. A transport failure after a partial write
can only trigger best-effort stop requests. There is no automatic trajectory retry.

HY7 defaults to 100 Hz for controller_manager and OCS2 update. MPC runs at
50 Hz for dual arms and 100 Hz for a single arm. In position mode
the driver uses the effective ros2_control hardware rate (info_.rw_rate).
At initialization it sets the ServoJ cycle to 1 / rw_rate seconds (10 ms by
default). Lookahead stays at 50 ms. Changing the YAML rate requires a restart.

## Cyclic I/O

The default `async_io=true` runs only the status monitor in the background.
Both single and dual configurations use two sessions on port 10003. Configuration
verifies the selected models and a status query on BoxID 1 before enable.
Lifecycle checks, the first measured hold point and teardown stay synchronous.

During active dual-arm position control the default schedule is

| Thread | Target | SDK calls in order |
|---|---|---|
| ros2_control read, BoxID 0 | 100 Hz | ReadActJointPos_nJ left, then right |
| ros2_control write, BoxID 0 | 100 Hz | PushServoJ_nJ left, then right, checking each reply |
| Status monitor, BoxID 1 | 50 Hz | ReadRobotState, ReadCurFSMFromCPS and ReadEmergencyInfo per selected arm |

A single-arm session uses just the selected arm during cyclic I/O. When a
velocity interface is exported, read also requests ReadActJointVel_nJ after
the position of each arm. Feedback mode never sends targets. A successful
SDK read does not establish the cabinet's internal sensor refresh rate.

* Read publishes a complete measurement to the state interfaces. Each write
  requires a new read. The driver checks the entire command before dispatch.
  A rejected left call suppresses the right call. There is no target queue,
  retry or background position cache. The controller manager's read and write
  times include the respective SDK calls, including ServoJ replies.
* The driver checks joint age after acquisition and before each cyclic push.
  The limit is two hardware periods from the start of read (20 ms at 100 Hz).
  A late final acknowledgement can still overrun the control cycle.
* The guard timestamps each successful scan at its first query. In position
  mode, loss of ready status, an emergency or FSM outside 33 and 25 inhibits
  output and requests stops. The controller also checks guard freshness during
  reads and before each push. The deadline is two guard periods (40 ms at the
  default `hardware_guard_rate:=50`). Reducing this rate increases the time
  to detect a fault and the allowed age of status. A blocked SDK call can
  delay stopping or teardown. This software monitor cannot replace an
  independent emergency stop.
* A non-positive write period faults position control.

For diagnostics, `hardware_async_io:=false` runs all queries inline on one
connection, without the independent guard or its freshness checks. The old
`hardware_parallel_read` and `hardware_feedback_rate` options have been retired.
The supplied HY7 OCS2 configurations use `cached_ob_state: false` to preserve
measured joint positions in the observation.

Read-only timing does not qualify the complete position loop for operation.
ServoJ timing under load, cabinet watchdog behavior and physical brake status
remain unverified. OCS2 task velocity soft costs are separate from the driver
checks. Do not rely on them as actuator limits.
