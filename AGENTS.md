# Space Panda

Follow the [workspace AGENTS.md](../../AGENTS.md) for the ROS 2 Jazzy environment, Distrobox commands, builds, tests, and process management. This repository turns a Franka Panda into a hand-guided input device with force feedback, normally leading the UR20. It is a separate stack from the UR/NEX10 robot managers and does not implement `robot_manager_interfaces`.

## Packages and repository boundaries

| Location | Responsibility / entry points |
| --- | --- |
| `space_panda_bringup` | Hardware launch and controller configuration: `launch/bringup.launch.py`, `config/ros2_controllers.yaml` |
| `space_panda_controller` | ros2_control plugin `space_panda_controller/SpacePandaController`; maps Cartesian wrench commands to seven joint efforts |
| `space_panda_description` | Panda URDF/Xacro, meshes, collision geometry, and visualization configuration, with a Space Panda `ft_frame` |
| `space_panda_link` | C++ executable/node `space_panda_link`; follower pose control, wrench feedback, and optional leader damping |
| `franka_ros2/` | Git submodule from `alexmnr/franka_ros2`; custom legacy Panda driver and its dependencies |

Run Git commands for local packages in `src/space_panda`; run Git commands for driver/library edits in `src/space_panda/franka_ros2`. Inspect both statuses before editing or committing. `libfranka` is ordinary source inside the submodule, not another submodule. Preserve existing local edits.

The Franka submodule contains seven packages:

- `libfranka`: bundled CMake library, version 0.7.1. The submodule README describes compatibility with legacy Panda arm version 3.0.3 and changes for Ubuntu 24.04 / Jazzy. Do not substitute a current upstream release without checking hardware compatibility.
- `franka_hardware`: `franka_hardware/FrankaHardwareInterface`, libfranka control threads, parameter services, and error recovery. Start at `src/franka_hardware_interface.cpp` and `src/robot.cpp`.
- `franka_semantic_components`: access to native robot state/model through hardware state interfaces, including Jacobian and end-effector pose helpers used by the controller.
- `franka_msgs`: state/error messages, parameter/recovery services, and gripper action definitions. Action definitions alone do not supply a gripper server.
- `franka_robot_state_broadcaster`: native Franka state and external-wrench broadcaster plugin.
- `franka_description`: general Panda description, separate from the Space Panda description.
- `franka_bringup`: alternative driver + MoveIt + optional standalone Servo/RViz bringup. Its robot-manager launch is commented out; it does not provide a Panda manager.

The four local packages use `ament_cmake`. The link executable is assembled from `src/space_panda_link.cpp`, `setup.cpp`, `mimicing.cpp`, `wrench_passthrough.cpp`, `damping.cpp`, and `helper_functions.cpp`; its shared declarations are in `include/space_panda_link/space_panda_link.hpp`. Keep the existing spelling `mimicing` in file names and parameter keys unless deliberately migrating callers.

## Runtime paths and startup

```text
Panda joint states -> robot_state_publisher -> leader TF
leader TF -> space_panda_link -> follower standalone MoveIt Servo -> follower robot
follower /wrench -> space_panda_link -> Panda command_wrench
                -> SpacePandaController -> J^T wrench -> Franka effort interfaces
```

`space_panda_bringup/launch/bringup.launch.py` starts a namespaced robot state publisher, `ros2_control_node`, and spawners for `space_panda_controller` and `joint_state_broadcaster`. Controller-manager update rate and requested TF publication frequency are both 1000 Hz. It does not start the link, MoveIt, RViz, a Franka state broadcaster, the follower, or a `world` transform publisher.

Launch arguments are `ns` (default empty), `ip` (default `192.168.19.151`), and `log_level` (`error`, with `info`/`debug` also accepted). A nonempty namespace derives `<ns>_` for joint/link names. Use `ns:=panda` to match the supplied link configuration. The launch hard-codes `use_mock_hardware:=false`; it has no mock-hardware launch argument.

After building and sourcing Jazzy and the workspace overlay inside the container, the hardware entry point is:

```zsh
ros2 launch space_panda_bringup bringup.launch.py ns:=panda
```

Start the link separately in its own managed container session:

```zsh
ros2 run space_panda_link space_panda_link --ros-args \
  --params-file /home/alex/ros2_ws/src/space_panda/space_panda_link/config/space_panda_link.yaml
```

The source YAML path is intentional: `space_panda_link/CMakeLists.txt` installs the executable and headers, but does not install `config/`. There is no link launch file. Without a parameter file, its three behaviors (`damping`, `wrench_passthrough`, `mimicing`) all default to disabled, while the node's top-level `enabled` defaults to true.

The supplied YAML enables all three behaviors and selects leader `panda`, follower `ur20`. Start the follower's standalone Servo and wrench publisher separately; the usual UR bringup supplies these. The link bypasses robot-manager motion arbitration by commanding standalone Servo directly. Its `PoseStamped` input is unrelated to the manager's custom `PoseServo` API and has no `target_id` field.

## ROS interfaces and coordinate frames

Endpoints below use the supplied leader/follower names. `leader_ns` and `follower_ns` are expected as bare names such as `panda`, not `/panda`: setup adds a leading slash for endpoints and an underscore suffix for TF names. Changing the link node namespace does not move these absolute endpoints.

| Endpoint | Type / use |
| --- | --- |
| `/ur20/wrench` | Subscribe `geometry_msgs/msg/WrenchStamped` with sensor-data QoS |
| `/panda/space_panda_controller/command_wrench` | Publish `geometry_msgs/msg/WrenchStamped` to the Panda controller |
| `/ur20/servo_node/switch_command_type` | Call `moveit_msgs/srv/ServoCommandType` to select `POSE` |
| `/ur20/servo_node/pose_target_cmds` | Publish `geometry_msgs/msg/PoseStamped` relative to `follower_reference` |

The controller's subscription is namespace-relative `space_panda_controller/command_wrench`, so it resolves to the leader endpoint when launched under `panda`. The link declares a twist-publisher member but never creates or uses it.

The description has seven revolute joints `<prefix>joint_1` through `joint_7`, rooted at `<prefix>mount_point -> <prefix>base_link -> <prefix>link_0`. Fixed links continue through `link_8 -> tool0 -> ft_frame`. `tool0` coincides with `link_8`; `ft_frame` has zero translation and a -90 degree rotation about Z relative to `tool0`. The top-level Xacro applies a 0.03 m collision safety-distance expansion.

For mimicing, the link requires connected TF paths from `world` to `panda_ft_frame` and `ur20_tool0`. It snapshots these poses into static `world -> leader_reference` and `world -> follower_reference` transforms. An external cell/TF publisher must connect the robot roots to `world`; neither Space Panda bringup nor the link creates those mount transforms. The reference frame names are global and hard-coded, so multiple link instances would collide.

## Link behavior

`main()` starts a `MultiThreadedExecutor` in a separate thread, then calls `setup()`. Setup first tares follower wrench when passthrough is enabled, then switches follower Servo to pose commands and captures references when mimicing is enabled. Only then does it set `ready_` for the loop. Missing input can block startup indefinitely.

The loop timer is **1 ms (nominally 1000 Hz)** despite a source comment saying 500 Hz. Each ready iteration:

1. Reads the current leader `ft_frame` relative to `leader_reference`. It scales the relative translation and rotation, then publishes the resulting pose in `follower_reference`. Translation uses the full `mimicing.scale`; rotation scales its axis-angle angle with scale capped at 1.0 from above. A failed leader-reference lookup returns from the entire iteration, also skipping wrench output.
2. Adds independently scaled filtered follower forces and torques to an initially zero command wrench.
3. Optionally subtracts `damping.value * linear_velocity` from force only. Velocity comes from finite differences of leader `base_link -> ft_frame` positions using node-clock sample times and is rotated into current `ft_frame` coordinates. Damping applies when the sum of absolute adjusted input force components reaches `damping.force_threshold`, or whenever passthrough is disabled. There is no angular damping.
4. Publishes a newly timestamped command wrench with an empty `header.frame_id`.

Wrench input uses a fixed axis mapping `(x, y, z) -> (y, -x, z)` for both force and torque, subtracts the tare offset, and applies `filtered = alpha * adjusted + (1 - alpha) * previous`. It does not transform the incoming message using TF or its frame ID. Tare averages 100 reads roughly 10 ms apart after observing nonzero adjusted Z force; it does not require distinct messages. A zero Z force or absent data can cause an indefinite busy wait.

| Parameter | Code default | Supplied YAML |
| --- | --- | --- |
| `enabled` | true | true |
| `leader_ns`, `follower_ns` | `panda`, `ur20` | same |
| `damping.enabled` | false | true |
| `damping.value`, `damping.force_threshold` | 100.0, 20.0 | same |
| `wrench_passthrough.enabled` | false | true |
| `wrench_passthrough.filter_alpha` | 0.1 | 0.1 |
| `wrench_passthrough.force_scale`, `wrench_passthrough.torque_scale` | 0.3, 0.3 | 0.5, 0.5 |
| `mimicing.enabled`, `mimicing.scale` | false, 1.0 | true, 1.0 |

Runtime parameter callbacks pause the loop and call `setup()` inside the per-parameter loop. Thus even gain changes can repeat tare, Servo switching, and reference capture; a batch can run setup multiple times. Namespace parameters are only applied during construction. The callback incorrectly checks `wrench_passthrough.force.scale` and `.torque.scale` rather than the declared `_scale` names, so changing the declared scale parameters at runtime does not update the stored gains. Numeric ranges are not validated.

Shutdown attempts to publish one zero wrench. Disabling the node stops publication and relies on the controller's command timeout; it does not immediately publish zero or stop the follower's Servo service. There is no follower-wrench freshness check: a stalled input can be republished with fresh timestamps indefinitely. The data mutex protects wrench samples, but readiness/configuration fields are shared across executor/setup threads without equivalent synchronization; do not assume setup and the timer are fully serialized.

## Panda wrench controller

Start at `space_panda_controller/src/space_panda_controller.cpp` and its header. Plugin registration is in `space_panda_controller.xml`. It claims the configured joints' effort command interfaces and native Franka model/state interfaces. Native interface names are hard-coded as `panda/robot_model` and `panda/robot_state`, independently of the ROS namespace and TF prefix; this assumption also exists in the driver/semantic components.

During configuration it reads its parameters and waits for `param_service_server/set_force_torque_collision_behavior` using a temporary node. The requested nominal lower/upper thresholds are 5/50 Nm for all seven joints and 10/100 for all six Cartesian components. It checks completion of the service future, but does not inspect the response's `success` field. Inspect service resolution when changing namespaces: the client uses a relative path on the temporary node, while driver services are private to `param_service_server`.

The update loop reads the latest wrench through `realtime_tools::RealtimeBuffer`. Commands older than 0.1 s contribute zero wrench. The actual comparison is only `age <= 0.1`, so future timestamps are also accepted. The controller ignores `header.frame_id`, treats components as native end-effector coordinates, clamps each component separately, rotates force and torque into the native base frame, and computes `tau = J_zero.transpose() * wrench_base`. It does not apply a wrench moment-arm translation or explicitly add gravity/Coriolis/nullspace terms.

Optional friction compensation adds a per-joint smooth Coulomb-plus-viscous term `c * tanh(40 * dq) + v * dq`; coefficients live in the header. This term can remain active even when the input wrench times out. Deactivation releases semantic interfaces and does not explicitly write zero efforts.

Code defaults are 5 N per force component and 0.5 Nm per torque component. Bringup YAML overrides these to **100 N and 10 Nm** and leaves `friction_compensation: false`. These clamps are Cartesian command limits, not a separate joint-torque saturation stage. The controller expects seven joints but configuration only validates that the list is nonempty.

## Editing and verification

- Keep wrench axis mapping, the URDF `ft_frame` rotation, native libfranka end-effector coordinates, and follower wrench conventions consistent. The link's TF frame and the controller's native EE frame are not automatically reconciled by message headers.
- Keep hardware/semantic-interface changes in `franka_ros2`, controller changes in `space_panda_controller`, and teleoperation/filter/reference changes in `space_panda_link`. Cell mounting/tool ownership still belongs in the cell configuration stack.
- `space_panda_description/launch/visualize_franka.launch.py` currently requests `urdf/panda.urdf.xacro`, but this package supplies `space_panda.urdf.xacro`. Do not assume the visualization entry point works unchanged.
- The description Xacro has a `mock_components/GenericSystem` branch, but it does not provide the native Franka model/state handles and collision-configuration service required by this controller. Selecting mock hardware alone is insufficient for a functional Space Panda controller test.
- Focused build from the workspace root, inside the sourced Jazzy container: `colcon build --symlink-install --packages-up-to space_panda_bringup space_panda_link`. The dependency chain includes the bundled `libfranka`; inspect `package.xml` and CMake dependencies when changing that chain. The Franka README lists Poco and fmt development dependencies; install dependencies only inside the container under workspace permission rules.
- After a successful build, source the overlay and run `colcon test --packages-select space_panda_bringup space_panda_controller space_panda_description space_panda_link --return-code-on-test-failure`, then `colcon test-result --verbose`. The four local CMake files currently register no automated tests, so this is not behavioral coverage. Include affected Franka package tests for submodule changes; its hardware/semantic packages register lint checks.
- Use source/configuration checks for documentation-only changes. Hardware bringup configures collision thresholds, the controller writes efforts, and the YAML-enabled link sends follower motion commands; running them is not a documentation check. Report separately whether builds, tests, TF/Servo integration, or physical operation were actually verified.
- Treat all `build/`, `install/`, and `log/` trees as generated, including existing nested ones under the submodule. Do not edit them as source.
