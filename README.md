# space_panda
Turning a franka panda into a force-feedback spacemouse

# Installation and Build
Clone the repository into your src diretory of the ros2 workspace you are using:
```bash
git clone https://github.com/alexmnr/space_panda.git
cd space_panda
git submodule update --init --recursive
```

## UR20 follower link

`space_panda_link` streams desired `tool0` poses through the UR20 robot manager's
`/ur20/admittance_pose_servo` topic. It calls `start_admittance_pose_servo` before
streaming and `stop_admittance_pose_servo` when disabled, reconfigured, or shut down.
Start the UR20 robot manager before enabling mimicing; standalone MoveIt Servo is
not required for the link (`launch_servo:=false` can be used in UR bringup).
The existing world transforms for Panda and UR20 are still required.

Run inside the sourced ROS 2 Jazzy container:

```zsh
ros2 run space_panda_link space_panda_link --ros-args \
  --params-file /home/alex/ros2_ws/src/space_panda/space_panda_link/config/space_panda_link.yaml
```

The same YAML contains the leader damping, wrench feedback, mimicing, and
`admittance` settings. Admittance arrays contain six values in
`[Fx, Fy, Fz, Tx, Ty, Tz]` order, using the manager's moving `tool0` axes.
`target_wrench`, `selection_vector`, `mass`, `damping`, `stiffness`, and
`max_velocity` are passed to the start service. Defaults match the UR admittance
example: translational compliance enabled, rotational compliance disabled.
Mass values must be positive; damping, stiffness, and velocity limits must be
nonnegative. A zero velocity limit means unlimited in the manager API.
Admittance parameters are read at startup; restart the link after editing them.
`mimicing.scale` continues to scale the Panda's relative pose, expressed in the
captured `follower_reference` frame.
