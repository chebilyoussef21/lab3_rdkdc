# Lab 3 verification tests

From the repository root in MATLAB, run:

```matlab
addpath('tests')
check_body_jacobian
check_getXi
```

`check_body_jacobian` compares the analytical body Jacobian with central differences at three configurations for each robot model. `check_getXi` checks linear-first twist coordinates and reconstructs each test transform.

For the RViz comparison, start the course's UR5e simulator, RViz, and MATLAB in the same isolated ROS 2 domain (`ROS_DOMAIN_ID` and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`). Add the course `ur5_interface.m` and `tf_frame.m` to the MATLAB path. From the repository root, run `addpath('tests')` and `check_ur5e_ros`. This moves the simulated arm through two poses, compares the predicted `base_link` to `tool0` transform with ROS, and publishes `Lab3_VerifiedTool` for viewing in RViz. This test is for the simulator.
