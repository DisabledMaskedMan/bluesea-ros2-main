# BlueSea ROS 2

ROS 2 Jazzy packages for Nav6 vehicle control and person detection.

The repository includes the ROS packages, their source tests, and a GitHub Actions workflow. Hardware configuration stays local. CI uses a separate synthetic configuration with loopback-only service URLs. The device safety SDK is distributed separately and is not included here.

Build and test with ROS 2 Jazzy from the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
colcon build
```

The Actions workflow runs hardware-independent C++ smoke tests and Python unit tests with ROS 2 Jazzy.
