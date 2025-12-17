ros2 topic pub /right_arm/joint_trajectory trajectory_msgs/msg/JointTrajectory '
{
  header: {
    stamp: {
      sec: 0,
      nanosec: 0
    },
    frame_id: ""
  },
  joint_names: ["motor1", "motor2", "motor3", "motor4", "motor5", "motor6","motor7"],
  points: [
    {
      positions: [0.0, 0.0, -0.0, 0.0, 0.0, 0.0,0.0],
      velocities: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0,0.0],
      accelerations: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0,0.0],
      effort: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0,0.0],
      time_from_start: {
        sec: 1,
        nanosec: 0
      }
    },
      {
      positions: [0.0, 0.0, -90.0, 0.0, 0.0, 0.0,0.0],
      velocities: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0,0.0],
      accelerations: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0,0.0],
      effort: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0,0.0],
      time_from_start: {
        sec: 1,
        nanosec: 0
      }
    }
  ]
}' -1
