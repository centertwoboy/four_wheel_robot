import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory
from std_msgs.msg import Int32
import gene_sdk_module as gene
import time
import math
import threading

class DualArmRobot(Node):
    def __init__(self):
        super().__init__('dual_arm_robot_node')
        
        # Initialize robot connection
        self.get_logger().info("Connecting to robot controller...")
        self.robot_ip = "192.168.88.126"
        self.robot_handle = None
        
        # Current joint positions storage
        self.current_left_joints = [0.0] * 7
        self.current_right_joints = [0.0] * 7
        
        # Movement control flags with thread-safe lock
        self.left_arm_moving = False
        self.right_arm_moving = False
        self._lock = threading.Lock()  # Lock for thread-safe access
        
        try:
            self.robot_handle = gene.ConnectRobotController(self.robot_ip)
            if self.robot_handle is None:
                self.get_logger().error("Failed to connect to robot controller")
                raise RuntimeError("Robot connection failed")
        except Exception as e:
            self.get_logger().error(f"Connection error: {str(e)}")
            raise

        # Initialize robot
        self.initialize_robot()
        
        # Publishers
        self.joint_state_pub = self.create_publisher(JointState, '/dual_arm/joint_states', 10)
        self.left_arm_state_pub = self.create_publisher(Int32, '/left_arm/state', 10)
        self.right_arm_state_pub = self.create_publisher(Int32, '/right_arm/state', 10)
        
        # Subscribers
        self.left_arm_sub = self.create_subscription(
            JointTrajectory, '/left_arm/joint_trajectory', self.left_arm_callback, 10)
        self.right_arm_sub = self.create_subscription(
            JointTrajectory, '/right_arm/joint_trajectory', self.right_arm_callback, 10)
        
        # Timers
        self.timer = self.create_timer(0.1, self.publish_joint_states)
        self.state_timer = self.create_timer(0.5, self.publish_arm_states)
        
        self.get_logger().info("Dual Arm Robot Node started")

    def initialize_robot(self):
        """Initialize the robot controller"""
        self.get_logger().info("Initializing robot...")
        try:
            ret = gene.SetOperManual(self.robot_handle)
            self.get_logger().info(f"SetOperManual ret = {ret}")
            ret = gene.SetCtrlEnable(self.robot_handle)
            self.get_logger().info(f"SetCtrlEnable ret = {ret}")
            time.sleep(1)
            ret = gene.SetOperAuto(self.robot_handle)
            self.get_logger().info(f"SetOperAuto ret = {ret}")
            time.sleep(1)
            ret = gene.SetMotorsOn(self.robot_handle)
            self.get_logger().info(f"SetMotorsOn ret = {ret}")
            

            ret = gene.MC_Init(self.robot_handle)
            self.get_logger().info(f"MC_Init ret = {ret}")
            ret = gene.MC_Start(self.robot_handle)
            self.get_logger().info(f"MC_Start ret = {ret}")
        except Exception as e:
            self.get_logger().error(f"Initialization error: {str(e)}")
            raise

    def publish_joint_states(self):
        """Publish current joint states of both arms"""
        try:
            # Get current positions (this is a relatively fast operation)
            left_joints = gene.TeachJointTarget(self.robot_handle, "R_DL6")
            right_joints = gene.TeachJointTarget(self.robot_handle, "R_DR6")
            left_speeds = gene.GetMotorSpeed(self.robot_handle, "R_DL6")
            right_speeds = gene.GetMotorSpeed(self.robot_handle, "R_DR6")
            left_torques = gene.GetMotorTorque(self.robot_handle, "R_DL6")
            right_torques = gene.GetMotorTorque(self.robot_handle, "R_DR6")
            print(right_torques)
            left_speeds = left_speeds + [0.0]  # Append 0 for 7th joint
            right_speeds = right_speeds + [0.0]
            left_torques = left_torques + [0.0]
            right_torques = right_torques + [0.0]
            
            # Update current positions with thread-safe lock
            with self._lock:
                self.current_left_joints = left_joints['rax'][:7]
                self.current_right_joints = right_joints['rax'][:7]
            
            # Publish joint states
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = [
                'left_joint1', 'left_joint2', 'left_joint3', 'left_joint4', 
                'left_joint5', 'left_joint6', 'left_joint7',
                'right_joint1', 'right_joint2', 'right_joint3', 'right_joint4',
                'right_joint5', 'right_joint6', 'right_joint7'
            ]
            msg.position = self.current_left_joints + self.current_right_joints
            msg.velocity = left_speeds + right_speeds
            msg.effort = left_torques + right_torques
            self.joint_state_pub.publish(msg)
        except Exception as e:
            self.get_logger().error(f"Failed to publish joint states: {str(e)}")

    def publish_arm_states(self):
        """Publish the current state of each arm (0=idle, 1=moving)"""
        try:
            # Access movement flags with thread-safe lock
            with self._lock:
                left_state = Int32()
                left_state.data = 1 if self.left_arm_moving else 0
                self.left_arm_state_pub.publish(left_state)
                
                right_state = Int32()
                right_state.data = 1 if self.right_arm_moving else 0
                self.right_arm_state_pub.publish(right_state)
        except Exception as e:
            self.get_logger().error(f"Failed to publish arm states: {str(e)}")

    def check_position_reached(self, target_positions, arm_index, timeout=120.0):
        """Check if the robot has reached the target position"""
        start_time = time.time()
        threshold = math.radians(1.0)  # 1 degree threshold in radians
        
        while time.time() - start_time < timeout:
            try:
                # Access current positions with thread-safe lock
                with self._lock:
                    current_joints = self.current_left_joints if arm_index == 0 else self.current_right_joints
                
                all_reached = all(abs(target - current) <= threshold 
                            for target, current in zip(target_positions, current_joints))
                if all_reached:
                    return True
                
                time.sleep(0.1)
                
            except Exception as e:
                self.get_logger().error(f"Position check error: {str(e)}")
                return False
        
        return False

    def execute_trajectory(self, points, arm_index):
        """Execute a sequence of trajectory points for the specified arm"""
        arm_name = "left" if arm_index == 0 else "right"
        
        for i, point in enumerate(points):
            self.get_logger().info(f"Executing {arm_name} arm trajectory point {i+1}/{len(points)}")
            
            command = {
                'rax': list(point.positions[:7]),
                'eax': [0.0] * 7
            }
            
            v2000 = {
                'tcpMS': 500.0,
                'oriRadS': 500.0,
                'extMS': 2000.0,
                'extRadS': 500.0
            }
            
            ret = gene.MC_MoveAbsJ(self.robot_handle, command, v2000, arm_index)
            self.get_logger().info(f"{arm_name} arm movement {i+1} result: {ret}")
            
            if not self.check_position_reached(command['rax'], arm_index):
                self.get_logger().warning(f"{arm_name} arm movement {i+1} timeout or failed to reach target")
                break
            
            time.sleep(0.1)  # Small delay between points

    def left_arm_callback(self, msg):
        """Handle trajectory commands for left arm"""
        with self._lock:
            if self.left_arm_moving:
                self.get_logger().warning("Left arm is already executing a trajectory, ignoring new command")
                return
            self.left_arm_moving = True
        
        # Start trajectory execution in a separate thread
        threading.Thread(target=self._execute_trajectory_thread, args=(msg.points, 0)).start()

    def right_arm_callback(self, msg):
        """Handle trajectory commands for right arm"""
        with self._lock:
            if self.right_arm_moving:
                self.get_logger().warning("Right arm is already executing a trajectory, ignoring new command")
                return
            self.right_arm_moving = True
        
        # Start trajectory execution in a separate thread
        threading.Thread(target=self._execute_trajectory_thread, args=(msg.points, 1)).start()

    def _execute_trajectory_thread(self, points, arm_index):
        """Execute trajectory in a separate thread and handle cleanup"""
        try:
            if len(points) > 0:
                self.get_logger().info(f"Starting threaded trajectory execution for {'left' if arm_index == 0 else 'right'} arm with {len(points)} points")
                self.execute_trajectory(points, arm_index)
        except Exception as e:
            self.get_logger().error(f"Threaded trajectory execution error: {str(e)}")
        finally:
            # Reset movement flag with thread-safe lock
            with self._lock:
                if arm_index == 0:
                    self.left_arm_moving = False
                else:
                    self.right_arm_moving = False

    def __del__(self):
        """Clean up resources"""
        if hasattr(self, 'robot_handle') and self.robot_handle is not None:
            pass

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DualArmRobot()
        rclpy.spin(node)
    except Exception as e:
        if node is not None:
            node.get_logger().error(f"Error in node: {str(e)}")
        else:
            print(f"Error before node creation: {str(e)}")
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()