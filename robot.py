
import time
import cv2
from typing import Optional
import numpy as np
from requests import options
from scipy import ndimage
from scipy.optimize import fsolve
from scipy.spatial.transform import Rotation as R
from tkinter import *
import os 
import math
import apriltag
from threading import Thread


"""Import Boston Dynamics libraries"""
import bosdyn.client
import bosdyn.client.util
from bosdyn.api import image_pb2, basic_command_pb2
from bosdyn.api import manipulation_api_pb2, gripper_camera_param_pb2
from bosdyn.api.spot import robot_command_pb2 as spot_command_pb2
from bosdyn.client.robot_command import RobotCommandBuilder as CmdBuilder

from bosdyn.client.image import ImageClient, build_image_request
from bosdyn.client.manipulation_api_client import ManipulationApiClient
from bosdyn.client.gripper_camera_param import GripperCameraParamClient
from bosdyn.client.robot_command import \
    RobotCommandBuilder, RobotCommandClient, \
        block_until_arm_arrives, block_for_trajectory_cmd, blocking_stand, blocking_selfright
from bosdyn.client.math_helpers import SE3Pose, Quat
from bosdyn.client.math_helpers import SE2Pose as bdSE2Pose
from bosdyn.client.math_helpers import SE3Pose as bdSE3Pose
import bosdyn.client.math_helpers as math_helpers
from bosdyn.client import frame_helpers
from bosdyn.client.frame_helpers import (BODY_FRAME_NAME, 
                                         VISION_FRAME_NAME, 
                                         HAND_FRAME_NAME,
                                         ODOM_FRAME_NAME,
                                         GRAV_ALIGNED_BODY_FRAME_NAME,
                                         get_se2_a_tform_b,
                                         get_vision_tform_body,
                                         get_a_tform_b,
                                         get_odom_tform_body)

import bosdyn.api.power_pb2 as PowerServiceProto
import bosdyn.api.robot_state_pb2 as robot_state_proto
import bosdyn.client.util
from bosdyn.api import arm_command_pb2, geometry_pb2, robot_command_pb2, \
    world_object_pb2, synchronized_command_pb2
from bosdyn.client import ResponseError, RpcError, create_standard_sdk
from bosdyn.client.async_tasks import AsyncPeriodicQuery
from bosdyn.client.estop import EstopClient, EstopEndpoint, EstopKeepAlive
from bosdyn.client.exceptions import TimedOutError as RobotRpcTimedOutError
from bosdyn.client.lease import Error as LeaseBaseError
from bosdyn.client.lease import LeaseClient, LeaseKeepAlive
from bosdyn.client.power import PowerClient
from bosdyn.client.robot_command import RobotCommandBuilder, RobotCommandClient
from bosdyn.client.robot_state import RobotStateClient
from bosdyn.client.world_object import WorldObjectClient
from bosdyn.util import duration_str, format_metric, secs_to_hms, seconds_to_duration
from bosdyn.client import ResponseError, RpcError, create_standard_sdk

from bosdyn.client.robot_command import (RobotCommandClient, RobotCommandStreamingClient,
                                         blocking_stand, blocking_sit)
from bosdyn.client.robot_state import RobotStateStreamingClient
import torch
from PIL import Image

from constants import DEFAULT_K_Q_P, DEFAULT_K_QD_P, DOF, ORDERED_DOF_NAMES
from joint_api_helper import JointAPIInterface
from hand_apriltag import (validate_tag_request, make_hand_tag_detector,
                           decode_hand_image, camera_tag_pose)
from camera_tag_pose import CameraPoseUnavailable
from camera_config import CAMERA_ADDRESSES, MAIN_CAMERA_ID, SECONDARY_CAMERA_ID
from camera_pose_fusion import MainCameraPoseFusion

from simulator.constants import SPOT_DEFAULT_JOINT_POS
# Hyperparameters for SPOT
VELOCITY_CMD_DURATION = 0.5  # seconds
COMMAND_INPUT_RATE = 0.1
VELOCITY_HAND_NORMALIZED = 0.5  # normalized hand velocity [0,1]
VELOCITY_ANGULAR_HAND = 1.0  # rad/sec

ROTATION_ANGLE = {
    'back_fisheye_image': 0,
    'frontleft_fisheye_image': -78,
    'frontright_fisheye_image': -102,
    'left_fisheye_image': 0,
    'right_fisheye_image': 180,
    'hand_color_image': 0
}

# Hyperparameters for RL for SPOT
DEFAULT_X = 2.0
DEFAULT_ANGLE = np.pi

# IsaacLab evaluates ReLIC at 100 Hz: 200 Hz physics with a low-level
# decimation of two.  Preserve that cadence on the physical robot.
RELIC_CONTROL_PERIOD_S = 0.010
RELIC_LEG_ACTION_SCALE = 0.2
RELIC_ACTION_DIM = 12
RELIC_ARM_ACTION_DIM = 7
RELIC_LEG_ACTION_DIM = 12
RELIC_BASE_HEIGHT_COMMAND = 0.55

# Names and ordering used by the pretrained ReLIC policy.  The 19-D state
# fields use IsaacLab's articulation order, whereas ReLIC's 12-D output is
# grouped by joint type (four hx, four hy, then four knees).
RELIC_OBSERVATION_JOINT_NAMES = (
    "arm_sh0",
    "fl_hx", "fr_hx", "hl_hx", "hr_hx",
    "arm_sh1",
    "fl_hy", "fr_hy", "hl_hy", "hr_hy",
    "arm_el0",
    "fl_kn", "fr_kn", "hl_kn", "hr_kn",
    "arm_el1", "arm_wr0", "arm_wr1", "arm_f1x",
)
RELIC_ARM_JOINT_NAMES = (
    "arm_sh0", "arm_sh1", "arm_el0", "arm_el1", "arm_wr0", "arm_wr1", "arm_f1x",
)
RELIC_LEG_ACTION_JOINT_NAMES = (
    "fl_hx", "fr_hx", "hl_hx", "hr_hx",
    "fl_hy", "fr_hy", "hl_hy", "hr_hy",
    "fl_kn", "fr_kn", "hl_kn", "hr_kn",
)

"""
Helper functions
"""
def pixel_format_type_strings():
    names = image_pb2.Image.PixelFormat.keys()
    return names[1:]


def pixel_format_string_to_enum(enum_string):
    return dict(image_pb2.Image.PixelFormat.items()).get(enum_string)


def hand_image_resolution(gripper_param_client, resolution):
    camera_mode = None
    if resolution is not None:
        if resolution == '640x480':
            camera_mode = gripper_camera_param_pb2.GripperCameraParams.MODE_640_480
        elif resolution == '1280x720':
            camera_mode = gripper_camera_param_pb2.GripperCameraParams.MODE_1280_720
        elif resolution == '1920x1080':
            camera_mode = gripper_camera_param_pb2.GripperCameraParams.MODE_1920_1080
        elif resolution == '3840x2160':
            camera_mode = gripper_camera_param_pb2.GripperCameraParams.MODE_3840_2160
        elif resolution == '4096x2160':
            camera_mode = gripper_camera_param_pb2.GripperCameraParams.MODE_4096_2160
        elif resolution == '4208x3120':
            camera_mode = gripper_camera_param_pb2.GripperCameraParams.MODE_4208_3120

    request = gripper_camera_param_pb2.GripperCameraParamRequest(
        params=gripper_camera_param_pb2.GripperCameraParams(camera_mode=camera_mode))
    response = gripper_param_client.set_camera_params(request)



class SPOT:
    def __init__(self, options):
		# Create robot object with an image client.
        sdk = bosdyn.client.create_standard_sdk('rl_policy_deployment')
        # Register the non-standard api clients
        sdk.register_service_client(RobotCommandStreamingClient)
        sdk.register_service_client(RobotStateStreamingClient)

        self.robot = sdk.create_robot(options.hostname)
        bosdyn.client.util.authenticate(self.robot)
        self.robot.sync_with_directory()
        self.robot.time_sync.wait_for_sync()
        
        
    
        self.gripper_param_client = self.robot.ensure_client(\
            GripperCameraParamClient.default_service_name)
        # Optionally set the resolution of the hand camera
        if hasattr(options, 'resolution') and 'hand_color_image' in options.image_sources:
            hand_image_resolution(self.gripper_param_client, options.resolution)
        
        if hasattr(options, 'image_service'):
            self.image_client = self.robot.ensure_client(options.image_service)
        else:
            self.image_client = self.robot.ensure_client(ImageClient.default_service_name)
        
        self.image_source_names = [
            src.name for src in self.image_client.list_image_sources() if
            (src.image_type == image_pb2.ImageSource.IMAGE_TYPE_VISUAL and 'depth' not in src.name)
        ]
        self.image_source_names.append("hand_color_image")
        # Clients
        self.state_client = self.robot.ensure_client(RobotStateClient.default_service_name)
        self.lease_client = self.robot.ensure_client(bosdyn.client.lease.LeaseClient.default_service_name)
        
        self.command_client = self.robot.ensure_client(RobotCommandClient.default_service_name)
        self.world_object_client = self.robot.ensure_client(WorldObjectClient.default_service_name)
        
        
        # Joint-level control API
        self.joint_api_interface = JointAPIInterface(self.robot, DOF.N_DOF)
        # The robot state streaming client will allow us to get the robot's joint and imu information.
        self.robot_state_streaming_client = self.robot.ensure_client(
            RobotStateStreamingClient.default_service_name)

        self.command_client = self.robot.ensure_client(RobotCommandClient.default_service_name)
        self.command_streaming_client = self.robot.ensure_client(
            RobotCommandStreamingClient.default_service_name)
        
        # Verification before the formal task
        assert self.robot.has_arm(), 'Robot requires an arm to run this example.'
        # Verify the robot is not estopped and that an external application has registered and holds
        # an estop endpoint.
        assert not self.robot.is_estopped(), 'Robot is estopped. Please use an external E-Stop client, ' \
                                        'such as the estop SDK example, to configure E-Stop.'

        # Handle sim-real gap
        self.real2sim_mapped = False
        self.sim2real_mapped = False
        self.state_thread = None
        self.activate_thread = None

        # State streaming may run in a dry run, but moving hardware through
        # joint control must be an explicit choice at the command line.
        self.enable_joint_commands = getattr(options, "enable_joint_commands", False)
        if not self.enable_joint_commands:
            self.robot.logger.warning(
                "ReLIC joint command transmission is disabled. "
                "Use --enable-joint-commands only after verifying the dry run."
            )
    """Section I: Fundamental functionalities"""
    def estop(self):
        # Legacy name: this requests self-right, NOT an emergency stop.
        self.self_right()

    def self_right(self):
        """Request the SDK's full-body recovery and wait for completion."""
        blocking_selfright(self.command_client, timeout_sec=10)
    
    def sit(self):
        """Command the robot to sit"""
        blocking_sit(self.command_client, timeout_sec=10)
    
    def lease_alive(self):
        self._lease_alive = bosdyn.client.lease.LeaseKeepAlive(\
            self.lease_client, must_acquire=True, return_at_exit=True)
        return self._lease_alive
    def lease_return(self):
        self._lease_alive.shutdown()
        self._lease_alive = None
        return self._lease_alive
    def power_on_stand(self):
        # Power on the robot
        self.robot.power_on(timeout_sec=20)
        assert self.robot.is_powered_on(), 'Robot power on failed.'

        
        blocking_stand(self.command_client, timeout_sec=10)
        self.robot.logger.info('Robot standing.')
        # Command the robot to open its gripper
        robot_command = RobotCommandBuilder.claw_gripper_open_fraction_command(1)

        # Send the trajectory to the robot.
        cmd_id = self.command_client.robot_command(robot_command)

        time.sleep(3)
    def get_walking_params(self, max_linear_vel, max_rotation_vel):
        max_vel_linear = geometry_pb2.Vec2(x=max_linear_vel, y=max_linear_vel)
        max_vel_se2 = geometry_pb2.SE2Velocity(linear=max_vel_linear,
                                            angular=max_rotation_vel)
        vel_limit = geometry_pb2.SE2VelocityLimit(max_vel=max_vel_se2)
        params = RobotCommandBuilder.mobility_params()
        params.vel_limit.CopyFrom(vel_limit)
        return params
    def _start_robot_command(self, desc, command_proto, end_time_secs=None):

        def _start_command():
            self.command_client.robot_command(command=command_proto,
                                                     end_time_secs=end_time_secs)

        self._try_grpc(desc, _start_command)
    def _try_grpc(self, desc, thunk):
        try:
            return thunk()
        except (ResponseError, RpcError, LeaseBaseError) as err:
            print(f'Failed {desc}: {err}')
            return None
    @property
    def robot_state(self):
        """Get latest robot state proto."""
        return self.state_client.get_robot_state()
    
    def get_desired_angle(self, xhat):
        """Compute heading based on the vector from robot to object."""
        zhat = [0.0, 0.0, 1.0]
        yhat = np.cross(zhat, xhat)
        mat = np.array([xhat, yhat, zhat]).transpose()
        return Quat.from_matrix(mat).to_yaw()
    
    def stand(self):
        """The function to stand still at the current height"""
        blocking_stand(self.command_client, timeout_sec=10)
        
    def power_off(self):
        # Power off the robot
        self.robot.power_off()
        assert not self.robot.is_powered_on(), 'Robot power off failed.'
    
    
    """Section II: Image services"""
    def list_image_sources(self):
        image_sources = self.image_client.list_image_sources()
        print('Image sources:')
        for source in image_sources:
            print('\t' + source.name)
    def rotate_image(self, img, source_name):
        img = ndimage.rotate(img, ROTATION_ANGLE[source_name])
        return img
    def capture_images(self, options):
        # Capture and save images to disk
        pixel_format = pixel_format_string_to_enum(options.pixel_format)
        image_request = [
            build_image_request(source, pixel_format=pixel_format)
            for source in options.image_sources
        ]
        image_responses = self.image_client.get_image(image_request)
        images = []
        image_extensions = []
        for image in image_responses:
            num_bytes = 1  # Assume a default of 1 byte encodings.
            if image.shot.image.pixel_format == image_pb2.Image.PIXEL_FORMAT_DEPTH_U16:
                dtype = np.uint16
                extension = '.png'
            else:
                if image.shot.image.pixel_format == image_pb2.Image.PIXEL_FORMAT_RGB_U8:
                    num_bytes = 3
                elif image.shot.image.pixel_format == image_pb2.Image.PIXEL_FORMAT_RGBA_U8:
                    num_bytes = 4
                elif image.shot.image.pixel_format == image_pb2.Image.PIXEL_FORMAT_GREYSCALE_U8:
                    num_bytes = 1
                elif image.shot.image.pixel_format == image_pb2.Image.PIXEL_FORMAT_GREYSCALE_U16:
                    num_bytes = 2
                dtype = np.uint8
                extension = '.jpg'

            img = np.frombuffer(image.shot.image.data, dtype=dtype)
            if image.shot.image.format == image_pb2.Image.FORMAT_RAW:
                try:
                    # Attempt to reshape array into a RGB rows X cols shape.
                    img = img.reshape((image.shot.image.rows, image.shot.image.cols, num_bytes))
                except ValueError:
                    # Unable to reshape the image data, trying a regular decode.
                    img = cv2.imdecode(img, -1)
            else:
                img = cv2.imdecode(img, -1)

            if options.auto_rotate:
                img = self.rotate_image(img, image.source.name)

            # Append the image to the list
            images.append(img)
            image_extensions.append(extension)
        # # Save the image from the GetImage request to the current directory with the filename
        # # matching that of the image source.
        # image_saved_path = image.source.name
        # image_saved_path = image_saved_path.replace(
        #     '/', '')  # Remove any slashes from the filename the image is saved at locally.
        # cv2.imwrite(image_saved_path + custom_tag + extension, img)
        return image_responses, images, image_extensions
    
    
    """
    Section III: Base movement services
    """
    def get_base_pose_se2(self, frame_name = ODOM_FRAME_NAME):
        # The function to get the robot's base pose in SE2
        robot_state = self.robot_state
        odom_T_base = frame_helpers.get_a_tform_b(\
            robot_state.kinematic_state.transforms_snapshot, frame_name, GRAV_ALIGNED_BODY_FRAME_NAME)
        return odom_T_base.get_closest_se2_transform()
        
    
    def send_velocity_command_se2(self, vx, vy, vtheta, exec_time = 1.0, build_on_command = None):
        # The function to send the se2 synchro velocity command to the robot
        move_cmd = RobotCommandBuilder.synchro_velocity_command(\
            v_x=vx, v_y=vy, v_rot=vtheta,\
            #params=self.get_walking_params(0.6, 1), \
            locomotion_hint=spot_command_pb2.LocomotionHint.HINT_TROT,
            build_on_command=build_on_command)
        cmd_id = self.command_client.robot_command(command=move_cmd,\
                            end_time_secs=time.time() + exec_time)
        # Wait until the robot reports that it is at the goal.
        # block_for_trajectory_cmd(self.command_client, cmd_id, timeout_sec=exec_time + 0.5)
    
    def _check_base_goal_error(self, x, y, theta, frame_name, position_tolerance=0.0):
        """Return (within tolerance, diagnostic); a failed state read is never accepted."""
        try:
            state = self.state_client.get_robot_state(timeout=1.0)
            pose = get_se2_a_tform_b(
                state.kinematic_state.transforms_snapshot, frame_name, BODY_FRAME_NAME)
            if pose is None:
                raise RuntimeError(f"Missing {frame_name}-to-body transform.")
            if not all(math.isfinite(value) for value in (pose.x, pose.y, pose.angle)):
                raise ValueError("Measured base pose contains non-finite values.")
            dx, dy = x - pose.x, y - pose.y
            distance_xy = math.hypot(dx, dy)
            yaw_error = math.atan2(math.sin(theta - pose.angle),
                                   math.cos(theta - pose.angle))
            diagnostic = (
                f"Final SE2 error in {frame_name} (goal - measured): "
                f"dx={dx:+.4f} m, dy={dy:+.4f} m, distance_xy={distance_xy:.4f} m, "
                f"yaw_error={yaw_error:+.4f} rad ({math.degrees(yaw_error):+.2f} deg).\n"
                f"Goal: x={x:.4f} m, y={y:.4f} m, yaw={math.degrees(theta):+.2f} deg.\n"
                f"Measured: x={pose.x:.4f} m, y={pose.y:.4f} m, yaw={math.degrees(pose.angle):+.2f} deg.")
            accepted = position_tolerance > 0 and distance_xy <= position_tolerance
            if accepted:
                print(f"Base approach timed out; continuing because XY error {distance_xy:.4f} m "
                      f"<= {position_tolerance:.4f} m (distance-only tolerance).\n{diagnostic}")
            return accepted, diagnostic
        except Exception as exc:
            return False, f"Final SE2 error unavailable ({type(exc).__name__}: {exc})."

    def send_pose_command_se2(self, x, y, theta, exec_time = 1.5, frame_name = ODOM_FRAME_NAME,
                              position_tolerance=0.0):
        """Send a base goal and wait for settled arrival; return its command ID.

        Blocked/cancelled commands and RPC failures always raise. After motion
        expiry, position_tolerance > 0 accepts a fresh final XY error within
        that distance (metres), without requiring heading/settled arrival.
        Zero retains strict SDK arrival checks. exec_time is the command expiry
        and the total time budget for sending/checking the command.
        A final diagnostic state read may add up to one second after a timeout;
        it does not extend or resend the motion command.
        """
        if not all(math.isfinite(v) for v in (x, y, theta, exec_time)) or exec_time <= 0:
            raise ValueError("Base target must be finite and exec_time must be positive.")
        if not math.isfinite(position_tolerance) or position_tolerance < 0:
            raise ValueError("position_tolerance must be finite and non-negative (metres).")
        move_cmd = RobotCommandBuilder.synchro_se2_trajectory_point_command(\
            goal_x=x, goal_y=y, goal_heading=theta, \
                frame_name=frame_name, \
                params=self.get_walking_params(0.6, 1)
            )
        deadline = time.monotonic() + exec_time
        try:
            cmd_id = self.command_client.robot_command(command=move_cmd,\
                                    end_time_secs=time.time() + exec_time, timeout=exec_time)
        except (TimeoutError, RobotRpcTimedOutError) as exc:
            exc.add_note(self._check_base_goal_error(x, y, theta, frame_name)[1])
            raise
        trajectory_status = basic_command_pb2.SE2TrajectoryCommand.Feedback
        command_status = basic_command_pb2.RobotCommandFeedbackStatus
        trajectory = None
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                accepted, diagnostic = self._check_base_goal_error(
                    x, y, theta, frame_name,
                    position_tolerance=position_tolerance if trajectory is not None else 0.0)
                if accepted:
                    return cmd_id
                message = (
                    f"Base did not reach and settle at its goal within {exec_time:g} s.\n"
                    + diagnostic)
                if trajectory is not None:
                    message += f"\nLast trajectory feedback:\n{trajectory}"
                raise TimeoutError(message)
            try:
                response = self.command_client.robot_command_feedback(cmd_id, timeout=remaining)
            except (TimeoutError, RobotRpcTimedOutError) as exc:
                exc.add_note(self._check_base_goal_error(x, y, theta, frame_name)[1])
                raise
            mobility = response.feedback.synchronized_feedback.mobility_command_feedback
            trajectory = mobility.se2_trajectory_feedback
            if trajectory.final_goal_status == trajectory_status.FINAL_GOAL_STATUS_BLOCKED:
                raise RuntimeError("Base trajectory is blocked; pre-grasp approach aborted.")
            if mobility.status not in (command_status.STATUS_UNKNOWN, command_status.STATUS_PROCESSING):
                message = "Base trajectory failed: " + command_status.Status.Name(mobility.status)
                if mobility.status == command_status.STATUS_COMMAND_TIMED_OUT:
                    accepted, diagnostic = self._check_base_goal_error(
                        x, y, theta, frame_name, position_tolerance)
                    if accepted:
                        return cmd_id
                    message += "\n" + diagnostic
                raise RuntimeError(message)
            if (mobility.status == command_status.STATUS_PROCESSING
                    and trajectory.status == trajectory_status.STATUS_STOPPED
                    and trajectory.body_movement_status == trajectory_status.BODY_STATUS_SETTLED):
                return cmd_id
            time.sleep(min(0.1, max(0.0, deadline - time.monotonic())))

    def send_pose_command_se2_body(self, x, y, theta, exec_time=1.5, reference_frame = ODOM_FRAME_NAME,
                                   position_tolerance=0.0):
        """Move to an SE(2) goal relative to the current body heading.

        x is forward, y is left (metres), and theta is counterclockwise (radians).
        As in the SDK's body-relative trajectory helper, use the body's planar
        pose from a fresh snapshot and fix the goal in odom before sending it.
        position_tolerance is forwarded to the fixed-frame sender; zero disables
        its distance-only timeout fallback.
        """
        if not all(math.isfinite(v) for v in (x, y, theta, exec_time)) or exec_time <= 0:
            raise ValueError("Body-relative target must be finite and exec_time must be positive.")
        if not math.isfinite(position_tolerance) or position_tolerance < 0:
            raise ValueError("position_tolerance must be finite and non-negative (metres).")
        state = self.state_client.get_robot_state(timeout=exec_time)
        odom_T_body = get_se2_a_tform_b(
            state.kinematic_state.transforms_snapshot, reference_frame, BODY_FRAME_NAME)
        if odom_T_body is None:
            raise RuntimeError("Robot state lacks the odom-to-body transform; base approach aborted.")
        odom_T_goal = odom_T_body * bdSE2Pose(x, y, theta)
        return self.send_pose_command_se2(
            x=odom_T_goal.x, y=odom_T_goal.y, theta=odom_T_goal.angle,
            exec_time=exec_time, frame_name=reference_frame, position_tolerance=position_tolerance)

    
    """Section IV: Arm services"""
    def get_hand_pose(self, reference_frame = BODY_FRAME_NAME):
        # Get the pose of the hand in the body frame
        robot_state = self.robot_state
        hand_T_body = frame_helpers.get_a_tform_b(\
            robot_state.kinematic_state.transforms_snapshot, reference_frame, HAND_FRAME_NAME)
        return hand_T_body
    def get_hand_pose_se2(self, reference_frame = BODY_FRAME_NAME):
        # Get the pose of the hand in the body frame
        robot_state = self.state_client.get_robot_state()
        hand_T_body = frame_helpers.get_a_tform_b(\
            robot_state.kinematic_state.transforms_snapshot, reference_frame, HAND_FRAME_NAME)
        return hand_T_body.get_closest_se2_transform()
    
    def open_gripper(self):
        # Open the gripper
        # Command the robot to open its gripper
        robot_command = RobotCommandBuilder.claw_gripper_open_fraction_command(1)
        # Send the trajectory to the robot.
        cmd_id = self.command_client.robot_command(robot_command)
        time.sleep(0.5)
        
    def close_gripper(self):
        # Close the gripper
        # Command the robot to close its gripper
        robot_command = RobotCommandBuilder.claw_gripper_open_fraction_command(0)
        cmd_id = self.command_client.robot_command(robot_command)
        time.sleep(0.5)
    
    def make_arm_joint_freeze_command(self):
        return RobotCommandBuilder.arm_joint_freeze_command()
    
    def get_arm_joint_angles(self):
        # Get the current arm joint angles
        robot_state = self.state_client.get_robot_state()
        joint_angles = robot_state.kinematic_state.joint_states
        arm_joint_angles = []
        joint_name_list = ["arm0.sh0", "arm0.sh1", "arm0.el0", "arm0.el1", "arm0.wr0", "arm0.wr1", "arm0.f1x"]
        for joint_angle in joint_angles:
            if joint_angle.name in joint_name_list:
                arm_joint_angles.append(joint_angle.position.value)
        return arm_joint_angles
    def make_robot_arm_joint_control_command(self, arm_joint_traj):
        """ Helper function to create a RobotCommand from an ArmJointTrajectory.
            The returned command will be a SynchronizedCommand with an ArmJointMoveCommand
            filled out to follow the passed in trajectory. """

        joint_move_command = arm_command_pb2.ArmJointMoveCommand.Request(trajectory=arm_joint_traj)
        arm_command = arm_command_pb2.ArmCommand.Request(arm_joint_move_command=joint_move_command)
        sync_arm = synchronized_command_pb2.SynchronizedCommand.Request(arm_command=arm_command)
        arm_sync_robot_cmd = robot_command_pb2.RobotCommand(synchronized_command=sync_arm)
        return RobotCommandBuilder.build_synchro_command(arm_sync_robot_cmd)
    def make_robot_arm_joint_command_displacement(self, displacement):
        """ Helper function to create a RobotCommand from an ArmJointTrajectory.
            However, the trajectory is specified as a displacement. """
        joint_angles = self.get_arm_joint_angles()
        arm_joint_target = torch.tensor(joint_angles) + displacement.squeeze()
        sh0 = arm_joint_target[0]
        sh1 = arm_joint_target[1]
        el0 = arm_joint_target[2]
        el1 = arm_joint_target[3]
        wr0 = arm_joint_target[4]
        wr1 = arm_joint_target[5]

        traj_point = RobotCommandBuilder.create_arm_joint_trajectory_point(
            sh0, sh1, el0, el1, wr0, wr1)
        arm_joint_traj = arm_command_pb2.ArmJointTrajectory(points=[traj_point])
        
        joint_move_command = arm_command_pb2.ArmJointMoveCommand.Request(trajectory=arm_joint_traj)
        arm_command = arm_command_pb2.ArmCommand.Request(arm_joint_move_command=joint_move_command)
        sync_arm = synchronized_command_pb2.SynchronizedCommand.Request(arm_command=arm_command)
        arm_sync_robot_cmd = robot_command_pb2.RobotCommand(synchronized_command=sync_arm)
        return RobotCommandBuilder.build_synchro_command(arm_sync_robot_cmd)
    
    def arm_joint_control(self, joint_positions):
        # Control the arm joints by specifying the desired joint positions
        sh0 = joint_positions[0]
        sh1 = joint_positions[1]
        el0 = joint_positions[2]
        el1 = joint_positions[3]
        wr0 = joint_positions[4]
        wr1 = joint_positions[5]

        traj_point = RobotCommandBuilder.create_arm_joint_trajectory_point(
            sh0, sh1, el0, el1, wr0, wr1)
        arm_joint_traj = arm_command_pb2.ArmJointTrajectory(points=[traj_point])
        # Make a RobotCommand
        command = self.make_robot_arm_joint_control_command(arm_joint_traj)

        # Send the request
        cmd_id = self.command_client.robot_command(command)
        self.robot.logger.info('Moving arm to grasp position.')
        
    def arm_control_wasd(self):
        # Print helper messages
        print("[wasd]: Radial/Azimuthal control")
        print("[rf]: Up/Down control")
        print("[uo]: X-axis rotation control")
        print("[ik]: Y-axis rotation control")
        print("[jl]: Z-axis rotation control")
        # Use tk to read user input and adjust arm poses
        root = Tk()

        root.bind("<KeyPress>", self.arm_control)
        root.mainloop()
    
    def arm_control(self, event):
        # Control arm by sending commands
        if event.keysym =='w':
            self._move_out()
        elif event.keysym == 's':
            self._move_in()
        elif event.keysym == 'a':
            self._rotate_ccw()
        elif event.keysym == 'd':
            self._rotate_cw()
        elif event.keysym == 'r':
            self._move_up()
        elif event.keysym == 'f':
            self._move_down()
        elif event.keysym == 'i':
            self._rotate_plus_ry()
        elif event.keysym == 'k':
            self._rotate_minus_ry()
        elif event.keysym == 'u':
            self._rotate_plus_rx()
        elif event.keysym == 'o':
            self._rotate_minus_ry()
        elif event.keysym == 'j':
            self._rotate_plus_rz()
        elif event.keysym == 'l':
            self._rotate_minus_rz()
        elif event.keysym == 'g':
            self._arm_stow()
    def _arm_stow(self, timeout_sec=3.0):
        stow = RobotCommandBuilder.arm_stow_command()

        # Issue the command via the RobotCommandClient
        stow_command_id = self.command_client.robot_command(stow)

        return block_until_arm_arrives(self.command_client, stow_command_id, timeout_sec)
        
    def _move_out(self):
        self._arm_cylindrical_velocity_cmd_helper('move_out', v_r=VELOCITY_HAND_NORMALIZED)

    def _move_in(self):
        self._arm_cylindrical_velocity_cmd_helper('move_in', v_r=-VELOCITY_HAND_NORMALIZED)

    def _rotate_ccw(self):
        self._arm_cylindrical_velocity_cmd_helper('rotate_ccw', v_theta=VELOCITY_HAND_NORMALIZED)

    def _rotate_cw(self):
        self._arm_cylindrical_velocity_cmd_helper('rotate_cw', v_theta=-VELOCITY_HAND_NORMALIZED)

    def _move_up(self):
        self._arm_cylindrical_velocity_cmd_helper('move_up', v_z=VELOCITY_HAND_NORMALIZED)

    def _move_down(self):
        self._arm_cylindrical_velocity_cmd_helper('move_down', v_z=-VELOCITY_HAND_NORMALIZED)

    def _rotate_plus_rx(self):
        self._arm_angular_velocity_cmd_helper('rotate_plus_rx', v_rx=VELOCITY_ANGULAR_HAND)

    def _rotate_minus_rx(self):
        self._arm_angular_velocity_cmd_helper('rotate_minus_rx', v_rx=-VELOCITY_ANGULAR_HAND)

    def _rotate_plus_ry(self):
        self._arm_angular_velocity_cmd_helper('rotate_plus_ry', v_ry=VELOCITY_ANGULAR_HAND)

    def _rotate_minus_ry(self):
        self._arm_angular_velocity_cmd_helper('rotate_minus_ry', v_ry=-VELOCITY_ANGULAR_HAND)

    def _rotate_plus_rz(self):
        self._arm_angular_velocity_cmd_helper('rotate_plus_rz', v_rz=VELOCITY_ANGULAR_HAND)

    def _rotate_minus_rz(self):
        self._arm_angular_velocity_cmd_helper('rotate_minus_rz', v_rz=-VELOCITY_ANGULAR_HAND)

    def _arm_cylindrical_velocity_cmd_helper(self, desc='', v_r=0.0, v_theta=0.0, v_z=0.0):
        """ Helper function to build a arm velocity command from unitless cylindrical coordinates.

        params:
        + desc: string description of the desired command
        + v_r: normalized velocity in R-axis to move hand towards/away from shoulder in range [-1.0,1.0]
        + v_theta: normalized velocity in theta-axis to rotate hand clockwise/counter-clockwise around the shoulder in range [-1.0,1.0]
        + v_z: normalized velocity in Z-axis to raise/lower the hand in range [-1.0,1.0]

        """
        # Build the linear velocity command specified in a cylindrical coordinate system
        cylindrical_velocity = arm_command_pb2.ArmVelocityCommand.CylindricalVelocity()
        cylindrical_velocity.linear_velocity.r = v_r
        cylindrical_velocity.linear_velocity.theta = v_theta
        cylindrical_velocity.linear_velocity.z = v_z

        arm_velocity_command = arm_command_pb2.ArmVelocityCommand.Request(
            cylindrical_velocity=cylindrical_velocity,
            end_time=self.robot.time_sync.robot_timestamp_from_local_secs(time.time() +
                                                                           VELOCITY_CMD_DURATION))

        self._arm_velocity_cmd_helper(arm_velocity_command=arm_velocity_command, desc=desc)

    def _arm_angular_velocity_cmd_helper(self, desc='', v_rx=0.0, v_ry=0.0, v_rz=0.0):
        """ Helper function to build a arm velocity command from angular velocities measured with respect
            to the odom frame, expressed in the hand frame.

        params:
        + desc: string description of the desired command
        + v_rx: angular velocity about X-axis in units rad/sec
        + v_ry: angular velocity about Y-axis in units rad/sec
        + v_rz: angular velocity about Z-axis in units rad/sec

        """
        # Specify a zero linear velocity of the hand. This can either be in a cylindrical or Cartesian coordinate system.
        cylindrical_velocity = arm_command_pb2.ArmVelocityCommand.CylindricalVelocity()

        # Build the angular velocity command of the hand
        angular_velocity_of_hand_rt_odom_in_hand = geometry_pb2.Vec3(x=v_rx, y=v_ry, z=v_rz)

        arm_velocity_command = arm_command_pb2.ArmVelocityCommand.Request(
            cylindrical_velocity=cylindrical_velocity,
            angular_velocity_of_hand_rt_odom_in_hand=angular_velocity_of_hand_rt_odom_in_hand,
            end_time=self.robot.time_sync.robot_timestamp_from_local_secs(time.time() +
                                                                           VELOCITY_CMD_DURATION))

        self._arm_velocity_cmd_helper(arm_velocity_command=arm_velocity_command, desc=desc)

    def _arm_velocity_cmd_helper(self, arm_velocity_command, desc=''):

        # Build synchronized robot command
        robot_command = robot_command_pb2.RobotCommand()
        robot_command.synchronized_command.arm_command.arm_velocity_command.CopyFrom(
            arm_velocity_command)

        self._start_robot_command(desc, robot_command,
                                  end_time_secs=time.time() + VELOCITY_CMD_DURATION)
    
    """Extra section: AprilTag services"""
    def pregrasp_location_apriltag(self, max_attempts = 10000, option = "image_service"):
        '''Move the robot to the object labeled by apriltag.'''
        attempts = 0
        if option != "image_service" and option != "world_object_service":
            raise ValueError("Invalid option. Must be 'image_service' or 'world_object_service'.")
        
        # Attempt to detect the apriltag & move towards it
        while attempts <= max_attempts:
            detected_fiducial = False
            fiducial_rt_world = None
            if option == "world_object_service":
                # Get the first fiducial object Spot detects with the world object service.
                fiducial = self.get_fiducial_objects()
                if fiducial is not None:
                    vision_tform_fiducial = get_a_tform_b(
                        fiducial.transforms_snapshot, VISION_FRAME_NAME,
                        fiducial.apriltag_properties.frame_name_fiducial).to_proto()
                    if vision_tform_fiducial is not None:
                        detected_fiducial = True
                        fiducial_rt_world = vision_tform_fiducial.position
            else:
                # Detect the april tag in the images from Spot using the apriltag library.
                bboxes, source_name, camera_tform_body, body_tform_world, intrinsics = self.image_to_bounding_box()
                if bboxes:
                    self._previous_source = source_name
                    (tvec, _, source_name) = self.pixel_coords_to_camera_coords(
                        bboxes, intrinsics, source_name)
                    vision_tform_fiducial_position = self.compute_fiducial_in_world_frame(tvec,\
                            camera_tform_body, body_tform_world)
                    fiducial_rt_world = geometry_pb2.Vec3(x=vision_tform_fiducial_position[0],
                                                          y=vision_tform_fiducial_position[1],
                                                          z=vision_tform_fiducial_position[2])
                    detected_fiducial = True

            if detected_fiducial:
                # Go to the tag and stop within a certain distance
                self.go_to_tag(fiducial_rt_world, tag_offset = 1 - 0.3)
                break
            else:
                print('No fiducials found')

            attempts += 1  #increment attempts at finding a fiducial
    ## Find the AprilTag fiducial. 
    # Option 1: Find the AprilTag using world-object service
    def get_fiducial_objects(self):
        """Get all fiducials that Spot detects with its perception system."""
        # Get all fiducial objects (an object of a specific type).
        request_fiducials = [world_object_pb2.WORLD_OBJECT_APRILTAG]
        fiducial_objects = self.world_object_client.list_world_objects(
            object_type=request_fiducials).world_objects
        if len(fiducial_objects) > 0:
            # Return the first detected fiducial.
            return fiducial_objects[0]
        # Return none if no fiducials are found.
        return None
    # Option 2: Use the pre-built service provided by image clients
    def image_to_bounding_box(self):
        """Determine which camera source has a fiducial.
           Return the bounding box of the first detected fiducial."""
        # Iterate through all six camera sources to check for a fiducial
        for source_name in self.image_source_names:
            # Get the image from the source camera.
            img_req = build_image_request(source_name, quality_percent=100,
                                          image_format=image_pb2.Image.FORMAT_RAW)
            image_response = self.image_client.get_image([img_req])
            camera_tform_body = get_a_tform_b(image_response[0].shot.transforms_snapshot,
                                                    image_response[0].shot.frame_name_image_sensor,
                                                    BODY_FRAME_NAME)
            body_tform_world = get_a_tform_b(image_response[0].shot.transforms_snapshot,
                                                   BODY_FRAME_NAME, VISION_FRAME_NAME)

            # Camera intrinsics for the given source camera.
            intrinsics = image_response[0].source.pinhole.intrinsics
            width = image_response[0].shot.image.cols
            height = image_response[0].shot.image.rows

            # detect given fiducial in image and return the bounding box of it
            bboxes = self.detect_fiducial_in_image(image_response[0].shot.image, (width, height),
                                                   source_name)
            if bboxes:
                print(f'Found bounding box for {source_name}')
                return bboxes, source_name, camera_tform_body, body_tform_world, intrinsics
            else:
                self._tag_not_located = True
                print(f'Failed to find bounding box for {source_name}')
        return [], None, None, None, None

    def detect_fiducial_in_image(self, image, dim, source_name, visualization=True):
        """Detect the fiducial within a single image and return its bounding box."""
        image_grey = np.array(
            Image.frombytes('P', (int(dim[0]), int(dim[1])), data=image.data, decoder_name='raw'))

        #Rotate each image such that it is upright
        image_grey = self.rotate_image(image_grey, source_name)

        #Make the image greyscale to use bounding box detections
        options = apriltag.DetectorOptions(families="tag36h11")
        detector = apriltag.Detector(options)
        detections = detector.detect(image_grey)

        bboxes = []
        for i in range(len(detections)):
            # Draw the bounding box detection in the image.
            (ptA, ptB, ptC, ptD) = detections[i].corners
            bbox = np.array([ptA, ptB, ptC, ptD])
            ptB = (int(ptB[0]), int(ptB[1]))
            ptC = (int(ptC[0]), int(ptC[1]))
            ptD = (int(ptD[0]), int(ptD[1]))
            ptA = (int(ptA[0]), int(ptA[1]))
            
            cv2.polylines(image_grey, [np.int32(bbox)], True, (1, 0, 0), 2)
            bboxes.append(bbox)

        if visualization:
            cv2.imshow(f'Fiducial Detection - {source_name}', image_grey)
            # Visualize the bboxes
            cv2.waitKey(0)
        return bboxes

    def bbox_to_image_object_pts(self, bbox):
        """Determine the object points and image points for the bounding box.
           The origin in object coordinates = top left corner of the fiducial.
           Order both points sets following: (TL,TR, BL, BR)"""
        fiducial_height_and_width = 146  #mm
        obj_pts = np.array([[0, 0], [fiducial_height_and_width, 0], [0, fiducial_height_and_width],
                            [fiducial_height_and_width, fiducial_height_and_width]],
                           dtype=np.float32)
        #insert a 0 as the third coordinate (xyz)
        obj_points = np.insert(obj_pts, 2, 0, axis=1)

        #['lb-rb-rt-lt']
        img_pts = np.array([[bbox[3][0], bbox[3][1]], [bbox[2][0], bbox[2][1]],
                            [bbox[0][0], bbox[0][1]], [bbox[1][0], bbox[1][1]]], dtype=np.float32)
        return obj_points, img_pts
    
    def make_camera_matrix(self, ints):
        """Transform the ImageResponse proto intrinsics into a camera matrix."""
        camera_matrix = np.array([[ints.focal_length.x, ints.skew.x, ints.principal_point.x],
                                  [ints.skew.y, ints.focal_length.y, ints.principal_point.y],
                                  [0, 0, 1]])
        return camera_matrix
    
    def pixel_coords_to_camera_coords(self, bbox, intrinsics, source_name):
        """Compute transformation of 2d pixel coordinates to 3d camera coordinates."""
        camera = self.make_camera_matrix(intrinsics)
        # Track a triplet of (translation vector, rotation vector, camera source name)
        best_bbox = (None, None, source_name)
        # The best bounding box is considered the closest to the robot body.
        closest_dist = float('inf')

        for i in range(len(bbox)):
            obj_points, img_points = self.bbox_to_image_object_pts(bbox[i])
            _, rvec, tvec = cv2.solvePnP(obj_points, img_points, camera, np.zeros((5, 1)))

            dist = math.sqrt(float(tvec[0][0])**2 + float(tvec[1][0])**2 +
                             float(tvec[2][0])**2) / 1000.0
            if dist < closest_dist:
                closest_dist = dist
                best_bbox = (tvec, rvec, source_name)

        # Flag indicating if the best april tag been found/located
        self._tag_not_located = best_bbox[0] is None and best_bbox[1] is None
        return best_bbox
    
    def compute_fiducial_in_world_frame(self, tvec, camera_tform_body, body_tform_world):
        """Transform the tag position from camera coordinates to world coordinates."""
        fiducial_rt_camera_frame = np.array(
            [float(tvec[0][0]) / 1000.0,
             float(tvec[1][0]) / 1000.0,
             float(tvec[2][0]) / 1000.0])
        body_tform_fiducial = (camera_tform_body.inverse()).transform_point(
            fiducial_rt_camera_frame[0], fiducial_rt_camera_frame[1], fiducial_rt_camera_frame[2])
        fiducial_rt_world = body_tform_world.inverse().transform_point(
            body_tform_fiducial[0], body_tform_fiducial[1], body_tform_fiducial[2])
        return fiducial_rt_world
    
    ## Go to the tag by an offset
    def go_to_tag(self, fiducial_rt_world, tag_offset = 1.15):
        """Use the position of the april tag in vision world frame and command the robot."""
        # Compute the go-to point (offset by .5m from the fiducial position) and the heading at
        # this point.
        self._current_tag_world_pose, self._tag_angle_desired = self.offset_tag_pose(
            fiducial_rt_world, tag_offset)

        #Command the robot to go to the tag in kinematic odometry frame
        mobility_params = self.get_walking_params(0.5, 1.0)
        tag_cmd = RobotCommandBuilder.synchro_se2_trajectory_point_command(
            goal_x=self._current_tag_world_pose[0], goal_y=self._current_tag_world_pose[1],
            goal_heading=self._tag_angle_desired, frame_name=VISION_FRAME_NAME, params=mobility_params,
            body_height=0.0, locomotion_hint=spot_command_pb2.HINT_AUTO)
        end_time = 5.0
        
        #Issue the command to the robot
        self.command_client.robot_command(lease=None, command=tag_cmd,
                                                     end_time_secs=time.time() + end_time)
        # Feedback to check and wait until the robot is in the desired position or timeout
        start_time = time.time()
        current_time = time.time()
        while (not self.pregrasp_final_state() and current_time - start_time < end_time):
            time.sleep(.25)
            current_time = time.time()
        return
    
    def offset_tag_pose(self, object_rt_world, dist_margin=1.0):
        """Offset the go-to location of the fiducial and compute the desired heading."""
        robot_rt_world = get_vision_tform_body(self.robot_state.kinematic_state.transforms_snapshot)
        robot_to_object_ewrt_world = np.array(
            [object_rt_world.x - robot_rt_world.x, object_rt_world.y - robot_rt_world.y, 0])
        robot_to_object_ewrt_world_norm = robot_to_object_ewrt_world / np.linalg.norm(
            robot_to_object_ewrt_world)
        heading = self.get_desired_angle(robot_to_object_ewrt_world_norm)
        goto_rt_world = np.array([
            object_rt_world.x - robot_to_object_ewrt_world_norm[0] * dist_margin,
            object_rt_world.y - robot_to_object_ewrt_world_norm[1] * dist_margin
        ])
        return goto_rt_world, heading
    
    def pregrasp_final_state(self):
        """Check if the current robot state is within range of the fiducial position."""
        robot_state = get_vision_tform_body(self.robot_state.kinematic_state.transforms_snapshot)
        robot_angle = robot_state.rot.to_yaw()
        if self._current_tag_world_pose.size != 0:
            x_dist = abs(self._current_tag_world_pose[0] - robot_state.x)
            y_dist = abs(self._current_tag_world_pose[1] - robot_state.y)
            angle = abs(self._tag_angle_desired - robot_angle)
            if ((x_dist < 0.05) and (y_dist < 0.05) and (angle < 0.075)):
                return True
        return False
    """Extra section: custom long-horizon task"""
    def move_base_apriltag(self, tag_pose: SE3Pose, distance: SE3Pose):
        '''Move the robot's base to the specified AprilTag pose.'''
        pass

    def get_body_assist_stance_command(self):
        '''A assistive stance is used when manipulating heavy
        objects or interacting with the environment. 
        
        Returns: A body assist stance command'''
        body_control = spot_command_pb2.BodyControlParams(
            body_assist_for_manipulation=spot_command_pb2.BodyControlParams.
            BodyAssistForManipulation(enable_hip_height_assist=True, enable_body_yaw_assist=False))
        
        
        stand_command = CmdBuilder.synchro_stand_command(
            params=spot_command_pb2.MobilityParams(body_control=body_control))
        return stand_command
    
    def drag_arm_impedance(self, gripper_target_pose:bdSE3Pose, spot_body_velocity,
                                reference_frame = BODY_FRAME_NAME, duration_sec=4.0):
        '''
        Part I: Build up the arm impedance control cmd 
        '''
        stand_command = self.get_body_assist_stance_command()
        
        gripper_arm_cmd = robot_command_pb2.RobotCommand()
        gripper_arm_cmd.CopyFrom(stand_command)  # Make sure we keep adjusting the body for the arm
        impedance_cmd = gripper_arm_cmd.synchronized_command.arm_command.arm_impedance_command
        # Set up our root frame; task frame, and tool frame are set by default
        impedance_cmd.root_frame_name = reference_frame

        # Set up stiffness and damping matrices. 
        # Note: these are values obtained from Bosdyn's customer support
        # They claim that these values are used for the arm joint level control
        impedance_cmd.diagonal_stiffness_matrix.CopyFrom(
            geometry_pb2.Vector(values=[500, 500, 500, 60, 60, 60]))
        impedance_cmd.diagonal_damping_matrix.CopyFrom(
            geometry_pb2.Vector(values=[2.0, 2.0, 2.0, 0.55, 0.55, 0.55]))

        # Set up our `desired_tool` trajectory. This is where we want the tool to be with respect
        # to the task frame. The stiffness we set will drag the tool towards `desired_tool`.
        traj = impedance_cmd.task_tform_desired_tool
        pt1 = traj.points.add()
        pt1.time_since_reference.CopyFrom(seconds_to_duration(duration_sec))
        pt1.pose.CopyFrom(gripper_target_pose.to_proto())


        # Set the claw to apply force        
        gripper_arm_cmd = CmdBuilder.claw_gripper_close_command(gripper_arm_cmd) 
        # NOTE: in some places more claw pressure helps. The command below
        #       fails. Need to find alternatives.
        # robot_cmd.gripper_command.claw_gripper_command.maximum_torque = 8

        '''
        Part II: send the trajectory command based on the arm&gripper command
        '''
        '''
        # Execute the impedance command
        cmd_id = self.spot._robot_command_client.robot_command(gripper_arm_cmd)
        succeeded = block_until_arm_arrives(self.spot._robot_command_client, 
                                            cmd_id, self._log,
                                            timeout_sec=duration_sec)
        return succeeded
        '''
        drag_trajectory_params = self.get_walking_params(0.3, 0.5)
        vx, vy, vtheta = spot_body_velocity
        # The function to send the se2 synchro velocity command to the robot
        move_cmd = RobotCommandBuilder.synchro_velocity_command(\
            v_x=vx, v_y=vy, v_rot=vtheta,\
                params=drag_trajectory_params, build_on_command=gripper_arm_cmd)
        cmd_id = self.command_client.robot_command(command=move_cmd,\
                            end_time_secs=time.time() + duration_sec)
        # Wait until the robot reports that it is at the goal.
        block_for_trajectory_cmd(self.command_client, cmd_id, timeout_sec=duration_sec + 2.5)
    
    def estimate_obj_distance(self, image_depth_response, bbox):
        ## Estimate the distance to the target object by estimating the depth image
        # Depth is a raw bytestream
        cv_depth = np.frombuffer(image_depth_response.shot.image.data, dtype=np.uint16)
        cv_depth = cv_depth.reshape(image_depth_response.shot.image.rows,
                                    image_depth_response.shot.image.cols)
        
        # Visualize the depth image
        # cv2.applyColorMap() only supports 8-bit; 
        # convert from 16-bit to 8-bit and do scaling
        min_val = np.min(cv_depth)
        max_val = np.max(cv_depth)
        depth_range = max_val - min_val
        depth8 = (255.0 / depth_range * (cv_depth - min_val)).astype('uint8')
        depth8_rgb = cv2.cvtColor(depth8, cv2.COLOR_GRAY2RGB)
        depth_color = cv2.applyColorMap(depth8_rgb, cv2.COLORMAP_JET)


        # Save the image locally
        filename = os.path.join("images", "initial_search_depth.png")
        cv2.imwrite(filename, depth_color)
        # Convert the value into real-world distance & Find the average value within bbox
        dist_avg = 0
        dist_count = 0
        dist_scale = image_depth_response.source.depth_scale

        for i in range(int(bbox[1]), int(bbox[3])):
            for j in range((int(bbox[0])), int(bbox[2])):
                if cv_depth[i, j] != 0:
                    dist_avg += cv_depth[i, j] / dist_scale
                    dist_count += 1
        
        distance = dist_avg / dist_count
        return distance

    def estimate_obj_pose_hand(self, bbox, image_response, distance):
        ## Estimate the target object pose (indicated by the bounding box) in hand frame
        bbox_center = [int((bbox[1] + bbox[3])/2), int((bbox[0] + bbox[2])/2)]
        pick_x, pick_y = bbox_center
        # Obtain the camera inforamtion
        camera_info = image_response.source
        
        w = camera_info.cols
        h = camera_info.rows
        fl_x = camera_info.pinhole.intrinsics.focal_length.x
        k1= camera_info.pinhole.intrinsics.skew.x
        cx = camera_info.pinhole.intrinsics.principal_point.x
        fl_y = camera_info.pinhole.intrinsics.focal_length.y
        k2 = camera_info.pinhole.intrinsics.skew.y
        cy = camera_info.pinhole.intrinsics.principal_point.y

        pinhole_camera_proj = np.array([
            [fl_x, 0, cx, 0],
            [0, fl_y, cy, 0],
            [0, 0, 1, 0]
        ])
        pinhole_camera_proj = np.float32(pinhole_camera_proj) # Converted into float type

        # Calculate the object's pose in hand camera frame
        initial_guess = [1, 1, 10]
        def equations(vars):
            x, y, z = vars
            eq = [
                pinhole_camera_proj[0][0] * x + pinhole_camera_proj[0][1] * y + pinhole_camera_proj[0][2] * z - pick_x * z,
                pinhole_camera_proj[1][0] * x + pinhole_camera_proj[1][1] * y + pinhole_camera_proj[1][2] * z - pick_y * z,
                x * x + y * y + z * z - distance * distance
            ]
            return eq

        root = fsolve(equations, initial_guess)
        # Correct the frame conventions in hand frame & pinhole model
        # pinhole model: z-> towards object, x-> rightward, y-> downward
        # hand frame in SPOT: x-> towards object, y->rightward
        result = SE3Pose(x=root[2], y=-root[0], z=-root[1], rot=Quat(w=1, x=0, y=0, z=0))
        return result
    def correct_body(self, obj_pose_hand):
        # Find the object pose in body frame
        robot_state = self.state_client.get_robot_state()
        body_T_hand = frame_helpers.get_a_tform_b(\
                    robot_state.kinematic_state.transforms_snapshot,
                    frame_helpers.GRAV_ALIGNED_BODY_FRAME_NAME, \
                    frame_helpers.HAND_FRAME_NAME)
        body_T_obj = body_T_hand * obj_pose_hand

        # Rotate the body 
        body_T_obj_se2 = body_T_obj.get_closest_se2_transform()

        # Command the robot to rotate its body
        move_command = RobotCommandBuilder.synchro_trajectory_command_in_body_frame(\
            0, 0, body_T_obj_se2.angle, \
                robot_state.kinematic_state.transforms_snapshot, \
                params=self.get_walking_params(0.6, 1))
        id = self.command_client.robot_command(command=move_command, \
                                               end_time_secs=time.time() + 10)
        block_for_trajectory_cmd(self.command_client,
                                    cmd_id=id, 
                                    feedback_interval_secs=5, 
                                    timeout_sec=10,
                                    logger=None)


    def move_base_arc(self, obj_pose_hand:SE3Pose, angle):
        # Find the object pose in body frame
        robot_state = self.state_client.get_robot_state()
        body_T_hand = frame_helpers.get_a_tform_b(\
                    robot_state.kinematic_state.transforms_snapshot,
                    frame_helpers.GRAV_ALIGNED_BODY_FRAME_NAME, \
                    frame_helpers.HAND_FRAME_NAME)
        body_T_obj = body_T_hand * obj_pose_hand

        # Rotate the robot base w.r.t the object pose
        body_T_obj_mat = body_T_obj.to_matrix()
        rot_mat = R.from_rotvec([0, 0, angle]).as_matrix()
        rot = np.eye(4)
        rot[0:3, 0:3] = rot_mat
        body_T_target = body_T_obj_mat @ rot @ np.linalg.inv(body_T_obj_mat)
        body_T_target = SE3Pose.from_matrix(body_T_target)
        odom_T_body = frame_helpers.get_a_tform_b(\
                    robot_state.kinematic_state.transforms_snapshot,
                    frame_helpers.ODOM_FRAME_NAME, \
                    frame_helpers.GRAV_ALIGNED_BODY_FRAME_NAME)
        odom_T_target = odom_T_body * body_T_target
        # Send the command to move the robot base
        odom_T_target_se2 = odom_T_target.get_closest_se2_transform()
        # Command the robot to open its gripper
        gripper_command = RobotCommandBuilder.claw_gripper_open_fraction_command(1)
        move_command = RobotCommandBuilder.synchro_se2_trajectory_point_command(\
            odom_T_target_se2.x, odom_T_target_se2.y, odom_T_target_se2.angle, \
                frame_name=ODOM_FRAME_NAME, \
                params=self.get_walking_params(0.6, 1),\
                build_on_command=gripper_command)
        id = self.command_client.robot_command(command=move_command, \
                                               end_time_secs=time.time() + 10)
        block_for_trajectory_cmd(self.command_client,
                                    cmd_id=id, 
                                    feedback_interval_secs=5, 
                                    timeout_sec=10,
                                    logger=None)
        print("Moving done")

    """Extra session: RL"""
    def joint_level_control_start(self):
        if self.state_thread is not None:
            return

        self.state_thread = Thread(target=self.joint_api_interface.handle_state_streaming,
                                  args=(self.robot_state_streaming_client,))
        self.state_thread.start()

        # Joint-control activation is not needed to collect observations in a
        # dry run, and changes the robot's control mode, so only do it for an
        # explicitly enabled live test.
        if self.enable_joint_commands:
            # Keep one gRPC request stream open for the entire rollout.  The
            # 100 Hz ReLIC loop publishes target snapshots into this stream;
            # it no longer performs a blocking RPC for every policy action.
            self.joint_api_interface.start_joint_pure_pd_command_stream(
                self.command_streaming_client
            )
            self.activate_thread = Thread(
                target=self.joint_api_interface.activate, args=(self.command_client,)
            )
            self.activate_thread.start()

    def joint_level_control_stop(self):
        self.joint_api_interface.set_should_stop(True)
        # Closing the request generator first lets the persistent gRPC call
        # return before clients and the robot are shut down.
        self.joint_api_interface.join_joint_pure_pd_command_stream()
        if self.state_thread:
            self.state_thread.join()
        if self.activate_thread:
            self.activate_thread.join()

    def shutdown_smooth(self, relic = True):
        """Stop ReLIC, release/stow, self-right, then request motor power-off.

        Recovery is physical motion, not an E-stop. Never enable motors or
        clear an E-stop to perform it, and do not add recovery to a dry run.
        """
        try:
            if relic: 
                # No policy targets may compete with the SDK recovery commands.
                self.joint_level_control_stop()
            if (self.enable_joint_commands and self.robot.is_powered_on()
                    and not self.robot.is_estopped()):
                self.robot.logger.info("ReLIC shutdown: releasing gripper, stowing arm, then self-righting.")
                # Release the chair BEFORE arm/body recovery. A synchronized
                # gripper command replaces full-body joint control; omitted
                # mobility/arm commands default to SDK safe-stop behavior.
                self.open_gripper()
                if not self._arm_stow(timeout_sec=10.0):
                    raise RuntimeError("Arm stow did not complete; skipping self-right and requesting power-off.")
            time.sleep(4)
            self.sit()
            self.self_right()
            time.sleep(2) # Give sufficient time for the self-right operation to complete
        finally:
            # Recovery failure/timeout must not bypass the power-off attempt.
            self.power_off()

    def get_current_arm_joint_positions(self):
        """Return the current seven arm positions in ReLIC command order."""
        state, _ = self.joint_api_interface.get_latest_state_with_receive_time()
        positions = torch.tensor(state.joint_states.position, dtype=torch.float32)
        arm_joint_ids = [
            DOF.A0_SH0,
            DOF.A0_SH1,
            DOF.A0_EL0,
            DOF.A0_EL1,
            DOF.A0_WR0,
            DOF.A0_WR1,
            DOF.A0_F1X,
        ]
        return positions[arm_joint_ids]
    def ensure_sim2real_mapping(self):
        # [1, 2, 3, 4, 6, 7, 8, 9, 11, 12, 13, 14]
        # [0, 5, 10, 15, 16, 17, 18]
        # {'fl': ['fl_hx', 'fl_hy', 'fl_kn'], 'fr': ['fr_hx', 'fr_hy', 'fr_kn'], 'hl': ['hl_hx', 'hl_hy', 'hl_kn'], 'hr': ['hr_hx', 'hr_hy', 'hr_kn']}
        # ['arm_sh0', 'arm_sh1', 'arm_el0', 'arm_el1', 'arm_wr0', 'arm_wr1', 'arm_f1x']
        if self.sim2real_mapped:
            return
        
        # The i-th element of the vector used in simulation environment is mapped to the 
        # the order of the same joint in practice
        self.sim2real_mapping_struct = {
            0: DOF.A0_SH0,
            1: DOF.FL_HX,
            2: DOF.FL_HY,
            3: DOF.FL_KN,
            4: DOF.FR_HX,
            5: DOF.A0_SH1,
            6: DOF.FR_HY,
            7: DOF.FR_KN,
            8: DOF.HL_HX,
            9: DOF.HL_HY,
            10: DOF.A0_EL0,
            11: DOF.HL_KN,
            12: DOF.HR_HX,
            13: DOF.HR_HY,
            14: DOF.HR_KN,
            15: DOF.A0_EL1,
            16: DOF.A0_WR0,
            17: DOF.A0_WR1,
            18: DOF.A0_F1X
        }
        
        self.sim2real_mapped = True
    
    def ensure_real2sim_mapping(self):
        if self.real2sim_mapped:
            return
        
        # The i-th element of the vector used in real robot is
        # mapped to the order of the same joint in simulation
        self.real2sim_mapping_struct = {
            DOF.A0_SH0: 0,
            DOF.FL_HX: 1,
            DOF.FR_HX: 2,
            DOF.HL_HX: 3,
            DOF.HR_HX: 4,
            DOF.A0_SH1: 5,
            DOF.FL_HY: 6,
            DOF.FR_HY: 7,
            DOF.HL_HY: 8,
            DOF.HR_HY: 9,
            DOF.A0_EL0: 10,
            DOF.FL_KN: 11,
            DOF.FR_KN: 12,
            DOF.HL_KN: 13,
            DOF.HR_KN: 14,
            DOF.A0_EL1: 15,
            DOF.A0_WR0: 16,
            DOF.A0_WR1: 17,
            DOF.A0_F1X: 18
        }
        
        self.real2sim_mapped = True
    
    def sim2real_reorder(self, vec: torch.Tensor):
        """For an executable vector ready in simulation, 
        correct the order so that it's executable in real world"""
        self.ensure_sim2real_mapping()
        vec_clone = vec.clone()
        for key, value in self.sim2real_mapping_struct.items():
            vec_clone[key] = vec[value]
        return vec_clone
    
    def real2sim_reorder(self, vec: torch.Tensor):
        """For an executable vector ready in real world, 
        correct the order so that it's executable in simulation"""
        self.ensure_real2sim_mapping()
        vec_clone = vec.clone()
        for key, value in self.real2sim_mapping_struct.items():
            vec_clone[value] = vec[key]
        return vec_clone    
    
    def build_joint_pos_default(self, vec):
        """Build up the default joint pos (ReLIC uses relative as their obs)"""
        vec[DOF.A0_SH0] = SPOT_DEFAULT_JOINT_POS["arm_sh0"]
        vec[DOF.A0_SH1] = SPOT_DEFAULT_JOINT_POS["arm_sh1"]
        vec[DOF.A0_EL0] = SPOT_DEFAULT_JOINT_POS["arm_el0"]
        vec[DOF.A0_EL1] = SPOT_DEFAULT_JOINT_POS["arm_el1"]
        vec[DOF.A0_WR0] = SPOT_DEFAULT_JOINT_POS["arm_wr0"]
        vec[DOF.A0_WR1] = SPOT_DEFAULT_JOINT_POS["arm_wr1"]
        vec[DOF.A0_F1X] = SPOT_DEFAULT_JOINT_POS["arm_f1x"]
        vec[DOF.FL_HX] = SPOT_DEFAULT_JOINT_POS["fl_hx"]
        vec[DOF.FL_HY] = SPOT_DEFAULT_JOINT_POS["fl_hy"]
        vec[DOF.FL_KN] = SPOT_DEFAULT_JOINT_POS["fl_kn"]
        vec[DOF.FR_HX] = SPOT_DEFAULT_JOINT_POS["fr_hx"]
        vec[DOF.FR_HY] = SPOT_DEFAULT_JOINT_POS["fr_hy"]
        vec[DOF.FR_KN] = SPOT_DEFAULT_JOINT_POS["fr_kn"]
        vec[DOF.HL_HX] = SPOT_DEFAULT_JOINT_POS["hl_hx"]
        vec[DOF.HL_HY] = SPOT_DEFAULT_JOINT_POS["hl_hy"]
        vec[DOF.HL_KN] = SPOT_DEFAULT_JOINT_POS["hl_kn"]
        vec[DOF.HR_HX] = SPOT_DEFAULT_JOINT_POS["hr_hx"]
        vec[DOF.HR_HY] = SPOT_DEFAULT_JOINT_POS["hr_hy"]
        vec[DOF.HR_KN] = SPOT_DEFAULT_JOINT_POS["hr_kn"]
        
        return vec
    
    # The helper functions to find the spot's body frame in 
    # camera frame
    def get_apriltag_pose_body(
        self, tag_id, tag_size_m, timeout_sec=5.0, max_age_sec=0.5,
        return_observation=False, *, tag_family="tag36h11",
    ):
        """Detect from hand_color_image and return body_T_tag as an SDK SE3Pose.

        Uses apriltag locally, not World Object Service, because World Object
        service is supposed to be supported only on base cameras. 
        
        Mechanisms: 
        The image's intrinsics give camera_T_tag; 
        its acquisition-time frame tree supplies hand_T_camera.
        
        Tag axes match the FLIR detector: X right, Y up, Z out of the printed face.
        tag_size_m is the black square's outer side, excluding the white margin.
        
        Returns:
        This method does not move Spot. With return_observation=True it returns
        (body_T_tag, ImageResponse).
        """
        # Step 1: Establish the "agents"
        validate_tag_request(tag_id, tag_size_m, timeout_sec, max_age_sec, tag_family)
        deadline = time.monotonic() + timeout_sec
        detector = make_hand_tag_detector(tag_family)
        request = build_image_request("hand_color_image", quality_percent=100,
                                      image_format=image_pb2.Image.FORMAT_JPEG, resize_ratio=1.0)
        requested_after = time.time()
        converter = self.robot.time_sync.get_robot_time_converter()
        reason = "no fresh image"
        
        # Step 2: Acquire the image
        while time.monotonic() < deadline:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            images = self.image_client.get_image([request], timeout=remaining)
            if len(images) != 1 or not images[0].shot.HasField("acquisition_time"):
                raise RuntimeError("Hand camera did not supply one timestamped image.")
            observation = images[0]
            acquired = converter.local_seconds_from_robot_timestamp(observation.shot.acquisition_time)
            
            # Step 3: Obtain the transformation between the hand & the tag
            if acquired >= requested_after and 0 <= time.time() - acquired <= max_age_sec:
                # Obtain the grayscale version of the image as well as the statistics
                gray, k, distortion = decode_hand_image(observation)
                # Step 4: Find the transformation matrix
                matrix, reason = camera_tag_pose(gray, k, distortion, detector,
                                                 tag_id, tag_size_m, tag_family)
                if matrix is not None:
                    try:
                        body_T_camera = get_a_tform_b(
                            observation.shot.transforms_snapshot, BODY_FRAME_NAME,
                            observation.shot.frame_name_image_sensor,
                        )
                    except frame_helpers.ValidateFrameTreeError as exc:
                        raise RuntimeError("Hand image supplied an invalid frame tree.") from exc
                    if body_T_camera is None or not np.isfinite(body_T_camera.to_matrix()).all():
                        raise RuntimeError("Hand image snapshot lacks a valid body-to-camera transform.")
                    # Detection itself can take time: never return an expired measurement.
                    if time.monotonic() < deadline and 0 <= time.time() - acquired <= max_age_sec:
                        # Step 5: Fix up the final transformation
                        body_T_tag = body_T_camera * SE3Pose.from_matrix(matrix)
                        return (body_T_tag, observation) if return_observation else hand_T_tag
                    reason = "image expired during detection"
            else:
                reason = "image timestamp is stale or inconsistent with time sync"
            time.sleep(min(0.05, max(0.0, deadline - time.monotonic())))
        raise TimeoutError(f"No valid hand-camera tag {tag_id}: {reason}.")

    def gripper_camera_look_down_on_back(
        self, joint_positions, timeout_sec=10.0, max_velocity=0.4, max_acceleration=0.8,
    ):
        """Move to a caller-tested viewing pose and wait; return the command ID.

        joint_positions: six radians [sh0, sh1, el0, el1, wr0, wr1]. 
        
        Requires a lease and powered, standing Spot; call BEFORE starting ReLIC.
        Does not change gripper opening, power, lease, or E-stop configuration.
        """
        
        # The joint angles to execute
        joints = np.asarray(joint_positions, dtype=float)
        if joints.shape != (6,) or not np.isfinite(joints).all():
            raise ValueError("Provide six finite arm joint angles in radians.")
        
        
        # Safety constraints checking
        limits = np.array([[-2.61799, 3.14159], [-3.14159, 0.523599], [0, 3.14159],
                           [-2.792530, 2.792530], [-1.8326, 1.8326], [-2.87989, 2.87979]])
        if np.any(joints < limits[:, 0]) or np.any(joints > limits[:, 1]):
            raise ValueError("Viewing pose exceeds the configured arm joint limits.")
        if not all(math.isfinite(v) and v > 0 for v in (timeout_sec, max_velocity, max_acceleration)):
            raise ValueError("Timeout, velocity and acceleration must be finite and positive.")
        if self.activate_thread is not None or self.joint_api_interface.started_streaming:
            raise RuntimeError("Perform arm/tag calibration before starting ReLIC joint control.")
        if not self.robot.is_powered_on() or self.robot.is_estopped():
            raise RuntimeError("Arm calibration requires powered, non-E-stopped Spot.")
        arm_command = RobotCommandBuilder.arm_joint_command(
            *joints, max_vel=max_velocity, max_accel=max_acceleration,
        )
        
        # Wrap up the commands & Send it to the robot
        command = RobotCommandBuilder.build_synchro_command(
            RobotCommandBuilder.synchro_stand_command(), arm_command,
        )
        try:
            command_id = self.command_client.robot_command(command, timeout=timeout_sec)
            if not block_until_arm_arrives(self.command_client, command_id, timeout_sec):
                raise RuntimeError("Arm did not reach the viewing pose; calibration aborted.")
        except BaseException:
            # A wait timeout/Ctrl-C must not leave the arm pursuing the target.
            stop = robot_command_pb2.RobotCommand()
            stop.synchronized_command.arm_command.arm_stop_command.SetInParent()
            try:
                self.command_client.robot_command(stop, timeout=2.0)
            except Exception as exc:
                self.robot.logger.warning("Could not stop calibration arm motion: %s", exc)
            raise
        return command_id

    def get_body_T_apriltag(
        self, tag_id, tag_size_m, joint_positions, timeout_sec=5.0, max_age_sec=0.5,
        *, tag_family="tag36h11", arm_timeout_sec=10.0, max_velocity=0.4, max_acceleration=0.8,
    ):
        """
        Move the arm, detect the body-mounted tag, then cache/return body_T_tag.

        Step 1: 
        Move the arm so that the gripper can stare at the back
        
        Step 2: 
        Detection returns hand_T_tag; the CURRENT state client supplies body_T_hand.
        Reject stale data or arm movement between the image and state snapshots.
        
        Step 3
        Return the result, which is an SDK SE3Pose in metres with the FLIR detector's tag axes.
        Recalibrate if the tag moves relative to the body.
        """
        self.body_T_AprilTag = None  # A failed recalibration must not reuse an old result.
        self.body_apriltag_id = None
        validate_tag_request(tag_id, tag_size_m, timeout_sec, max_age_sec, tag_family)
        
        # Step 1: Move the arm
        self.gripper_camera_look_down_on_back(
            joint_positions, timeout_sec=arm_timeout_sec,
            max_velocity=max_velocity, max_acceleration=max_acceleration,
        )
        time.sleep(2) # Wait until the arm is stable & calibration is good
        # Step 2: Find the transformation
        body_T_tag, observation = self.get_apriltag_pose_body(
            tag_id, tag_size_m, timeout_sec=timeout_sec, max_age_sec=max_age_sec,
            return_observation=True, tag_family=tag_family,
        )
        
        
        # Return the final result
        self.body_T_AprilTag = body_T_tag
        self.body_apriltag_id = tag_id
        return self.body_T_AprilTag

    # Preserve the original spelling for existing callers (viewing pose now required).
    get_body_T_AprilTag = get_body_T_apriltag

    def get_high_level_obs(self):
        """Measured proprioception in PolicyCfg order/scales; camera terms live in the env."""
        state, _ = self.joint_api_interface.get_latest_state_with_receive_time()
        positions = vector(state.joint_states.position, 19, "measured joint positions").reshape(-1)
        velocities = vector(state.joint_states.velocity, 19, "measured joint velocities").reshape(-1)
        defaults = self.build_joint_pos_default(torch.zeros_like(positions))
        defaults = self.real2sim_reorder(defaults)
        
        # Simulation drops only arm_f1x (last in articulation order), and uses
        # default-relative position, not absolute position or the grasp reference.
        joint_pos_rel = (self.real2sim_reorder(positions) - defaults)[:-1]
        joint_vel = self.real2sim_reorder(velocities)[:-1] * 0.05

        kinematics = state.kinematic_state
        vision_T_body = bdSE3Pose.from_proto(kinematics.vision_tform_body)
        velocity = kinematics.velocity_of_body_in_vision.angular
        base_ang_vel = torch.tensor(vision_T_body.rot.inverse().transform_point(
            velocity.x, velocity.y, velocity.z), dtype=torch.float32) * 0.25
        
        # Vision is gravity aligned. Its arbitrary origin/yaw do not affect roll/pitch.
        body_orientation = torch.tensor(_rotation_rpy(vision_T_body.to_matrix())[:2],
                                        dtype=torch.float32)

        frame_state = self.state_client.get_robot_state()
        # The training URDF fixes arm_link_jaw directly to arm_link_wr1 with an
        # identity joint. SDK 'hand' has a tool offset and is a different origin.
        body_T_jaw = get_a_tform_b(frame_state.kinematic_state.transforms_snapshot,
                                  BODY_FRAME_NAME, frame_helpers.WR1_FRAME_NAME)
        if body_T_jaw is None:
            raise RuntimeError("Robot state lacks the wrist frame needed for arm_link_jaw observations.")
        ee_pose = torch.tensor([body_T_jaw.x, body_T_jaw.y, body_T_jaw.z,
                                body_T_jaw.rot.w, body_T_jaw.rot.x,
                                body_T_jaw.rot.y, body_T_jaw.rot.z], dtype=torch.float32)
        return {"joint_pos": joint_pos_rel, "joint_vel": joint_vel,
                "body_orientation": body_orientation, "base_ang_vel": base_ang_vel,
                "ee_pose_in_robot_frame": ee_pose}
        
    def get_ReLIC_obs(self, return_joint_sample_receive_time=False):
        """Build a ReLIC observation from one streamed robot-state snapshot.

        When requested, also return the local monotonic timestamp at which the
        state containing the joint angles arrived from the robot.
        """
        # Obtain the joint and kinematic data from the same streamed state. This
        # also provides the timestamp needed to measure joint-sample freshness.
        state, joint_sample_receive_time = self.joint_api_interface.get_latest_state_with_receive_time()
        curr_pose = state.joint_states.position
        curr_vel = state.joint_states.velocity
        curr_kinematic_state = state.kinematic_state

        # Find the transformation between vision & body frame
        vision_T_body = bdSE3Pose.from_proto(curr_kinematic_state.vision_tform_body)
        body_T_vision = vision_T_body.inverse()
        curr_body_velocity_vision = curr_kinematic_state.velocity_of_body_in_vision

        # Part 1: Current body velocities (convert from vision frame into body frame)
        curr_body_lin_vel = torch.tensor(
            body_T_vision.rot.transform_point(
                curr_body_velocity_vision.linear.x,
                curr_body_velocity_vision.linear.y,
                curr_body_velocity_vision.linear.z),
            dtype=torch.float32)
        curr_body_ang_vel = torch.tensor(
            body_T_vision.rot.transform_point(
                curr_body_velocity_vision.angular.x,
                curr_body_velocity_vision.angular.y,
                curr_body_velocity_vision.angular.z),
            dtype=torch.float32)
        
        # Part 2: Project world/vision gravity into the body frame.  This
        # matches IsaacLab's projected_gravity observation even when Spot is
        # slightly pitched or rolled.
        projected_gravity = torch.tensor(
            body_T_vision.rot.transform_point(0.0, 0.0, -1.0), dtype=torch.float32
        )
        
        # Part 3: Current joint positions & velocities
        joint_pos_default = torch.tensor(curr_pose).clone()
        joint_pos_default = self.build_joint_pos_default(joint_pos_default)
        joint_pos_default = self.real2sim_reorder(joint_pos_default)
        
        curr_pose = torch.tensor(curr_pose, dtype=torch.float32)
        curr_vel = torch.tensor(curr_vel, dtype=torch.float32)
        joint_pos_rel = self.real2sim_reorder(curr_pose) - joint_pos_default
        joint_vel_rel = self.real2sim_reorder(curr_vel) # zero velocities by default
        
        obs = torch.cat(
            [curr_body_lin_vel, curr_body_ang_vel, projected_gravity, joint_pos_rel, joint_vel_rel], dim=0
        )
        if return_joint_sample_receive_time:
            return obs, joint_sample_receive_time
        return obs

    def check_joint_limits(self, target_cmd_poses):
        """Final guard to make sure that the joints are acceptable"""
        # Position limits from assets/spot/spot_with_arm.urdf.
        joint_limits = {
            "fl_hx": (DOF.FL_HX, -0.785398, 0.785398),
            "fr_hx": (DOF.FR_HX, -0.785398, 0.785398),
            "hl_hx": (DOF.HL_HX, -0.785398, 0.785398),
            "hr_hx": (DOF.HR_HX, -0.785398, 0.785398),
            "fl_hy": (DOF.FL_HY, -0.898845, 2.295108),
            "fr_hy": (DOF.FR_HY, -0.898845, 2.295108),
            "hl_hy": (DOF.HL_HY, -0.898845, 2.295108),
            "hr_hy": (DOF.HR_HY, -0.898845, 2.295108),
            "fl_kn": (DOF.FL_KN, -2.7929, -0.2471),
            "fr_kn": (DOF.FR_KN, -2.7929, -0.2471),
            "hl_kn": (DOF.HL_KN, -2.7929, -0.2471),
            "hr_kn": (DOF.HR_KN, -2.7929, -0.2471),
            "arm_sh0": (DOF.A0_SH0, -2.61799, 3.14159),
            "arm_sh1": (DOF.A0_SH1, -3.14159, 0.523599),
            "arm_el0": (DOF.A0_EL0, 0.0, 3.14159),
            "arm_el1": (DOF.A0_EL1, -2.792530, 2.792530),
            "arm_wr0": (DOF.A0_WR0, -1.8326, 1.8326),
            "arm_wr1": (DOF.A0_WR1, -2.87989, 2.87979),
            "arm_f1x": (DOF.A0_F1X, -1.5708, 0.0),
        }
        # Check each joint against its limits
        for joint, (joint_idx, lower, upper) in joint_limits.items():
            if not (lower <= target_cmd_poses[joint_idx] <= upper):
                # Raise an error & E-stop
                self.estop()
                raise ValueError(f"Joint {joint} with index {joint_idx} is out of limits: {target_cmd_poses[joint_idx]} not in [{lower}, {upper}]")
                # Truncated the value
                # target_cmd_poses[joint_idx] = max(min(target_cmd_poses[joint_idx], upper), lower)
        return True
    
    def execute_actions(
        self,
        leg_actions,
        arm_joint_targets,
        scale=RELIC_LEG_ACTION_SCALE,
        joint_pose_visualizer=None,
        high_level_action=None,
        policy_env_obs=None,
        relic_update_count=None,
    ):
        """Execute one ReLIC leg command and absolute arm joint targets.

        This is the physical equivalent of IsaacLab's low-level action path:
        ``leg_target = policy_action * 0.2 + default_joint_position``.  The
        arm command is absolute because the high-level action is a delta from
        the latched standing reference, exactly as it is in IsaacLab.
        """
        leg_actions = leg_actions.detach().reshape(-1).cpu()
        arm_joint_targets = arm_joint_targets.detach().reshape(-1).cpu()
        if leg_actions.numel() != RELIC_LEG_ACTION_DIM:
            raise ValueError(
                f"ReLIC must produce {RELIC_LEG_ACTION_DIM} leg actions; "
                f"got {leg_actions.numel()}."
            )
        if arm_joint_targets.numel() != RELIC_ARM_ACTION_DIM:
            raise ValueError(
                f"Expected {RELIC_ARM_ACTION_DIM} absolute arm targets; "
                f"got {arm_joint_targets.numel()}."
            )

        # Build a single target in Boston Dynamics' native 19-DOF order.
        cmd_poses, _, _ = self.joint_api_interface.get_latest_pos_vel_and_load_state()
        current_cmd_poses = torch.tensor(cmd_poses, dtype=torch.float32)
        target_cmd_poses = current_cmd_poses.clone()
        default_joint_poses = self.build_joint_pos_default(target_cmd_poses.clone())

        # ReLIC action order is the IsaacLab order used by the original
        # deployment logic: four hx, four hy, then four knee joints.
        leg_joint_ids = [
            DOF.FL_HX,
            DOF.FR_HX,
            DOF.HL_HX,
            DOF.HR_HX,
            DOF.FL_HY,
            DOF.FR_HY,
            DOF.HL_HY,
            DOF.HR_HY,
            DOF.FL_KN,
            DOF.FR_KN,
            DOF.HL_KN,
            DOF.HR_KN,
        ]
        for action_index, joint_id in enumerate(leg_joint_ids):
            target_cmd_poses[joint_id] = (
                leg_actions[action_index] * scale + default_joint_poses[joint_id]
            )

        arm_joint_ids = [
            DOF.A0_SH0,
            DOF.A0_SH1,
            DOF.A0_EL0,
            DOF.A0_EL1,
            DOF.A0_WR0,
            DOF.A0_WR1,
            DOF.A0_F1X,
        ]
        for action_index, joint_id in enumerate(arm_joint_ids):
            target_cmd_poses[joint_id] = arm_joint_targets[action_index]

        # The visualizer is observational only: it receives the measured pose
        # and the exact target derived from the latest policy prediction.
        if joint_pose_visualizer is not None:
            try:
                joint_pose_visualizer.update(
                    current_cmd_poses,
                    target_cmd_poses,
                    high_level_action=high_level_action,
                    policy_env_obs=policy_env_obs,
                    leg_actions=leg_actions,
                    arm_joint_names=RELIC_ARM_JOINT_NAMES,
                    observation_joint_names=RELIC_OBSERVATION_JOINT_NAMES,
                    leg_action_joint_names=RELIC_LEG_ACTION_JOINT_NAMES,
                    relic_update_count=relic_update_count,
                )
            except Exception as error:
                print(f"ReLIC pose visualizer update failed: {error}")

        if not self.enable_joint_commands:
            print("**************************")
            print("Joint angles in degrees [name: current -> target]:")
            for joint_name, current_angle, target_angle in zip(
                ORDERED_DOF_NAMES,
                current_cmd_poses.tolist(),
                target_cmd_poses.tolist(),
            ):
                print(
                    f"  {joint_name:10s}: {np.degrees(current_angle):+.2f} -> "
                    f"{np.degrees(target_angle):+.2f}"
                )
            print("**************************")
            return target_cmd_poses

        # Keep the pre-existing, manually measured limits as the final guard
        # before transmitting a physical command.  A dry run must never invoke
        # the guard's emergency-stop behavior.
        self.check_joint_limits(target_cmd_poses)

        # Queue a snapshot for the one persistent Spot streaming RPC.  Each
        # request still has q_des from the policy, qdot_des = 0, and no
        # feedforward load; publishing never interpolates or blocks on gRPC.
        self.joint_api_interface.publish_joint_pure_pd_target(
            target_cmd_poses.tolist(),
            DEFAULT_K_Q_P,
            DEFAULT_K_QD_P,
        )
        return target_cmd_poses



## Environment to deploy pretrained policy on SPOT

# TODO: might need to adjust the action & observation space
class SpotRLEnvPLAY():
    
    # Initialize the necessary attributes
    def __init__(self, robot):
        self.robot = robot
        
        # Buffer of the actions sent to the robot, used to compute the observation
        self.action_buffer = torch.zeros((1, 12))

    
    def reset(self):
        """TODO: figure out how to write reset on policy deployment..."""
        pass
    
    def step(self, action):
        """TODO: Temporarily only support the movement of SE(2) velocity"""
        joint_action = action[:, 3:10]
        velocity = action[:, 0:3]
        velocity = velocity.squeeze()
        arm_joint_movement = self.robot.make_robot_arm_joint_command_displacement(joint_action)
        
        arm_joint_movement = self.robot.make_arm_joint_freeze_command()
        self.robot.send_velocity_command_se2(\
            vx = velocity[0], vy = velocity[1], vtheta = velocity[2],\
            build_on_command = arm_joint_movement, exec_time=0.5)
        
    def update_robot(self, robot):
        # Update the robot to use
        self.robot = robot
        
    def close(self):
        # Close the robot connection
        self.robot.power_off()

# PolicyCfg order; scaling and joint selection belong to get_high_level_obs().
OBS_TERMS = (
    ("joint_pos", 18),
    ("joint_vel", 18),
    ("body_orientation", 2),
    ("base_ang_vel", 3),
    ("last_action", 9),
    ("ee_pose_in_robot_frame", 7),
    ("obj_pose_in_robot_frame", 3),
    ("obj_to_goal_pos_local", 2),
    ("obj_to_goal_rot_local", 1),
)


def vector(value, size, name):
    value = torch.as_tensor(value, dtype=torch.float32, device="cpu").reshape(1, -1)
    if value.shape != (1, size) or not torch.isfinite(value).all():
        raise ValueError(f"{name} must contain {size} finite values; got {value.shape}.")
    return value


def _checked_transform(value, name):
    transform = np.asarray(value, dtype=np.float64)
    if (transform.shape != (4, 4) or not np.isfinite(transform).all()
            or not np.allclose(transform[3], [0, 0, 0, 1], atol=1e-6)
            or not np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(transform[:3, :3]), 1., atol=1e-5)):
        raise ValueError(f"{name} must be a finite rigid 4x4 transform.")
    return transform.copy()


def _rotation_rpy(transform):
    """XYZ Euler angles in radians, matching mdp.observations._euler_from_quat."""
    return np.array([math.atan2(transform[2, 1], transform[2, 2]),
                     math.asin(float(np.clip(-transform[2, 0], -1., 1.))),
                     math.atan2(transform[1, 0], transform[0, 0])])


def _se2_transform(pose):
    x, y, yaw = np.asarray(pose, dtype=np.float64).reshape(3)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.]])


class HighLevelSpotEnv:
    """Camera/proprioception policy observations and decimated ReLIC execution.

    Calibrate the body tag first, then call define_world_pose() after grasping.
    Each camera stays fixed and the object tag defines the object frame.
    Per-tag camera fallback uses fixed extrinsics. Only an explicit new GUI
    target starts a new world; world and goal remain fixed during each move.
    """

    HIGH_LEVEL_FREQUENCY_HZ = 20.0

    def __init__(self, robot, low_level_env, goal_pose_world, low_level_frequency_hz=100.0,
                 camera_pose_reader=None, main_camera_ip=CAMERA_ADDRESSES[MAIN_CAMERA_ID],
                 secondary_camera_ip=CAMERA_ADDRESSES[SECONDARY_CAMERA_ID],
                 camera_extrinsics_path=None, main_T_secondary=None, camera_max_skew_s=.05,
                 base_command_visualizer=None):
        # The real-world robot
        self.robot = robot
        if camera_pose_reader is None:
            raise ValueError("HighLevelSpotEnv requires an object/robot camera tag reader.")
        
        # The tag on the back of SPOT robot
        calibration = getattr(robot, "body_T_AprilTag", None)
        self.robot_tag_id = getattr(robot, "body_apriltag_id", None)
        if calibration is None or self.robot_tag_id is None:
            raise ValueError("Calibrate body_T_AprilTag before constructing HighLevelSpotEnv.")
        self.body_T_robot_tag = _checked_transform(calibration.to_matrix(), "body_T_robot_tag")
        
        # The camera reader to read the poses of the object & robot
        self.camera_pose_reader = camera_pose_reader
        self.camera_tag_poses = None
        camera_frames = getattr(camera_pose_reader, "camera_sources", {})
        
        self.camera_fusion = (MainCameraPoseFusion(
            main_camera_ip, secondary_camera_ip, camera_frames,
            extrinsics_path=camera_extrinsics_path, main_T_secondary=main_T_secondary,
            max_skew_s=camera_max_skew_s) if camera_frames else None)
        self.main_camera_ip = main_camera_ip
        self.main_T_secondary = None # Transformation between the two cameras
        
        # Low-level locomotion policy execution environment
        ratio = low_level_frequency_hz / self.HIGH_LEVEL_FREQUENCY_HZ
        if not math.isfinite(ratio) or ratio < 1 or not math.isclose(ratio, round(ratio), abs_tol=1e-9):
            raise ValueError(f"low_level_frequency_hz must be a positive integer multiple of {self.HIGH_LEVEL_FREQUENCY_HZ:g} Hz.")
        self.low_level_updates_per_action = round(ratio)
        self.low_level_frequency_hz = float(low_level_frequency_hz)
        self.low_level_env = low_level_env
        self.base_command_visualizer = base_command_visualizer
        # Policy/target update cadence only; the SDK joint-stream rate is unchanged.
        self.low_level_env.control_period_s = 1.0 / self.low_level_frequency_hz
        
        # Fixed goal in the initial object-tag frame, using the main camera.
        self.goal_pose_world = vector(goal_pose_world, 3, "goal_pose_world")
        self.camera_T_world = self.camera_T_goal = None
        self._world_camera_identity = None
        self._world_camera_source = None
        
        # Buffer to store the last actions
        self.last_action = torch.zeros((1, 12))
        self._deadline = time.perf_counter()

    def define_world_pose(self, camera_T_world=None, *, reset_action_history=True):
        """Use the current object-tag pose as the fixed world and compose the goal.

        Both tags are assumed flat; no IMU alignment or tilt correction is needed.
        Optional camera_T_world supplies an explicit initial frame. A repeated
        camera goal instead uses the current live object pose for each move.
        goal_pose_world is [x, y, yaw] in this initial object-tag frame.
        World and goal stay fixed, including during per-tag camera fallback.
        Reuse loaded extrinsics; otherwise bootstrap and store them from BOTH
        tags in main and at least one shared tag in secondary. With saved
        extrinsics, fresh tags may come from either camera independently.
        """
        readings = (self.camera_pose_reader.read_all(require_complete=False)
                    if self.camera_fusion else self.get_camera_tag_poses())
        self._set_world_pose(readings, camera_T_world=camera_T_world)
        if reset_action_history:
            self.last_action.zero_()
        self._deadline = time.perf_counter()
        return self.camera_T_world.copy()

    def set_camera_goal(self, camera_T_goal):
        """Rebase an absolute camera target on the current observed object tag.

        Keep arm offsets, the grasp reference and low-level action history across
        moves. The full target remains in camera coordinates; GOAL_POSE_WORLD is
        its planar [x, y, yaw] representation in the newly observed world frame.
        """
        target = _checked_transform(camera_T_goal, "camera_T_goal")
        self.define_world_pose(reset_action_history=False)
        self.world_T_goal = np.linalg.inv(self.camera_T_world) @ target
        self.goal_pose_world = vector(
            [self.world_T_goal[0, 3], self.world_T_goal[1, 3], _rotation_rpy(self.world_T_goal)[2]],
            3, "goal_pose_world")
        # Retain the actual selected pose, including small out-of-plane camera
        # measurement differences that cannot be represented by a 3-D SE2 tuple.
        self.camera_T_goal = target
        return self.goal_pose_world.squeeze(0).tolist()

    def _set_world_pose(self, readings, camera_T_world=None):
        if self.camera_fusion:
            if any(reading.robot.tag_id != self.robot_tag_id for reading in readings.values()):
                raise CameraPoseUnavailable("Camera robot tag ID does not match body_T_AprilTag calibration.")
            if self.camera_fusion.main_T_secondary is None:
                self.camera_fusion.calibrate(readings)
            sample = self.camera_fusion.fuse(readings)
            self.main_T_secondary = self.camera_fusion.main_T_secondary.copy()
        else:
            sample = readings
        if not sample.fresh_complete:
            raise CameraPoseUnavailable('World initialization requires fresh object and robot poses, not buffered poses.')
        if sample.robot.tag_id != self.robot_tag_id:
            raise CameraPoseUnavailable("Camera robot tag ID does not match body_T_AprilTag calibration.")
        # Always in the MAIN camera frame; fallback never redefines this world.
        camera_T_world = _checked_transform(
            sample.object.T_camera_tag if camera_T_world is None else camera_T_world, "camera_T_world")
        self.camera_T_goal = camera_T_world @ _se2_transform(self.goal_pose_world.detach().numpy())
        self.camera_T_world = camera_T_world
        self._world_camera_identity = self._camera_identity(sample)
        self._world_camera_source = self._camera_source(sample)
        self.camera_tag_poses = sample

    @staticmethod
    def _camera_source(sample):
        return (sample.camera_id or sample.camera_frame, sample.camera_frame)

    @staticmethod
    def _camera_identity(sample):
        return (sample.family, sample.object.tag_id,
                sample.object.tag_size_m, sample.robot.tag_id, sample.robot.tag_size_m)

    def _camera_frame_poses(self, sample):
        """Method to extract both camera_T_obj & camera_T_body from the raw message"""
        camera_T_object = _checked_transform(sample.object.T_camera_tag, "camera_T_object")
        camera_T_robot_tag = _checked_transform(sample.robot.T_camera_tag, "camera_T_robot_tag")
        camera_T_body = camera_T_robot_tag @ np.linalg.inv(self.body_T_robot_tag)
        return camera_T_object, camera_T_body

    def _require_world(self):
        """The world & goal should be defined"""
        if self.camera_T_world is None or self.camera_T_goal is None:
            raise RuntimeError("Call define_world_pose() before policy observations or actions.")

    def get_camera_tag_poses(self):
        """
        Get usable object/robot poses expressed in the main camera frame.
        So that get_observations() composes the body/object/goal 
        transforms.

        Returns:
        A complete CameraTagPoseArray matching the body-tag calibration.
        
        Marks:
        1. The cameras are not stable. 
        Sometimes, the image frames will be lost
        In those cases, it may use explicitly marked, age-bounded 
        held poses.
        2. Unavailable/expired input raises CameraPoseUnavailable and clears the pair.
        3. Calibration is assumed to be completed. 
        Dual-camera tags are already transformed into the 
        main optical frame of the main camera;
        """
        self.camera_tag_poses = None

        # Fuse the samples from the two cameras
        # (require_complete is false, so there is no need for the camera
        # to read both tags. The fusion will do the jobs to compensate the missing one)
        sample = (self.camera_fusion.fuse(self.camera_pose_reader.read_all(require_complete=False))
                  if self.camera_fusion else self.camera_pose_reader.read())
        
        # Sanity check on the received data from the camera
        if not sample.complete:
            raise CameraPoseUnavailable("Both object and robot tags need usable, unexpired poses.")
        if sample.robot.tag_id != self.robot_tag_id:
            raise CameraPoseUnavailable("Camera robot tag ID does not match body_T_AprilTag calibration.")
        if (self._world_camera_identity is not None
                and self._camera_identity(sample) != self._world_camera_identity):
            raise CameraPoseUnavailable("Camera tag configuration changed during execution.")
        if (self._world_camera_source is not None
                and self._camera_source(sample) != self._world_camera_source):
            raise CameraPoseUnavailable("Observation optical frame changed; refusing to reset the fixed world.")
        
        # Return the raw readings
        self.camera_tag_poses = sample
        return self.camera_tag_poses


    def get_observations(self):
        # Require that the calibration & other preparation tasks are done
        self._require_world()
        
        # Obtain the readings from the camera & the robot
        # (Optinal: check the availability of the camera)
        # self.get_camera_tag_poses()
        measured = self.robot.get_high_level_obs()
        if not isinstance(measured, dict):
            raise TypeError("get_high_level_obs() must return the documented observation dictionary.")
        terms = dict(measured)
        
        # Obtain the object & robot poses in the camera frame
        sample = self.get_camera_tag_poses()  # Check freshness again after robot-state I/O.
        
        # Extract out the needed frames
        camera_T_object, camera_T_body = self._camera_frame_poses(sample)
        

        # Same full relative transforms, XY selection and wrapped yaw as the
        # simulation's obj_pose_in_robot_frame_SE2 / obj_to_goal_* functions.
        body_T_object = np.linalg.inv(camera_T_body) @ camera_T_object
        object_T_goal = np.linalg.inv(camera_T_object) @ self.camera_T_goal

        terms["obj_pose_in_robot_frame"] = np.array(
            [body_T_object[0, 3], body_T_object[1, 3], _rotation_rpy(body_T_object)[2]])
        terms["obj_to_goal_pos_local"] = object_T_goal[:2, 3]
        terms["obj_to_goal_rot_local"] = [_rotation_rpy(object_T_goal)[2]]

        # Same first nine elements and clipping as mdp.last_high_level_action.
        terms["last_action"] = self.last_action[:, :9].clamp(-100, 100)
        missing = [name for name, _ in OBS_TERMS if name not in terms]
        if missing:
            raise ValueError(f"get_high_level_obs() is missing policy terms: {missing}")

        return torch.cat([vector(terms[name], size, name) for name, size in OBS_TERMS], dim=1)

    def step(self, action):
        """Execute the high-level command & Return the observations"""
        # [vx, vy, yaw rate, 7 arm deltas, pitch, height], as in the simulation.
        self._require_world()
        action = vector(action, 12, "high-level action").detach().clone()
        action_clip = torch.tensor([0.6, 0.0, 0.6, 0.05, 0.05, 0.05, 0.05, 0.05, 0.05, 0, 0, 0], device=action.device)
        action = torch.clamp(action, -action_clip, action_clip)

        for update in range(self.low_level_updates_per_action):
            # A loss/stale update during decimation must stop the next target.
            self.get_camera_tag_poses()
            if update == 0 and self.base_command_visualizer is not None:
                # Publish only the clipped base command at the ReLIC handoff.
                # Rendering and history storage happen outside the control loop.
                try:
                    self.base_command_visualizer.update(vx=action[0, 0].item(),
                                                        vtheta=action[0, 2].item())
                except Exception as error:
                    print(f"Base command visualization disabled: {error}")
                    self.base_command_visualizer = None
            self.low_level_env.step(action)
            self._deadline += self.low_level_env.control_period_s
            remaining = self._deadline - time.perf_counter()
            if remaining > 0:
                time.sleep(remaining)
            else:
                self._deadline = time.perf_counter()  # Never burst updates to catch up.
        self.last_action = action
        return self.get_observations()


class SpotReLICEnvPLAY():
    
    # Initialize the necessary attributes
    def __init__(
        self,
        robot,
        enable_latency_reporting=True,
        enable_observation_logging=False,
        observation_log_path="relic_observations.pt",
        enable_policy_trace_logging=False,
        policy_trace_log_path="relic_policy_trace.txt",
        joint_pose_visualizer=None,
    ):
        self.robot = robot
        self.enable_latency_reporting = enable_latency_reporting
        self.enable_observation_logging = enable_observation_logging
        self.observation_log_path = observation_log_path
        self.enable_policy_trace_logging = enable_policy_trace_logging
        self.policy_trace_log_path = policy_trace_log_path
        self.joint_pose_visualizer = joint_pose_visualizer
        self._relic_update_count = 0
        self.control_period_s = RELIC_CONTROL_PERIOD_S
        self.locomotion_policy_path = os.path.join(
            os.path.dirname(os.path.abspath(__file__)),
            "weights",
            "pretrained_relic",
            "policy.pt",
        )
        # Same CPU TorchScript loading as IsaacLab's helper, without importing
        # the simulator. Load failures propagate before joint streaming starts.
        self.locomotion_policy = torch.jit.load(self.locomotion_policy_path, map_location="cpu")
        self.locomotion_policy.eval()
        
        # Start the thread for state streaming
        self.robot.joint_level_control_start()
        
        # Initialize the buffer
        self.leg_actions_buf = torch.zeros((1, RELIC_LEG_ACTION_DIM))
        # The simulation uses an active grasp-pose reference.  For this
        # standing smoke test we latch the real arm's current pose instead,
        # then interpret high-level arm actions as deltas from it.
        self.arm_joint_reference = None
        self._dry_run_target_reported = False
        self._obs_history = []
        self._policy_env_obs_history = []
        self._policy_trace_file = None
        if self.enable_policy_trace_logging:
            trace_directory = os.path.dirname(self.policy_trace_log_path)
            if trace_directory:
                os.makedirs(trace_directory, exist_ok=True)
            self._policy_trace_file = open(
                self.policy_trace_log_path, "w", encoding="utf-8", buffering=64 * 1024
            )
            self._policy_trace_file.write(
                "# ReLIC policy trace: exact 84-D input and raw 12-D output.\n"
                "# joint_pos_rel and joint_vel_rel use the IsaacLab articulation order.\n"
            )
        self._latency_sample_count = 0
        self._max_latency_ms = {
            "joint_sample_age_on_read": 0.0,
            "joint_observation_build": 0.0,
            "policy_inference": 0.0,
            "joint_sample_to_policy_action": 0.0,
            "observation_request_to_policy_action": 0.0,
        }
    def reset(self):
        """TODO: figure out how to write reset on policy deployment..."""
        pass

    @staticmethod
    def _synchronize_for_latency_measurement(device):
        """Wait for CUDA work before taking a latency timestamp, when needed."""
        if device.type == "cuda":
            torch.cuda.synchronize(device)

    @staticmethod
    def _format_named_trace_values(names, values, first_index, unit):
        """Format one named vector using its exact index in the 84-D input."""
        return "\n".join(
            f"  [{first_index + index:02d}] {name:<8} = {float(value):+.6f} {unit}"
            for index, (name, value) in enumerate(zip(names, values))
        )

    def _record_policy_trace(self, policy_env_obs, leg_actions):
        """Append one grouped SuperQ_ALORE ReLIC input/output record."""
        if self._policy_trace_file is None:
            return

        obs = policy_env_obs.detach().reshape(-1).cpu().tolist()
        output = leg_actions.detach().reshape(-1).cpu().tolist()
        if len(obs) != 84 or len(output) != RELIC_LEG_ACTION_DIM:
            raise RuntimeError("Cannot record malformed ReLIC policy input or output.")

        arm_targets = self._format_named_trace_values(
            RELIC_ARM_JOINT_NAMES, obs[12:19], 12, "rad"
        )
        leg_command = self._format_named_trace_values(
            RELIC_LEG_ACTION_JOINT_NAMES, obs[19:31], 19, "raw command"
        )
        joint_pos = self._format_named_trace_values(
            RELIC_OBSERVATION_JOINT_NAMES, obs[34:53], 34, "rad"
        )
        joint_vel = self._format_named_trace_values(
            RELIC_OBSERVATION_JOINT_NAMES, obs[53:72], 53, "rad/s"
        )
        previous_action = self._format_named_trace_values(
            RELIC_LEG_ACTION_JOINT_NAMES, obs[72:84], 72, "raw action"
        )
        policy_output = self._format_named_trace_values(
            RELIC_LEG_ACTION_JOINT_NAMES, output, 0, "raw action"
        )
        self._policy_trace_file.write(
            f"\n=== ReLIC update {self._relic_update_count} ===\n"
            "-- LocomotionPolicyCfg: base state --\n"
            f"base_lin_vel       [ 0: 3] (m/s): {obs[0:3]}\n"
            f"base_ang_vel       [ 3: 6] (rad/s): {obs[3:6]}\n"
            f"projected_gravity  [ 6: 9] (unit): {obs[6:9]}\n"
            "-- action-term insertion into the ReLIC input --\n"
            f"base_velocity      [ 9:12] (vx, vy, yaw rad/s): {obs[9:12]}\n"
            "arm_joint_target   [12:19] (rad):\n"
            f"{arm_targets}\n"
            "leg_joint_command  [19:31]:\n"
            f"{leg_command}\n"
            f"base_pose          [31:34] (roll rad, pitch rad, height m): {obs[31:34]}\n"
            "-- LocomotionPolicyCfg: joint state and previous action --\n"
            "joint_pos_rel      [34:53] (rad):\n"
            f"{joint_pos}\n"
            "joint_vel_rel      [53:72] (rad/s):\n"
            f"{joint_vel}\n"
            "actions            [72:84] (previous raw leg action):\n"
            f"{previous_action}\n"
            "-- ReLIC policy output --\n"
            "leg_actions         [ 0:12] (raw):\n"
            f"{policy_output}\n"
            "===============================\n"
        )

    def step(self, action):
        """Run one 100 Hz ReLIC update for a 12-D high-level command."""
        action = action.detach().to(device="cpu", dtype=torch.float32)
        if action.ndim != 2 or action.shape != (1, RELIC_ACTION_DIM):
            raise ValueError(
                "Physical ReLIC deployment accepts exactly one 12-D action "
                f"[vx, vy, yaw, 7 arm deltas, pitch, height]; got {tuple(action.shape)}."
            )
        self._relic_update_count += 1

        # Step 1: Wrap up the observations from the robot
        if self.enable_latency_reporting:
            joint_read_start_time = time.perf_counter()
            obs, joint_sample_receive_time = self.robot.get_ReLIC_obs(
                return_joint_sample_receive_time=True
            )
            joint_obs_ready_time = time.perf_counter()
        else:
            obs = self.robot.get_ReLIC_obs()
        obs = obs.unsqueeze(0)
        
        # Step 2: Reproduce the IsaacLab command construction.  In simulation
        # this reference is the active grasp pose.  On the real robot we latch
        # the pose at the start of this standing test, so zero arm action holds
        # the arm instead of commanding it toward a simulator default.
        arm_actions_delta = action[:, 3:10]
        if self.arm_joint_reference is None:
            self.arm_joint_reference = self.robot.get_current_arm_joint_positions().unsqueeze(0)
        arm_joint_targets = self.arm_joint_reference + arm_actions_delta
        base_velocity = action[:, 0:3]
        
        # IsaacLab fixes roll and height for this action term.  The remaining
        # input is [pitch, height], producing [roll, pitch, height] below.
        base_pose = torch.tensor(
            [[0.0, RELIC_BASE_HEIGHT_COMMAND]], dtype=torch.float32
        )
        arm_joints = arm_joint_targets
        leg_joints = torch.zeros(arm_joints.shape[0], RELIC_LEG_ACTION_DIM)
        roll_target = torch.zeros(arm_joints.shape[0], 1)
        arm_leg_joint_base_pose_command = torch.cat(
            [
                arm_joints,
                leg_joints,
                roll_target,
                base_pose,
            ],
            dim=1,
        )
        
        policy_env_obs = torch.cat(
                [
                    obs[:, :9],
                    base_velocity,
                    arm_leg_joint_base_pose_command,
                    obs[:, 9:],
                ],
                dim=1,
            )
        
        # The last leg action is part of IsaacLab's locomotion observation.
        policy_env_obs = torch.cat([policy_env_obs, self.leg_actions_buf[-1, :].unsqueeze(0)], dim=1)
        
        # Temporarily, only attache zero
        # policy_env_obs = torch.cat([policy_env_obs, torch.zeros(1, RELIC_LEG_ACTION_DIM)], dim=1)
        
        if policy_env_obs.shape != (1, 84):
            raise RuntimeError(
                f"ReLIC policy input must be shape (1, 84); got {tuple(policy_env_obs.shape)}."
            )
        if self.enable_observation_logging:
            # Store CPU copies so the saved values are independent of future tensor updates.
            self._obs_history.append(obs.detach().cpu().clone())
            self._policy_env_obs_history.append(policy_env_obs.detach().cpu().clone())
        # Step 3: Obtain & Execute the leg actions from the locomotion policy
        if self.enable_latency_reporting:
            self._synchronize_for_latency_measurement(policy_env_obs.device)
            policy_start_time = time.perf_counter()
        with torch.inference_mode():
            leg_actions = self.locomotion_policy(policy_env_obs)
        if leg_actions.shape != (1, RELIC_LEG_ACTION_DIM):
            raise RuntimeError(
                f"ReLIC policy output must be shape (1, 12); got {tuple(leg_actions.shape)}."
            )
        if self.enable_latency_reporting:
            self._synchronize_for_latency_measurement(leg_actions.device)
            policy_action_ready_time = time.perf_counter()

            joint_sample_age_ms = (joint_read_start_time - joint_sample_receive_time) * 1000
            joint_observation_build_ms = (joint_obs_ready_time - joint_read_start_time) * 1000
            policy_inference_ms = (policy_action_ready_time - policy_start_time) * 1000
            joint_to_policy_action_ms = (policy_action_ready_time - joint_sample_receive_time) * 1000
            observation_request_to_policy_action_ms = (policy_action_ready_time - joint_read_start_time) * 1000
            latency_ms = {
                "joint_sample_age_on_read": joint_sample_age_ms,
                "joint_observation_build": joint_observation_build_ms,
                "policy_inference": policy_inference_ms,
                "joint_sample_to_policy_action": joint_to_policy_action_ms,
                "observation_request_to_policy_action": observation_request_to_policy_action_ms,
            }
            for name, value in latency_ms.items():
                self._max_latency_ms[name] = max(self._max_latency_ms[name], value)
            self._latency_sample_count += 1

            print(
                "ReLIC latency | joint_sample_age_on_read={joint_sample_age_on_read:.3f} ms | "
                "joint_observation_build={joint_observation_build:.3f} ms | policy_inference={policy_inference:.3f} ms | "
                "joint_sample_to_policy_action={joint_sample_to_policy_action:.3f} ms | "
                "observation_request_to_policy_action_ms={observation_request_to_policy_action_ms:.3f} ms".format(
                    joint_sample_age_on_read=joint_sample_age_ms,
                    joint_observation_build=joint_observation_build_ms,
                    policy_inference=policy_inference_ms,
                    joint_sample_to_policy_action=joint_to_policy_action_ms,
                    observation_request_to_policy_action_ms=observation_request_to_policy_action_ms,
                )
            )

        self._record_policy_trace(policy_env_obs, leg_actions)

        # update the buffer
        self.leg_actions_buf[-1, :] = leg_actions.squeeze()
        
        
        target_cmd_poses = self.robot.execute_actions(
            leg_actions,
            arm_joint_targets,
            joint_pose_visualizer=self.joint_pose_visualizer,
            high_level_action=action.squeeze(0).tolist(),
            policy_env_obs=policy_env_obs.squeeze(0).tolist(),
            relic_update_count=self._relic_update_count,
        )
        if not self.robot.enable_joint_commands and not self._dry_run_target_reported:
            print(
                "ReLIC dry run | no joint commands sent | first 19-DOF target: "
                f"{target_cmd_poses.tolist()}"
            )
            self._dry_run_target_reported = True
        return target_cmd_poses
        
    def report_max_latency(self):
        """Print the largest latency seen across all ReLIC policy steps."""
        if not self.enable_latency_reporting:
            return
        if self._latency_sample_count == 0:
            print("ReLIC maximum latency | no policy actions were generated.")
            return

        max_latency = self._max_latency_ms
        print(
            "ReLIC maximum latency over {count} policy steps | "
            "joint_sample_age_on_read={joint_sample_age_on_read:.3f} ms | "
            "joint_observation_build={joint_observation_build:.3f} ms | "
            "policy_inference={policy_inference:.3f} ms | "
            "joint_sample_to_policy_action={joint_sample_to_policy_action:.3f} ms | "
            "observation_request_to_policy_action={observation_request_to_policy_action:.3f} ms".format(
                count=self._latency_sample_count,
                **max_latency,
            )
        )

    def save_observation_log(self):
        """Save the collected proprioceptive and policy-input observations."""
        if not self.enable_observation_logging:
            return
        if not self._obs_history:
            print("ReLIC observation log | no observations were collected.")
            return

        log_directory = os.path.dirname(self.observation_log_path)
        if log_directory:
            os.makedirs(log_directory, exist_ok=True)
        torch.save(
            {
                "obs": torch.cat(self._obs_history, dim=0),
                "policy_env_obs": torch.cat(self._policy_env_obs_history, dim=0),
            },
            self.observation_log_path,
        )
        print(
            f"Saved {len(self._obs_history)} ReLIC observations to {self.observation_log_path}"
        )

    def update_robot(self, robot):
        # Update the robot to use
        self.robot = robot

    def set_joint_pose_visualizer(self, visualizer):
        """Attach or remove the optional browser pose visualizer."""
        self.joint_pose_visualizer = visualizer
        
    def close(self, relic = True):
        # `zero_agent_ReLIC_spot.py` calls close after its rollout, making this
        # summary the final latency output of a normal program execution.
        try:
            self.report_max_latency()
            self.save_observation_log()
        finally:
            try:
                if self.joint_pose_visualizer is not None:
                    self.joint_pose_visualizer.close()
                    self.joint_pose_visualizer = None
            finally:
                try:
                    if self._policy_trace_file is not None:
                        self._policy_trace_file.close()
                        self._policy_trace_file = None
                finally:
                    # A dashboard failure must never keep the robot in joint control.
                    self.robot.shutdown_smooth(relic=relic)
                    
class SpotHighLevelEnvPLAY():
    def __init__(self):
        pass
