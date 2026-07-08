#!/usr/bin/env python3
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    RegisterEventHandler,
    TimerAction,
    LogInfo,
    SetLaunchConfiguration,
    OpaqueFunction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessStart, OnProcessExit
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder

from ag_robot_bringup.utils import yaml_utils as yu
from ag_robot_description import srdf_generator

import json
import os
import yaml

import rclpy.logging
import pprint as pp

logger = rclpy.logging.get_logger("ag_robot_moveit.launch")
info = lambda x: logger.info(message=f"{pp.pformat(x)}")
warn = lambda x: logger.warn(message=f"{pp.pformat(x)}")


def launch_setup(context: LaunchContext):
    # Default Args
    ag_robot_description = LaunchConfiguration("ag_robot_description")
    ag_robot_tf_prefix = LaunchConfiguration("ag_robot_tf_prefix")
    __ag_robot_tf_prefix = SetLaunchConfiguration(
        name="__ag_robot_tf_prefix",
        value=ag_robot_tf_prefix.perform(context) + "__",
    ).execute(context)
    ag_robot_semantic_description = LaunchConfiguration(
        "ag_robot_robot_description"
    )
    controller_spawner_timeout = LaunchConfiguration(
        "controller_spawner_timeout"
    )
    launch_amiga_hardware = LaunchConfiguration("launch_amiga_hardware")
    launch_linear_slider_hardware = LaunchConfiguration(
        "launch_linear_slider_hardware"
    )
    launch_rviz = LaunchConfiguration("launch_rviz")
    launch_servo = LaunchConfiguration("launch_servo")
    launch_ur5e_hardware = LaunchConfiguration("launch_ur5e_hardware")
    mock_sensor_commands = LaunchConfiguration("mock_sensor_commands")
    robot_base_part = LaunchConfiguration("robot_base_part")
    robot_eef_part = LaunchConfiguration("robot_eef_part")
    use_mock_hardware = LaunchConfiguration("use_mock_hardware")
    warehouse_sqlite_path = LaunchConfiguration("warehouse_sqlite_path")

    # Amiga args

    # Linear slider args
    linear_slider_tf_prefix = LaunchConfiguration("linear_slider_tf_prefix")
    __linear_slider_tf_prefix = SetLaunchConfiguration(
        name="__linear_slider_tf_prefix",
        value=linear_slider_tf_prefix.perform(context) + "__",
    ).execute(context)

    # UR robot args
    headless_mode = LaunchConfiguration("headless_mode")
    start_servo_mode = LaunchConfiguration("start_servo_mode")
    ur_robot_ip = LaunchConfiguration("ur_robot_ip")
    ur_tf_prefix = LaunchConfiguration("ur_tf_prefix")
    __ur_tf_prefix = SetLaunchConfiguration(
        name="__ur_tf_prefix", value=ur_tf_prefix.perform(context) + "__"
    ).execute(context)
    ur_type = LaunchConfiguration("ur_type")

    # ======================
    #     Robot config
    # ======================
    robot_conf = yu.load_yaml(
        package_name="ag_robot_description",
        file_path=os.path.join("config", "robot_config.yaml"),
    )

    xacro_mappings = {}
    parent_child_mappings = {}

    # Add the required urdf args from each element of the robot_stack config
    for i, robot_part in enumerate(robot_conf["robot_stack"]):
        robot_part = robot_part.strip().lower()
        # Assign parent frames
        if i == 0:
            parent_child_mappings.update({f"parent{i}": "world"})
            # Set the robot's base part as a launch config to pass to nodes
            SetLaunchConfiguration(
                name="robot_base_part", value=robot_part
            ).execute(context=context)
        else:
            parent_child_mappings.update(
                {f"parent{i}": robot_conf["robot_stack"][i - 1]}
            )
        # Assign part frame ids
        parent_child_mappings.update(
            {f"robot_part{i}": robot_conf["robot_stack"][i]}
        )

        if robot_part == "ur5e":
            robot_part_pkg = "ag_robot"
        else:
            robot_part_pkg = robot_part
        # Add each robot part's config to the robot_conf
        part_conf = yu.load_yaml(
            package_name=f"{robot_part_pkg}_description",
            file_path=os.path.join("config", f"{robot_part}.yaml"),
        )
        if part_conf is not None:
            parent_child_mappings.update(part_conf)
        else:
            raise ValueError(
                f"Robot part config '{robot_part}' not found in '{robot_part_pkg}_description'"
            )

    # Set the robot's end-effector part as a launch config to pass to the nodes
    else:
        SetLaunchConfiguration(name="robot_eef_part", value=robot_part).execute(
            context=context
        )

    xacro_mappings.update(parent_child_mappings)

    _ur_robot_mappings = {
        "robot_ip": ur_robot_ip.perform(context),
        "headless_mode": headless_mode.perform(context),
        "initial_positions_file": os.path.join(
            get_package_share_directory("ag_robot_description"),
            "config/ur_initial_positions.yaml",
        ),
        "kinematics_params_file": os.path.join(
            get_package_share_directory("ag_robot_description"),
            "config",
            "ur_robot_calibration.yaml",
        ),
        "joint_limit_params": os.path.join(
            get_package_share_directory("ur_description"),
            "config",
            ur_type.perform(context),
            "joint_limits.yaml",
        ),
        "physical_params": os.path.join(
            get_package_share_directory("ur_description"),
            "config",
            ur_type.perform(context),
            "physical_parameters.yaml",
        ),
        "visual_params": os.path.join(
            get_package_share_directory("ur_description"),
            "config",
            ur_type.perform(context),
            "visual_parameters.yaml",
        ),
        "script_filename": os.path.join(
            get_package_share_directory("ur_client_library"),
            "resources",
            "external_control.urscript",
        ),
        "input_recipe_filename": os.path.join(
            get_package_share_directory("ur_robot_driver"),
            "resources",
            "rtde_input_recipe.txt",
        ),
        "output_recipe_filename": os.path.join(
            get_package_share_directory("ur_robot_driver"),
            "resources",
            "rtde_output_recipe.txt",
        ),
        "safety_pos_margin": "0.15",
        "safety_k_position": "20",
        "script_command_port": "50004",
        "reverse_port": "50001",
        "script_sender_port": "50002",
        "trajectory_port": "50003",
        # "warehouse_port": "33829"
        "use_tool_communication": "false",
    }

    xacro_mappings.update(_ur_robot_mappings)

    _extra_mappings = {
        "ag_robot_tf_prefix": ag_robot_tf_prefix.perform(context=context),
        "mock_sensor_commands": mock_sensor_commands.perform(context=context),
        "robot_base_part": LaunchConfiguration("robot_base_part").perform(
            context=context
        ),
        "robot_eef_part": LaunchConfiguration("robot_eef_part").perform(
            context=context
        ),
        "robot_stack_qty": str(len(robot_conf["robot_stack"])),
        "use_mock_hardware": use_mock_hardware.perform(context=context),
    }
    xacro_mappings.update(_extra_mappings)

    # warn(f"{xacro_mappings}")

    """Dynamically evaluate parameter files with their prefix names"""
    # Kinematics
    _filepath_kinematics = os.path.join(
        get_package_share_directory("ag_robot_moveit_config"),
        "config/kinematics.yaml",
    )
    _parameterfile_kinematics = ParameterFile(
        param_file=_filepath_kinematics, allow_substs=True
    )
    _parameterfile_kinematics.evaluate(context=context)

    # Joint limits
    _filepath_joint_limits = os.path.join(
        get_package_share_directory("ag_robot_moveit_config"),
        "config/joint_limits.yaml",
    )
    _parameterfile_joint_limits = ParameterFile(
        param_file=_filepath_joint_limits, allow_substs=True
    )
    _parameterfile_joint_limits.evaluate(context=context)

    # MoveIt controllers
    _filepath_moveit_controllers = os.path.join(
        get_package_share_directory("ag_robot_moveit_config"),
        "config/moveit_controllers.yaml",
    )
    _parameterfile_moveit_controllers = ParameterFile(
        param_file=_filepath_moveit_controllers, allow_substs=True
    )
    _parameterfile_moveit_controllers.evaluate(context=context)

    # Hardware controllers
    _filepath_amiga_controllers = os.path.join(
        get_package_share_directory("ag_robot_moveit_config"),
        "config/amiga_controllers.yaml",
    )
    _parameterfile_amiga_controllers = ParameterFile(
        param_file=_filepath_amiga_controllers, allow_substs=True
    )

    ################################
    # Linear slider controllers
    ################################
    _filepath_linear_slider_controllers = os.path.join(
        get_package_share_directory("linear_slider_controllers"),
        "config/linear_slider_controllers.yaml",
    )
    _parameterfile_linear_slider_controllers = ParameterFile(
        param_file=_filepath_linear_slider_controllers, allow_substs=True
    )
    _parameterfile_linear_slider_controllers.evaluate(context=context)

    _filepath_ur_controllers = os.path.join(
        get_package_share_directory("ag_robot_moveit_config"),
        "config/ur_controllers.yaml",
    )
    _parameterfile_ur_controllers = ParameterFile(
        param_file=_filepath_ur_controllers, allow_substs=True
    )
    _parameterfile_ur_controllers.evaluate(context=context)

    ##############################
    # MoveIt Configs Builder
    ##############################
    # warn(xacro_mappings)
    mcb = MoveItConfigsBuilder(
        robot_name="ag_robot", package_name="ag_robot_moveit_config"
    )
    mcb.robot_description(
        file_path=os.path.join(
            get_package_share_directory("ag_robot_description"),
            "urdf/ag_robot.urdf.xacro",
        ),
        mappings=xacro_mappings,
    )
    mcb.robot_description_semantic(
        file_path=os.path.join(
            get_package_share_directory("ag_robot_description"),
            "srdf/ag_robot.srdf",
        ),
        # mappings=xacro_mappings,
    )
    moveit_configs = (
        mcb.to_moveit_configs()
    )  # this is a bunch of bs, find way to disable automatic srdf search?
    data = srdf_generator.parse_urdf_relationships(
        mcb.to_moveit_configs().robot_description["robot_description"]
    )
    pairs = srdf_generator.collision_disable_pairs(
        data["adjacency"], max_distance=1
    )
    json_pairs = json.dumps(pairs)
    # logger.warn(f"{json_pairs}")
    xacro_mappings.update({"collisions": json_pairs})
    xacro_mappings.update({"num_collisions": str(int(len(pairs)))})

    mcb.robot_description_semantic(
        file_path=os.path.join(
            get_package_share_directory("ag_robot_description"),
            "srdf/ag_robot.srdf.xacro",
        ),
        mappings=xacro_mappings,
    )
    mcb.robot_description_kinematics(
        file_path=_parameterfile_kinematics.param_file
    )
    mcb.joint_limits(file_path=_parameterfile_joint_limits.param_file)
    mcb.pilz_cartesian_limits(
        file_path=os.path.join(
            get_package_share_directory("ag_robot_moveit_config"),
            "config/pilz_cartesian_limits.yaml",
        )
    )
    mcb.trajectory_execution(
        _parameterfile_moveit_controllers.param_file,
        moveit_manage_controllers=False,
    )
    moveit_configs = mcb.to_moveit_configs()

    moveit_configs_dict = moveit_configs.to_dict()

    # warn(ag_robot_moveit_configs.perform(context))
    # warn(moveit_configs.to_dict())
    SetLaunchConfiguration(
        name="ag_robot_robot_description",
        value=moveit_configs_dict["robot_description"],
    ).execute(context=context)

    update_rate_config_file = PathJoinSubstitution(
        [
            get_package_share_directory("ur_robot_driver"),
            "config",
            ur_type.perform(context) + "_update_rate.yaml",
        ]
    )

    ##############################################################
    # SAVE HARD-CODED URDF
    import xml.etree.ElementTree as ET

    et = ET.XML(moveit_configs.robot_description["robot_description"])
    tree = ET.ElementTree(et)
    ET.indent(tree)
    tree.write(
        "/home/luke/ag_robot_ws/src/ag-robot/ag_robot_description/urdf/tmp/ag_robot.urdf",
        encoding="utf-8",
        xml_declaration=True,
    )

    # Save HARD-CODED SRDF
    et = ET.XML(
        moveit_configs.robot_description_semantic["robot_description_semantic"]
    )
    tree = ET.ElementTree(et)
    ET.indent(tree)
    tree.write(
        "/home/luke/ag_robot_ws/src/ag-robot/ag_robot_description/srdf/tmp/ag_robot.srdf",
        encoding="utf-8",
        xml_declaration=True,
    )

    # ##############################################################

    ##################
    # Nodes
    ##################
    _node_robot_state_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[moveit_configs.robot_description],
    )
    # ur_prefix = ur_tf_prefix
    _node_ros2_control = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            moveit_configs.robot_description,
            update_rate_config_file,
            _parameterfile_linear_slider_controllers,
        ],
        namespace="linear_slider",
        output="screen",
        condition=IfCondition(use_mock_hardware),
    )

    _node_joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "linear_slider/controller_manager",
        ],
    )

    # Planning Configuration
    ompl_planning_pipeline_config = {
        "move_group": {
            "planning_plugin": "ompl_interface/OMPLPlanner",
            "request_adapters": """default_planner_request_adapters/AddTimeOptimalParameterization default_planner_request_adapters/FixWorkspaceBounds default_planner_request_adapters/FixStartStateBounds default_planner_request_adapters/FixStartStateCollision default_planner_request_adapters/FixStartStatePathConstraints""",
            "start_state_max_bounds_error": 0.1,
        }
    }
    _filepath_ompl_planning = os.path.join(
        get_package_share_directory("ag_robot_moveit_config"),
        "config",
        "ompl_planning.yaml",
    )
    _parameterfile_ompl_planning = ParameterFile(
        param_file=_filepath_ompl_planning, allow_substs=True
    )
    _parameterfile_ompl_planning.evaluate(context=context)
    with open(_parameterfile_ompl_planning.param_file) as f:
        _yamlcontent_ompl_planning = yaml.safe_load(f)
    ompl_planning_pipeline_config["move_group"].update(
        _yamlcontent_ompl_planning
    )

    if use_mock_hardware.perform(context) == "true":
        moveit_configs.trajectory_execution[
            "scaled_joint_trajectory_controller"
        ]["default"] = False
        moveit_configs.trajectory_execution["joint_trajectory_controller"][
            "default"
        ] = True

    # TODO: If trajectory_execution is part of mcb, check to see if this should be in yaml file?
    params_trajectory_execution = {
        "trajectory_execution.allowed_execution_duration_scaling": 1.2,
        "trajectory_execution.allowed_goal_duration_margin": 0.5,
        "trajectory_execution.allowed_start_tolerance": 0.01,
    }

    # logger.warn(f"{moveit_configs.trajectory_execution}")

    warehouse_ros_config = {
        "warehouse_plugin": "warehouse_ros_sqlite::DatabaseConnection",
        "warehouse_host": warehouse_sqlite_path,
        "warehouse_port": 33829,
    }

    _node_warehouse_server = Node(
        package="moveit_ros_warehouse",
        executable="moveit_warehouse_services",
        output="screen",
        parameters=[
            warehouse_ros_config,
        ],
    )

    _node_move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_configs.robot_description,
            moveit_configs.robot_description_semantic,
            moveit_configs.robot_description_kinematics,
            moveit_configs.joint_limits,
            ompl_planning_pipeline_config,
            # trajectory_execution,
            # moveit_controllers,
            {
                "moveit_simple_controller_manager": moveit_configs.trajectory_execution,
                "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
            },
            params_trajectory_execution,
            moveit_configs.planning_scene_monitor,
            {"use_sim_time": use_mock_hardware},
            warehouse_ros_config,
        ],
    )

    # MoveIt Servo
    _filepath_servo_config = PathJoinSubstitution(
        [
            get_package_share_directory("ag_robot_moveit_config"),
            "config",
            "ag_robot_servo.yaml",
        ]
    )
    _parameterfile_servo_config = ParameterFile(
        _filepath_servo_config, allow_substs=True
    )
    _parameterfile_servo_config.evaluate(context=context)
    with open(_parameterfile_servo_config.param_file) as f:
        _yamlcontent_servo_config = yaml.safe_load(f)
    servo_params = dict(moveit_servo=_yamlcontent_servo_config)

    _node_servo = Node(
        package="moveit_servo",
        executable="servo_node_main",
        output="screen",
        parameters=[
            servo_params,
            moveit_configs.robot_description,
            moveit_configs.robot_description_semantic,
            moveit_configs.robot_description_kinematics,
            moveit_configs.joint_limits,
        ],
        condition=IfCondition(launch_servo),
    )

    rviz_config_file = PathJoinSubstitution(
        [
            get_package_share_directory("ag_robot_bringup"),
            "rviz",
            "ag_robot.rviz",
        ]
    )
    _node_rviz = Node(
        package="rviz2",
        condition=IfCondition(launch_rviz),
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[
            moveit_configs.robot_description,
            moveit_configs.robot_description_semantic,
            moveit_configs.robot_description_kinematics,
            moveit_configs.joint_limits,
            ompl_planning_pipeline_config,
            warehouse_ros_config,
        ],
    )

    _register_event_delay_rviz_after_JSB_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=_node_joint_state_broadcaster_spawner,
            on_exit=[_node_rviz, _node_warehouse_server],
        )
    )

    # Spawn controllers
    def controller_spawner(controllers, active=True):
        inactive_flags = ["--inactive"] if not active else []
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "--controller-manager",
                "/controller_manager",
                "--controller-manager-timeout",
                controller_spawner_timeout,
            ]
            + inactive_flags
            + controllers,
        )

    controllers_active = [
        # "io_and_status_controller",
        # "speed_scaling_state_broadcaster",
        # "force_torque_sensor_broadcaster",
        # "tcp_pose_broadcaster",
        # "ur_configuration_controller",
    ]
    controllers_inactive = [
        "scaled_joint_trajectory_controller",
        "joint_trajectory_controller",
        # "forward_velocity_controller",
        "forward_position_controller",
        # "force_mode_controller",
        # "passthrough_trajectory_controller",
        # "freedrive_mode_controller",
        # "tool_cont_controller",
    ]

    _register_event_delay_SJTC_after_JSB = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=_node_joint_state_broadcaster_spawner,
            on_exit=[
                controller_spawner(controllers=["joint_trajectory_controller"])
            ],
        )
    )

    # if start_servo_mode.perform(context) == "true":
    #     controllers_active.insert(0, "forward_position_controller")
    #     controllers_inactive.remove("forward_position_controller")
    # else:
    #     if use_mock_hardware.perform(context) == "true":
    #         controllers_active.insert(0, "joint_trajectory_controller")
    #         controllers_inactive.remove("joint_trajectory_controller")
    #     else:
    #         controllers_active.insert(0, "scaled_joint_trajectory_controller")
    #         controllers_inactive.remove("scaled_joint_trajectory_controller")

    # controller_spawners = [controller_spawner(controllers_active)] + [
    #     controller_spawner(controllers_inactive, active=False)
    # ]

    # # Delay loading and activation of robot_controller after 'joint_state_broadcaster'
    # _register_events_delay_robot_controller_spawners_after_JSB_spawner = []
    # for controller in controller_spawners:
    #     _register_events_delay_robot_controller_spawners_after_JSB_spawner.append(
    #         RegisterEventHandler(
    #             event_handler=OnProcessExit(target_action=_node_joint_state_broadcaster_spawner, on_exit=[controller])
    #         )
    #     )

    _to_start = [
        # _node_move_group,
        # _node_robot_state_pub,
        # _node_ros2_control,
        # _node_joint_state_broadcaster_spawner,
        # _register_event_delay_rviz_after_JSB_spawner,
        # # _register_events_delay_robot_controller_spawners_after_JSB_spawner,
        # _register_event_delay_SJTC_after_JSB,
        # _node_servo,
    ]

    return _to_start


def generate_launch_description():
    declared_configs = [
        dict(
            name="ag_robot_description",
            default_value="None",
            description="Robot description for the ",
        ),
        dict(
            name="ag_robot_kinematics",
            default_value="None",
            description="MoveIt Configs dictionary for passing to other launch files",
        ),
        dict(
            name="ag_robot_tf_prefix",
            default_value="ag_robot",
            description="TF prefix for the ag robot",
        ),
        dict(
            name="ag_robot_semantic_description",
            default_value="None",
            description="MoveIt Configs dictionary for passing to other launch files",
        ),
        dict(
            name="controller_spawner_timeout",
            default_value="10",
            description="Timeout used when spawning controllers",
        ),
        dict(
            name="headless_mode",
            default_value="true",
            description="Headless mode for the UR robot",
            choices=["true", "false"],
        ),
        dict(
            name="launch_rviz",
            default_value="true",
            description="Launch rviz",
            choices=["true", "false"],
        ),
        dict(
            name="launch_servo",
            default_value="true",
            description="Launch servo",
            choices=["true", "false"],
        ),
        dict(
            name="launch_amiga_hardware",
            default_value="false",
            description="Launch linear slider",
            choices=["true", "false"],
        ),
        dict(
            name="launch_linear_slider_hardware",
            default_value="false",
            description="Launch linear slider",
            choices=["true", "false"],
        ),
        dict(
            name="launch_ur5e_hardware",
            default_value="false",
            description="Launch UR robot",
            choices=["true", "false"],
        ),
        dict(
            name="linear_slider_tf_prefix",
            default_value="linear_slider",
            description="TF prefix for the linear slider",
        ),
        dict(
            name="mock_sensor_commands",
            default_value="false",
            description="Mock sensor commands",
        ),
        dict(
            name="start_servo_mode",
            default_value="forward_position_controller",
            description="Default UR controller",
        ),
        dict(
            name="ur_robot_ip",
            default_value="169.254.177.220",
            description="IP address for the UR robot",
        ),
        dict(
            name="ur_tf_prefix",
            default_value="ur5e",
            description="TF prefix for the UR robot",
        ),
        dict(name="ur_type", default_value="ur5e", description="UR robot type"),
        dict(
            name="use_mock_hardware",
            default_value="false",
            description="Use mock hardware, does not connect to external robots.",
        ),
        dict(
            name="warehouse_sqlite_path",
            default_value=os.path.expanduser("~/.ros/warehouse_ros.sqlite"),
        ),
    ]

    declared_args = [
        DeclareLaunchArgument(
            name=config.get("name"),
            default_value=config.get("default_value"),
            choices=config.get("choices"),
            description=config.get("description"),
        )
        for config in declared_configs
    ]

    ld = LaunchDescription(
        declared_args + [OpaqueFunction(function=launch_setup)]
    )

    return ld
