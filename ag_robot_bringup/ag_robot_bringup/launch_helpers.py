#!/usr/bin/env python3
from ament_index_python import get_package_share_directory
from launch import LaunchContext
from launch.actions import SetLaunchConfiguration
import os
import yaml

def load_file(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)

    try:
        with open(absolute_file_path, "r") as file:
            return file.read()
    except EnvironmentError:  # parent of IOError, OSError *and* WindowsError where available
        return None


def load_yaml(package_name: str, file_path: str) -> dict:
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    print(absolute_file_path)
    try:
        with open(absolute_file_path, "r") as file:
            return yaml.safe_load(file)
    except EnvironmentError:  # parent of IOError, OSError *and* WindowsError where available
        return None
    

def build_xacro_args_from_robot_stack(robot_config: dict, launch_context: LaunchContext) -> dict:
    """Dynamically build the robot using the robot.yaml file"""
    parent_child_mappings = {}

    # Add the required urdf args from each element of the robot_stack config
    for i, robot_part in enumerate(robot_config["robot_stack"]):
        robot_part = robot_part.strip().lower()
        robot_part_description_package = robot_part + "_description"
        # Assign parent frames
        if i == 0:
            parent_child_mappings.update({f"parent{i}": "world"})
            # Set the robot's base part as a launch config to pass to nodes
            robot_base_part = SetLaunchConfiguration(name="robot_base_part", value=robot_part)
            robot_base_part.execute(context=launch_context)
        else:
            parent_child_mappings.update({f"parent{i}": robot_config["robot_stack"][i - 1]})
        # Assign part frame ids
        parent_child_mappings.update({f"robot_part{i}": robot_config["robot_stack"][i]})
        # Add each robot part's config to the robot_conf
        part_conf = load_yaml(
            package_name=robot_part_description_package, file_path=os.path.join("config", f"{robot_part}.yaml")
        )
        if part_conf is not None:
            parent_child_mappings.update(part_conf)
        else:
            raise ValueError(f"Robot part {robot_part} not found in {robot_part_description_package}")

    # Set the robot's end-effector part as a launch config to pass to the nodes
    else:
        robot_eef_part = SetLaunchConfiguration(name="robot_eef_part", value=robot_part)
        robot_eef_part.execute(context=launch_context)


    return parent_child_mappings

    