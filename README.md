# Spine Robot Surgery Workspace

This repository contains a ROS 2 workspace dedicated to simulating and controlling the Elfin robotic arm for tasks related to spine surgery planning. It integrates modified third-party packages with custom planning logic and visualization tools.

## Features

- Elfin Robot Simulation: Complete URDF and configuration for the Elfin robot in a Gazebo/RViz environment.

- Surgical Planning Integration: Custom modifications to the slicer_ros2_module for data exchange.

- Custom Cartesian Planner GUI: A Python node with a graphical user interface (GUI) for interactive planning of robot end-effector poses (Cartesian goals).

- Simplified Launch Files: Pre-configured launch files for quick setup of the simulation and planning environment.

## Prerequisites

This project requires a working installation of ROS 2 (Humble Hawksbill) and standard development tools. Besides, we also need to build 3D Slicer application from Source

1. ROS 2 Humble Installation: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html

2. ROS 2 Development Tools: rosdep, colcon, etc.
    ```
    sudo apt install ros-dev-tools
    ```

3. Build 3D Slicer from Source: https://slicer.readthedocs.io/en/latest/developer_guide/build_instructions/linux.html

## Setup and Installation

Follow these steps to set up the workspace and build all packages.

1. Create a root directory
    ```
    cd
    mkdir spine_robot_surgery
    ```

2. Navigate to the root directory and Clone the Repository 
    ```
    cd spine_robot_surgery
    git clone git@github.com:dianbot0704/intraop-plan-extension.git
    ```  

3. Resolve Dependencies
    Navigate to the ros2 workspace and use rosdep to install any system dependencies required by the ROS2 packages
    ```
    cd spine_robot_surgery_ws
    sudo rosdep init
    rosdep update
    rosdep install --from-paths src --ignore-src -r -y
    ```

4. Build the Workspace  
    For the first time build, specify the Slicer_DIR (as mentioned [here](https://slicer-ros2.readthedocs.io/en/v1.0/pages/getting-started.html#pre-requisites)) to build the slicer_ros2_module package
    ```
    colcon build --packages-select slicer_ros2_module --cmake-args \
        -DSlicer_DIR:PATH=<path_to_Slicer>/Slicer-SuperBuild-Debug/Slicer-build \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_C_COMPILER:PATH=<path_to_compiler>
    ```
    After finish build the slicer_ros2_module package, build all the remain packages.
    ```
    colcon build --symlink-install
    ```
    For the future builds, just use `colcon build --symlink-install` 

## Usage

Source the workspace and launch the GUI. 
```
source install/setup.zsh
ros2 launch spine_robot_launch simple_gui.launch.py
```
It will bring up the robot model in RViz, Gazebo, and open the simple GUI window for controlling robot end-effector.

## Package Breakdown

| Package Name | Type | Description |
| :----------- | :--- | :---------- |
| elfin_robot_ros2 | Modified External | Base package for the Elfin arm. Modified: Some packages are removed, only use packages that related to Elfin E10L. |
| slicer_ros2_module | Modified External | Provides ROS 2 interface for 3D Slicer. Modified: prefix handling in URDF file processing. |
| elfin_planner | Custom Code | Python node that provides a GUI for defining Cartesian goals. |
| spine_robot_launch | Custom Code | Contains centralized launch file |