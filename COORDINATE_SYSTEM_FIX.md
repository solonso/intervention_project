# Coordinate System Standardization Fix

## Problem
The project had inconsistent coordinate system handling between planning and intervention components, causing the need to flip odometry signs for different subsystems to work.

## Root Cause
The Kobuki robot publishes odometry with:
- **Y position**: `-pose.y()` (left positive, which is unconventional)
- **Yaw angle**: `-pose.heading()` (clockwise positive, which is unconventional)

This conflicts with standard ROS coordinate conventions where:
- **Y should be forward-positive** 
- **Yaw should be counter-clockwise positive**

## Solution
Implemented **unified coordinate system conversion** across all components:

### 1. Intervention System (`tp_manipulator.py`, `mobilemanipulator.py`)
- **Input**: Convert robot odometry to standard ROS convention
  - `y = -odom.y` (flip Y to forward-positive)
  - `yaw = -odom.yaw` (flip yaw to counter-clockwise positive)
- **Output**: Convert velocity commands back to robot convention
  - `cmd.angular.z = -w` (flip angular velocity back to clockwise for robot)

### 2. Planning System (`path_*.py`, `turtlebot_online_path_planning_node.py`)
- **Input**: Convert robot odometry to standard ROS convention (same as intervention)
  - `y = -odom.y` (flip Y to forward-positive)  
  - `yaw = -odom.yaw` (flip yaw to counter-clockwise positive)
- **Output**: Convert velocity commands back to robot convention
  - `cmd.angular.z = -w` (flip angular velocity back to clockwise for robot)

### 3. Path Controller (`PidController.py`)
- **Input**: Convert robot odometry to standard ROS convention
- **Output**: Convert angular velocity back to robot convention

## Files Modified
1. `src/tp_manipulator.py` - odom_cbk(), send_velocity()
2. `src/mobilemanipulator.py` - odom_callback(), get_current_pose()  
3. `path_controllers/PidController.py` - odom_callback(), move_to_point(), send_command()
4. `src/PathBehavior/path_Explore.py` - _cb_odom(), update()
5. `src/PathBehavior/path_FindNBV.py` - _cbk_odom()
6. `src/PathBehavior/path_PlanPath.py` - odom_callback() 
7. `src/turtlebot_online_path_planning_node.py` - get_odom()

## Result
- **Both planning and intervention systems now use the same coordinate convention internally**
- **Both systems convert back to robot convention for velocity commands**
- **No more need to manually flip odometry signs - it's handled automatically**
- **Consistent behavior across all components**

## Testing
After these changes:
1. Planning system should work with original robot odometry
2. Intervention system should work with original robot odometry  
3. Both systems should work together seamlessly
4. Robot should move in expected directions for both systems 