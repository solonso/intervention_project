# intervention_project

## To Run

Use the unified `test.launch` file with the appropriate `robot_mode`:

### SwiftPro with Task-Priority Control
\`\`\`bash
roslaunch intervention_project test.launch robot_mode:=swiftpro
\`\`\`

### Turtlebot + SwiftPro (HOI)
\`\`\`bash
roslaunch intervention_project test.launch robot_mode:=hoi
\`\`\`

### SwiftPro with Resolved-Rate Control Only
\`\`\`bash
roslaunch intervention_project test.launch robot_mode:=resolvedrate
\`\`\`

## Issues

Robot not visible in RViz:
\`\`\`bash
RViz >> Global Options >> Fixed Frame -> swiftpro/manipulator_base_link
\`\`\`

For HOI mode:
\`\`\`bash
RViz >> Global Options >> Fixed Frame -> turtlebot/swiftpro/manipulator_base_link
\`\`\`

## Joint Limit Control

Joint limits are enforced using orientation-based constraints on link frames. The robot URDF specifies the following physical joint limits:

- Joint 1: [-1.571, 1.571]  
- Joint 2: [-1.571, 0.05]  
- Joint 3: [-1.571, 0.05]  
- Joint 4: [-1.571, 1.571]  

Currently, we constrain all joints in the controller to the narrower range:
\`\`\`
[-0.5, 0.5] with a margin of 0.05
\`\`\`

This is implemented as:
\`\`\`python
activation = [0.5, 0.05, -0.5, 0.05]  # [upper, upper_margin, lower, lower_margin]
\`\`\`

## Practical Tuning Strategy

1. Start with:  
\`\`\`
activation = [0.5, 0.05, -0.5, 0.05]
\`\`\`

2. If the robot reacts too late or hits joint limits:  
   - Increase the margin (e.g., 0.1)

3. If the robot reacts too early or interferes with task motion:  
   - Decrease the margin (e.g., 0.03)

## Key Insight

To ensure correct behavior:

- \`upper - upper_margin\` must remain > any active joint value to trigger deactivation  
- \`lower + lower_margin\` must remain < any active joint value to trigger deactivation

So:

- \`upper_margin < upper\`  
- \`lower_margin > lower\`  

Otherwise, the task may stay active forever or never activate.

## Aruco detection
need to integrate it with the launcher

rosrun intervention_project aruco_detector_node.py

it will run a node that publish aruco pose in /aruco/poses_world discarting all poses close in a 0.5m threshold (it consider only 1 pose)

## Behaviour tree V1.0

rosrun intervention_project pick_place_tree.py

    * DetectObj: behaviour to detect object pose with aruco
    * Pick: behaviour to pick an object
          - prepositioning mobile base + arm to approach position
          - activate vacuum 
          - move arm to pick position
          - move arm and detect movement of the aruco to check if the object is picked
          - move arm to safe position
    * Place: behaviour to place the object
          - prepositioning mobile base + arm to approach position
          - move arm to place position
          - deactivate vacuum
          - move arm and detect movement of the aruco to check if the object is placed
          - move arm to safe position

