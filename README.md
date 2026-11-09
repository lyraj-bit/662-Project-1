# 662-Project-1

building package: 
```bash
colcon build --packages-select train --cmake-clean-cache
```

## Executables:

open gazebo sim:
```bash
ros2 launch train track.launch.py
```

teleop:
```bash
ros2 run train teleop.py
```

press `esc` key to quit teleop node.


closed-loop controller:
```bash 
ros2 run train train_goal_controller.py
```

