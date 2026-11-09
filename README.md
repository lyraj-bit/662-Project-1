# 662-Project-1

building package: 
```bash
colcon build --packages-select train --cmake-clean-cache
```

## Executables:

teleop:
```bash
ros2 run train teleop.py
```

closed-loop controller:
```bash 
ros2 run train train_goal_controller.py
```

