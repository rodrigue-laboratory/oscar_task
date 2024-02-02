# Mimik Task Space
Quick one shots examples for direct control in task space.

## Open/Close Thermal Cycler Lid (Biorad T100)

### Simulation
On the 1st terminal, launch:

``` sh
# open
roslaunch mimik_task_space mtc_open_lid_biorad_t100.launch

# close
roslaunch mimik_task_space mtc_close_lid_biorad_t100.launch
```

On the 2nd terminal, launch the task node:
``` sh
# open
roslaunch mimik_task_space open_lid_biorad_t100.launch

# close
roslaunch mimik_task_space close_lid_biorad_t100.launch
```

### Real Hardware

Start the UR3 robot.

On the 1st terminal, launch the robot driver:
``` sh
roslaunch mimik_ur3_setup_bringup mimik_ur3_lab_mobile_bringup.launch
```
Jog the robot to an appropriate starting pose. You can check the simulation starting pose to give you an idea.


On the 2nd terminal, launch RViz + MTC plugin + `move_group.launch`:
``` sh
# open
roslaunch mimik_task_space mtc_open_lid_biorad_t100.launch simulation:=false

# close
roslaunch mimik_task_space mtc_close_lid_biorad_t100.launch simulation:=false
```


On the 3rd terminal, launch the task node:
``` sh
# open
roslaunch mimik_task_space open_lid_biorad_t100.launch simulation:=false

# close
roslaunch mimik_task_space close_lid_biorad_t100.launch simulation:=false
```
You can vizualize the task with RViz.


Before executing the task, you must run the `external_ros` program on the teach pendant. Don't forget to press play. You can press `Enter` on the 3rd terminal to execute the planned task.


