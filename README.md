# Mimik Task
Library for building complex tasks using the [Moveit Task Constructor](https://github.com/ros-planning/moveit_task_constructor) (MTC) framework.

## Simulation

``` sh
# launch the desired robot (ur3 | ur5 | panda)
$ roslaunch mimik_task_demo demo_ur3.launch

# in another terminal, start the protocol (alpha | beta | gamma)
$ roslaunch mimik_task_demo alpha_protocol.launch
```


## Real Hardware

``` sh
# 1st terminal
$ roslaunch mimik_robot_setup_bringup mimik_ur3_lab3023_bringup.launch robot_ip:=192.168.0.8

# 2nd terminal
$ roslaunch mimik_task_demo demo_ur3.launch simulation:=false

# 3rd terminal (alpha | beta | gamma)
$ roslaunch mimik_task_demo alpha_protocol.launch simulation:=false
```
