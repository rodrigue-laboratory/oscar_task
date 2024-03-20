<?xml version="1.0"?>
<launch>
  <arg name="config_file" doc="collision checking benchmark configuration file" />
  <arg name="node_type" doc="executable name" />
  <arg name="visualize" default="" doc="turns on and off visualization with rviz (bool type)"/>

  <!-- By default, we are not in debug mode -->
  <arg name="debug" default="false" />
  <arg unless="$(arg debug)" name="launch_prefix" value="" />
  <arg     if="$(arg debug)" name="launch_prefix" value="gdb --args" />

  <!-- Load RViz without robot_description -->
  <include file="$(find moveit_benchmark_suite_mtc)/launch/moveit_rviz.launch" if="$(eval bool(visualize) == 1)">
    <!--<arg name="debug" value="$(arg debug)"/>-->
    <arg name="rviz_config" value="$(find mimik_task_space)/etc/mtc_ur3_mobile.rviz"/>
  </include>

  <!-- Launch benchmark node -->
  <!-- Launch benchmark node -->
  <node name="mimik_demo" pkg="mimik_task_space" type="$(arg node_type)" output="screen" required="true" launch-prefix="$(arg launch_prefix)" >

    <rosparam command="load" file="$(arg config_file)"/>
    <param name="visualize" value="$(arg visualize)"/>
    <param name="config_file" value="$(arg config_file)"/>

    <param name="execute" value="false" />
  </node>
</launch>
