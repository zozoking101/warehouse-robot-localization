#!/usr/bin/env python3
"""Writes worlds/warehouse.sdf and config/landmarks.yaml. Run from the package folder."""
import yaml

LANDMARKS = [(-8, -5), (-8, 5), (0, -5.5), (0, 5.5), (8, -5), (8, 5)]   # pillar centres (x, y), metres
SHELVES = [(-4, 0), (4, 0)]                                            # each 0.8 x 6 x 1.8 m
OBSTACLES = [('obs1', -8, -3.5, 1.5708), ('obs2', 8, 3.5, -1.5708)]    # name, x, y, yaw (patrol along y)

def static_box(name, x, y, z, sx, sy, sz, rgb):
    r, g, b = rgb
    return f'''
    <model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual>
      </link></model>'''

def static_cylinder(name, x, y, radius, height, rgb):
    r, g, b = rgb
    return f'''
    <model name="{name}"><static>true</static><pose>{x} {y} {height/2} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><cylinder><radius>{radius}</radius><length>{height}</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>{radius}</radius><length>{height}</length></cylinder></geometry>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual>
      </link></model>'''

def obstacle(name, x, y, yaw):
    """Small differential-drive vehicle (0.4 x 0.3 x 0.5 m box) driven through /<name>/cmd_vel."""
    inertial = '<inertial><mass>0.5</mass><inertia><ixx>0.002</ixx><iyy>0.002</iyy><izz>0.002</izz></inertia></inertial>'
    def wheel(side, ypos):
        return f'''
      <link name="{side}_wheel"><pose>0 {ypos} 0.1 -1.5707 0 0</pose>{inertial}
        <collision name="c"><geometry><cylinder><radius>0.1</radius><length>0.05</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>0.1</radius><length>0.05</length></cylinder></geometry></visual></link>
      <joint name="{side}_wheel_joint" type="revolute"><parent>chassis</parent><child>{side}_wheel</child>
        <axis><xyz expressed_in="__model__">0 1 0</xyz></axis></joint>'''
    return f'''
    <model name="{name}"><pose>{x} {y} 0 0 0 {yaw}</pose>
      <link name="chassis"><pose>0 0 0.3 0 0 0</pose>
        <inertial><mass>5</mass><inertia><ixx>0.2</ixx><iyy>0.2</iyy><izz>0.2</izz></inertia></inertial>
        <collision name="c"><geometry><box><size>0.4 0.3 0.5</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>0.4 0.3 0.5</size></box></geometry>
          <material><ambient>1 0.5 0 1</ambient><diffuse>1 0.5 0 1</diffuse></material></visual></link>{wheel('left', 0.22)}{wheel('right', -0.22)}
      <link name="caster"><pose>0.15 0 0.05 0 0 0</pose>{inertial}
        <collision name="c"><geometry><sphere><radius>0.05</radius></sphere></geometry>
          <surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><sphere><radius>0.05</radius></sphere></geometry></visual></link>
      <joint name="caster_joint" type="ball"><parent>chassis</parent><child>caster</child></joint>
      <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
        <left_joint>left_wheel_joint</left_joint><right_joint>right_wheel_joint</right_joint>
        <wheel_separation>0.44</wheel_separation><wheel_radius>0.1</wheel_radius>
        <topic>/{name}/cmd_vel</topic><odom_publish_frequency>1</odom_publish_frequency>
      </plugin></model>'''

parts = []
parts.append(static_box('wall_n', 0, 7.05, 1.0, 20.2, 0.1, 2.0, (0.7, 0.7, 0.7)))
parts.append(static_box('wall_s', 0, -7.05, 1.0, 20.2, 0.1, 2.0, (0.7, 0.7, 0.7)))
parts.append(static_box('wall_e', 10.05, 0, 1.0, 0.1, 14.0, 2.0, (0.7, 0.7, 0.7)))
parts.append(static_box('wall_w', -10.05, 0, 1.0, 0.1, 14.0, 2.0, (0.7, 0.7, 0.7)))
for i, (x, y) in enumerate(SHELVES):
    parts.append(static_box(f'shelf{i}', x, y, 0.9, 0.8, 6.0, 1.8, (0.4, 0.4, 0.8)))
for i, (x, y) in enumerate(LANDMARKS):
    parts.append(static_cylinder(f'pillar{i}', x, y, 0.25, 2.0, (0.8, 0.1, 0.1)))
for name, x, y, yaw in OBSTACLES:
    parts.append(obstacle(name, x, y, yaw))

world = f'''<?xml version="1.0"?>
<sdf version="1.9">
  <world name="warehouse">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.5 0.1 -0.9</direction></light>
    <model name="ground"><static>true</static><link name="link">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry></collision>
      <visual name="v"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        <material><ambient>0.5 0.5 0.5 1</ambient><diffuse>0.5 0.5 0.5 1</diffuse></material></visual></link></model>
    {''.join(parts)}
  </world>
</sdf>'''

open('worlds/warehouse.sdf', 'w').write(world)
yaml.safe_dump({'landmarks': [[float(x), float(y)] for x, y in LANDMARKS]}, open('config/landmarks.yaml', 'w'))
print('wrote worlds/warehouse.sdf and config/landmarks.yaml')
