#!/usr/bin/env python3
"""Create a non-destructive, independent 2WD Gazebo variant inside GPSRobot_SIM_2WD_PLANET.
No launch, install, Firebase or files outside the project are modified.
"""
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

ROOT = Path.home() / 'GPSRobot_Versions/GPSRobot_SIM_2WD_PLANET'
PKG = ROOT / 'ackermann_ws/src/vehicle_description'
NAV = ROOT / 'GPSRobot_Project/navigation/gpsrobot_rpp_v2_debug'

base_x = PKG / 'urdf/vehicle_diff_sensors_ekf.urdf.xacro'
base_y = PKG / 'config/controllers_diff_ekf.yaml'
base_l = PKG / 'launch/gazebo_diff_sensors_ekf.launch.py'
base_n = NAV / 'gpsrobot_all.launch.py'

out_x = PKG / 'urdf/vehicle_2wd_planet.urdf.xacro'
out_y = PKG / 'config/controllers_2wd_planet.yaml'
out_l = PKG / 'launch/gazebo_2wd_planet.launch.py'
out_n = NAV / 'gpsrobot_all_2wd_planet.launch.py'

for p in [base_x, base_y, base_l, base_n]:
    if not p.is_file():
        sys.exit(f'[DUNG] Khong tim thay tep nguon: {p}')
for p in [out_x, out_y, out_l, out_n]:
    if p.exists():
        sys.exit(f'[DUNG] Tep dich da ton tai, khong ghi de: {p}')

def replace_once(src, old, new, label):
    n = src.count(old)
    if n != 1:
        raise ValueError(f'{label}: can 1 cho, tim thay {n} cho')
    return src.replace(old, new, 1)

x = base_x.read_text(encoding='utf-8')
for name, old, new in [
    ('body_length', '0.70', '0.50'),
    ('body_width', '0.46', '0.32'),
    ('body_bottom', '0.09', '0.055'),
    ('vehicle_top', '0.28', '0.155'),
    ('wheel_radius', '0.14', '0.10'),
    ('wheel_width', '0.13', '0.05'),
    ('wheel_separation', '0.60', '0.395'),
]:
    x = replace_once(x, f'<xacro:property name="{name}" value="{old}"/>',
                         f'<xacro:property name="{name}" value="{new}"/>', name)

old_section_start = '  <!-- 4 BANH XE VI SAI -->'
old_section_end = '  </ros2_control>'
if x.count(old_section_start) != 1 or x.count(old_section_end) != 1:
    sys.exit('[DUNG] Cau truc doan banh va ros2_control khong nhu du kien')
start = x.index(old_section_start)
end = x.index(old_section_end, start) + len(old_section_end)

section = '''  <!-- 2 drive wheels, 2 passive 360-degree swivel caster wheels -->
  <!-- Caster trail and mass: provisional values for simulation -->
  <xacro:property name="caster_radius" value="0.02"/>
  <xacro:property name="caster_width" value="0.015"/>
  <xacro:property name="caster_mass" value="0.10"/>
  <xacro:property name="caster_trail" value="0.012"/>

  <xacro:wheel name="left_wheel" x="0" y="${wheel_separation/2.0}"/>
  <xacro:wheel name="right_wheel" x="0" y="${-wheel_separation/2.0}"/>

  <!-- Pivot point has free yaw; wheel axle has free roll. -->
  <xacro:macro name="passive_caster" params="name pivot_x">
    <link name="${name}_fork_link">
      <inertial>
        <origin xyz="0 0 0"/>
        <mass value="0.05"/>
        <inertia ixx="0.00005" iyy="0.00005" izz="0.00005"
                 ixy="0" ixz="0" iyz="0"/>
      </inertial>
    </link>
    <joint name="${name}_swivel_joint" type="continuous">
      <parent link="base_link"/>
      <child link="${name}_fork_link"/>
      <origin xyz="${pivot_x} 0 ${caster_radius-body_z}"/>
      <axis xyz="0 0 1"/>
      <dynamics damping="0.002" friction="0.0"/>
    </joint>
    <link name="${name}_wheel_link">
      <inertial>
        <mass value="${caster_mass}"/>
        <origin xyz="0 0 0"/>
        <inertia
          ixx="${caster_mass*(3*caster_radius*caster_radius+caster_width*caster_width)/12.0}"
          iyy="${caster_mass*caster_radius*caster_radius/2.0}"
          izz="${caster_mass*(3*caster_radius*caster_radius+caster_width*caster_width)/12.0}"
          ixy="0" ixz="0" iyz="0"/>
      </inertial>
      <visual>
        <origin rpy="1.57079632679 0 0"/>
        <geometry><cylinder radius="${caster_radius}" length="${caster_width}"/></geometry>
        <material name="caster_color"><color rgba="0.12 0.12 0.12 1"/></material>
      </visual>
      <collision>
        <origin rpy="1.57079632679 0 0"/>
        <geometry><cylinder radius="${caster_radius}" length="${caster_width}"/></geometry>
      </collision>
    </link>
    <joint name="${name}_roll_joint" type="continuous">
      <parent link="${name}_fork_link"/>
      <child link="${name}_wheel_link"/>
      <origin xyz="${-caster_trail} 0 0"/>
      <axis xyz="0 1 0"/>
      <dynamics damping="0.001" friction="0.0"/>
    </joint>
  </xacro:macro>

  <!-- Wheel centers at x=+/-0.2375 m, close to two chassis ends. -->
  <xacro:passive_caster name="front_caster" pivot_x="${body_length/2.0-0.0005}"/>
  <xacro:passive_caster name="rear_caster" pivot_x="${-body_length/2.0+0.0125+caster_trail}"/>

  <ros2_control name="GazeboSystem" type="system">
    <hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>
    <joint name="left_wheel_joint">
      <command_interface name="velocity"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <joint name="right_wheel_joint">
      <command_interface name="velocity"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <!-- Passive caster states for RViz and JointStateBroadcaster -->
    <joint name="front_caster_swivel_joint">
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <joint name="front_caster_roll_joint">
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <joint name="rear_caster_swivel_joint">
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <joint name="rear_caster_roll_joint">
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
  </ros2_control>'''
x = x[:start] + section + x[end:]
x = replace_once(x, 'config/controllers_diff_ekf.yaml', 'config/controllers_2wd_planet.yaml', 'xacro controller filename')
ET.fromstring(x)

y = base_y.read_text(encoding='utf-8')
y = replace_once(y,
    '''    left_wheel_names:
      - front_left_wheel_joint
      - rear_left_wheel_joint

    right_wheel_names:
      - front_right_wheel_joint
      - rear_right_wheel_joint''',
    '''    left_wheel_names:
      - left_wheel_joint

    right_wheel_names:
      - right_wheel_joint''', 'controller joint list')
y = replace_once(y, 'wheel_separation: 0.60', 'wheel_separation: 0.395', 'controller separation')
y = replace_once(y, 'wheel_radius: 0.14', 'wheel_radius: 0.10', 'controller radius')

l = base_l.read_text(encoding='utf-8')
l = replace_once(l, 'vehicle_diff_sensors_ekf.urdf.xacro', 'vehicle_2wd_planet.urdf.xacro', 'gazebo launch xacro')
l = replace_once(l, 'controllers_diff_ekf.yaml', 'controllers_2wd_planet.yaml', 'gazebo launch yaml')
compile(l, str(out_l), 'exec')

n = base_n.read_text(encoding='utf-8')
n = replace_once(n, 'gazebo_diff_sensors_ekf.launch.py', 'gazebo_2wd_planet.launch.py', 'navigation launch')
compile(n, str(out_n), 'exec')

# All validations above pass before creating any output file.
for path, data in [(out_x, x), (out_y, y), (out_l, l), (out_n, n)]:
    path.write_text(data, encoding='utf-8')
    print('[TAO]', path.relative_to(ROOT))

print('[OK] Da tao bien the 2WD trong ban sao, khong sua file cu')
print('[CHUA TEST] Can build / xacro / Gazebo de kiem chung')
