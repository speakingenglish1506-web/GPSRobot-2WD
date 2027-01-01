#!/usr/bin/env python3
"""Create separate GPSRobot sensor simulation files. Does not change originals."""
from pathlib import Path
import argparse
import ast
import re
import sys
import xml.etree.ElementTree as ET

SENSORS = r'''
  <!-- GPSRobot sensor frames; virtual placement and visual markers only.
       No new collision shapes, inertial masses or wheel/controller changes. -->
  <link name="imu_link"/>
  <joint name="imu_fixed_joint" type="fixed">
    <parent link="base_link"/><child link="imu_link"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>
  <link name="gps_link">
    <visual>
      <geometry><cylinder radius="0.025" length="0.04"/></geometry>
      <material name="gps_marker"><color rgba="0.95 0.95 0.95 1"/></material>
    </visual>
  </link>
  <joint name="gps_fixed_joint" type="fixed">
    <parent link="base_link"/><child link="gps_link"/>
    <origin xyz="0 0 ${body_height/2+0.02}" rpy="0 0 0"/>
  </joint>
  <link name="camera_link">
    <visual>
      <origin xyz="-0.015 0 0"/>
      <geometry><box size="0.03 0.05 0.04"/></geometry>
      <material name="camera_marker"><color rgba="0.12 0.20 0.35 1"/></material>
    </visual>
  </link>
  <joint name="camera_fixed_joint" type="fixed">
    <parent link="base_link"/><child link="camera_link"/>
    <origin xyz="${body_length/2+0.03} 0 0" rpy="0 0 0"/>
  </joint>
  <link name="camera_optical_frame"/>
  <joint name="camera_optical_joint" type="fixed">
    <parent link="camera_link"/><child link="camera_optical_frame"/>
    <origin xyz="0 0 0" rpy="-1.5707963267948966 0 -1.5707963267948966"/>
  </joint>

  <!-- Attach sensors directly to physical base_link; fixed frames above are
       for TF/visualization, avoiding dependency on fixed-joint preservation. -->
  <gazebo reference="base_link">
    <sensor name="gpsrobot_imu" type="imu">
      <pose>0 0 0 0 0 0</pose>
      <always_on>true</always_on><update_rate>50</update_rate>
      <topic>/gpsrobot/sensors/imu/data</topic>
      <gz_frame_id>imu_link</gz_frame_id>
    </sensor>
    <sensor name="gpsrobot_magnetometer" type="magnetometer">
      <pose>0 0 0 0 0 0</pose>
      <always_on>true</always_on><update_rate>20</update_rate>
      <topic>/gpsrobot/sensors/imu/mag</topic>
      <gz_frame_id>imu_link</gz_frame_id>
    </sensor>
    <sensor name="gpsrobot_navsat" type="navsat">
      <pose>0 0 ${body_height/2+0.02} 0 0 0</pose>
      <always_on>true</always_on><update_rate>5</update_rate>
      <topic>/gpsrobot/sensors/gps/fix</topic>
      <gz_frame_id>gps_link</gz_frame_id>
    </sensor>
    <sensor name="gpsrobot_camera" type="camera">
      <pose>${body_length/2+0.03} 0 0 0 0 0</pose>
      <always_on>true</always_on><update_rate>15</update_rate>
      <topic>/gpsrobot/sensors/camera/image_raw</topic>
      <gz_frame_id>camera_optical_frame</gz_frame_id>
      <camera>
        <camera_info_topic>/gpsrobot/sensors/camera/camera_info</camera_info_topic>
        <horizontal_fov>1.0471975512</horizontal_fov>
        <image><width>640</width><height>480</height><format>R8G8B8</format></image>
        <clip><near>0.03</near><far>50</far></clip>
      </camera>
    </sensor>
  </gazebo>
'''

SYSTEMS = [('physics','Physics'), ('user-commands','UserCommands'),
           ('scene-broadcaster','SceneBroadcaster'), ('imu','Imu'),
           ('magnetometer','Magnetometer'), ('navsat','NavSat'), ('sensors','Sensors')]
BRIDGES = [
    ('/gpsrobot/sensors/imu/data','sensor_msgs/msg/Imu','gz.msgs.IMU'),
    ('/gpsrobot/sensors/imu/mag','sensor_msgs/msg/MagneticField','gz.msgs.Magnetometer'),
    ('/gpsrobot/sensors/gps/fix','sensor_msgs/msg/NavSatFix','gz.msgs.NavSat'),
    ('/gpsrobot/sensors/camera/image_raw','sensor_msgs/msg/Image','gz.msgs.Image'),
    ('/gpsrobot/sensors/camera/camera_info','sensor_msgs/msg/CameraInfo','gz.msgs.CameraInfo'),
]

def prepare(pkg):
    urdf = pkg / 'urdf/vehicle_diff.urdf.xacro'
    world = pkg / 'worlds/ackermann_world.sdf'
    launch = pkg / 'launch/gazebo_diff.launch.py'
    files = [urdf, world, launch]
    for p in files:
        if not p.is_file():
            raise ValueError(f'Missing source: {p}')
    ut = urdf.read_text()
    robot = ET.fromstring(ut)
    if robot.tag != 'robot' or not robot.findall("link[@name='base_link']"):
        raise ValueError('Unexpected robot/base_link structure; no files written.')
    for name in ('body_height','body_length'):
        if not robot.findall(f"{{http://www.ros.org/wiki/xacro}}property[@name='{name}']"):
            raise ValueError(f'Missing xacro property: {name}')
    existing = {x.get('name') for x in robot.findall('link')}
    if existing & {'imu_link','gps_link','camera_link','camera_optical_frame'} or robot.findall('.//sensor'):
        raise ValueError('Original model already contains sensor frames/sensors; stop to avoid duplicates.')
    if ut.count('</robot>') != 1:
        raise ValueError('Unexpected robot closing tag.')
    new_urdf = ut.replace('</robot>', SENSORS + '\n</robot>')
    ET.fromstring(new_urdf)

    tree = ET.parse(world, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    w = tree.getroot().find("world[@name='default']")
    if w is None:
        raise ValueError('Expected world named default; no files written.')
    for stem, cls in SYSTEMS:
        matches = [p for p in w.findall('plugin') if
                   p.get('name','').split('::')[-1].lower() == cls.lower() or
                   re.search(r'(?<![\w-])'+ re.escape(stem) + r'-system(?:\.so)?$', p.get('filename','')) or
                   p.get('filename','').endswith('-'+stem+'-system') or
                   p.get('filename','').endswith('-'+stem+'-system.so')]
        if len(matches) > 1:
            raise ValueError(f'Existing duplicate world system {cls}; no files written.')
        if not matches:
            p = ET.SubElement(w,'plugin', {'filename':f'gz-sim-{stem}-system','name':f'gz::sim::systems::{cls}'})
            if cls == 'Sensors':
                ET.SubElement(p,'render_engine').text = 'ogre2'
    # Set geographic reference only in the new world copy.
    for previous in w.findall('spherical_coordinates'):
        w.remove(previous)
    sc = ET.SubElement(w,'spherical_coordinates')
    for key, value in {'surface_model':'EARTH_WGS84','world_frame_orientation':'ENU',
                       'latitude_deg':'18.758828','longitude_deg':'105.693563',
                       'elevation':'0','heading_deg':'0'}.items():
        ET.SubElement(sc,key).text = value
    ET.indent(tree, space='  ')
    new_world = ET.tostring(tree.getroot(), encoding='unicode', xml_declaration=False) + '\n'
    ET.fromstring(new_world)

    lt = launch.read_text()
    for old,new in [('vehicle_diff.urdf.xacro','vehicle_diff_sensors.urdf.xacro'),
                    ('ackermann_world.sdf','gpsrobot_sensors_world.sdf')]:
        if lt.count(old) != 1:
            raise ValueError(f'Unexpected launch source: {old}')
        lt = lt.replace(old,new)
    bridge_anchor = '"/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"'
    if lt.count(bridge_anchor) != 1:
        raise ValueError('Unexpected clock bridge declaration.')
    bridge_lines = ',\n'.join('                ' + repr(f'{topic}@{ros}[{gz}') for topic,ros,gz in BRIDGES)
    lt = lt.replace(bridge_anchor, bridge_anchor + ',\n' + bridge_lines)
    ast.parse(lt)
    return {pkg/'urdf/vehicle_diff_sensors.urdf.xacro': new_urdf,
            pkg/'worlds/gpsrobot_sensors_world.sdf': new_world,
            pkg/'launch/gazebo_diff_sensors.launch.py': lt}

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--package', type=Path, default=Path.home()/'ackermann_ws/src/vehicle_description')
    args = parser.parse_args()
    try:
        outputs = prepare(args.package)
        for p, content in outputs.items():
            if p.exists() and p.read_text() != content:
                raise ValueError(f'Existing different output not overwritten: {p}')
        for p, content in outputs.items():
            if not p.exists():
                with p.open('x') as f:
                    f.write(content)
            print(f'OK: {p}')
        print('Original files unchanged. SENSOR_FILES_READY')
    except (ValueError, OSError, ET.ParseError, SyntaxError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        return 1
    return 0

if __name__ == '__main__':
    sys.exit(main())
