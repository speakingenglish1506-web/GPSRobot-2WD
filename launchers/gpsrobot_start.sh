#!/usr/bin/env bash
# GPSRobot simulation: one launcher, separate EKF TF model, never edits originals.
set -e
MODE=${1:-}
if [[ -n "$MODE" && "$MODE" != '--rviz' && "$MODE" != '--prepare-only' ]]; then
    echo 'Usage: bash gpsrobot_start.sh [--rviz]' >&2; exit 2
fi
DOWNLOAD=$(xdg-user-dir DOWNLOAD)
export GPSROBOT_DOWNLOAD="$DOWNLOAD"
python3 - <<'PY'
from pathlib import Path
import os, re, ast
home=Path.home()
pkg=home/'ackermann_ws/src/vehicle_description'
run=home/'gpsrobot_system'
download=Path(os.environ['GPSROBOT_DOWNLOAD'])
def read(p):
    if not p.is_file(): raise SystemExit(f'Thieu file: {p}')
    return p.read_text()
def replace1(s,a,b):
    if s.count(a)!=1: raise SystemExit(f'Khong tim thay dung mot cau hinh: {a!r}. Khong thay doi file goc.')
    return s.replace(a,b,1)
config=read(pkg/'config/controllers_diff.yaml')
config,n=re.subn(r'(?m)^(\s*enable_odom_tf:\s*)true\s*$',r'\g<1>false',config)
if n!=1: raise SystemExit('Cau hinh enable_odom_tf khong dung nhu ban da gui; dung lai.')
urdf=replace1(read(pkg/'urdf/vehicle_diff_sensors.urdf.xacro'),'controllers_diff.yaml','controllers_diff_ekf.yaml')
launch=replace1(read(pkg/'launch/gazebo_diff_sensors.launch.py'),'controllers_diff.yaml','controllers_diff_ekf.yaml')
launch=replace1(launch,'vehicle_diff_sensors.urdf.xacro','vehicle_diff_sensors_ekf.urdf.xacro')
ekf=replace1(read(download/'gpsrobot_ekf_sim.py'),'publish_tf: false','publish_tf: true')
ekf=replace1(ekf,'No cmd_vel or TF output.','No cmd_vel; EKF publishes TF.')
path=replace1(read(download/'gpsrobot_rviz_actual_path.py'),"ODOM_TOPIC = '/diff_drive_controller/odom'","ODOM_TOPIC = '/gpsrobot/localization/odometry'")
pp=read(download/'gpsrobot_pure_pursuit_ekf.py')
android=read(download/'gpsrobot_ekf_android.py')
all_launch='''from pathlib import Path
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    root=Path(__file__).resolve().parent
    pkg=Path(get_package_share_directory('vehicle_description'))
    bridge=Path(get_package_share_directory('rosbridge_server'))
    rviz_config=Path.home()/'gpsrobot_ekf.rviz'
    def script(name,output='log',args=()):
        return ExecuteProcess(cmd=[sys.executable,str(root/name),*args],output=output)
    rviz_cmd=['rviz2']
    if rviz_config.is_file(): rviz_cmd+=['-d',str(rviz_config)]
    rviz_cmd+=['--ros-args','-p','use_sim_time:=true']
    return LaunchDescription([
        DeclareLaunchArgument('rviz',default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(pkg/'launch/gazebo_diff_sensors_ekf.launch.py'))),
        script('ekf_tf.py'),
        script('pure_pursuit.py','screen'),
        script('android_position.py','screen'),
        script('actual_path.py',args=('--ros-args','-p','use_sim_time:=true')),
        IncludeLaunchDescription(AnyLaunchDescriptionSource(str(bridge/'launch/rosbridge_websocket_launch.xml'))),
        ExecuteProcess(cmd=rviz_cmd,condition=IfCondition(LaunchConfiguration('rviz')),output='log'),
    ])
'''
outputs={pkg/'config/controllers_diff_ekf.yaml':config,pkg/'urdf/vehicle_diff_sensors_ekf.urdf.xacro':urdf,pkg/'launch/gazebo_diff_sensors_ekf.launch.py':launch,run/'ekf_tf.py':ekf,run/'pure_pursuit.py':pp,run/'android_position.py':android,run/'actual_path.py':path,run/'gpsrobot_all.launch.py':all_launch}
import xml.etree.ElementTree as ET
ET.fromstring(urdf)
for p,s in outputs.items():
    if p.suffix=='.py': ast.parse(s,filename=str(p))
    if p.exists() and p.read_text()!=s: raise SystemExit(f'File moi da ton tai voi noi dung khac: {p}. Khong ghi de; can kiem tra.')
for p,s in outputs.items():
    p.parent.mkdir(parents=True,exist_ok=True)
    if not p.exists(): p.write_text(s)
print('FILES_READY: original files unchanged; EKF TF enabled in separate version.')
PY
if [[ "$MODE" == '--prepare-only' ]]; then exit 0; fi
source /opt/ros/jazzy/setup.bash
cd "$HOME/ackermann_ws"
colcon build --symlink-install --packages-select vehicle_description
source "$HOME/ackermann_ws/install/setup.bash"
export GZ_IP=127.0.0.1
RVIZ=false
if [[ "$MODE" == '--rviz' ]]; then RVIZ=true; fi
printf '\nGPSRobot: Ctrl+C to stop this session. RViz=%s\n' "$RVIZ"
exec ros2 launch "$HOME/gpsrobot_system/gpsrobot_all.launch.py" rviz:="$RVIZ"
