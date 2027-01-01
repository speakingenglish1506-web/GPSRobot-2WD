from pathlib import Path
import sys, subprocess
old=Path(subprocess.check_output(['xdg-user-dir','DOWNLOAD'],text=True).strip())/'GPSRobot_Android_Navigation_V3'
sys.path.insert(0,str(old))
import run_preview_v3
from live_sensor_publisher import main
run_preview_v3.main=main
run_preview_v3.main_run()
