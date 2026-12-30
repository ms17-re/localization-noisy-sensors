"""Stage shared source for a conventional ament build; generated copies are ignored."""
from pathlib import Path
import shutil

root = Path(__file__).resolve().parents[1]
destination = root / 'ros2_ws' / 'src' / 'fault_localization_ros'
for name in ('localization', 'fault_localization'):
    shutil.copytree(root / name, destination / name, dirs_exist_ok=True,
                    ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
print('Staged shared Python modules in project-local ROS package')
