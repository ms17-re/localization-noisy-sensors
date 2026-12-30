"""Read-only environment evidence, run with Jazzy's system Python."""
import importlib
import json
import os
import platform
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

report = {"python": sys.version, "platform": platform.platform(), "cpu": platform.processor(),
          "ros_distro": os.environ.get("ROS_DISTRO"), "packages": {}}
if Path('/proc/cpuinfo').exists():
    for line in Path('/proc/cpuinfo').read_text().splitlines():
        if line.startswith('model name'):
            report['cpu'] = line.split(':', 1)[1].strip()
            break
report['logical_cpus'] = os.cpu_count()
for name in ("numpy", "matplotlib", "PIL", "pytest", "rclpy", "rosbag2_py", "yaml"):
    try:
        module = importlib.import_module(name)
        report["packages"][name] = getattr(module, "__version__", "importable")
    except ImportError as exc:
        report["packages"][name] = str(exc)
from ament_index_python.packages import get_package_share_directory
for name in ("robot_localization", "rosbag2_transport", "nav_msgs", "sensor_msgs"):
    root = Path(get_package_share_directory(name))
    report["packages"][name] = ET.parse(root / "package.xml").getroot().findtext("version")
print(json.dumps(report, indent=2))
