"""Shared circle timing used by the parameter editor, mission runner and ROS."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent/'RotorTM-Python-ROS/rotor_tm_utils/src'))
from rotor_tm_utils.circle_profiles import closed_circle_timing,compact_speed_shape
