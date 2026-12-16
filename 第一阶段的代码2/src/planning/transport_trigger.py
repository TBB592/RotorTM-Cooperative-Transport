"""Request manual motion start from an already-running scene."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import sys


def main():
    import rospy
    from std_srvs.srv import Trigger
    rospy.init_node('begin_eight',anonymous=True,disable_signals=True)
    try:
        rospy.wait_for_service('/transport/start',timeout=8)
        response=rospy.ServiceProxy('/transport/start',Trigger)()
    except (rospy.ROSException,rospy.ServiceException) as exc:
        print('未连接到待运行的场景。请先启动RotorTM，等待提示就绪后再点击开始运输.cmd。\n'+str(exc))
        return 1
    print(response.message)
    return 0 if response.success else 1


if __name__=='__main__':sys.exit(main())
