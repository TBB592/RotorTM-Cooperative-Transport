"""Request manual motion start from an already-running scene."""
import sys


def main():
    import rospy
    from std_srvs.srv import Trigger
    rospy.init_node('begin_eight',anonymous=True,disable_signals=True)
    try:
        rospy.wait_for_service('/transport/start',timeout=8)
        response=rospy.ServiceProxy('/transport/start',Trigger)()
    except (rospy.ROSException,rospy.ServiceException) as exc:
        print('未连接到待运行的场景。请先启动RotorTM，等待提示就绪后再点击8字绕行。\n'+str(exc))
        return 1
    print(response.message)
    return 0 if response.success else 1


if __name__=='__main__':sys.exit(main())
