import sys
import unittest
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'rotor_tm_sim/src/rotor_tm_sim'))
from simulation_base import cooperativeGuard, simulation_base

class CooperativeCableEvents(unittest.TestCase):
    def test_mixed_modes_keep_robot_indices(self):
        x=np.zeros(52)
        for i,z in enumerate([0.9,0.8,1.1],start=1): x[13*i+2]=z
        x[6]=1
        flags=np.array([False,True,False])
        actual=[cooperativeGuard(0,x,3,flags,np.zeros((3,3)),np.ones(3),i) for i in range(3)]
        np.testing.assert_allclose(actual,[-0.0999,-0.2,0.1001],atol=1e-12)

    def test_taut_to_slack_boundary_switches_mode(self):
        x=np.zeros(52); x[6]=1
        for i in range(1,4): x[13*i+2]=1.0-1e-4
        rho=np.zeros((3,3)); lengths=np.ones(3)
        guards=[cooperativeGuard(0,x,3,np.zeros(3,dtype=bool),rho,lengths,i) for i in range(3)]
        np.testing.assert_allclose(guards,0,atol=1e-12)
        sim=simulation_base.__new__(simulation_base)
        flags=sim.isslack_multi(rho,x[13*np.arange(1,4)+np.array([[0],[1],[2]])],lengths)
        self.assertTrue(np.all(flags),'Taut-to-slack event must change mode, otherwise the solver retriggers without advancing time')

    def test_full_length_cable_remains_taut(self):
        sim=simulation_base.__new__(simulation_base)
        ends=np.zeros((3,3)); ends[2,:]=1
        self.assertFalse(np.any(sim.isslack_multi(np.zeros((3,3)),ends,np.ones(3))))

class TrajectoryClock(unittest.TestCase):
    def test_trajectory_uses_integrated_odometry_time(self):
        import importlib
        from unittest.mock import patch
        from nav_msgs.msg import Odometry
        import rospy
        sys.path.insert(0,str(ROOT/'rotor_tm_traj/traj'))
        module=importlib.import_module('traj_node')
        node=module.traj_node.__new__(module.traj_node)
        captured=[]
        node.send_des_traj=lambda stamp: captured.append(stamp)
        message=Odometry()
        message.header.stamp=rospy.Time.from_sec(1234.5)
        message.pose.pose.orientation.w=1
        with patch.object(module.rospy,'get_time',return_value=9999):
            node.odom_callback(message)
        self.assertEqual(captured,[1234.5],'Trajectory must follow integrated simulation time rather than the workstation clock')
if __name__=='__main__': unittest.main()

