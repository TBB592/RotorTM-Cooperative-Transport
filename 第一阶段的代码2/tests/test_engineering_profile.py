
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import unittest
import numpy as np
from engineering_profile import combine_rigid_bodies, motor_kf_rpm, thrust_margin, shell_inertia, px4_proxy

class EngineeringTests(unittest.TestCase):
    def test_px4_aggregation_includes_rotors_and_unit_conversion(self):
        uav,com,I,mesh,radius=px4_proxy()
        self.assertAlmostEqual(uav['mass'],2+4*.016076923076923075)
        self.assertAlmostEqual(uav['num_props']*uav['motor_coefficients']*uav['max_rpm']**2,4*8.54858)
        self.assertGreater(radius,.38)
    def test_parallel_axis_preserves_com_and_mass(self):
        m,c,I=combine_rigid_bodies([(1.,np.zeros(3),np.eye(3)),(1.,np.array([2.,0,0]),np.eye(3))])
        self.assertEqual(m,2.)
        np.testing.assert_allclose(c,[1,0,0]);np.testing.assert_allclose(I,np.diag([2,4,4]))

    def test_motor_conversion_preserves_force(self):
        k=8.54858e-6;rpm=1000*60/(2*np.pi)
        self.assertAlmostEqual(motor_kf_rpm(k)*rpm*rpm,k*1000**2)

    def test_reject_overloaded_original_dragonfly(self):
        self.assertLess(thrust_margin(.25,4*3.9408732e-9*16400**2,1.478,3),0.)
        self.assertGreater(thrust_margin(.5,4*5.55e-8*7500**2,1.478,3),.2)

    def test_shell_inertia_is_positive_and_physical(self):
        I=shell_inertia(1.2,[.271,.248,.123],[.236,.181,.105])
        self.assertTrue(np.all(np.diag(I)>0));self.assertLessEqual(2*max(np.diag(I)),np.trace(I))
        with self.assertRaises(ValueError):shell_inertia(1,[1,1,1],[2,2,2])

if __name__=='__main__':unittest.main()
