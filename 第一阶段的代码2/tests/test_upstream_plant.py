import importlib.util
import unittest
import numpy as np


@unittest.skipUnless(importlib.util.find_spec('rospy'),'需要WSL ROS环境')
class UpstreamPlantTests(unittest.TestCase):
    def create(self):
        from synchronous_transport import BASE,load_parameters,UpstreamPlant
        p,u=load_parameters(BASE/'参数设置/论文参考三机科研平台_代理参数/profile.json')
        return UpstreamPlant(p,u)

    def test_original_equations_hover_and_respond_to_force(self):
        plant=self.create()
        np.testing.assert_allclose(plant.derivative(0,plant.state),0,atol=1e-10)
        plant.model.uav_F+=.2
        self.assertGreater(plant.derivative(0,plant.state)[5],0)

    def test_hover_integration_does_not_follow_an_injected_path(self):
        plant=self.create();initial=plant.state.copy()
        for k in range(20):plant.step(k*.005,.005)
        np.testing.assert_allclose(plant.state,initial,atol=1e-10)
