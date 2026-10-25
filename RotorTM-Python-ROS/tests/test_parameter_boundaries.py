import sys,tempfile,unittest
from pathlib import Path
import numpy as np,yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'rotor_tm_utils/src/rotor_tm_utils'),str(ROOT/'rotor_tm_sim/src/rotor_tm_sim'),str(ROOT/'experiments/stage1')]
from transport_parameters import load_transport_parameters
from model_factory import model
from ground_takeoff import TakeoffController,initialize_ground

class ParameterBoundaryTests(unittest.TestCase):
    def sources(self,payload=None):
        c=ROOT/'rotor_tm_config/config'
        return dict(payload_path=payload or c/'load_params/triangular_payload.yaml',mechanism_path=c/'attach_mechanism/cable/3_robots_triangular_payload_1m.yaml',uav_directory=c/'uav_params',rope_path=c/'rope_params/hybrid_cables.yaml')
    def heavy_config(self,tmp):
        p=self.sources()['payload_path'];d=yaml.safe_load(p.read_text());d['mass']*=1.2
        for k in d['inertia']:d['inertia'][k]*=1.2
        f=Path(tmp)/'heavier.yaml';f.write_text(yaml.safe_dump(d));return f
    def test_changed_physical_mass_before_controller_creation_is_not_leaked(self):
        with tempfile.TemporaryDirectory() as d:
            plant=model(payload_path=self.heavy_config(d));initialize_ground(plant)
            nominal=load_transport_parameters(**self.sources())
            controller=TakeoffController(plant,nominal=nominal)
            self.assertAlmostEqual(controller.nominal_masses[0],.278+.009)
            self.assertAlmostEqual(plant.body_masses[0],.278*1.2+.009)
            self.assertNotEqual(controller.nominal_masses[0],plant.body_masses[0])
            nominal.body_masses.flags.writeable=False
            with self.assertRaises(ValueError):nominal.body_masses[0]=0
    def test_same_thrust_gives_different_physical_acceleration(self):
        with tempfile.TemporaryDirectory() as d:
            a=model();b=model(payload_path=self.heavy_config(d));F=np.full(3,a.total_mass*a.gravity/3)
            def com(m):
                y=m.derivative(m.state,F,np.zeros((3,3)));b=y[:m.body_size].reshape(-1,13)
                return np.sum(b[:,3:6]*m.body_masses[:,None],axis=0)/m.total_mass
            np.testing.assert_allclose(com(a),[0,0,0],atol=1e-10)
            self.assertLess(com(b)[2],-.1)
    def test_nominal_input_changes_commands_without_changing_plant(self):
        with tempfile.TemporaryDirectory() as d:
            plant=model();initialize_ground(plant);state=plant.state.copy()
            a=TakeoffController(plant,nominal=load_transport_parameters(**self.sources()))
            b=TakeoffController(plant,nominal=load_transport_parameters(**self.sources(self.heavy_config(d))))
            self.assertGreater(np.max(np.abs(a.vertical_load-b.vertical_load)),.1)
            differences=[np.max(np.abs(a.commands(t)[0]-b.commands(t)[0])) for t in np.linspace(0,12,25)]
            self.assertGreater(max(differences),1e-4)
            np.testing.assert_array_equal(state,plant.state)
    def test_invalid_mass_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            f=self.heavy_config(d);p=yaml.safe_load(f.read_text());p['mass']=-1;f.write_text(yaml.safe_dump(p))
            with self.assertRaises(ValueError):load_transport_parameters(**self.sources(f))

    def test_explicit_matched_nominal_preserves_legacy_baseline_commands(self):
        plant=model();initialize_ground(plant)
        a=TakeoffController(plant);b=TakeoffController(plant,nominal=load_transport_parameters(**self.sources()))
        for t in [0.,3.,5.,8.,12.]:
            for left,right in zip(a.commands(t),b.commands(t)):
                np.testing.assert_allclose(left,right,rtol=1e-12,atol=1e-12)
