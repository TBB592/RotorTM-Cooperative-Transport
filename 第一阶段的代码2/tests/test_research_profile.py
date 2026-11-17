
# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import tempfile
import unittest
from pathlib import Path
import numpy as np
import yaml
from research_profile import make_parameters, build
from literature_basis import SOURCE, validate_inertia


class ResearchProfileTests(unittest.TestCase):
    def test_coherent_paper_scale_without_inventing_motor_data(self):
        p, mech, u, pg, ug, audit = make_parameters()
        root = SOURCE / 'rotor_tm_config/config'
        original = yaml.safe_load((root/'uav_params/hummingbird.yaml').read_text())
        load = yaml.safe_load((root/'load_params/triangular_payload.yaml').read_text())
        self.assertEqual(mech['num_of_robots'], 3)
        self.assertEqual(mech['cable_length'], [1., 1., 1.])
        self.assertEqual(p['mass'], 1.4)
        self.assertEqual(u['mass'], .6)
        np.testing.assert_allclose(validate_inertia(u['inertia']), validate_inertia(original['inertia'])*.6/original['mass'])
        np.testing.assert_allclose(validate_inertia(p['inertia']), validate_inertia(load['inertia'])*1.4/load['mass'])
        for key in ['num_props', 'motor_coefficients', 'max_rpm', 'arm_length']:
            self.assertEqual(u[key], original[key])
        self.assertAlmostEqual(audit['静力核算']['单机竖直悬停推力_牛'], (.6+1.4/3)*9.81)
        self.assertFalse(audit['完整实机标定'])

    def test_profile_is_consumable_by_existing_loader(self):
        from run_literature_baseline import load_external_profile
        with tempfile.TemporaryDirectory() as tmp:
            path = build(Path(tmp)/'reference')
            profile, files, folder = load_external_profile(path)
            self.assertEqual(profile['构型']['n'], 3)
            for f in files.values(): self.assertTrue(f.is_file())
            mechanism = yaml.safe_load(files['mechanism'].read_text(encoding='utf-8'))
            for model in mechanism['robot_list']:
                self.assertTrue((folder/(model+'.yaml')).is_file())
                self.assertTrue((folder/(model+'_control_gains.yaml')).is_file())


if __name__ == '__main__': unittest.main()
