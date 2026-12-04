"""Configuration sampling must respect every affine-coupled hinge limit."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import unittest

spec = importlib.util.spec_from_file_location(
    'export_hand_profile', Path(__file__).parents[1] / 'examples/export_hand_profile.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def joint(dof, ratio, offset, limits):
    return SimpleNamespace(dof=dof, ratio=ratio, offset_rad=offset, range_rad=limits)


class CoupledBoundsTest(unittest.TestCase):
 def test_affine_follower_limits_intersect_driver_interval(self):
    chains = [[joint(0, 1., 0., (0., 2.)), joint(0, 2., -.2, (.2, 1.8))]]
    np.testing.assert_allclose(module.coupled_dof_bounds(chains, 1), [[.2, 1.]])


 def test_negative_ratio_reverses_follower_bounds(self):
    chains = [[joint(0, 1., 0., (-2., 2.)), joint(0, -2., .5, (-.5, 1.5))]]
    np.testing.assert_allclose(module.coupled_dof_bounds(chains, 1), [[-.5, .5]])


 def test_infeasible_coupled_limits_are_rejected(self):
    chains = [[joint(0, 1., 0., (0., 1.)), joint(0, 1., 2., (0., 1.))]]
    with self.assertRaisesRegex(ValueError, 'infeasible'):
        module.coupled_dof_bounds(chains, 1)

class MimicReferenceTest(unittest.TestCase):
 def test_nonzero_reference_angles_preserve_absolute_urdf_offset(self):
    path = Path(__file__).parents[1] / 'examples/prepare_urdf_hand.py'
    spec = importlib.util.spec_from_file_location('prepare_urdf_hand', path)
    preparation = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(preparation)
    c0, c1 = preparation.mimic_polynomial(.2, -1.5, .6, -.4)
    for driver in [-.3, 0., .7]:
        reconstructed = .6 + c0 + c1 * (driver + .4)
        self.assertAlmostEqual(reconstructed, .2 - 1.5 * driver)

class ProfileMimicTest(unittest.TestCase):
 def test_declared_planning_coupling_is_explicit_in_prepared_urdf(self):
    import xml.etree.ElementTree as ET
    path = Path(__file__).parents[1] / 'examples/prepare_urdf_hand.py'
    spec = importlib.util.spec_from_file_location('prepare_profile', path)
    preparation = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(preparation)
    root = ET.fromstring('<robot><joint name="driver" type="revolute"/><joint name="follower" type="revolute"/></robot>')
    preparation.apply_profile_mimics(root, {'follower': {'driver': 'driver', 'ratio': 1.2, 'offset_rad': -.1}})
    mimic = root.find("joint[@name='follower']/mimic")
    self.assertEqual(mimic.get('joint'), 'driver')
    self.assertAlmostEqual(float(mimic.get('offset')), -.1)

 def test_conflicting_source_coupling_is_rejected(self):
    import xml.etree.ElementTree as ET
    path = Path(__file__).parents[1] / 'examples/prepare_urdf_hand.py'
    spec = importlib.util.spec_from_file_location('prepare_profile', path)
    preparation = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(preparation)
    root = ET.fromstring('<robot><joint name="driver" type="revolute"/><joint name="follower" type="revolute"><mimic joint="driver" multiplier=".7"/></joint></robot>')
    with self.assertRaisesRegex(ValueError, 'conflicts'):
        preparation.apply_profile_mimics(root, {'follower': {'driver': 'driver', 'ratio': 1.2, 'offset_rad': 0.}})

class ProfileDriverTest(unittest.TestCase):
 def test_cross_wired_follower_with_equal_coefficients_is_rejected(self):
    follower = joint(1, 1.06399, -.04545, (0., 1.6))
    follower.mujoco_joint = 'index_intermediate_joint'
    index = joint(0, 1., 0., (0., 1.5))
    index.mujoco_joint = 'index_proximal_joint'
    middle = joint(1, 1., 0., (0., 1.5))
    middle.mujoco_joint = 'middle_proximal_joint'
    hand = SimpleNamespace(dof_joints=['index_proximal_joint', 'middle_proximal_joint'],
                           chains=[[index, follower], [middle]])
    profile = {'independent_dofs': 2, 'hinges': 3,
               'couplings': {'index_intermediate_joint': [1.06399, -.04545]},
               'mimic_joints': {'index_intermediate_joint': {'driver': 'index_proximal_joint',
                                                            'ratio': 1.06399, 'offset_rad': -.04545}}}
    with self.assertRaisesRegex(ValueError, 'driver'):
        module.validate_profile(hand, profile)

 def test_declared_driver_and_affine_map_are_accepted(self):
    driver = joint(0, 1., 0., (0., 1.5))
    driver.mujoco_joint = 'index_proximal_joint'
    follower = joint(0, 1.06399, -.04545, (0., 1.6))
    follower.mujoco_joint = 'index_intermediate_joint'
    hand = SimpleNamespace(dof_joints=['index_proximal_joint'], chains=[[driver, follower]])
    profile = {'independent_dofs': 1, 'hinges': 2,
               'mimic_joints': {'index_intermediate_joint': {'driver': 'index_proximal_joint',
                                                           'ratio': 1.06399, 'offset_rad': -.04545}}}
    module.validate_profile(hand, profile)


class ProfileVelocityAndSchemaTest(unittest.TestCase):
 def test_validate_profile_accepts_and_rejects_dof_velocities(self):
    driver = joint(0, 1., 0., (-1.5, 0.))
    driver.mujoco_joint = 'index_proximal_joint'
    preshape = joint(1, 1., 0., (-0.5, 0.5))
    preshape.mujoco_joint = 'thumb_yaw'
    hand = SimpleNamespace(dof_joints=['index_proximal_joint', 'thumb_yaw'], chains=[[driver], [preshape]])
    profile = {
        'independent_dofs': 2, 'hinges': 2,
        'preshape_joints': ['thumb_yaw'],
        'dof_velocities': {'index_proximal_joint': -1.0},
    }
    module.validate_profile(hand, profile)
    with self.assertRaisesRegex(ValueError, 'independent DOFs'):
        module.validate_profile(hand, {**profile, 'dof_velocities': {'unknown': 1.0}})
    with self.assertRaisesRegex(ValueError, 'preshape'):
        module.validate_profile(hand, {**profile, 'dof_velocities': {'thumb_yaw': 1.0}})

 def test_prepare_urdf_hand_clears_meshdir_and_supports_visual_display_only(self):
    import json
    import subprocess
    import sys
    import tempfile

    try:
        import mujoco  # noqa: F401
    except ImportError:
        self.skipTest('mujoco is not installed')

    import struct
    verts = [
        (0.0, 0.0, 0.0), (0.02, 0.0, 0.0), (0.02, 0.02, 0.0), (0.0, 0.02, 0.0),
        (0.0, 0.0, 0.02), (0.02, 0.0, 0.02), (0.02, 0.02, 0.02), (0.0, 0.02, 0.02),
    ]
    tris = [
        (0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
        (0, 1, 5), (0, 5, 4), (2, 3, 7), (2, 7, 6),
        (0, 4, 7), (0, 7, 3), (1, 2, 6), (1, 6, 5),
    ]
    stl_bytes = bytearray(b"\x00" * 80 + struct.pack("<I", len(tris)))
    for a, b, c in tris:
        stl_bytes.extend(struct.pack("<12fH", 0.0, 0.0, 0.0, *verts[a], *verts[b], *verts[c], 0))
    with tempfile.TemporaryDirectory() as td:
        root_dir = Path(td)
        (root_dir / 'meshes').mkdir()
        (root_dir / 'meshes' / 'vis.stl').write_bytes(bytes(stl_bytes))
        urdf = root_dir / 'hand.urdf'
        urdf.write_text("""<robot name="test_hand">
  <mujoco><compiler meshdir="meshes" discardvisual="false"/></mujoco>
  <link name="palm">
    <visual><geometry><mesh filename="meshes/vis.stl"/></geometry></visual>
    <collision><geometry><box size="0.02 0.02 0.02"/></geometry></collision>
  </link>
</robot>""")
        script = Path(__file__).parents[1] / 'examples/prepare_urdf_hand.py'
        subprocess.check_call([sys.executable, str(script), str(urdf), str(root_dir / 'col'), '--geometry-only'])
        col_prep = json.loads((root_dir / 'col/preparation.json').read_text())
        self.assertFalse(col_prep['visual_display_only'])
        self.assertNotIn('meshdir', (root_dir / 'col/prepared.urdf').read_text())

        subprocess.check_call([sys.executable, str(script), str(urdf), str(root_dir / 'vis'),
                               '--geometry-only', '--visual-display-only'])
        vis_prep = json.loads((root_dir / 'vis/preparation.json').read_text())
        self.assertTrue(vis_prep['visual_display_only'])
        self.assertIn('vis.stl', (root_dir / 'vis/prepared.urdf').read_text())

 def test_all_checked_in_hand_profiles_are_consistent(self):
    import json
    pdir = Path(__file__).parents[1] / 'examples/hand_profiles'
    profiles = sorted(pdir.glob('*.json'))
    self.assertGreaterEqual(len(profiles), 10)
    by_id = {}
    for path in profiles:
        data = json.loads(path.read_text())
        by_id[data['id']] = data
        self.assertEqual(data['id'], path.stem)
        self.assertGreater(data['independent_dofs'], 0)
        self.assertGreaterEqual(data['hinges'], data['independent_dofs'])
        preshape = set(data.get('preshape_joints', []))
        vels = data.get('dof_velocities', {})
        for name, v in vels.items():
            if name in preshape:
                self.assertEqual(float(v), 0.0)
        self.assertEqual(set(data.get('couplings', {})), set(data.get('mimic_joints', {})))
        for name, pair in data.get('couplings', {}).items():
            mimic = data['mimic_joints'][name]
            self.assertAlmostEqual(pair[0], mimic['ratio'])
            self.assertAlmostEqual(pair[1], mimic['offset_rad'])
    for base in ('unitree_dex3_1', 'unitree_dex5_1', 'unitree_dex2_5', 'unitree_inspire_dfx', 'unitree_brainco_v2'):
        l, r = by_id[f'{base}_left'], by_id[f'{base}_right']
        self.assertNotEqual(l['palm'], r['palm'])
        self.assertTrue(set(l.get('dof_velocities', {})).isdisjoint(set(r.get('dof_velocities', {}))))
