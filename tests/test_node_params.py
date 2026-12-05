from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from placenav import node_params as npm  # noqa: E402

TEB = 'TebLocalPlannerROS'


class NodeParamsTest(unittest.TestCase):
    def sections(self):
        return npm.parse_sections([
            {'nodes': [115, 119], TEB: {'inflation_dist': 0.4, 'weight_inflation': 1}},
            {'nodes': [200, 210], TEB: {'min_obstacle_dist': 0.1},
             '/local_costmap/inflation/': {'inflation_radius': 0.5}},
        ])

    def test_parse(self):
        sections = self.sections()
        self.assertEqual(sections[0], ((115, 119), {TEB: {'inflation_dist': 0.4, 'weight_inflation': 1}}))
        self.assertIn('local_costmap/inflation', sections[1][1])
        self.assertEqual(npm.parse_sections(None), [])

    def test_parse_rejects_bad_sections(self):
        for bad in ([[1, 2]],                                         # crosswalk style
                    [{'nodes': [3, 3], TEB: {'a': 1}}],               # start == end
                    [{'nodes': [5, 8], TEB: {'a': 1}}, {'nodes': [7, 9], TEB: {'a': 1}}],  # overlap
                    [{'nodes': [1, 2]}],                              # nothing set
                    [{'nodes': [1, 2], TEB: {'a': 'x'}}],             # not a number
                    [{'nodes': [1, 2.5], TEB: {'a': 1}}]):
            with self.assertRaises(ValueError, msg=bad):
                npm.parse_sections(bad)

    def test_section_index_follows_the_crosswalk_rule(self):
        sections = self.sections()
        self.assertEqual([npm.section_index(sections, s) for s in (None, 115, 116, 119, 120, 201, 210, 211)],
                         [None, None, 0, 0, None, 1, 1, None])

    def test_targets_restore_the_baseline_outside(self):
        sections = self.sections()
        self.assertEqual(npm.changed_parameters(sections),
                         {TEB: {'inflation_dist', 'weight_inflation', 'min_obstacle_dist'},
                          'local_costmap/inflation': {'inflation_radius'}})
        baseline = {TEB: {'inflation_dist': 0.7, 'weight_inflation': 5.0, 'min_obstacle_dist': 0.15},
                    'local_costmap/inflation': {'inflation_radius': 0.7}}
        self.assertEqual(npm.target_values(sections, None, baseline), baseline)
        self.assertEqual(npm.target_values(sections, 0, baseline)[TEB],
                         {'inflation_dist': 0.4, 'weight_inflation': 1, 'min_obstacle_dist': 0.15})
        self.assertEqual(npm.target_values(sections, 1, baseline)['local_costmap/inflation'],
                         {'inflation_radius': 0.5})
        self.assertEqual(baseline[TEB]['inflation_dist'], 0.7)  # not modified


if __name__ == '__main__':
    unittest.main()
