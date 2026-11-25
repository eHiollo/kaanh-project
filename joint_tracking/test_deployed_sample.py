"""Check embedded hardware replay against the unmodified original ZIP arrays."""
import re
import unittest
from pathlib import Path
import numpy as np
from trajectory import load,JOINTS

class DeployedSampleTest(unittest.TestCase):
    def test_full_prediction_and_initial_mapping(self):
        root=Path(__file__).resolve().parent
        text=(root/'model_sample.hpp').read_text()
        initial=re.search(r'sample_initial=\{\{(.*?)\}\};',text).group(1)
        rows=re.findall(r'\{\{([^{}]+)\}\}',text.split('sample_positions=')[1])
        actual=np.array([[float(x) for x in row.split(',')] for row in rows])
        expected=np.load(root/'data/model_action_sample/actions_full.npy')[:,JOINTS]
        self.assertEqual(actual.shape,(30,12))
        np.testing.assert_array_equal(actual,expected)
        np.testing.assert_array_equal(np.array([float(x) for x in initial.split(',')]),load()[1][JOINTS])
        np.testing.assert_array_equal(actual[:20],load()[0][:,JOINTS])

if __name__=='__main__':unittest.main()
