import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import rth_preview as preview


class PreviewTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "巡检 01.yaml"
        self.path.write_text("""waypoints:
  - {x: 9, y: 9, z: 9, stop: false}
  - {x: 0, y: 0, z: 0, stop: true}
  - {x: 20, y: 0, z: 12, stop: false}
  - {x: 3, y: 4, z: 0, stop: true}
  - {x: 3, y: 4, z: 12, stop: true}
""")

    def test_stop_number_and_wire_order(self):
        self.assertEqual(preview.distances(self.path, 1), (3, 17000, 0))
        self.assertEqual(preview.distances(self.path, 2), (3, 17000, 5000))
        self.assertEqual(preview.distances(self.path, 3), (3, 17000, 17000))
        self.assertEqual(preview.sample(self.path, "2", "80", "40"), [80, 40, 17000, 5000])

    def test_invalid_inputs_are_not_sent(self):
        for args in [("0","80","40"),("4","80","40"),("2","90","91"),
                     ("1","101","50"),("1","50","-1"),("","80","60")]:
            with self.assertRaises(ValueError):
                preview.sample(self.path, *args)
        for invalid in ("waypoints: []", "bad yaml: [", "waypoints: [{stop: true}]",
                        "waypoints: [{stop: false}]", "waypoints: [{stop: true, x: .nan, y: 0, z: 0}]"):
            self.path.write_text(invalid)
            with self.assertRaises(ValueError):
                preview.distances(self.path, 1)


if __name__ == "__main__":
    unittest.main()
