"""Synthetic pixel regression tests; these do not establish real camera accuracy."""
import importlib.util
from pathlib import Path
import unittest
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def load_pipeline():
    spec = importlib.util.spec_from_file_location('pollen', ROOT / 'vision/pollen_pipeline.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def scene(radius=30, center=(160, 120), color=(0, 220, 220), holes=True):
    image = np.zeros((240, 320, 3), dtype=np.uint8)
    cv2.circle(image, center, radius, color, -1)
    if holes:
        for dx, dy in [(-0.4, -0.3), (0.4, -0.3), (0, 0.35)]:
            point = (round(center[0]+radius*dx), round(center[1]+radius*dy))
            cv2.circle(image, point, max(2, round(radius*0.4/2.8)), (0, 0, 0), -1)
    return image


class PollenTest(unittest.TestCase):
    def setUp(self):
        self.p = load_pipeline()

    def test_perforated_yellow_candidate_and_confirmation(self):
        for radius in (20, 30, 50, 70):
            self.p = load_pipeline()
            # Control elapsed time so test scheduling cannot decide confirmation.
            self.p.time = type('Clock', (), {'monotonic': staticmethod(lambda: 1.0)})
            for expected in (0, 0, 1, 1):
                contour, _, packet = self.p.runPipeline(scene(radius), [])
                self.assertEqual(packet[2], expected, (radius, packet))
                self.assertEqual(bool(len(contour)), bool(expected))

    def test_wrong_colors_and_solid_objects(self):
        for color in [(0, 0, 220), (220, 0, 0), (0, 220, 0), (180, 180, 180), (255,255,255)]:
            self.assertFalse(self.p.find_candidates(scene(color=color)), color)
        self.assertFalse(self.p.find_candidates(scene(holes=False)))
        self.assertFalse(self.p.find_candidates(np.zeros((240, 320, 3), dtype=np.uint8)))

    def test_yellow_square_strip_ring_clipped_and_tiny(self):
        for shape in ('square', 'strip', 'ring'):
            image = np.zeros((240, 320, 3), dtype=np.uint8)
            if shape == 'square': cv2.rectangle(image, (100,60), (180,140), (0,220,220), -1)
            elif shape == 'strip': cv2.rectangle(image, (30,100), (250,115), (0,220,220), -1)
            else: cv2.circle(image, (160,120), 40, (0,220,220), 8)
            self.assertFalse(self.p.find_candidates(image), shape)
        self.assertFalse(self.p.find_candidates(scene(center=(10,120))))
        self.assertFalse(self.p.find_candidates(scene(radius=10)))

    def test_loss_jump_and_time_gap_reset_confirmation(self):
        now = [1.0]
        self.p.time = type('Clock', (), {'monotonic': staticmethod(lambda: now[0])})
        for _ in range(3): self.p.runPipeline(scene(), [])
        self.assertEqual(self.p.runPipeline(scene(center=(260,120)), [])[2][2], 0)
        self.p.runPipeline(np.zeros((240,320,3), np.uint8), [])
        self.assertEqual(self.p.runPipeline(scene(), [])[2][2], 0)
        self.p.runPipeline(scene(), [])
        now[0] += 0.3
        self.assertEqual(self.p.runPipeline(scene(), [])[2][2], 0)

    def test_sequence_and_resolution(self):
        image = cv2.resize(scene(), (640,480), interpolation=cv2.INTER_NEAREST)
        self.assertTrue(self.p.find_candidates(image))
        packets = [self.p.runPipeline(scene(), [])[2] for _ in range(3)]
        self.assertEqual([p[3] for p in packets], [1,2,3])
        self.assertAlmostEqual(self.p.POLLEN_DIAMETER_MM, 71.12)


if __name__ == '__main__': unittest.main(verbosity=2)
