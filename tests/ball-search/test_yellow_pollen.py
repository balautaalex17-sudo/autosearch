"""Disposable synthetic images. No camera, robot, downloads or network calls."""
import importlib.util
import math
from pathlib import Path
import unittest

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location('yellow_pollen', ROOT/'vision/yellow_pollen.py')
p = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(p)


def ball(image, center=(160, 120), radius=30, color=(0, 220, 220), angle=0,
         hole_color=(10, 10, 10), holes=3):
    cv2.circle(image, center, radius, color, -1)
    for i in range(holes):
        a = angle + 2*math.pi*i/3
        x = round(center[0] + 0.43*radius*math.cos(a))
        y = round(center[1] + 0.43*radius*math.sin(a))
        cv2.circle(image, (x, y), max(2, round(radius*0.4/2.8)), hole_color, -1)
    return image


def scene(**kwargs):
    return ball(np.full((240, 320, 3), 22, np.uint8), **kwargs)


class YellowPollenTest(unittest.TestCase):
    def confirmed(self, image):
        detector = p.PollenDetector()
        values = [detector.process(image, 1+i/30) for i in range(3)]
        self.assertEqual([v[2][2] for v in values], [0, 0, 1])
        return values[-1]

    def test_yellow_holes_across_sizes_rotations_and_brightness(self):
        for radius in (18, 24, 40, 80):
            for angle in (0, 0.7, 1.5):
                for level in (85, 150, 230):
                    with self.subTest(radius=radius, angle=angle, level=level):
                        self.confirmed(scene(radius=radius, angle=angle, color=(0, level, level)))

    def test_reject_colors_solid_disks_and_glare(self):
        colors = ((0, 0, 220), (220, 0, 0), (0, 220, 0), (255, 255, 255), (150, 150, 150))
        for color in colors:
            self.assertFalse(p.find_candidates(scene(color=color)), color)
        self.assertFalse(p.find_candidates(scene(holes=0)))
        self.assertFalse(p.find_candidates(scene(holes=1)))
        self.assertFalse(p.find_candidates(scene(hole_color=(255, 255, 255))))

    def test_reject_perforated_rectangle_strip_ring_and_clipped_ball(self):
        for shape in ('square', 'strip', 'ring'):
            image = np.zeros((240, 320, 3), np.uint8)
            if shape == 'square':
                cv2.rectangle(image, (110, 70), (210, 170), (0, 220, 220), -1)
            elif shape == 'strip':
                cv2.rectangle(image, (40, 90), (280, 150), (0, 220, 220), -1)
            else:
                cv2.circle(image, (160, 120), 45, (0, 220, 220), 10)
            for point in ((140, 110), (180, 110), (160, 135)):
                cv2.circle(image, point, 5, (0, 0, 0), -1)
            self.assertFalse(p.find_candidates(image), shape)
        self.assertFalse(p.find_candidates(scene(center=(8, 120))))
        self.assertFalse(p.find_candidates(scene(radius=10)))

    def test_blur_noise_and_jpeg(self):
        rng = np.random.default_rng(5851)
        image = scene(radius=35)
        noisy = np.clip(image.astype(float)+rng.normal(0, 6, image.shape), 0, 255).astype(np.uint8)
        ok, encoded = cv2.imencode('.jpg', noisy, [cv2.IMWRITE_JPEG_QUALITY, 75])
        self.assertTrue(ok)
        for frame in (noisy, cv2.GaussianBlur(image, (3, 3), 0.6), cv2.imdecode(encoded, 1)):
            self.confirmed(frame)

    def test_larger_wrong_object_does_not_hide_ball(self):
        image = scene(center=(80, 160), radius=22)
        cv2.rectangle(image, (150, 30), (305, 210), (0, 220, 220), -1)
        candidates = p.find_candidates(image)
        self.assertEqual(len(candidates), 1)
        self.assertAlmostEqual(candidates[0]['x'], 80/320, delta=0.01)

    def test_nearby_speckles_do_not_become_holes(self):
        image = scene(holes=0)
        for pt in ((155, 115), (165, 115), (160, 126)):
            cv2.circle(image, pt, 1, (0, 0, 0), -1)
        self.assertFalse(p.find_candidates(image))

    def test_loss_jump_and_time_reset_never_return_stale_contour(self):
        for replacement, now in ((np.zeros((240, 320, 3), np.uint8), 1.10),
                                 (scene(center=(260, 120)), 1.10),
                                 (scene(), 2.0), (scene(), 0.5), (scene(), 1.06)):
            detector = p.PollenDetector()
            for t in (1.0, 1.03, 1.06):
                detector.process(scene(), t)
            contour, _, packet = detector.process(replacement, now)
            self.assertEqual(packet[2], 0)
            self.assertEqual(len(contour), 0)

    def test_motion_and_multiple_candidates_keep_target_identity(self):
        detector = p.PollenDetector()
        for i in range(6):
            image = scene(center=(90+i*5, 130), radius=22)
            if i >= 3:
                ball(image, center=(235, 120), radius=35)
            contour, _, packet = detector.process(image, 1+i/30)
            self.assertEqual(packet[2], int(i >= 2))
            if i >= 2:
                self.assertLess(cv2.boundingRect(contour)[0], 130)

    def test_similar_targets_are_ambiguous_before_lock(self):
        image = scene(center=(90, 120), radius=25)
        ball(image, center=(230, 120), radius=25)
        detector = p.PollenDetector()
        for i in range(5):
            contour, _, packet = detector.process(image, 1+i/30)
            self.assertEqual(packet[2], 0)
            self.assertEqual(len(contour), 0)
            self.assertEqual(detector.status, 'AMBIGUOUS')

    def test_two_matches_after_lock_reset_confirmation(self):
        detector = p.PollenDetector()
        for i in range(3): detector.process(scene(radius=36), 1+i/30)
        image = scene(center=(132, 120), radius=24)
        ball(image, center=(188, 120), radius=24)
        contour, _, packet = detector.process(image, 1.1)
        self.assertEqual(len(contour), 0)
        self.assertEqual(packet[2], 0)
        self.assertEqual(detector.status, 'AMBIGUOUS')
        self.assertEqual(detector.process(scene(radius=36), 1.13)[2][2], 0)

    def test_missing_frame_requires_three_new_observations(self):
        detector = p.PollenDetector()
        for i in range(3): detector.process(scene(), 1+i/30)
        detector.process(np.zeros((240, 320, 3), np.uint8), 1.1)
        recovered = [detector.process(scene(), 1.14+i/30)[2][2] for i in range(3)]
        self.assertEqual(recovered, [0, 0, 1])

    def test_clutter_budget_fails_closed(self):
        image = np.zeros((1200, 320, 3), np.uint8)
        for y in range(30, 1180, 55):
            for x in range(30, 300, 55):
                ball(image, center=(x, y), radius=18)
        detector = p.PollenDetector()
        contour, _, packet = detector.process(image, 1)
        self.assertEqual(packet[2], 0)
        self.assertEqual(len(contour), 0)
        self.assertEqual(detector.status, 'CLUTTER')

    def test_resolution_scaling_and_change_reset(self):
        source = scene(center=(190, 120), radius=28)
        for w, h in ((320, 240), (640, 480), (1280, 960)):
            image = cv2.resize(source, (w, h), interpolation=cv2.INTER_NEAREST)
            contour, _, packet = self.confirmed(image)
            center, _ = cv2.minEnclosingCircle(contour)
            self.assertAlmostEqual(center[0]/w, 190/320, delta=0.01)
            self.assertGreaterEqual(packet[7], 0.1)
        detector = p.PollenDetector()
        for i in range(3): detector.process(source, 1+i/30)
        self.assertEqual(detector.process(cv2.resize(source, (640, 480)), 1.1)[2][2], 0)

    def test_invalid_input_and_packet_contract(self):
        detector = p.PollenDetector()
        for image in (None, np.zeros((2, 2, 3), np.uint8), np.zeros((240, 320), np.uint8),
                      np.zeros((240, 320, 3), np.float32)):
            self.assertEqual(detector.process(image, 1)[2][2], 0)
        for now in (float('nan'), float('inf')):
            self.assertEqual(detector.process(scene(), now)[2][2], 0)
        contour, _, packet = self.confirmed(scene())
        self.assertEqual(len(packet), 8)
        self.assertEqual(packet[:3], [5851, 1, 1])
        self.assertTrue(all(math.isfinite(v) for v in packet))
        self.assertTrue(0.75 <= packet[4] <= 1.01)
        self.assertTrue(1 <= packet[5] <= 1.20)
        self.assertTrue(0.45 <= packet[6] <= 0.96)
        self.assertTrue(0.10 <= packet[7] <= 1)
        self.assertEqual(contour.dtype, np.int32)

    def test_input_is_not_modified_and_counter_increments(self):
        image = scene()
        original = image.copy()
        detector = p.PollenDetector()
        sequences = [detector.process(image, 1+i/30)[2][3] for i in range(4)]
        np.testing.assert_array_equal(image, original)
        self.assertEqual(sequences, [1, 2, 3, 4])


if __name__ == '__main__':
    unittest.main(verbosity=2)
