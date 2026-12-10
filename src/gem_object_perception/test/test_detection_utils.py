import os
import sys

import numpy as np


sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from gem_object_perception.detection_utils import Detection, draw_detections, non_max_suppression


def test_non_max_suppression_keeps_best_overlapping_box():
    detections = [
        Detection('person', 0.90, 10, 10, 100, 100),
        Detection('person', 0.50, 15, 15, 100, 100),
        Detection('person', 0.80, 200, 200, 50, 50),
    ]

    kept = non_max_suppression(detections, 0.3)

    assert [det.confidence for det in kept] == [0.9, 0.8]


def test_draw_detections_preserves_image_shape():
    image = np.zeros((120, 160, 3), dtype=np.uint8)
    detections = [Detection('sign', 0.8, 20, 30, 40, 50)]

    output = draw_detections(image, detections, (0, 255, 0))

    assert output.shape == image.shape
