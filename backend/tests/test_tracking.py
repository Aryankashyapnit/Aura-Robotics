import numpy as np
import pytest

pytest.importorskip("cv2")
OpenCvPerceptionPipeline = pytest.importorskip("backend.vision.cv_detector").OpenCvPerceptionPipeline


def test_nearby_red_objects_cannot_share_a_track():
    pipeline = OpenCvPerceptionPipeline()

    def tracks(*positions):
        image = np.zeros((80, 100, 3), dtype=np.uint8)
        for x in positions:
            image[30:42, x:x + 12, 2] = 255
        detections = pipeline.detect_from_bgr(image)["detections"]
        return {obj["bboxPx"][0]: obj["trackId"] for obj in detections}

    original = tracks(30)[30]
    pair = tracks(31, 55)
    assert pair[31] == original
    assert pair[55] != original
    assert tracks(32, 56) == {32: original, 56: pair[55]}
