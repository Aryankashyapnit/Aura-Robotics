import base64

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
OpenCvPerceptionPipeline = pytest.importorskip("backend.vision.cv_detector").OpenCvPerceptionPipeline


@pytest.mark.parametrize("payload", ["", "data:image/png;base64,", "abc", "!!!", "YWJj"])
def test_bad_frames_return_a_structured_error(payload):
    result = OpenCvPerceptionPipeline().detect_from_base64(payload)
    assert result["error"] == "Invalid image buffer"
    assert result["detections"] == []


def test_png_data_url_and_plain_base64_produce_the_same_frame():
    ok, png = cv2.imencode(".png", np.zeros((24, 32, 3), dtype=np.uint8))
    assert ok
    payload = base64.b64encode(png).decode("ascii")
    pipeline = OpenCvPerceptionPipeline()
    frame = pipeline.detect_from_base64(payload)
    assert frame["frameWidth"] == 32
    assert pipeline.detect_from_base64("data:image/png;base64," + payload) == frame
