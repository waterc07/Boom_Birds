import numpy as np
import pytest

from boom_birds_sensing.front_standoff_detector import pointInBox


def test_median_depth_of_detection_center_excludes_box_edges():
    depth = np.full((32, 32), 4., dtype=np.float32)
    depth[12:20, 12:20] = 1.2
    k = (100., 0., 14., 0., 100., 17., 0., 0., 1.)
    assert pointInBox(depth, (8., 8., 24., 24.), k) == pytest.approx([.024, -.012, 1.2])


def test_invalid_or_mixed_center_depth_is_rejected():
    k = (100., 0., 16., 0., 100., 16., 0., 0., 1.)
    depth = np.full((32, 32), np.nan)
    assert pointInBox(depth, (8., 8., 24., 24.), k) is None
    depth[:, :16] = 1.2
    depth[:, 16:] = 2.5
    assert pointInBox(depth, (8., 8., 24., 24.), k) is None
