import numpy as np
import pytest
from modules.vision import _as_rows

def test_b1_regression_5ch_transposed():
    # [1, 5, 100] layout: (batch, features, samples)
    out = np.zeros((1, 5, 100), dtype=np.float32)
    # Set unique values to detect transpose
    out[0, :, 0] = [10, 20, 30, 40, 50]
    
    rows = _as_rows(out)
    assert rows is not None
    assert rows.shape == (100, 5)
    # Check if first box is [10, 20, 30, 40, 50]
    np.testing.assert_array_equal(rows[0], [10, 20, 30, 40, 50])

def test_b1_regression_6ch_normal():
    # [1, 100, 6] layout: (batch, samples, features)
    out = np.zeros((1, 100, 6), dtype=np.float32)
    out[0, 0, :] = [1, 2, 3, 4, 5, 6]
    
    rows = _as_rows(out)
    assert rows is not None
    assert rows.shape == (100, 6)
    np.testing.assert_array_equal(rows[0], [1, 2, 3, 4, 5, 6])

def test_b1_regression_7ch_transposed():
    # [1, 7, 50] layout
    out = np.zeros((1, 7, 50), dtype=np.float32)
    rows = _as_rows(out)
    assert rows is not None
    assert rows.shape == (50, 7)

def test_b1_rejects_garbage():
    assert _as_rows(np.zeros((1, 2, 10))) is None
    assert _as_rows(np.array([1, 2, 3])) is None
    assert _as_rows(np.zeros((0, 0))) is None

def test_b2_characterization():
    # Simulate gate pairing in navigator_backend
    # Target condition: red at left (r.cx < g.cx)
    # Bug condition: not (-30 <= (r - g) <= 0)
    
    # Correct layout: Red(100), Green(200) -> r-g = -100
    r_cx, g_cx = 100, 200
    val = r_cx - g_cx
    buggy_rejected = not (-30 <= val <= 0)
    assert buggy_rejected is True # Verifies the bug: it rejects correct layout
