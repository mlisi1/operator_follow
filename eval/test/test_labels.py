import os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from labels import Labels, base_to_odom, odom_to_base


def test_frame_roundtrip():
    pose = (3.0, -2.0, 1.1)
    xo, yo = base_to_odom(pose, 4.0, 1.5)
    assert np.allclose(odom_to_base(pose, xo, yo), (4.0, 1.5))


def test_interpolate_in_odom_and_gaps():
    L = Labels()
    pose = (0.0, 0.0, 0.0)
    L.set(0.0, 100.0, 0, pose, 2.0, 0.0)
    L.set(1.0, 101.0, 0, pose, 4.0, 2.0)
    L.set(4.0, 104.0, 0, pose, 6.0, 0.0)   # 3 s gap: not bridged with max_gap 1.5
    out = L.interpolate(0, [100.5, 102.0, 104.0, 99.0], max_gap=1.5)
    assert np.allclose(out[0], (3.0, 1.0))
    assert np.isnan(out[1]).all() and np.isnan(out[3]).all()
    assert np.allclose(out[2], (6.0, 0.0))


def test_not_visible_blocks_interpolation():
    L = Labels()
    pose = (0.0, 0.0, 0.0)
    L.set(0.0, 100.0, 0, pose, 2.0, 0.0)
    L.set(0.5, 100.5, 0, pose, 0, 0, visible=False)
    L.set(1.0, 101.0, 0, pose, 3.0, 0.0)
    out = L.interpolate(0, [100.25, 100.5, 100.75])
    assert np.isnan(out).all()


def test_save_load(tmp_path):
    L = Labels(); L.meta['ids']['0'] = {'class': 'orange'}
    L.set(0.0, 100.0, 0, (1.0, 1.0, 0.5), 2.0, 0.5)
    L.set(0.5, 100.5, 3, (1.0, 1.0, 0.5), 0, 0, visible=False)
    p = str(tmp_path / 'l.csv'); L.save(p)
    M = Labels.load(p)
    assert M.meta['ids']['0']['class'] == 'orange'
    assert M.ids() == [0, 3]
    r = M.at(100.0)[0]
    assert np.isclose(r['x_base'], 2.0) and r['visible'] == 1
    assert M.at(100.5)[0]['visible'] == 0
