import os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from labels import Labels
from label_assist import frame_clusters, predict, suggest, reflective_snap, pick_from_image, has_object, GROUND_Z
from camgeom import project


def person_pts(x, y, refl=False):
    rng = np.random.default_rng(0)
    h = rng.uniform(0.2, 1.75, 200)
    return np.c_[x + rng.normal(0, 0.08, 200), y + rng.normal(0, 0.08, 200), h,
                 np.where(refl & (np.abs(h - 1.05) < 0.05), 200, 20)]


def test_frame_clusters_finds_people_and_drops_walls():
    wall = np.c_[np.full(400, 3.0), np.linspace(-5, 5, 400), np.full(400, 1.0), np.full(400, 10)]
    pts = np.vstack([person_pts(5, 1, refl=True), person_pts(8, -2), wall])
    c = frame_clusters(pts)
    assert len(c) == 2
    c = c[np.argsort(c[:, 0])]
    assert np.allclose(c[0, :2], (5, 1), atol=0.1) and c[0, 4] > 0
    assert np.allclose(c[1, :2], (8, -2), atol=0.1) and c[1, 4] == 0


def test_predict_constant_velocity_in_odom():
    L = Labels()
    pose = (0.0, 0.0, 0.0)
    L.set(0.0, 100.0, 0, pose, 2.0, 0.0)
    L.set(0.5, 100.5, 0, pose, 2.5, 0.0)       # 1 m/s along x
    # robot moved 1 m forward by t=101.0: person at odom 3.0 -> base 2.0
    xb, yb = predict(L, 0, 101.0, (1.0, 0.0, 0.0))
    assert np.isclose(xb, 2.0) and np.isclose(yb, 0.0)
    assert predict(L, 0, 110.0, pose) is None   # too old
    assert predict(L, 1, 101.0, pose) is None   # unknown id


def test_suggest_ok_none_ambiguous():
    c = np.array([[5.0, 1.0, 1.7, 0.5, 2], [5.0, 1.6, 1.7, 0.5, 0], [9.0, 0.0, 1.7, 0.5, 0]])
    assert suggest(c, (9.2, 0.1))[2] == 'ok'
    assert suggest(c, (12.0, 0.0))[2] == 'none'
    assert suggest(c, (5.0, 1.3))[2] == 'ambiguous'   # two people 0.6 m apart, click between
    x, y, s = suggest(c, (5.0, 1.05))
    assert s == 'ok' and np.isclose(y, 1.0)            # clearly closer to one


def test_pick_from_image_hits_projected_person():
    pts = person_pts(6.0, -1.0)
    xyz = np.array([[6.0, -1.0, GROUND_Z + 1.0]])
    uv, ok = project('front_camera', xyz, 0.5)
    assert ok[0]
    x, y = pick_from_image('front_camera', uv[0, 0], uv[0, 1], pts, 0.5)
    assert np.hypot(x - 6.0, y + 1.0) < 0.3


def test_pick_from_image_ground_fallback():
    xyz = np.array([[7.0, 2.0, GROUND_Z]])
    uv, ok = project('back_camera', np.array([[-7.0, 2.0, GROUND_Z]]), 0.5)
    assert ok[0]
    x, y = pick_from_image('back_camera', uv[0, 0], uv[0, 1], np.zeros((0, 4)), 0.5)
    assert np.hypot(x + 7.0, y - 2.0) < 0.4   # distortion ignored in the fallback


def test_frame_clusters_splits_two_people_standing_together():
    pts = np.vstack([person_pts(5, 0.4, refl=True), person_pts(5, -0.4)])
    c = frame_clusters(pts)
    assert len(c) == 2
    c = c[np.argsort(c[:, 1])]
    assert np.allclose(c[:, 1], (-0.4, 0.4), atol=0.12)
    assert c[1, 4] > 0 and c[0, 4] == 0


def test_reflective_snap_finds_tape_next_to_hedge():
    hedge = np.c_[np.full(600, 3.6), np.linspace(-6, 0, 600), np.tile(np.linspace(0.3, 2.2, 6), 100), np.full(600, 20)]
    person = person_pts(3.3, -3.0, refl=True)
    pts = np.vstack([hedge, person])
    assert len(frame_clusters(pts)) == 0          # merged with the hedge: no separate object
    x, y, st = reflective_snap(pts, (3.2, -2.7))
    assert st == "ok" and np.hypot(x - 3.3, y + 3.0) < 0.2
    assert reflective_snap(pts, (8.0, 0.0))[2] == 'none'


def test_has_object_refuses_empty_ground_and_low_grass():
    assert has_object(person_pts(6, -1), (6, -1))
    assert not has_object(person_pts(6, -1), (9, -1))
    assert not has_object(np.zeros((0, 4)), (6, -1))
    low = person_pts(6, -1); low[:, 2] *= 0.3
    assert not has_object(low, (6, -1))
