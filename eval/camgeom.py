"""Camera geometry of the bags: base_link -> colour optical frame, intrinsics (from camera_info).
The pitch corrections were measured in curb_test (ground plane and accelerometer): front -3.3 deg,
back -1.0 deg."""
import numpy as np, cv2


def Ry(d): r = np.radians(d); return np.array([[np.cos(r), 0, np.sin(r)], [0, 1, 0], [-np.sin(r), 0, np.cos(r)]])
def Rz(d): r = np.radians(d); return np.array([[np.cos(r), -np.sin(r), 0], [np.sin(r), np.cos(r), 0], [0, 0, 1]])


OPT = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])
CAMS = {
    'front_camera': dict(t=np.array([0.336, -0.045, 0.278]), R=Ry(-3.3),
                         K=np.array([[647.51, 0, 647.42], [0, 646.58, 361.89], [0, 0, 1]]),
                         D=np.array([-0.0555, 0.0651, 0.0002, 0.0013, -0.021]), size=(1280, 720)),
    'back_camera': dict(t=np.array([-0.306, 0.073, 0.278]), R=Ry(-1.0) @ Rz(180),
                        K=np.array([[645.26, 0, 648.24], [0, 644.35, 373.17], [0, 0, 1]]),
                        D=np.array([-0.0552, 0.0654, -0.0003, 0.0006, -0.0207]), size=(1280, 720)),
}


def project(cam, xyz_base, scale=1.0):
    """base_link points (N,3) -> pixel (N,2) and a mask of points in front of the camera and in the image."""
    E = CAMS[cam]
    pc = (OPT @ E['R'].T @ (np.atleast_2d(xyz_base) - E['t']).T).T
    uv = np.full((len(pc), 2), np.nan)
    # in front of the camera and inside the pinhole field of view (+10%): the distortion
    # polynomial folds points far outside the image back into it
    W0, H0 = E['size']
    K = E['K']
    with np.errstate(divide='ignore', invalid='ignore'):
        xn, yn = pc[:, 0] / pc[:, 2], pc[:, 1] / pc[:, 2]
    f = (pc[:, 2] > 0.3) & (np.abs(xn) < 1.1 * max(K[0, 2], W0 - K[0, 2]) / K[0, 0]) & \
        (np.abs(yn) < 1.1 * max(K[1, 2], H0 - K[1, 2]) / K[1, 1])
    if f.any():
        u, _ = cv2.projectPoints(pc[f], np.zeros(3), np.zeros(3), E['K'], E['D']); uv[f] = u.reshape(-1, 2)
    uv *= scale
    W, H = E['size'][0] * scale, E['size'][1] * scale
    ok = f & (uv[:, 0] >= 0) & (uv[:, 0] < W) & (uv[:, 1] >= 0) & (uv[:, 1] < H)
    return uv, ok
