import numpy as np
from pyorbslam3_ros import frames, trajectory
import pytest

# base_frame in the camera optical frame, and the camera in the IMU body frame
T_CAM_BASE = frames.inverse(frames.make_T(frames.R_BODY_OPTICAL, [0.42, 0.02, 0.26]))
T_BODY_CAM = frames.make_T(frames.R_from_rotvec([0.01, -0.02, 0.005]), [-0.005, 0.005, 0.012])


def base_poses(n=30):
    rng = np.random.default_rng(5)
    poses, T = [], frames.make_T(frames.R_from_rotvec([0.0, 0.0, 0.4]), [1.0, -2.0, 0.1])
    for _ in range(n):
        poses.append(T.copy())
        T = T @ frames.make_T(frames.R_from_rotvec(rng.normal(scale=0.05, size=3)),
                              rng.normal(scale=0.1, size=3))
    return poses


def write(path, fmt, poses):
    with open(path, 'w') as f:
        for i, T in enumerate(poses):
            if fmt == 'kitti':
                f.write(' '.join(f'{v:.9f}' for v in T[:3, :].ravel()) + '\n')
            else:
                t = 100 + 0.05 * i
                stamp = f'{1e9 * t:.6f}' if fmt == 'euroc' else f'{t:.6f}'
                f.write(' '.join([stamp] + [f'{v:.9f}' for v in
                                            (*T[:3, 3], *frames.quat_from_R(T[:3, :3]))]) + '\n')


def read(path, fmt):
    poses, stamps = [], []
    for line in open(path):
        tok = line.split()
        if fmt == 'kitti':
            T = np.eye(4)
            T[:3, :] = np.array([float(v) for v in tok]).reshape(3, 4)
        else:
            stamps.append(tok[0])
            v = [float(x) for x in tok[1:8]]
            T = frames.make_T(frames.R_from_quat(*v[3:]), v[:3])
        poses.append(T)
    return poses, stamps


@pytest.mark.parametrize('inertial', [True, False])
@pytest.mark.parametrize('fmt,keyframes', [('tum', False), ('kitti', False), ('euroc', False),
                                           ('tum', True), ('euroc', True)])
def test_written_poses_become_base_poses(tmp_path, fmt, keyframes, inertial):
    B = base_poses()            # base_frame in the node's map frame
    # ORB-SLAM3 world: the map itself (inertial), or the camera at the first frame
    T_world_map = np.eye(4) if inertial else T_CAM_BASE
    cam = [T_world_map @ T @ frames.inverse(T_CAM_BASE) for T in B]           # T_world_cam
    if trajectory.sensor_of(fmt, inertial) == 'body':
        sensor = [T @ frames.inverse(T_BODY_CAM) for T in cam]                 # T_world_body
    else:
        sensor = cam
    if keyframes:
        written = sensor                                     # in the ORB-SLAM3 world
        expected = B                                         # in the map frame
    else:
        written = [frames.inverse(sensor[0]) @ T for T in sensor]   # from the first keyframe
        expected = [frames.inverse(B[0]) @ T for T in B]

    src, dst = tmp_path / 'raw.txt', tmp_path / 'base.txt'
    write(src, fmt, written)
    L, R = trajectory.base_transforms(fmt, keyframes, inertial, T_CAM_BASE, T_BODY_CAM)
    trajectory.transform_file(str(src), str(dst), fmt, L, R)
    got, stamps = read(dst, fmt)
    assert len(got) == len(expected)
    for G, E in zip(got, expected):
        np.testing.assert_allclose(G, E, atol=1e-6)
    if fmt != 'kitti':
        assert stamps == read(src, fmt)[1]        # stamps kept verbatim


def test_body_pose_needs_imu_extrinsic():
    with pytest.raises(ValueError):
        trajectory.base_transforms('euroc', False, True, T_CAM_BASE, None)
    trajectory.base_transforms('tum', False, True, T_CAM_BASE, None)    # camera pose: fine
