"""ORB-SLAM3 trajectory files re-expressed for base_frame.

What ORB-SLAM3's writers save (UZ-SLAMLab/ORB_SLAM3 4452a3c, the commit pyorbslam3
builds), and what save_trajectory with frame "base" turns it into:

Writer           Pose of                 Relative to
tum, kitti       camera                  camera at the first keyframe
euroc            IMU body (inertial),    that sensor at the first keyframe of the largest
                 else camera             map (frames of other maps are left out)
tum keyframes    camera                  ORB-SLAM3 world
euroc keyframes  IMU body / camera       ORB-SLAM3 world (largest map only)

With frame "base", every pose becomes that of base_frame, relative to base_frame at
the first keyframe (all-frame writers) or in the node's map frame (keyframe writers,
like ~/odometry).
"""

from typing import Tuple

import numpy as np

from . import frames


def sensor_of(fmt: str, inertial: bool) -> str:
    """'body' (IMU) or 'camera': whose pose ORB-SLAM3 writes in this format."""
    return 'body' if inertial and fmt == 'euroc' else 'camera'


def base_transforms(fmt: str, keyframes_only: bool, inertial: bool, T_cam_base: np.ndarray,
                    T_body_cam: np.ndarray = None) -> Tuple[np.ndarray, np.ndarray]:
    """(T_left, T_right) so that T_left @ written_pose @ T_right is the base_frame pose.

    T_cam_base is base_frame in the camera frame; T_body_cam (IMU.T_b_c1) the camera in
    the IMU body frame, needed when the writer saves the body pose.
    """
    if sensor_of(fmt, inertial) == 'body':
        if T_body_cam is None:
            raise ValueError('the IMU-camera extrinsic (IMU.T_b_c1) is needed')
        T_sensor_base = T_body_cam @ T_cam_base
    else:
        T_sensor_base = T_cam_base
    if keyframes_only:
        # ORB-SLAM3 world -> the node's map frame (see slam_node._after_track)
        T_left = np.eye(4) if inertial else frames.inverse(T_cam_base)
    else:
        T_left = frames.inverse(T_sensor_base)
    return T_left, T_sensor_base


def transform_file(src: str, dst: str, fmt: str, T_left: np.ndarray, T_right: np.ndarray):
    """Rewrite each pose P in src as T_left @ P @ T_right into dst, keeping the format."""
    out = []
    with open(src) as f:
        for line in f:
            tok = line.split()
            if not tok or tok[0].startswith('#'):
                out.append(line.rstrip('\n'))
                continue
            if fmt == 'kitti':
                T = np.eye(4)
                T[:3, :] = np.array([float(v) for v in tok[:12]]).reshape(3, 4)
                T = T_left @ T @ T_right
                out.append(' '.join(f'{v:.9f}' for v in T[:3, :].ravel()))
            else:   # tum / euroc: stamp tx ty tz qx qy qz qw
                v = [float(x) for x in tok[1:8]]
                T = T_left @ frames.make_T(frames.R_from_quat(*v[3:7]), v[:3]) @ T_right
                q = frames.quat_from_R(T[:3, :3])
                out.append(' '.join([tok[0]] + [f'{x:.9f}' for x in (*T[:3, 3], *q)]))
    with open(dst, 'w') as f:
        f.write('\n'.join(out) + ('\n' if out else ''))
