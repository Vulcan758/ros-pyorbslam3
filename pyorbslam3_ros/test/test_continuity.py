import numpy as np
from pyorbslam3_ros import frames
from pyorbslam3_ros.continuity import ContinuousTrack, step_difference

DT = 1.0 / 30.0


def drive(n, v=0.6, w=0.3, dt=DT, t0=0.0):
    """Return stamps and base poses of a robot driving an arc at constant (v, w)."""
    poses, T = [], np.eye(4)
    for _ in range(n):
        poses.append(T.copy())
        R = frames.R_from_rotvec([0.0, 0.0, w * dt])
        T = T @ frames.make_T(R, R @ np.array([v, 0.0, 0.0]) * dt)
    return [t0 + i * dt for i in range(n)], poses


def correction(dx=0.0, dz=0.0, yaw=0.0, tilt=0.0):
    """Return the transform ORB-SLAM3 applies to its whole map (poses get left-multiplied)."""
    return frames.make_T(frames.R_from_rotvec([tilt, 0.0, yaw]), [dx, 0.0, dz])


def run(track, ts, poses):
    return [track.update(t, T) for t, T in zip(ts, poses)]


def assert_close(A, B, trans=1e-6, rot=1e-6):
    d_t, d_r = step_difference(A, B)
    assert d_t < trans and d_r < rot, (d_t, d_r)


def test_rotvec_roundtrip():
    rng = np.random.default_rng(3)
    for _ in range(20):
        rv = rng.normal(size=3)
        rv *= rng.uniform(0.0, 3.0) / np.linalg.norm(rv)
        np.testing.assert_allclose(frames.rotvec_from_R(frames.R_from_rotvec(rv)), rv,
                                   atol=1e-9)


def test_smooth_motion_passes_through():
    ts, poses = drive(200)
    steps = run(ContinuousTrack(), ts, poses)
    assert all(s.jump is None for s in steps)
    for s, T in zip(steps, poses):
        assert_close(s.T_cont, T)
    v, w = steps[-1].twist
    np.testing.assert_allclose(v, [0.6, 0.0, 0.0], atol=0.01)
    np.testing.assert_allclose(w, [0.0, 0.0, 0.3], atol=1e-6)
    assert steps[0].twist is None


def test_map_jump_is_removed():
    ts, poses = drive(200)
    C = correction(dx=1.5, dz=-0.8, yaw=0.1, tilt=0.05)   # like a loop closure / VIBA
    jumped = poses[:100] + [C @ T for T in poses[100:]]
    steps = run(ContinuousTrack(), ts, jumped)
    assert [i for i, s in enumerate(steps) if s.jump is not None] == [100]
    assert steps[100].twist is None
    # the constant-velocity bridge is exact for constant-velocity motion
    for s, T in zip(steps, poses):
        assert_close(s.T_cont, T, trans=1e-6, rot=1e-6)


def test_small_corrections_pass_through():
    ts, poses = drive(200)
    C = correction(dx=0.03, yaw=0.01)    # below the 0.1 m / 0.05 rad thresholds
    steps = run(ContinuousTrack(), ts, poses[:100] + [C @ T for T in poses[100:]])
    assert all(s.jump is None for s in steps)


def test_jump_right_after_start_without_velocity():
    # inertial modes: the map is rotated/rescaled right after the first published pose
    ts, poses = drive(50)
    C = correction(dx=2.0, dz=0.6, yaw=0.3)
    steps = run(ContinuousTrack(), ts, poses[:1] + [C @ T for T in poses[1:]])
    assert steps[1].jump is not None
    assert all(s.jump is None for s in steps[2:])
    # the first step after the jump is bridged as standing still: one step of motion lost
    assert step_difference(steps[-1].T_cont, poses[-1])[0] < 0.6 * DT * 1.01


def test_new_map_after_short_gap_is_bridged():
    ts, poses = drive(200)
    track = ContinuousTrack(max_bridge_dt=0.5)
    steps = run(track, ts[:100], poses[:100])
    # 10 frames without a pose, then a new map whose origin is the robot's pose then
    track.mark_break()
    new_origin = frames.inverse(poses[110])
    steps += run(track, ts[110:], [new_origin @ T for T in poses[110:]])
    assert steps[100].jump is not None
    assert all(s.jump is None for s in steps[101:])
    # bridged with the last velocity: on this arc, 1 cm off after 11 frames
    for s, T in zip(steps[100:], poses[110:]):
        assert_close(s.T_cont, T, trans=0.02, rot=1e-6)


def test_new_map_after_long_gap_assumes_no_motion():
    ts, poses = drive(200)
    track = ContinuousTrack(max_bridge_dt=0.5)
    run(track, ts[:100], poses[:100])
    track.mark_break()
    new_origin = frames.inverse(poses[190])
    steps = run(track, ts[190:], [new_origin @ T for T in poses[190:]])
    assert steps[0].jump is not None and steps[0].twist is None
    # continues from the last pose before the gap: the gap's motion is unknown
    assert_close(steps[0].T_cont, poses[99])
    assert steps[1].twist is not None


def test_time_going_back_after_break():
    ts, poses = drive(100)
    track = ContinuousTrack()
    run(track, ts, poses)
    last = track.T_cont.copy()
    assert track.update(ts[-1], poses[-1]).jump is None     # duplicate stamp: no-op
    track.mark_break()
    steps = run(track, ts[:50], poses[:50])                 # replayed from the start
    assert steps[0].jump is not None
    assert_close(steps[0].T_cont, last)
    assert all(s.jump is None for s in steps[1:])


def test_recovers_from_a_bad_velocity():
    # After a long gap no velocity is known, so the first step is only checked loosely.
    # If that step is a glitch (as right after an IMU re-initialization), it seeds a wrong
    # velocity; the real steps after it must not all be rejected against it (lock-out).
    ts, poses = drive(200)
    track = ContinuousTrack()
    run(track, ts[:10], poses[:10])
    track.mark_break()
    track.update(ts[100], poses[100])                            # new map after the gap
    glitch = frames.make_T(np.eye(3), [0.15, 0.0, 0.0])          # under the loose limit
    steps = run(track, ts[101:], [glitch @ T for T in poses[101:]])
    assert sum(s.jump is not None for s in steps) <= 2
    v, _ = steps[-1].twist
    np.testing.assert_allclose(v, [0.6, 0.0, 0.0], atol=0.01)
