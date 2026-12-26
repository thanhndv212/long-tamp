"""What every ObjectPoseSource must do: call it from each source's own test."""

from long_tamp.tasks.task_planning import ObjectPoseSource, ObservedPose


def check_pose_source(source, expected, frame="world"):
    """``source`` reports exactly the ``expected`` objects, in ``frame``."""
    assert isinstance(source, ObjectPoseSource)
    poses = source.object_poses()
    assert set(poses) == set(expected)
    for name, pose in poses.items():
        assert isinstance(name, str)
        assert isinstance(pose, ObservedPose)
        assert pose.frame == frame
    again = source.object_poses()
    assert all(again[name].stamp >= poses[name].stamp for name in poses)
