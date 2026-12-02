from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def test_backend_frame_has_synchronized_cloud_pose_and_quality():
    message = ROOT / "src/dima_lio/msg/BackendFrame.msg"
    assert message.exists()

    text = message.read_text(encoding="utf-8")
    for field in (
        "std_msgs/Header header",
        "uint64 frame_id",
        "geometry_msgs/Pose pose",
        "geometry_msgs/Vector3 velocity",
        "sensor_msgs/PointCloud2 cloud",
        "float32 match_score",
        "uint8 tracking_phase",
    ):
        assert field in text


def test_backend_frame_is_registered_and_published_from_local_cloud():
    cmake = (ROOT / "src/dima_lio/CMakeLists.txt").read_text(encoding="utf-8")
    header = (ROOT / "src/dima_lio/include/ros/ROSWrapper.h").read_text(
        encoding="utf-8"
    )
    wrapper = (ROOT / "src/dima_lio/src/ros/ROSWrapper.cpp").read_text(
        encoding="utf-8"
    )
    lio = (ROOT / "src/dima_lio/src/lio/dima_lio.cpp").read_text(
        encoding="utf-8"
    )

    assert "msg/BackendFrame.msg" in cmake
    assert "pub_backend_frame" in header
    assert '"/lio/backend/frame"' in wrapper
    assert 'message.header.frame_id = "imu"' in wrapper
    assert "message.cloud.header = message.header" in wrapper
    assert "pub_backend_frame(ds_undistort_" in lio
