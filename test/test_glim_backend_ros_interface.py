from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "src" / "dima_lio_glim_backend"


def test_backend_node_exposes_mapping_outputs_and_save_service():
    source = (PACKAGE / "src" / "backend_node.cpp").read_text()
    for interface in (
        "/lio/backend/frame",
        "/lio/backend/optimized_path",
        "/lio/backend/frontend_path",
        "/lio/backend/map",
        "/lio/backend/loop_markers",
        "/lio/backend/status",
        "/lio/backend/save_map",
    ):
        assert interface in source
    assert "sendTransform" in source
    assert "ComputeMapToWorld" in source


def test_mapping_launch_enables_frontend_backend_frame_and_system_gtsam_abi():
    launch = (PACKAGE / "launch" / "mapping.launch.py").read_text()
    assert "lio.backend.enable" in launch
    assert "dima_lio_glim_backend_node" in launch
    assert "/usr/lib/x86_64-linux-gnu" in launch


def test_backend_config_enables_verified_loop_closure():
    config = (PACKAGE / "config" / "backend.yaml").read_text()
    assert "loop.enable: true" in config
    assert "loop.scan_context.distance_threshold" in config
    assert "loop.verification.fitness_threshold" in config
    assert "loop.verification.min_inlier_ratio" in config
