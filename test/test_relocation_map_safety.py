import ast
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def _relocation_node_parameters():
    launch_path = ROOT / "src/dima_lio/launch/relocation.py"
    tree = ast.parse(launch_path.read_text(encoding="utf-8"))

    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        if not isinstance(node.func, ast.Name) or node.func.id != "Node":
            continue

        keywords = {keyword.arg: keyword.value for keyword in node.keywords}
        executable = keywords.get("executable")
        if not isinstance(executable, ast.Constant):
            continue
        if executable.value != "relocation_node":
            continue

        parameters = keywords.get("parameters")
        assert isinstance(parameters, ast.List)
        return parameters

    raise AssertionError("relocation_node launch action not found")


def test_relocation_launch_forces_read_only_map_parameters():
    parameters = _relocation_node_parameters()
    overrides = {}

    for item in parameters.elts:
        if not isinstance(item, ast.Dict):
            continue
        for key, value in zip(item.keys, item.values):
            if isinstance(key, ast.Constant) and isinstance(value, ast.Constant):
                overrides[key.value] = value.value

    assert overrides["lio.map.save_map"] is False
    assert overrides["lio.relocation.update_map"] is False


def test_relocation_runtime_disables_map_saving():
    source = (
        ROOT / "src/dima_lio/src/lio/dima_lio_reloc.cpp"
    ).read_text(encoding="utf-8")

    init_body = source.split("void DimaLIOReLoc::init(){", 1)[1]
    init_body = init_body.split("bool DimaLIOReLoc::map_init", 1)[0]

    assert "g_save_map = false;" in init_body


def test_relocation_shutdown_does_not_call_save_map():
    source = (
        ROOT / "src/dima_lio/src/apps/relocation_node.cpp"
    ).read_text(encoding="utf-8")

    assert "lio->saveMap();" not in source
