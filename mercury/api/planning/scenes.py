from __future__ import annotations

from pathlib import Path


ROOT = Path(__file__).resolve().parents[3]
DEFAULT_MODEL_PATH = ROOT / "mercury" / "sim" / "mujoco" / "mercury_b1_simplified.xml"


SCENES = {
    "tabletop_clear_v0": {
        "scene_id": "tabletop_clear_v0",
        "description": "Baseline tabletop scene with the support table, fixture, and target object.",
        "objects": [
            {"id": "table", "role": "support", "body": "table", "geoms": ["table_top"]},
            {"id": "fixture", "role": "forbidden_zone", "body": "table", "geoms": ["fixture"]},
            {"id": "target_object", "role": "target", "body": "demo_object", "geoms": ["demo_box"], "mass_kg": 0.42},
        ],
        "model": "mercury/sim/mujoco/mercury_b1_simplified.xml",
        "obstacle_xml": "",
    },
    "tabletop_box_pick_v0": {
        "scene_id": "tabletop_box_pick_v0",
        "description": "Compatibility alias for the original tabletop box-pick validation scene.",
        "objects": [
            {"id": "table", "role": "support", "body": "table", "geoms": ["table_top"]},
            {"id": "fixture", "role": "forbidden_zone", "body": "table", "geoms": ["fixture"]},
            {"id": "target_object", "role": "target", "body": "demo_object", "geoms": ["demo_box"], "mass_kg": 0.42},
        ],
        "model": "mercury/sim/mujoco/mercury_b1_simplified.xml",
        "obstacle_xml": "",
    },
    "tabletop_obstacle_box_v0": {
        "scene_id": "tabletop_obstacle_box_v0",
        "description": "Tabletop scene with an extra obstacle box near the straight dual-arm path.",
        "objects": [
            {"id": "table", "role": "support", "body": "table", "geoms": ["table_top"]},
            {"id": "fixture", "role": "forbidden_zone", "body": "table", "geoms": ["fixture"]},
            {"id": "target_object", "role": "target", "body": "demo_object", "geoms": ["demo_box"], "mass_kg": 0.42},
            {"id": "obstacle_box", "role": "obstacle", "body": "obstacle_box_body", "geoms": ["obstacle_box"]},
        ],
        "model": "generated from mercury/sim/mujoco/mercury_b1_simplified.xml",
        "obstacle_xml": '    <body name="obstacle_box_body" pos="0.30 0.105 0.30">\n'
        '      <geom name="obstacle_box" type="box" size="0.055 0.055 0.055" rgba="0.85 0.08 0.12 1"/>\n'
        "    </body>\n",
    },
    "dual_arm_fixture_v0": {
        "scene_id": "dual_arm_fixture_v0",
        "description": "Fixture-focused dual-arm scene for bimanual contact and forbidden-zone checks.",
        "objects": [
            {"id": "table", "role": "support", "body": "table", "geoms": ["table_top"]},
            {"id": "fixture", "role": "forbidden_zone", "body": "table", "geoms": ["fixture"]},
            {"id": "target_object", "role": "target", "body": "demo_object", "geoms": ["demo_box"], "mass_kg": 0.42},
            {"id": "fixture_guard", "role": "obstacle", "body": "fixture_guard_body", "geoms": ["fixture_guard"]},
        ],
        "model": "generated from mercury/sim/mujoco/mercury_b1_simplified.xml",
        "obstacle_xml": '    <body name="fixture_guard_body" pos="0.42 -0.10 0.28">\n'
        '      <geom name="fixture_guard" type="box" size="0.045 0.08 0.06" rgba="0.70 0.16 0.80 1"/>\n'
        "    </body>\n",
    },
}


def scene(scene_id: str | None) -> dict:
    key = scene_id or "tabletop_clear_v0"
    if key not in SCENES:
        raise KeyError(key)
    return SCENES[key]


def scene_role_maps(scene_id: str | None) -> tuple[dict[str, str], dict[str, str]]:
    body_roles: dict[str, str] = {}
    geom_roles: dict[str, str] = {}
    for item in scene(scene_id)["objects"]:
        role = item["role"]
        body = item.get("body")
        if body:
            body_roles[body] = role
        for geom in item.get("geoms", []):
            geom_roles[geom] = role
    return geom_roles, body_roles


def materialize_scene_model(scene_id: str | None, output_dir: Path) -> Path:
    info = scene(scene_id)
    obstacle_xml = info.get("obstacle_xml") or ""
    if not obstacle_xml:
        return DEFAULT_MODEL_PATH

    xml = DEFAULT_MODEL_PATH.read_text(encoding="utf-8")
    marker = '    <body name="mercury_base" pos="0 0 0.05">'
    if marker not in xml:
        raise RuntimeError("Mercury MuJoCo scene insertion marker is missing")
    model_path = output_dir / "scene_model.xml"
    model_path.write_text(xml.replace(marker, obstacle_xml + "\n" + marker), encoding="utf-8")
    return model_path
