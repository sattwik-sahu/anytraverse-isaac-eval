"""Unit tests for params, .env, naming and run records (no ROS needed)."""

import datetime as dt
import json

import pytest

from anytraverse_sim_eval import config, records


def test_slug_and_run_name():
    assert config.slug("  Jane DOE_2 ") == "jane-doe-2"
    when = dt.datetime(2026, 12, 11, 9, 5, 7)
    assert config.run_name("Jane Doe", "w5_scrubland_windy", "jackal", when) == \
        "jane-doe__w5_scrubland_windy__jackal__20261211-090507"
    with pytest.raises(ValueError):
        config.slug("!!!")


def test_env_roundtrip(tmp_path):
    p = tmp_path / ".env"
    assert config.read_env(p) == {}
    config.write_env({"EVALUATOR_NAME": "Jane Doe"}, p)
    config.write_env({"ISAACSIM_PATH": "/opt/isaac"}, p)
    config.write_env({"EVALUATOR_NAME": "Jane D"}, p)
    assert config.read_env(p) == {"EVALUATOR_NAME": "Jane D", "ISAACSIM_PATH": "/opt/isaac"}


def test_params_cell_override(tmp_path):
    p = tmp_path / "e.yaml"
    p.write_text("robots: [jackal]\nworlds:\n  a: {pair: [s2, g3], init_prompt: 'x: 1'}\n  b:\n"
                 "init_prompt: 'y: 1'\nprotocol: {}\nsim: {}\nbag: {topics: ['/{robot}/cmd_vel', /odom]}\n")
    params = config.Params.load(p)
    assert params.cell("jackal", "a") == config.Cell("jackal", "a", "s2", "g3", "x: 1")
    assert params.cell("jackal", "b") == config.Cell("jackal", "b", "s1", "g1", "y: 1")
    assert params.bag_topics("jackal") == ["/jackal/cmd_vel", "/odom"]


def _meta(run_id, user, robot, world, status):
    return {"run_id": run_id, "user": {"name": user, "slug": user}, "robot": robot, "world": world,
            "status": status, "laps": [{"result": "success", "hoc_requests": 3}]}


def test_records_index_and_completion(tmp_path):
    runs = tmp_path / "runs"
    records.write_run(_meta("r1", "ann", "jackal", "w1", records.COMPLETED), runs)
    records.write_run(_meta("r2", "ann", "husky", "w1", records.ABORTED), runs)
    records.write_run(_meta("r3", "bob", "husky", "w2", records.COMPLETED), runs)
    assert records.completed_cells("ann", directory=runs) == {("jackal", "w1")}
    assert records.completed_cells("ann", "other", runs) == set()
    assert records.completed_cells("bob", directory=runs) == {("husky", "w2")}
    index = json.loads((tmp_path / "index.json").read_text())
    assert index["users"] == ["ann", "bob"]
    assert [r["run_id"] for r in index["runs"]] == ["r1", "r2", "r3"]
    assert index["runs"][0]["hoc_requests"] == [3]


def test_bag_profiles_and_world_prompts():
    p = config.Params.load()
    lite, full = p.bag_topics("go2", "lite"), p.bag_topics("go2", "full")
    assert "/go2/lidar/points" not in lite and "/go2/lidar/points" in full
    assert "/bag/camera/compressed" in lite and "/go2/camera/image_raw/compressed" not in lite
    assert set(lite) < set(full)
    assert p.bag_topics("go2") == (full if p.bag["profile"] == "full" else lite)
    for w in p.worlds:
        assert p.cell("go2", w).init_prompt  # every world resolves to a prompt
    assert {p.cell("go2", w).init_prompt for w in p.worlds} == {"ground: 1"}   # no prior knowledge of the world
