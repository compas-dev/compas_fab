from collections.abc import Iterable

import pytest
from compas.data import Data
from compas.data import json_dumps
from compas.data import json_loads

from compas_fab.ghpython import MoveItPlannerOptions


def test_moveit_planner_options_defaults_and_non_iterable():
    opts = MoveItPlannerOptions()
    assert isinstance(opts, Data)
    assert not isinstance(opts, Iterable)
    with pytest.raises(TypeError):
        iter(opts)
    assert opts.to_load_kwargs() == {}
    assert repr(opts) == "MoveItPlannerOptions(urdf_param_name=None, srdf_param_name=None, http_file_server_base_url=None)"


def test_moveit_planner_options_serialization_roundtrip():
    opts = MoveItPlannerOptions(
        urdf_param_name="/custom_robot_description",
        srdf_param_name="/custom_robot_description_semantic",
        http_file_server_base_url="http://localhost:8000",
        name="ros2_options",
    )
    assert opts.to_load_kwargs() == {
        "urdf_param_name": "/custom_robot_description",
        "srdf_param_name": "/custom_robot_description_semantic",
        "http_file_server_base_url": "http://localhost:8000",
    }

    from_data = MoveItPlannerOptions.__from_data__(opts.__data__)
    assert from_data.urdf_param_name == opts.urdf_param_name
    assert from_data.srdf_param_name == opts.srdf_param_name
    assert from_data.http_file_server_base_url == opts.http_file_server_base_url

    restored = json_loads(json_dumps(opts))
    assert isinstance(restored, MoveItPlannerOptions)
    assert restored.guid == opts.guid
    assert restored.name == "ros2_options"
    assert restored.to_load_kwargs() == opts.to_load_kwargs()

    default_rt = json_loads(json_dumps(MoveItPlannerOptions()))
    assert isinstance(default_rt, MoveItPlannerOptions)
    assert default_rt.to_load_kwargs() == {}

    copied = opts.copy()
    assert isinstance(copied, MoveItPlannerOptions)
    assert copied.guid != opts.guid
    assert copied.name == "ros2_options"
    copied.urdf_param_name = "/other"
    assert opts.urdf_param_name == "/custom_robot_description"
