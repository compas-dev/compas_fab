import math

import pytest
from compas.data import Data
from compas.data import json_dumps
from compas.data import json_loads
from compas.geometry import Frame
from compas.geometry import Point
from compas.geometry import Vector
from compas.geometry import allclose

from compas_fab.robots import FrameInterpolator
from compas_fab.robots import PointAxisInterpolator


def test_frame_interpolator_data_serialization():
    start = Frame(Point(0.0, 0.0, 0.0), Vector(1.0, 0.0, 0.0), Vector(0.0, 1.0, 0.0))
    end = Frame(Point(1.0, 0.0, 0.0), Vector(0.0, 1.0, 0.0), Vector(-1.0, 0.0, 0.0))
    interp = FrameInterpolator(
        start,
        end,
        max_step_distance=0.2,
        max_step_angle=0.5,
        min_step_distance=0.01,
        min_step_angle=0.02,
        name="linear_move",
    )
    assert isinstance(interp, Data)

    from_data = FrameInterpolator.__from_data__(interp.__data__)
    assert from_data.total_distance == pytest.approx(interp.total_distance)
    assert from_data.total_angle == pytest.approx(interp.total_angle)
    assert from_data.regular_interpolation_steps == interp.regular_interpolation_steps
    assert from_data.min_step_distance == 0.01
    assert from_data.min_step_angle == 0.02

    restored = json_loads(json_dumps(interp))
    assert isinstance(restored, FrameInterpolator)
    assert restored.guid == interp.guid
    assert restored.name == "linear_move"
    assert restored.total_distance == pytest.approx(1.0)
    assert restored.total_angle == pytest.approx(math.pi / 2.0)
    assert restored.regular_interpolation_steps == interp.regular_interpolation_steps

    for t in (0.0, 0.5, 1.0):
        f1 = interp.get_interpolated_frame(t)
        f2 = restored.get_interpolated_frame(t)
        assert allclose(f1.point, f2.point)
        assert allclose(f1.xaxis, f2.xaxis)
        assert allclose(f1.yaxis, f2.yaxis)

    assert restored.check_if_subdivision_possible(0.0, 0.5)[2] is True
    assert restored.check_if_subdivision_possible(0.0, 0.001)[2] is False

    copied = interp.copy()
    assert isinstance(copied, FrameInterpolator)
    assert copied.guid != interp.guid
    assert copied.name == "linear_move"
    copied.start_frame.point.x = 10.0
    assert interp.start_frame.point.x == 0.0


def test_point_axis_interpolator_data_serialization():
    interp = PointAxisInterpolator(
        (Point(0.0, 0.0, 0.0), Vector(0.0, 0.0, 1.0)),
        (Point(1.0, 2.0, 3.0), Vector(0.0, 1.0, 0.0)),
        max_step_distance=0.5,
        max_step_angle=0.25,
        name="axis_move",
    )
    assert isinstance(interp, Data)

    from_data = PointAxisInterpolator.__from_data__(interp.__data__)
    assert from_data.total_distance == pytest.approx(interp.total_distance)
    assert from_data.total_angle == pytest.approx(interp.total_angle)
    assert from_data.regular_interpolation_steps == interp.regular_interpolation_steps

    restored = json_loads(json_dumps(interp))
    assert isinstance(restored, PointAxisInterpolator)
    assert restored.guid == interp.guid
    assert restored.name == "axis_move"
    assert restored.total_distance == pytest.approx(interp.total_distance)
    assert restored.total_angle == pytest.approx(math.pi / 2.0)
    assert restored.regular_interpolation_steps == interp.regular_interpolation_steps

    for t in (0.0, 0.5, 1.0):
        pt1, ax1 = interp.get_interpolated_point_axis(t)
        pt2, ax2 = restored.get_interpolated_point_axis(t)
        assert allclose(pt1, pt2)
        assert allclose(ax1, ax2)

    parallel = PointAxisInterpolator(
        (Point(0.0, 0.0, 0.0), Vector(0.0, 0.0, 1.0)),
        (Point(0.0, 0.0, 1.0), Vector(0.0, 0.0, 1.0)),
    )
    parallel_rt = json_loads(json_dumps(parallel))
    pt, ax = parallel_rt.get_interpolated_point_axis(0.5)
    assert allclose(pt, [0.0, 0.0, 0.5])
    assert allclose(ax, Vector(0.0, 0.0, 1.0))

    copied = interp.copy()
    assert isinstance(copied, PointAxisInterpolator)
    assert copied.guid != interp.guid
    assert copied.name == "axis_move"
    copied.start_point.x = 99.0
    assert interp.start_point.x == 0.0
