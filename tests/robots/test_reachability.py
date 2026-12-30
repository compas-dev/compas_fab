import math
import os

from compas.data import Data
from compas.data import json_dumps
from compas.data import json_loads
from compas.geometry import Frame
from compas.geometry import Point
from compas.geometry import Vector
from compas.geometry import allclose

from compas_fab.backends import AnalyticalPyBulletClient
from compas_fab.backends import AnalyticalPyBulletPlanner
from compas_fab.backends import UR5Kinematics
from compas_fab.robots import ReachabilityMap
from compas_fab.robots import RobotCellLibrary
from compas_fab.robots import TargetMode
from compas_fab.robots.reachability_map import DeviationVectorsGenerator
from compas_fab.robots.reachability_map import OrthonormalVectorsFromAxisGenerator

filename = os.path.join(os.path.dirname(__file__), "fixtures", "map.json")


def test_vector_generators():
    generator = OrthonormalVectorsFromAxisGenerator((0, 0, 1), math.radians(120))
    result = [xaxis for xaxis in generator]
    assert allclose(result[0], Vector(0.000, -1.000, 0.000), tol=1e-3)
    assert allclose(result[1], Vector(0.866, 0.500, 0.000), tol=1e-3)
    assert allclose(result[2], Vector(-0.866, 0.500, 0.000), tol=1e-3)

    generator = DeviationVectorsGenerator((0, 0, -1), math.radians(120), 1)
    result = [zaxis for zaxis in generator]
    assert allclose(result[0], Vector(0.000, 0.000, -1.000), tol=1e-3)
    assert allclose(result[1], Vector(-0.866, 0.000, 0.500), tol=1e-3)
    assert allclose(result[2], Vector(0.433, 0.750, 0.500), tol=1e-3)
    assert allclose(result[3], Vector(0.433, -0.750, 0.500), tol=1e-3)


def test_vector_generators_data_serialization():
    ortho_default = OrthonormalVectorsFromAxisGenerator((0, 0, 1), math.radians(120), name="ortho_default")
    assert isinstance(ortho_default, Data)

    ortho_from_data = OrthonormalVectorsFromAxisGenerator.__from_data__(ortho_default.__data__)
    assert allclose(ortho_from_data.axis, ortho_default.axis)
    assert ortho_from_data.angle_step == ortho_default.angle_step
    assert ortho_from_data.start_vector is None

    ortho_rt = json_loads(json_dumps(ortho_default))
    assert isinstance(ortho_rt, OrthonormalVectorsFromAxisGenerator)
    assert ortho_rt.guid == ortho_default.guid
    assert ortho_rt.name == "ortho_default"
    for v1, v2 in zip(ortho_default, ortho_rt):
        assert allclose(v1, v2)

    ortho_with_start = OrthonormalVectorsFromAxisGenerator(Vector(0, 0, 1), math.radians(90), start_vector=Vector(1, 0, 0), name="ortho_start")
    ortho_start_rt = json_loads(json_dumps(ortho_with_start))
    assert isinstance(ortho_start_rt, OrthonormalVectorsFromAxisGenerator)
    assert ortho_start_rt.guid == ortho_with_start.guid
    assert allclose(ortho_start_rt.start_vector, Vector(1, 0, 0))
    for v1, v2 in zip(ortho_with_start, ortho_start_rt):
        assert allclose(v1, v2)

    ortho_copy = ortho_with_start.copy()
    assert ortho_copy.guid != ortho_with_start.guid
    assert ortho_copy.name == "ortho_start"

    dev = DeviationVectorsGenerator((0, 0, -1), math.radians(120), 1, name="dev_gen")
    assert isinstance(dev, Data)

    dev_from_data = DeviationVectorsGenerator.__from_data__(dev.__data__)
    assert allclose(dev_from_data.axis, dev.axis)
    assert dev_from_data.max_alpha == dev.max_alpha
    assert dev_from_data.step == dev.step

    dev_rt = json_loads(json_dumps(dev))
    assert isinstance(dev_rt, DeviationVectorsGenerator)
    assert dev_rt.guid == dev.guid
    assert dev_rt.name == "dev_gen"
    for v1, v2 in zip(dev, dev_rt):
        assert allclose(v1, v2)

    dev_copy = dev.copy()
    assert dev_copy.guid != dev.guid
    assert dev_copy.name == "dev_gen"


def test_reachability_scores():
    map = ReachabilityMap.from_json(filename)

    assert allclose(map.score, [0, 38, 102, 145, 132, 137])
    assert allclose(map.best_score, (145, 3))


if __name__ == "__main__":

    def frame_generator(pt):
        zaxis = Vector(0, 0, 1)
        for axis in DeviationVectorsGenerator(zaxis, math.radians(40), 1):
            for xaxis in OrthonormalVectorsFromAxisGenerator(axis, math.radians(60)):
                yaxis = axis.cross(xaxis)
                yield Frame(pt, xaxis, yaxis)

    def generator():
        for i in range(6):
            pt = Point(0, 0, 0) + Vector(0, i * 0.1, 0)
            yield frame_generator(pt)

    with AnalyticalPyBulletClient(connection_type="direct") as client:
        # load robot and define settings
        robot_cell, robot_cell_state = RobotCellLibrary.ur5()
        planner = AnalyticalPyBulletPlanner(client, UR5Kinematics())
        planner.set_robot_cell(robot_cell, robot_cell_state)

        options = {"solver": "ur5", "check_collision": True, "keep_order": True}
        # calculate reachability map
        map = ReachabilityMap()
        map.calculate(generator(), planner, robot_cell_state, TargetMode.ROBOT, options)
        # save to json
        map.to_json(filename)
