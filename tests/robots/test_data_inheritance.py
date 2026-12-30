import inspect
from enum import Enum

from compas.data import Data

import compas_fab.robots as robots
from compas_fab.ghpython import MoveItPlannerOptions

NON_DATA_ROBOT_CLASSES = {
    robots.RigidBodyLibrary,
    robots.RobotCellLibrary,
    robots.ToolLibrary,
}


def test_all_robot_entity_classes_inherit_from_data():
    for name in robots.__all__:
        obj = getattr(robots, name)
        if not inspect.isclass(obj):
            continue
        if issubclass(obj, Enum) or obj in NON_DATA_ROBOT_CLASSES:
            continue
        assert issubclass(obj, Data), "{} must inherit from compas.data.Data".format(name)


def test_moveit_planner_options_inherits_from_data():
    assert issubclass(MoveItPlannerOptions, Data)
