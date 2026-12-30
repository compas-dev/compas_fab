import pytest
from compas.data import Data
from compas.data import json_dumps
from compas.data import json_loads
from compas.geometry import Point

from compas_fab.robots import Inertia


def test_inertia_basic_and_repr():
    tensor = [[1.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 3.0]]
    inertia = Inertia(tensor, 5.0, Point(0.1, 3.1, 4.4))
    assert isinstance(inertia, Data)
    assert inertia.principal_moments == [1.0, 2.0, 3.0]
    assert repr(inertia) == "Inertia([[1.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 3.0]], 5.0, Point(x=0.1, y=3.1, z=4.4))"

    with pytest.raises(NotImplementedError):
        Inertia.calculate_inertia_tensor(Inertia, None)


def test_inertia_serialization_roundtrip():
    tensor = [[1.5, 0.1, -0.2], [0.1, 2.5, 0.3], [-0.2, 0.3, 3.5]]
    inertia = Inertia(tensor, 12.5, [0.1, 0.2, 0.3], name="link_inertia")

    from_data = Inertia.__from_data__(inertia.__data__)
    assert from_data.inertia_tensor == tensor
    assert from_data.mass == 12.5
    assert from_data.center_of_mass == Point(0.1, 0.2, 0.3)

    restored = json_loads(json_dumps(inertia))
    assert isinstance(restored, Inertia)
    assert restored.guid == inertia.guid
    assert restored.name == "link_inertia"
    assert restored.inertia_tensor == tensor
    assert restored.mass == 12.5
    assert restored.center_of_mass == Point(0.1, 0.2, 0.3)
    assert restored.principal_moments == [1.5, 2.5, 3.5]


def test_inertia_copy_independence():
    tensor = [[1.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 3.0]]
    inertia = Inertia(tensor, 2.0, Point(1.0, 2.0, 3.0), name="body")
    copied = inertia.copy()
    assert isinstance(copied, Inertia)
    assert copied.guid != inertia.guid
    assert copied.name == "body"

    copied.inertia_tensor[0][0] = 99.0
    copied.center_of_mass.x = 42.0
    assert inertia.inertia_tensor[0][0] == 1.0
    assert inertia.center_of_mass.x == 1.0
