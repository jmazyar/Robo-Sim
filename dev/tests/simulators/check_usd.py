"""Opens exported Isaac Sim files with USD's own library and checks them.

Isaac Sim itself needs an NVIDIA RTX card, so it can't run here.
"""

import json
import os
import py_compile
import sys
import tempfile

from pxr import Usd, UsdGeom, UsdPhysics

SETUP = {
    "name", "robot", "scene", "kind", "drive", "start", "fixed_base", "base_link",
    "home", "topics", "lidar", "limits", "arm_joints", "gripper_joints",
}


def check_scene(file):
    stage = Usd.Stage.Open(file)
    assert stage, f"{file}: cannot be opened"
    errors = stage.GetCompositionErrors()
    assert not errors, f"{file}: {errors}"
    assert UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.z, f"{file}: up is not z"
    assert UsdGeom.GetStageMetersPerUnit(stage) == 1.0, f"{file}: not in metres"
    world = stage.GetDefaultPrim()
    assert world and world.GetName() == "World", f"{file}: World is not the default prim"
    prims = list(stage.Traverse())
    assert any(p.IsA(UsdPhysics.Scene) for p in prims), f"{file}: no PhysicsScene"
    solid = loose = 0
    for thing in world.GetChildren():
        if thing.IsA(UsdPhysics.Scene) or not thing.IsA(UsdGeom.Xformable):
            continue
        if thing.GetTypeName().endswith("Light"):
            continue
        inside = list(Usd.PrimRange(thing))
        assert any(p.HasAPI(UsdPhysics.CollisionAPI) for p in inside), (
            f"{file}: {thing.GetPath()} has no CollisionAPI"
        )
        solid += 1
        if thing.GetAttribute("physics:mass").HasAuthoredValue():
            loose += 1
            assert thing.HasAPI(UsdPhysics.RigidBodyAPI), f"{thing.GetPath()}: no RigidBodyAPI"
            assert thing.HasAPI(UsdPhysics.MassAPI), f"{thing.GetPath()}: no MassAPI"
            mass = UsdPhysics.MassAPI(thing).GetMassAttr().Get()
            assert mass > 0, f"{thing.GetPath()}: mass {mass}"
        else:
            assert not thing.HasAPI(UsdPhysics.RigidBodyAPI), f"{thing.GetPath()}: moves without a mass"
        nested = [p for p in inside[1:] if p.HasAPI(UsdPhysics.RigidBodyAPI)]
        assert not nested, f"{file}: rigid bodies inside rigid bodies: {nested}"
    assert solid, f"{file}: World has no objects with CollisionAPI"
    for prim in prims:
        if not prim.IsA(UsdGeom.Mesh):
            continue
        mesh = UsdGeom.Mesh(prim)
        points = len(mesh.GetPointsAttr().Get())
        counts = mesh.GetFaceVertexCountsAttr().Get()
        indices = mesh.GetFaceVertexIndicesAttr().Get()
        assert sum(counts) == len(indices), f"{prim.GetPath()}: faces don't match"
        assert all(0 <= i < points for i in indices), f"{prim.GetPath()}: a missing point"
    return f"{len(prims)} prims, {solid} solid objects, {loose} loose"


def check_folder(folder):
    with open(os.path.join(folder, "setup.json")) as f:
        setup = json.load(f)
    assert set(setup) == SETUP, f"{folder}: setup.json has {sorted(set(setup) ^ SETUP)}"
    for key in ("robot", "scene"):
        assert os.path.isfile(os.path.join(folder, setup[key])), f"{folder}: no {setup[key]}"
    assert len(setup["start"]) == 4
    assert setup["fixed_base"] == (setup["kind"] == "arm")
    # The folder is read-only here.
    with tempfile.TemporaryDirectory() as tmp:
        py_compile.compile(
            os.path.join(folder, "isaac_sim.py"), cfile=os.path.join(tmp, "x.pyc"), doraise=True
        )


for file in sys.argv[1:]:
    text = check_scene(file)
    check_folder(os.path.dirname(file))
    print(f"ok      {file}: {text}")
