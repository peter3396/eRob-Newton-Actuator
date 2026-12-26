"""Build the fixed-base six-axis Newton scene from the published 912 mm arm assembly."""

import json
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics as Phys
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent


# Reference pose in signed CAD encoder counts. Keeping the coordinates near zero
# preserves slow wrist motion in the host solver's single-precision joint arrays.
ORIGIN = (59287, 55368, 100873, -25112, -131071, -170732)


def quat(rotation):
    x, y, z, w = rotation.as_quat().tolist()
    return Gf.Quatf(w, x, y, z)


def scene():
    robot = json.loads((ROOT / "reference/assembly/robot.json").read_text(encoding="utf-8-sig"))
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    arm = UsdGeom.Xform.Define(stage, "/Arm").GetPrim()
    stage.SetDefaultPrim(arm)
    Phys.ArticulationRootAPI.Apply(arm)
    p = np.zeros(3)
    rotation = Rotation.identity()
    for j, (link, joint) in enumerate(zip(robot["links"][1:], robot["joints"], strict=True), 1):
        body = UsdGeom.Xform.Define(stage, f"/Arm/Link{j}")
        offset = np.array(joint["origin_parent_m"])
        p += rotation.apply(offset)
        mount = Rotation.from_rotvec(np.array(joint["axis"]) * (ORIGIN[j - 1] * 2 * np.pi / 524288))
        rotation = rotation * mount
        body.AddTranslateOp().Set(Gf.Vec3d(*p))
        body.AddOrientOp().Set(quat(rotation))
        Phys.RigidBodyAPI.Apply(body.GetPrim())
        mass = Phys.MassAPI.Apply(body.GetPrim())
        mass.CreateMassAttr(float(link["mass_kg"]))
        mass.CreateCenterOfMassAttr(Gf.Vec3f(*link["com_m"]))
        vals, axes = np.linalg.eigh(link["inertia_com_kg_m2"])
        if np.linalg.det(axes) < 0:
            axes[:, 2] *= -1
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*vals.tolist()))
        mass.CreatePrincipalAxesAttr(quat(Rotation.from_matrix(axes)))
        axis = Phys.RevoluteJoint.Define(stage, f"/Arm/J{j}")
        if j > 1:
            axis.CreateBody0Rel().SetTargets([f"/Arm/Link{j - 1}"])
        axis.CreateBody1Rel().SetTargets([f"/Arm/Link{j}"])
        k = int(np.argmax(joint["axis"]))
        np.testing.assert_allclose(joint["axis"], np.eye(3)[k])
        axis.CreateAxisAttr("XYZ"[k])
        axis.CreateLocalPos0Attr(Gf.Vec3f(*offset.tolist()))
        axis.CreateLocalRot0Attr(quat(mount))
        axis.CreateLocalPos1Attr(Gf.Vec3f(0.0))
        axis.GetPrim().CreateAttribute("newton:armature", Sdf.ValueTypeNames.Float).Set(0.0)
        drive = stage.DefinePrim(f"/Arm/Drive{j}", "NewtonActuator")
        drive.AddAppliedSchema("ZeroErrERobSixV4API")
        drive.SetCustomDataByKey("newton:requires", "zeroerr-erob-oem>=0.2.0")
        drive.CreateRelationship("newton:targets").SetTargets([axis.GetPath()])
        drive.CreateAttribute("erob:axisNumber", Sdf.ValueTypeNames.Float).Set(float(j))
        drive.CreateAttribute("erob:originCount", Sdf.ValueTypeNames.Float).Set(float(ORIGIN[j - 1]))
    return stage


if __name__ == "__main__":
    out = ROOT / "assets/arm.usda"
    stage = scene()
    stage.GetRootLayer().Export(out.as_posix())
    print(out)
