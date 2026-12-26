"""Author a one-axis USD bench for Newton PR #6139 using a public SimReady eRob110I V6.
Run before simulation and whenever the payload, mount or gravity changes.
"""
from importlib.metadata import distribution
from pathlib import Path
import argparse
import math
import os
import shutil

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics as U
import newton
import warp as wp

AXIS = "/Rig/Module/joints/revolute_joint"
G = 9.81


def catalog_path():
    return Path(distribution("zeroerr-erob-oem").locate_file("zeroerr_erob_oem/erob110.usda")).resolve()


def load_model(scene):
    b = newton.ModelBuilder(gravity=(0., 0., -G))
    b.add_usd(scene, enable_self_collisions=False, load_visual_shapes=False, skip_mesh_approximation=True)
    return b.finalize(device="cpu")


def axis_terms(model):
    """Evaluate constant projected inertia and g(q) = C cos(q) + S sin(q) in native joint coordinates."""
    if (model.joint_dof_count != 1 or model.joint_coord_count != 1 or model.articulation_count != 1
            or int(newton.JointType.REVOLUTE) not in model.joint_type.numpy()):
        raise ValueError("A fixed-base, one-revolute-DOF scene is required")
    if model.joint_target_ke.numpy()[0] or model.joint_target_kd.numpy()[0] or model.joint_friction.numpy()[0]:
        raise ValueError("The digital twin supplies the drive and friction")
    s = model.state()
    m = wp.zeros((1, 1, 1), dtype=float, device=model.device)
    g = wp.zeros(1, dtype=float, device=model.device)

    def probe(angle):
        s.joint_q.numpy()[0] = angle
        newton.eval_fk(model, s.joint_q, s.joint_qd, s)
        newton.eval_inverse_dynamics_passive(model, s, mass_matrix=m, gravity_force=g)
        return float(m.numpy()[0, 0, 0]), float(g.numpy()[0])

    j, c = probe(0.)
    j90, sine = probe(math.pi / 2)
    if j <= 0. or not math.isclose(j, j90, rel_tol=2e-6, abs_tol=1e-9):
        raise ValueError("Expected constant, positive projected inertia")
    return j, c, sine


def attach(stage, axis, path, drive_sign=1., max_effort=217., *, diagnostic_keep_armature=False):
    """Author a reusable layer. The draft's control.finalize() has no access to the scene."""
    model = load_model(stage)
    if not diagnostic_keep_armature and model.joint_armature.numpy()[0] != 0.:
        raise ValueError("The rotor is explicit in the twin. Clear joint armature in the actuator layer")
    j, c, sine = axis_terms(model)
    prim = stage.DefinePrim(path)
    prim.GetReferences().AddReference(catalog_path().as_posix(), "/ERob110V6")
    prim.CreateRelationship("newton:targets").SetTargets([Sdf.Path(axis)])
    for name, x in (("erob:driveSign", drive_sign), ("erob:axisInertia", j), ("erob:gravityCos", c),
                    ("erob:gravitySin", sine), ("newton:maxEffort", max_effort)):
        prim.CreateAttribute(name, Sdf.ValueTypeNames.Float).Set(float(x))
    return stage


def make_scene(asset, fixture=None, drive_sign=1., *, diagnostic_keep_armature=False):
    """Reference the released, articulated USD without editing its layers. The positive joint axis is world X."""
    asset = Path(asset).resolve(strict=True)
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    rig = UsdGeom.Xform.Define(stage, "/Rig")
    stage.SetDefaultPrim(rig.GetPrim())
    rig.AddRotateYOp().Set(-90.)
    module = stage.DefinePrim("/Rig/Module")
    module.GetReferences().AddReference(asset.as_posix())
    brake = module.GetVariantSet("brake")
    if "released" not in brake.GetVariantNames():
        raise ValueError("Use erob110i_v6_brake_joint.usdc, the articulated SimReady asset")
    brake.SetVariantSelection("released")
    joint = stage.GetPrimAtPath(AXIS)
    drive = U.DriveAPI.Get(joint, "angular")
    limit = float(drive.GetMaxForceAttr().Get())
    # Keep the joint's published effort limit and velocity limit. Disable both PD terms.
    drive.GetStiffnessAttr().Set(0.)
    drive.GetDampingAttr().Set(0.)
    if not diagnostic_keep_armature:
        for attr in ("newton:armature", "physxJoint:armature"):
            joint.GetAttribute(attr).Set(0.)
    fix = U.FixedJoint.Define(stage, "/Rig/Fix")
    fix.CreateBody1Rel().SetTargets(["/Rig/Module/housing"])
    fix.CreateLocalRot0Attr().Set(Gf.Quatf(math.sqrt(.5), 0., -math.sqrt(.5), 0.))
    if fixture is not None:
        mass, inertia, peak, phase = map(float, fixture)
        radius = peak / (mass * G)
        j_cm = inertia - mass * radius**2
        if j_cm <= 0. or mass <= 0.:
            raise ValueError("Check fixture inertia, mass and gravity moment")
        payload = UsdGeom.Xform.Define(stage, "/Rig/Pendulum").GetPrim()
        U.RigidBodyAPI.Apply(payload)
        p = U.MassAPI.Apply(payload)
        p.CreateMassAttr(mass)
        p.CreateCenterOfMassAttr(Gf.Vec3f(-radius*math.cos(phase), radius*math.sin(phase), 0.))
        # Only the inertia about the revolute axis is observable on this bench.
        p.CreateDiagonalInertiaAttr(Gf.Vec3f(j_cm))
        p.CreatePrincipalAxesAttr(Gf.Quatf(1.))
        weld = U.FixedJoint.Define(stage, "/Rig/Clamp")
        weld.CreateBody0Rel().SetTargets(["/Rig/Module/output"])
        weld.CreateBody1Rel().SetTargets(["/Rig/Pendulum"])
    return attach(stage, AXIS, "/Rig/Actuator", drive_sign, limit,
                  diagnostic_keep_armature=diagnostic_keep_armature)


def export_scene(stage, asset, output):
    """Keep only relative references in the overlay. The USDC and original defaults stay intact."""
    out = Path(output).resolve()
    out.parent.mkdir(exist_ok=True, parents=True)
    local_catalog = out.parent / "erob110.usda"
    if local_catalog != catalog_path():
        shutil.copyfile(catalog_path(), local_catalog)
    layer = Sdf.Layer.CreateAnonymous("bench.usda")
    layer.TransferContent(stage.GetRootLayer())
    for src, dst in ((catalog_path(), local_catalog), (Path(asset).resolve(), Path(asset).resolve())):
        path = Path(os.path.relpath(dst, out.parent)).as_posix()
        if not path.startswith("."):
            path = "./" + path
        layer.UpdateCompositionAssetDependency(src.as_posix(), path)
    if not layer.Export(out.as_posix()):
        raise OSError(out)
    return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("asset", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--loaded", action="store_true", help="Add the 25.382 kg bench fixture")
    parser.add_argument("--phase-deg", type=float, default=0., help="Initial fixture angle from gravity-down")
    parser.add_argument("--sign", type=float, choices=[1., -1.], default=1.)
    args = parser.parse_args()
    wp.init()
    wp.set_device("cpu")
    body = (25.382, 4.49234, 99.90, math.radians(args.phase_deg)) if args.loaded else None
    scene = make_scene(args.asset, body, args.sign)
    out = export_scene(scene, args.asset, args.output)
    m = load_model(out.as_posix())
    ctrl = m.actuators[0].control
    print(out.name, "J [kg m^2]", ctrl.j, "gravity [N m]", ctrl.peak, "armature", m.joint_armature.numpy())
