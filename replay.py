"""Run an offline one-DOF eRob110 V6 experiment on the unmodified Newton PR 6139 branch."""
from pathlib import Path
import os
import sys
import json
import time
import math
import argparse
from importlib.metadata import distribution
import numpy as np
from pxr import Usd

# Deliberately initialise OpenUSD before importing Newton, as in a running host.
Usd.SchemaRegistry().FindAppliedAPIPrimDefinition("PhysicsRigidBodyAPI")
import newton
import warp as wp
from prepare_scene import attach, load_model, make_scene

DT = 50e-6
def benchmark():
    root = Path(os.getenv("EROB_TWIN_ROOT", Path(__file__).resolve().parent / "reference")).resolve()
    if not (root / "isaac_sim_extension/validation/real_100nm_bench_500hz.npz").is_file():
        raise FileNotFoundError("Select the eRob Digital Twin repository with EROB_TWIN_ROOT, or use the demo archive")
    sys.path.insert(0, str(root / "isaac_sim_extension/validation"))
    import replay_100nm_validation as bench
    return bench


def hub_inertia():
    catalog = distribution("zeroerr-erob-oem").locate_file("zeroerr_erob_oem/erob110.usda")
    asset = Usd.Stage.Open(Path(catalog).as_posix())
    return float(asset.GetDefaultPrim().GetCustomDataByKey("outputHubInertia"))


def build_model(mass, j_load, j_hub, peak, phase, armature=0., drive_sign=1.):
    # Single-axis equivalent pendulum. Its X-axis inertia and first moment are specified.
    # The two transverse inertias are immaterial to this single revolute DOF.
    r = peak / (mass * 9.81)
    j_cm = j_load + j_hub - mass*r*r
    if j_cm <= 0: raise ValueError("Nonphysical pendulum parameters")
    stage = Usd.Stage.CreateInMemory()
    stage.GetRootLayer().ImportFromString(f"""#usda 1.0
(
    defaultPrim = "Bench"
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "Bench" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{{
    def Xform "Fixture" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {{
        float physics:mass = {mass}
        point3f physics:centerOfMass = (0, {r*math.sin(phase)}, {-r*math.cos(phase)})
        float3 physics:diagonalInertia = ({j_cm}, {j_cm}, {j_cm})
        quatf physics:principalAxes = (1,0,0,0)
    }}
    def PhysicsRevoluteJoint "Axis"
    {{
        rel physics:body1 = </Bench/Fixture>
        uniform token physics:axis = "X"
        float newton:armature = {armature}
    }}
}}
""")
    attach(stage, "/Bench/Axis", "/Bench/Motor", drive_sign, diagnostic_keep_armature=bool(armature))
    model = load_model(stage)
    assert model.joint_dof_count == 1 and model.actuator_count == 1
    act, = model.actuators
    assert type(act.control).__module__ == "zeroerr_erob_oem.servo"
    assert model.joint_target_ke.numpy()[0] == model.joint_target_kd.numpy()[0] == 0
    assert abs(float(model.joint_armature.numpy()[0])-armature) < 1e-6
    assert abs(act.control.j - (j_load+j_hub+armature)) < 3e-6 and act.control.sign == drive_sign
    assert abs(act.control.peak - peak) < 0.0001
    assert abs(act.control.peak*math.sin(act.control.phase)-drive_sign*peak*math.sin(phase)) < 0.0001
    print("loaded", type(act.control), "mass", model.body_mass.numpy(), "com", model.body_com.numpy(),
          "inertia", model.body_inertia.numpy()[:,0,0], "armature", model.joint_armature.numpy(),
          "predictor_J", act.control.j, "bias", act.control.peak, act.control.phase, flush=True)
    return model


def real_model(asset, rig, drive_sign=1., duplicate=False):
    mass, j_load, _, peak, phase = rig
    fixture = (mass, j_load, peak, phase)
    stage = make_scene(asset, fixture, drive_sign, diagnostic_keep_armature=duplicate)
    model = load_model(stage)
    act, = model.actuators
    assert type(act.control).__module__ == "zeroerr_erob_oem.servo"
    assert model.joint_target_ke.numpy()[0] == model.joint_target_kd.numpy()[0] == 0.
    assert abs(float(model.joint_effort_limit.numpy()[0])-217.) < 1e-5
    assert abs(float(model.joint_velocity_limit.numpy()[0])-math.radians(150.)) < 1e-5
    armature = float(model.joint_armature.numpy()[0])
    assert abs(armature - (4.55904 if duplicate else 0.)) < 1e-6
    assert abs(act.control.j - (j_load + 0.000717286 + armature)) < 6e-6
    assert abs(act.control.peak - peak) < 0.0001
    assert abs(act.control.peak*math.sin(act.control.phase)-drive_sign*peak*math.sin(phase)) < 0.0001
    print("loaded", type(act.control), "mass", model.body_mass.numpy(), "armature", armature,
          "predictor_J", act.control.j, "bias", act.control.peak, act.control.phase, flush=True)
    return model


def inputs(case):
    bench = benchmark()
    a = np.load(bench.DEFAULT_NPZ, allow_pickle=False)
    k = f"run{case}_"
    theta0 = bench.estimate_vertical_offset_deg(*(a["run1_"+n].astype(float) for n in ("theta_deg","vel_dps","iq_a")))
    t, pos, vel, iq = (a[k+n].astype(float) for n in ("time_s","theta_deg","vel_dps","iq_a"))
    meta = json.loads(str(a[k+"meta_json"]))
    arg = (float(a["fixture_total_mass_kg"]), float(a["fixture_j_add_kg_m2"]), hub_inertia(),
           float(a["fixture_peak_gravity_nm"]), np.deg2rad(pos[0]-theta0))
    ref_t = np.arange(int(round(t[-1]*20000.)) + 1)/20000.
    ref = np.deg2rad(bench.build_pp_ref_deg(pos[0],meta,ref_t,latency_s=0.006)-pos[0])
    return arg, ref, (t,pos,vel,iq), meta, theta0


def move(model, ref, hold, use_graph=True, kick=False):
    act, = model.actuators
    solve = newton.solvers.SolverFeatherstone(model, angular_damping=0.)
    s = (model.state(),model.state())
    newton.eval_fk(model,model.joint_q,model.joint_qd,s[0])
    control = model.control()
    a = (act.state(),act.state())
    targets = control.joint_target_q.numpy()
    effort = control.joint_f.numpy()
    q = [z.joint_q.numpy() for z in s]
    v = [z.joint_qd.numpy() for z in s]
    data = np.empty((len(ref),4))
    graphs = [None,None]
    start = time.perf_counter()
    for idx in range(len(ref)+hold):
        k = idx - hold
        i = idx & 1
        j = 1-i
        targets[0] = ref[k] if k>=0 else 0.
        effort[0] = 0.
        act.step(s[i],control,a[i],a[j],dt=DT)
        if k >= 0:
            data[k] = (q[i][0],v[i][0],a[j].control_state.iq,effort[0])
        if kick and 2000<=k<2800:
            effort[0] += 8.
        if idx >= 6 and use_graph:
            if graphs[i] is None:
                with wp.ScopedCapture(device="cpu") as cap:
                    solve.step(s[i],s[j],control,None,DT)
                graphs[i] = cap.graph
            wp.capture_launch(graphs[i])
        else:
            solve.step(s[i],s[j],control,None,DT)
        if idx == 10:
            start = time.perf_counter()
        if idx and idx%100000 == 0:
            print("steps",idx,"sec",round(time.perf_counter()-start,1), "q",float(q[j][0]),flush=True)
    print("steps",len(ref)+hold,"seconds excluding initialization",round(time.perf_counter()-start,3),flush=True)
    assert np.all(np.isfinite(data))
    return data


if __name__ == "__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--asset", type=Path, help="Articulated eRob110I V6 SimReady USDC")
    parser.add_argument("--case",type=int,choices=[1,2,3],default=3)
    parser.add_argument("--limit",type=int,default=0)
    parser.add_argument("--smoke", action="store_true", help="Check standalone USD import, state feedback and an 8 Nm pulse without any recordings")
    parser.add_argument("--eager",action="store_true")
    parser.add_argument("--kick",action="store_true")
    parser.add_argument("--double",action="store_true")
    parser.add_argument("--out",type=Path)
    args=parser.parse_args()
    wp.init()
    wp.set_device("cpu")
    print("Newton",newton.__version__,"from",newton.__file__,"Warp",wp.__version__,flush=True)
    if args.smoke:
        assert "zeroerr_erob_oem" not in sys.modules
        rig = (25.382, 4.49234, hub_inertia(), 99.90, 0.)
        model = real_model(args.asset, rig) if args.asset else build_model(*rig)
        x = np.zeros(6000)
        base = move(model,x,0,not args.eager)
        pulse = move(model,x,0,not args.eager,True)
        delta = pulse-base
        step = 8.*DT/model.actuators[0].control.j
        np.testing.assert_array_equal(delta[:2001],0.)
        np.testing.assert_allclose(delta[2001,1],step,atol=1e-7)
        assert np.max(abs(delta[2002:,2]))>0.01
        print("Newton-only 8 Nm pulse: first delta-v [rad/s], peak delta-Iq [A]",delta[2001,1],np.max(abs(delta[:,2])))
        raise SystemExit(0)
    rig, ref, truth, meta, theta0 = inputs(args.case)
    print("case",args.case,"rig",rig,"start",truth[1][0],flush=True)
    assert "zeroerr_erob_oem" not in sys.modules
    model = (real_model(args.asset, rig, duplicate=args.double) if args.asset
             else build_model(*rig, armature=3.6178277025 if args.double else 0.))
    if args.limit:ref=ref[:args.limit]
    hold=6000 if abs(np.sin(rig[-1]))>0.1 else 0
    result=move(model,ref,hold,not args.eager,args.kick)
    if args.out: np.save(args.out,result)
    if not args.kick and len(result) > 1:
        c = model.actuators[0].control
        balance = c.j*np.diff(result[:,1])/DT + c.peak*np.sin(result[:-1,0]+c.phase) - result[:-1,3]
        print("Peak |effort| and RMS numerical torque balance [N m]", abs(result[:,3]).max(),
              np.sqrt(np.mean(balance**2)), flush=True)
    if not args.limit and not args.kick:
        from scoring import compare
        compare(benchmark(),args.case,truth,meta,theta0,rig,result)
    print("last sample q, qd, Iq, port",result[-1],flush=True)
