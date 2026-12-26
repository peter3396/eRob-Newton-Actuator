"""Evaluate an unmodified eRob reference and a Newton actuator replay on the same hardware sample clock."""
import numpy as np


def rms(v):
    return float(np.sqrt(np.mean(np.square(v))))


def compare(bench, case, hardware, meta, theta0, rig, result):
    t, pos, vel, iq = hardware
    worker = bench.load_plugin_worker()
    raw = bench.replay_run(worker, "erob110_120_v6", t, pos, meta, theta0, rig[3], rig[1])
    ts = np.arange(len(result)) / 20000.
    if abs(ts[-1]-t[-1]) > 0.000051:
        raise ValueError("Supply the complete trajectory")
    def collect(series):
        return np.interp(t, ts, series)
    origin = np.column_stack([raw["theta_deg"], raw["vel_dps"], raw["iq_a"]])
    estimate = np.column_stack([collect(np.rad2deg(result[:,0]))+pos[0],
                                collect(np.rad2deg(result[:,1])), collect(result[:,2])])
    measured = np.column_stack([pos,vel,iq])
    use = t>=0.10
    motion=use & (abs(vel)>2.)
    def metrics(error):
        return (rms(error[use,0]),rms(error[use,1]),rms(error[use,2]),float(np.mean(abs(error[motion,2]))),
                float(abs(error[use,0]).max()))
    print(f"Run {case}, t >= 0.10 s, N={use.sum()}, moving={motion.sum()} (|v|>2 deg/s)")
    print("RMS position [deg] / RMS speed [deg/s] / RMS Iq [A] / moving Iq MAE [A] / max position [deg]")
    for name, x in [("standalone minus HW", origin-measured),
                    ("OEM minus HW", estimate-measured),("OEM minus standalone",estimate-origin)]:
        print(name, " ".join(f"{v:.7f}" for v in metrics(x)),flush=True)
    return (t,measured,origin,estimate)
