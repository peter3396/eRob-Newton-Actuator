"""Compare a recorded bench run, an independent standalone replay and two Newton USD imports.
Run after the standard and --double case-3 replays. Plot data use unshifted hardware timestamps.
"""
from pathlib import Path
import argparse
import numpy as np

from replay import benchmark, inputs, DT
from scoring import compare, rms


def main(folder, out, language):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    if language == "zh":
        plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "Noto Sans CJK SC", "DejaVu Sans"]
    plt.rcParams.update({"font.size": 11, "axes.unicode_minus": False, "axes.spines.right": False,
                         "axes.spines.top": False, "axes.edgecolor": "#a9b8c4", "text.color": "#18364e",
                         "axes.labelcolor": "#18364e", "xtick.color": "#425c70", "ytick.color": "#425c70"})
    def L(zh,en):
        return zh if language == "zh" else en
    rig, ref, hw, meta, theta0 = inputs(3)
    raw = np.load(folder/"real3.npy")
    duplicate = np.load(folder/"dup3.npy")
    t, hwdata, base, newton = compare(benchmark(), 3, hw, meta, theta0, rig, raw)
    ind = t >= .1
    ts = np.arange(len(raw))*DT
    qref = np.interp(t, ts, np.rad2deg(ref)) + hwdata[0,0]
    electrical = newton[:,2] - base[:,2]
    doubled = np.interp(t,ts,duplicate[:,2]) - base[:,2]
    blue, red, black, dim = "#006e9b", "#bf4824", "#203448", "#8d6aa3"
    fig, axes = plt.subplots(3, 1, figsize=(12.7, 8.8), sharex=True, gridspec_kw={"height_ratios":[1,1,.90]})
    fig.subplots_adjust(left=.081, right=.98, top=.815, bottom=.12, hspace=.47)
    fig.text(.043, .944, L("eRob110I V6 在 Newton 中的带载回放", "Loaded eRob110I V6 replay in Newton"),
             fontsize=20, fontweight="bold")
    fig.text(.044, .902, L("±45° 往复，最高 30°/s，最大加速度 60°/s²。台架负载 25.382 kg，重力矩峰值 99.90 N·m。",
                            "±45° motion at 30°/s and 60°/s². Fixture mass 25.382 kg, peak gravity torque 99.90 N·m."),
             color="#486274", fontsize=11)
    for i,ax in enumerate(axes):
        ax.grid(color="#d9e2eb", lw=.65, alpha=.8)
        ax.set_axisbelow(True)
        ax.set_xlim(.1, t[-1])
        ax.set_xticks(np.arange(1, 16, 1))
        ax.tick_params(length=3)
        ax.axhline(0, color="#96a7b6", lw=.68, zorder=1)
    for i, (col,y,title) in enumerate([(0, L("角度差 (°)", "Angle (°)"),
                    L("输出位置相对重建给定的偏差", "Output position minus reconstructed target")),
                    (2, L("电流 (A)", "Current (A)"), L("q 轴电流", "q-axis current"))]):
        ax = axes[i]
        ax.set_title(title, loc="left", fontsize=13, fontweight="bold", pad=11)
        y0 = qref if col == 0 else np.zeros_like(t)
        for array, color, label, width, style in [
            (hwdata, red, L("实机", "Hardware"), .94, "-"),
            (newton, blue, L("Newton 接入", "Newton OEM"), 1.85, "-"),
            (base, black, L("独立孪生", "Standalone"), .95, (0,(3,4)))]:
            ax.plot(t[ind],(array[:,col]-y0)[ind],label=label,color=color,linewidth=width,linestyle=style)
        ax.set_ylabel(y)
    axes[0].legend(ncol=3, loc="lower right", bbox_to_anchor=(1.,1.005), fontsize=10, frameon=False)
    ax=axes[2]
    ax.set_title(L("电流预测与独立孪生的差值", "Current difference from standalone"), loc="left",
                 fontsize=13, fontweight="bold", pad=11)
    for signal, label, color, width in [
        (doubled,L("保留折算惯量", "Armature retained"), dim, 1.0),
        (electrical,L("移除重复惯量", "Explicit rotor only"), blue, 1.35)]:
        ax.plot(t[ind], signal[ind], lw=width, color=color, label=f"{label}   RMS {rms(signal[ind]):.4f} A")
    ax.set_ylabel(L("电流差 (A)", "Difference (A)"))
    ax.legend(ncol=2,loc="lower right",bbox_to_anchor=(1.,1.005),fontsize=10,frameon=False)
    ax.set_xlabel(L("采集时间 (s)", "Recording time (s)"))
    fig.text(.045,.027,L("实机为 500 Hz EtherCAT 记录。仿真按实测时刻取样，从 0.10 s 起统计 7,634 个样本。按触发记录重建位置给定，沿用 6 ms 延迟。",
                          "500 Hz EtherCAT data. Both predictions sampled at 7,634 hardware timestamps from 0.10 s. Trigger-based target reconstruction uses the original 6 ms delay."),
             fontsize=9.2, color="#4d6777")
    fig.savefig(out,dpi=180,facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--language",choices=("zh","en"),default="en")
    args=parser.parse_args()
    main(args.folder,args.output,args.language)
