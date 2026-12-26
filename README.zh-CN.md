# 在 Newton 中调用 eRob 执行器数字孪生

[English](README.md) · [六轴耦合原理与测试](ARM.md) · [单关节带载试验](BENCH.md)

这个项目把单关节 eRob110I V6 和一台 5 kg 规格、臂展 912 mm 的六轴机械臂接入 Newton。Newton 从 USD 识别执行器，接收模型返回的力矩，推进关节运动，再把位置和速度反馈给执行器。示例可以在 CPU 上离线运行，无需连接实机或安装 Isaac Sim。

这里验证的是 [Newton #6139](https://github.com/newton-physics/newton/pull/6139) 提出的执行器接口。仓库附带从 [f01a974](https://github.com/jvonmuralt/newton/tree/f01a974f1d2b51250c6bf0dbae9ceb9456c75ee1) 构建的 Newton 开发版和 eRob 插件。请用独立环境安装，其他 Newton 版本的兼容性取决于其执行器接口。

## 先试六轴耦合

[下载 ZIP](https://github.com/peter3396/eRob-Newton-Actuator/archive/refs/heads/main.zip) 并解压，在包含 `requirements.txt` 的目录打开 PowerShell。已验证的环境为 Windows x64 和 Python 3.14.3。首次安装需要联网下载其余依赖，第一次运行会编译计算内核，可能需要几分钟。

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe check_arm.py
```

最后一行以 **PASS** 开头表示通过。脚本先让机械臂静止保持，再从同一状态分别发起两次测试。两次都保持 J3 的位置目标不变。

- **只给 J2 施加外力矩。** 在 Newton 中给 J2 施加 2 N·m，持续 10 ms。J3 第一拍的速度变化为 −6.105586 × 10⁻⁵ rad/s，独立用机械臂惯量矩阵计算为 −6.105580 × 10⁻⁵ rad/s。
- **只改变 J2 的位置指令。** J2 在 150 ms 内转动 1° 并返回。相对静止对照，J3 的最大位置变化折合 60.82 count，电流最大变化 2.525 A。

脚本还会在三种姿态下核对连杆坐标、惯量矩阵和动力学偏置力矩，并检查断点恢复和整臂复位。以上测试仅使用模型和临时生成的指令。

**六轴联动换向测试**可用 `.\.venv\Scripts\python.exe check_wrist.py` 单独运行。两条绘图轨迹中 J6 的给定跨度均小于 0.005°。这组 2.4 s 的仿真把 J6 给定跨度增至 24°，其余五轴也同步运动。插件与原独立孪生的末端三维位置差为 0.000835 mm RMS。这组使用程序生成的目标，没有对应实机录波。

## 复现两条完整轨迹

```powershell
.\.venv\Scripts\python.exe run_arm.py --case 1 --verify
.\.venv\Scripts\python.exe run_arm.py --case 2 --verify
```

只想先跑前两秒，可用 `.\.venv\Scripts\python.exe run_arm.py --case 1 --seconds 2 --verify`。短段只核对两套仿真。完整运行结束后，程序再读实机录波，按各轴各自的时间戳计算误差。

**插件接入带来了多大差异？** 两种仿真使用同一套装机参数和指令，伺服频率 20 kHz，机械积分频率 40 kHz。下表列出全部 800 Hz 指令组上，插件与原独立数字孪生的差异。两条轨迹的负载编码器最大绝对差均为 1 count。

| 轨迹 | 指令时长 | 指令组数 | 负载位置 RMS（count） | 电流 RMS（A） | 末端三维位置 RMS（mm） |
|---|---:|---:|---:|---:|---:|
| 机甲 | 29.985 s | 23,989 | 0.2174 | 0.01330 | 0.001378 |
| 海浪 | 28.000 s | 22,401 | 0.2519 | 0.01460 | 0.002085 |

**插件仿真与实机相差多少？** 下表使用 2026 年 12 月 8 日的六轴实机录波，按全部单轴样本合并计算，包含段间转移。位置为负载编码器反馈，每圈 524,288 count。速度为滤波后的电机速度折算到输出端，电流为 q 轴电流。上表的末端三维位置差来自两套仿真，实机记录提供的是各关节反馈。

| 轨迹 | 单轴样本合计 | 负载位置 RMS（count） | 速度 RMS（°/s） | 电流 RMS（A） |
|---|---:|---:|---:|---:|
| 机甲 | 11,245 | 7.459 | 0.192 | 0.551 |
| 海浪 | 11,200 | 9.623 | 0.205 | 0.642 |

![两条目标轨迹及 J2 跟踪偏差、电流的仿真与实机对比](arm_replay.png)

## 试单关节，或换成自己的指令

运行 `.\.venv\Scripts\python.exe run_scene.py assets/loaded.usda`，可观察 eRob110I V6 带载转动 2° 再返回。另附最大重力矩 99.9 N·m 下三档速度的[实机对比和复现方法](BENCH.md)。

六轴示例使用前三轴 eRob110T V4、后三轴 eRob70T V4，实际速比分别为 121 和 101。[run_arm.py](run_arm.py) 从 `command.npz` 读取 `counts_local`，每一行是同一时刻 J1 至 J6 的六个模组局部整数位置给定。更换指令时请沿用该装配的零位、方向和 800 Hz 周期。原录波仅对应仓库自带的指令。详见[坐标与信号定义](ARM.md#frames-and-returned-data)。

当前验证范围为这台固定基座机械臂的自由运动和指定关节扰动。USD 包含惯性和关节信息，省略外观网格。更换机械臂、工具或负载时，需要同步更新装配参数和场景。模型、装配和实机数据来源为 [ZeroErr Control — eRob Digital Twin](https://github.com/ZeroErrControl/eRob_Digital_Twin/tree/f67b32d)。
