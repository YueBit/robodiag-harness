# RoboDiag

**从话题检查到整机诊断。**

RoboDiag 是一款 ROS 2 终端诊断工具。它可以检查传感器数据、比对多个信号、追踪反复出现的故障，并把诊断结论和测量依据一起导出。**基础诊断不需要 AI 或 API Key。**

[English](README.md) · [官网](https://robodiag.cn) · [完整参考手册（英文）](docs/reference.md) · [PyPI](https://pypi.org/project/robodiag-harness/)

比如，`ros2 topic list` 里能看到 IMU 话题，是否就说明 IMU 工作正常？下面是按 Q1 实机配置检查时可能看到的结果（示意，已简化）：

| 检查 | 结果 | 依据 |
|---|---|---|
| 电池 | `PASS` | 已收到有效的电池数据 |
| 关节状态 | `NOT_SUPPORTED` | 当前配置不要求全身关节反馈 |
| IMU | `FAIL` | 配置要求有 IMU，但 2 秒内未收到消息 |

关节和 IMU 都没有数据，只有后者需要排查。先确认 IMU 是否有发布者、当前工作模式是否提供数据，再判断硬件是否有问题。

## 快速开始

推荐 ROS 2 Humble 和 Python 3.10。启动机器人节点后，在同一个终端加载 ROS 环境和厂商消息包所在的工作空间，确认 `ros2 topic list -t` 能看到机器人话题。

```bash
source /opt/ros/humble/setup.bash
python3 -m pip install robodiag-harness
robodiag
```

进入 RoboDiag 后依次输入：

```text
/graph
/healthcheck
/report html
```

第一条查看 ROS 节点和话题，第二条执行全面检查，第三条导出本次会话中各项检查的最新结果。报告默认保存在 `~/.robodiag/reports/`，终端会显示具体路径。

看不到机器人话题时，先检查两端的 `ROS_DOMAIN_ID` 和 DDS 网络发现。没有真机也可以[分析录包](#离线分析)。

> **版本说明：** 下文的同步采样和接收频率统计是 [v0.4.0](https://github.com/YueBit/robodiag-harness/tree/v0.4.0) 之后的源码改动。若要使用这些功能，请按[源码启动说明](docs/reference.md#getting-started)运行包含这些改动的版本，用 `/version` 确认实际加载的文件和提交。

## 选择机器人

| 机器人 | 在系统终端运行 | 适用场景 |
|---|---|---|
| 通用 ROS 2 机器人 | `robodiag` | 先查看实际可用的话题 |
| [Mini Pupper 2](rdcd/mini_pupper_2.yaml) | `robodiag --rdcd mini_pupper_2` | 标准 ROS 消息，不要求电池数据 |
| [启元 Q1](rdcd/qyro_q1.yaml) | `robodiag --rdcd qyro_q1` | 接口与 SDK 文档一致 |
| [Q1 实机配置](rdcd/qyro_q1_live.yaml) | `robodiag --rdcd qyro_q1_live` | 使用头部 IMU 话题，不要求全身关节反馈 |

**Q1 用户请注意：** 先加载 `aimdk_msgs`，对照[接入说明](docs/reference.md#qyro-q1)选择配置。Q1 不响应默认 `/stop` 发出的 Twist 指令，紧急情况下请使用硬件急停。

RoboDiag 用 YAML 文件描述每台机器人应该提供哪些信号，这份描述叫 **RDCD**。接入新机型时，可以先运行 `/rdcd-guess my_robot`，核对话题和消息类型，参考[现有配置](rdcd/)编写 YAML，再用 `/rdcd path/to/my_robot.yaml` 加载。新的厂商消息格式可能还需要适配代码。

## 如何解读检查结果

`PASS` 表示本项检查通过，`WARN` 和 `FAIL` 表示发现了需要排查的问题。`SKIP` 表示证据不足或缺少前置条件，`NOT_SUPPORTED` 表示当前机型配置没有声明相应能力。后两者不降低总评，**即使总评为 `PASS`，也要查看哪些项目没有完成检查。**

| 想了解的问题 | 在 RoboDiag 中输入 |
|---|---|
| 当前机型要求哪些接口？ | `/rdcd` |
| 传感器数据是否稳定？ | `/sample /imu/data 5 10`，按实际话题替换 |
| 里程计和 IMU 是否一致？ | `/run odometry_vs_imu` |
| 没有速度指令时机器人还在移动吗？ | `/run cmd_vel_vs_motion` |
| 故障是否反复出现？ | `/history`、`/trend` |
| 如何分享排查结果？ | `/report md` 或 `/report html` |

**没有指令，不等于静止。** 在本地 ROS 2 Humble 模拟中，速度指令话题没有消息，里程计却显示 0.50 m/s。当前源码的交叉检查给出了 `WARN`。这时应核对其他控制来源和里程计读数，而不是直接断定机器人失控。若里程计也没有数据，结果则为 `SKIP`。

**采样频率不等于接收频率。** `/sample /joint_states 3 10` 表示采集 3 秒，每秒最多保留约 10 个样本用于统计。当前源码在降采样之前统计实际收到的消息，因此可以区分每秒收到 500 条与每秒保留 10 条。接收频率也不等于发布端的发送频率。

## 离线分析

安装 Python 包后，无需运行 ROS 2，即可分析 rosbag2 的 SQLite 录包：

```bash
python3 -m robodiag_bag ./recording --expect /imu/data --expect /odom
```

输入可以是目录或 `.db3` 文件。工具检查频率、间隔、抖动和缺失话题，不解析消息内容，也不支持 MCAP。

## 可选的 AI 辅助诊断

安装 `python3 -m pip install "robodiag-harness[agent]"`，按[配置说明](docs/reference.md#configuration)接入兼容 OpenAI 的服务。执行 `/check` 后，可以直接追问：“哪些读数支持这个判断？还有什么没有验证？”

AI 可以请求测量并解释结果，检查结论由代码产生。启用前请确认哪些遥测数据可以发送给模型服务商。

## 安全边界

RoboDiag 是实验性诊断工具，不是经过认证的安全系统。健康检查通过不代表可以安全运动。软件停止依赖 ROS 通信和机器人控制接口，不能替代物理急停。

[命令速查](docs/reference.md#repl-commands) · [检查项目](docs/reference.md#deterministic-health-tests) · [安全机制](docs/reference.md#safety-model) · [提交问题](https://github.com/YueBit/robodiag-harness/issues) · [Apache 2.0 许可证](LICENSE)
