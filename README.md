# CUArm 数据可视化

## 运行

```bash
cd cuarm_data_visualizer
python3 -m http.server 8765
```

浏览器打开 http://127.0.0.1:8765 。Plotly 使用同目录下的 `plotly-2.35.2.min.js`（不再访问 CDN）。字段说明请点页面上的「字段说明」，或打开 **[fields.html](fields.html)**。不要用浏览器直接打开 `README.md`：`python3 -m http.server` 会按纯文本发送且不声明编码，中文会乱码。

## 推荐用法

1. 选择或拖入 `log_YYYYMMDD_HHMMSS.txt`、`log_YYYYMMDD_HHMMSS.txt.gz` 或 `telemetry_YYYYMMDD_HHMMSS.bin`（CTLG 二进制遥测）。压缩日志由支持 `DecompressionStream` 的浏览器在本地流式解压。
2. 再打开同名的 `log_YYYYMMDD_HHMMSS.structure.json`（「结构 JSON」按钮）——列名与维度会自动对齐
3. 若没有 sidecar：TXT 在左侧填关节/夹爪数；**BIN 会从文件头自动读取 ArmSize / 关节数，无需 structure JSON**
4. 若没有 sidecar 且为 TXT：在左侧填关节/夹爪数（例如 `6` 关节、夹爪空 → **155** 列），靠 `log_schema.json` 解析

最后一行若被进程退出截断，会自动跳过，状态栏会提示跳过行数（仅 TXT）。

### 二进制 CTLG（`.bin`）

与 `pyplotc/telemetry_helper.py` 使用同一套 **version=1** 布局：

- 文件头 magic `CTLG`，含 `arm_size`、`arm_joint_size`、`gripper_size`、`record_size`
- 列名由解析器按头信息展开，并映射为网页字段键（如 `Arm0.J1.motor_target`）
- 无需 sidecar JSON；打开 `.bin` 后左侧结构表单会自动填充

浏览器端默认使用 [telemetry_binary.js](telemetry_binary.js)。若已构建 [telemetry](../telemetry/) WASM，可将 `telemetry.js` / `telemetry.wasm` 复制到本目录，并通过 [telemetry_wasm_bridge.js](telemetry_wasm_bridge.js) 切换到与 C++ 核心一致的解析实现。

## 时间轴

默认用 `Meta.running_cost`（控制周期耗时，单位 **微秒**）做累积：

- `t[0] = 0`
- `t[r] = t[r-1] + running_cost[r-1] × 10⁻⁶`（秒）

在左侧填写 `sample_time` 并点击「应用结构并重新解析」后，横轴改为固定步长 `t = i × sample_time`。清空 `sample_time` 再点应用，或重新打开 TXT，会回到 `running_cost`。没有有效 `running_cost` 且未指定采样时间时，横轴用行号。

## 字段从哪来？

可视化按**列数**自动选 schema（状态栏 `schema=telemetry` 或 `rt_control`）。完整说明见 **[fields.html](fields.html)**。

| 格式 | C++ 写盘 | Schema 文件 | 典型列数（双臂 [7,2,7]） |
|------|----------|-------------|---------------------------|
| 遥测 TXT / CTLG `.bin` | `log_utils.ipp::writeToLogFile` | `log_schema.json` | 依关节数 |
| rt_control 文本 | `rt_control.cpp::write_data_task` | `log_schema_rt_control.json` | **439**（含 task 三组×6）；旧版 **385** |

| 文件 | 作用 |
|------|------|
| `log_schema.json` / `log_schema_rt_control.json` | 离线 TXT 列布局（与写盘顺序一致） |
| `log_*.structure.json` | 遥测 sidecar：关节数 + 列名 |

改遥测写盘时同步：`writeToLogFile`、`appendLogColumnNames`、`log_schema.json`。

改 `write_data_task` 时同步：`rt_control.cpp` 写盘顺序、`log_schema_rt_control.json`、[fields.html](fields.html) rt_control 小节。

## 字段含义

下文为 **遥测**（`log_schema.json`）。**rt_control 文本**（`motion_type`、`task_sliced_tar_*`、`gripper_command` 等）见 [fields.html#rt-control](fields.html#rt-control)。

**单位**：非力矩模式时，角度相关量写成 **度**；力矩模式保持原单位。`*_cost` 为微秒。`tool_pose` 的 xyz 是米、姿态是四元数。遥测里笛卡尔 `rx/ry/rz` 为旋转向量；**rt_control** task 三组中 `rx/ry/rz` 在日志里为**度**。

### Meta（整机，遥测）

| 字段 | 含义 |
|------|------|
| `running_cost` | 整圈控制周期墙钟时间（含 sleep），微秒；也用于时间轴 |
| `robotics_total_cost` | 规划 / 运动学这一段耗时 |
| `hardware_communication_cost` | 从周期开始到硬件读写结束 |
| `communication_cost` | 到发完状态、入日志队列为止（sleep 前） |
| `motor_communication_cost` | 电机总线读写耗时 |
| `gripper_communication_cost` | 夹爪通信耗时 |
| `button_communication_cost` | 按钮通信耗时 |
| `actuator_mode` | 下发给驱动器的模式：`0` 位置 / `1` 速度 / `2` 力矩 |
| `control_strategy` | 规划策略：`0` 关节 / `1` 笛卡尔 / `2` 直线 / `3` 零空间 / `4` 重力补偿 / `5` 示教 / `6` 回放 |
| `branch_state` | 本周期主循环分支（故障、恢复、新指令、无客户端等） |
| `system_state` | `1` 启动 / `2` 空闲 / `3` 运动 / `4` 到位收敛 / `5` 错误 / `6` 恢复 / `7` 关机 / `8` 离线 |
| `plan_result` | `0` 成功 / `1` 位姿不可达 / `2` 直线路径失败 |
| `system_diagnostic_flags` | 系统诊断位掩码（限位、饱和、跟踪失败、碰撞等） |
| `button_state` | 物理按钮状态 |
| `simulation` | `1` 不把命令真正发给硬件 |
| `target_type` | 上层目标类型：位置 / 速度 / 力矩（决定 PID 怎么算） |

### 每关节：指令链路

```
用户目标
  → target_before_interpolation   插值前的关节目标
  → sliced_tar                    插值后、本周期要跟的目标
  → pid_cmd                       按「目标类型 × 执行器模式」算出的命令
  → guard_pos_cmd                 关节限位保护后
  → sat_cmd                       软限位饱和后
  → jump_cmd                      限制单步跳变后
  → motor_target                  最终下发给电机的命令
```

| 字段 | 含义 |
|------|------|
| `motor_target` | 本周期发给硬件的最终命令 |
| `joint_position / velocity / acceleration` | 规划器侧关节状态（`srv_state`） |
| `joint_torque` | 规划器侧关节力矩 |
| `motor_position / velocity / torque` | 硬件读回来的关节量（`robot_state`） |
| `pid_cmd` | 位置跟位置直接透传；位置跟速度是 `Kp*(tar-x)`；力矩环再加阻尼等 |
| `guard_pos_cmd` | 速度/力矩模式下，防止下一拍冲出位置限位 |
| `sat_cmd` | 按软限位把命令夹到合法范围 |
| `jump_cmd` | 限制相邻周期命令跳变 |
| `joint_gravity` | 逆动力学算出的重力矩 |
| `friction` | 摩擦补偿（库仑 + 粘滞，用滤波速度） |
| `gravity_kd_effect` | 重力环阻尼项（当前代码里常为 0） |
| `filtered_joint_vel` | 低通 + 死区后的关节速度，给摩擦模型用 |
| `arm_diagnostic_flags` | 该关节诊断位（硬限位、跟踪失败等） |

对比跟踪：`sliced_tar` vs `joint_position`。对比下发是否被削：`pid_cmd` → `sat_cmd` → `jump_cmd` → `motor_target`。

### 末端 / 任务空间（每臂固定列）

| 字段 | 含义 |
|------|------|
| `tool_pose_{x,y,z,qw,qx,qy,qz}` | 工具位姿：米 + 四元数 |
| `task_target_before_interpolation_*` | 笛卡尔目标，插值前 |
| `task_sliced_tar_*` | 笛卡尔插值后的本周期目标 |
| `task_pose_*` | 当前任务空间位姿（旋转向量） |

关节空间看 `sliced_tar`，笛卡尔/直线看 `task_sliced_tar`。

### 夹爪（有夹爪才写，遥测）

| 字段 | 含义 |
|------|------|
| `gripper_target` | 夹爪目标 |
| `gripper_position` | 夹爪实际位置 |
| `gripper_diagnostic_flags` | 夹爪诊断位 |

### rt_control 文本（摘要）

- **Meta**：`running_cost`、`robotics_*_cost` 拆分、`command_mode`、`motion_type`（无 `system_state` / `plan_result`）。
- **关节主链**：每关节 8 列 `sliced_tar` … `motor_torque` → `tool_pose`×7 → `target_before_interpolation` →（可选）task 三组×6 → 重力/饱和/阻抗/力矩/摩擦等。
- **MoveL**：看 `Meta.motion_type=4` 与 `Arm*.task_sliced_tar_*`；**MoveJ** 看 `sliced_tar`。
- **夹爪**：`gripper_command` / `gripper_act_set_command` / `gripper_position`（非 `gripper_target`）。

详见 [fields.html](fields.html)。
