# Mantis C++ 示例

[English](README_EN.md) | 中文

本目录提供 31 个分类示例。每个 `.cpp` 都是独立的 C++17 程序，文件头说明执行流程、输出和运行前提。构建命令在 `mantis-sdk` 根目录执行；各分类示例的可执行文件位于 `build/examples/<分类>/`。

## 构建

```bash
cmake -S . -B build
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```

| CMake 选项 | 默认值 | 作用 |
| --- | --- | --- |
| `MANTIS_BUILD_EXAMPLES` | `ON` | 构建分类示例程序 |
| `MANTIS_BUILD_KINEMATICS` | `ON` | 构建运动学库、运动学示例和笛卡尔运动流程 |

CMake 使用 `file(GLOB_RECURSE ... CONFIGURE_DEPENDS)` 扫描分类目录，目标名等于源文件名去掉 `.cpp`，可执行文件位于 `build/examples/<分类>/`，统一启用 `-Wall -Wextra -Wpedantic`。`kinematics/` 示例通过 C ABI 调用运动学，仅链接 `mantis::kinematics`；其余示例链接 `mantis::device`，笛卡尔工作流同时链接 `mantis::kinematics`。

## 参数与运行约定

在线示例默认通过 `mantis::OpenOptions{}` 连接 `/run/tnca-mantis/hardware.sock`，可用第 1 个位置参数替换 socket。`mantis_maint_set_gripper_profile` 与 `mantis_maint_raw_json` 需要同时传入 socket 和必填的第 2 个位置参数；使用默认路径时显式填写 `/run/tnca-mantis/hardware.sock`。`mantis_maint_open_start_if_missing` 还支持按顺序传入守护进程、硬件 YAML、串口和运行时 YAML。离线示例直接运行即可。

成功返回 `0`，参数错误、RPC 错误、反馈过期或工作流到位超时返回 `1`。设备示例通过最外层的 `catch (const std::exception& e)` 输出错误原因；运动学示例检查 C ABI 状态码。状态和故障查询用于观察当前设备，查询成功不等同于设备可运动。只读循环、续约和 Servo 示例用 `Ctrl+C` 或 `SIGTERM` 正常结束；工作流中断时返回 `1`。控制程序正常结束时显式释放会话，异常退出时由 `Device` 析构函数尝试释放。

下面表格中的 `$MANTIS_SOCKET` 可按实际环境设置：

```bash
export MANTIS_SOCKET=/run/tnca-mantis/hardware.sock
```

## 示例索引

以下按功能分为 6 类；“需连接设备”表示需要真实机械臂或 `fake_firmware.py` 仿真设备及运行中的 `mantis-hardwared`。“无需设备”可离线直接运行。各小节表格中的运行命令均在对应的 `build/examples/<分类>/` 目录下执行。

### 只读查询（`read/`，需连接设备）

可执行文件目录：`cd build/examples/read`

| 源文件 | 功能 | 运行命令 |
| --- | --- | --- |
| [mantis_read_activation_status_once.cpp](read/mantis_read_activation_status_once.cpp) | 读取激活状态 | `./mantis_read_activation_status_once "$MANTIS_SOCKET"` |
| [mantis_read_configuration_once.cpp](read/mantis_read_configuration_once.cpp) | 读取规格和夹爪配置匹配状态 | `./mantis_read_configuration_once "$MANTIS_SOCKET"` |
| [mantis_read_device_info_once.cpp](read/mantis_read_device_info_once.cpp) | 读取固件信息、夹爪型号与限位 | `./mantis_read_device_info_once "$MANTIS_SOCKET"` |
| [mantis_read_diagnostic_loop.cpp](read/mantis_read_diagnostic_loop.cpp) | 2 Hz 读取缓存诊断 | `./mantis_read_diagnostic_loop "$MANTIS_SOCKET"` |
| [mantis_read_diagnostic_once.cpp](read/mantis_read_diagnostic_once.cpp) | 读取五舵机与电源诊断 | `./mantis_read_diagnostic_once "$MANTIS_SOCKET"` |
| [mantis_read_fault_once.cpp](read/mantis_read_fault_once.cpp) | 读取故障上下文与 fault_nonce | `./mantis_read_fault_once "$MANTIS_SOCKET"` |
| [mantis_read_joint_state_loop.cpp](read/mantis_read_joint_state_loop.cpp) | 10 Hz 读取四轴位置与速度 | `./mantis_read_joint_state_loop "$MANTIS_SOCKET"` |
| [mantis_read_joint_state_once.cpp](read/mantis_read_joint_state_once.cpp) | 读取一次四轴位置与速度 | `./mantis_read_joint_state_once "$MANTIS_SOCKET"` |
| [mantis_read_status_loop.cpp](read/mantis_read_status_loop.cpp) | 10 Hz 读取阶段与反馈新鲜度 | `./mantis_read_status_loop "$MANTIS_SOCKET"` |
| [mantis_read_status_once.cpp](read/mantis_read_status_once.cpp) | 读取阶段、会话与目标发送状态 | `./mantis_read_status_once "$MANTIS_SOCKET"` |

### 运动与会话控制（`control/`，需连接设备）

可执行文件目录：`cd build/examples/control`

| 源文件 | 功能 | 运行命令 |
| --- | --- | --- |
| [mantis_ctrl_gripper.cpp](control/mantis_ctrl_gripper.cpp) | 保持前三轴目标，发送夹爪 0.50 rad 目标 | `./mantis_ctrl_gripper "$MANTIS_SOCKET"` |
| [mantis_ctrl_hold.cpp](control/mantis_ctrl_hold.cpp) | 请求保持并等待停稳确认 | `./mantis_ctrl_hold "$MANTIS_SOCKET"` |
| [mantis_ctrl_move_j.cpp](control/mantis_ctrl_move_j.cpp) | 发送一次 {0.10, 0, 2.50, 0} rad 目标 | `./mantis_ctrl_move_j "$MANTIS_SOCKET"` |
| [mantis_ctrl_move_j_relative.cpp](control/mantis_ctrl_move_j_relative.cpp) | 发送实测 J1 加 0.02 rad 的目标 | `./mantis_ctrl_move_j_relative "$MANTIS_SOCKET"` |
| [mantis_ctrl_servo_stream.cpp](control/mantis_ctrl_servo_stream.cpp) | 50 Hz 发送 J1 正弦目标，振幅 0.03 rad | `./mantis_ctrl_servo_stream "$MANTIS_SOCKET"` |
| [mantis_ctrl_session_keep_alive.cpp](control/mantis_ctrl_session_keep_alive.cpp) | 申请 TRAJECTORY 会话并周期续约 | `./mantis_ctrl_session_keep_alive "$MANTIS_SOCKET"` |
| [mantis_ctrl_switch_mode.cpp](control/mantis_ctrl_switch_mode.cpp) | 保持确认后将 TRAJECTORY 切为 SERVO | `./mantis_ctrl_switch_mode "$MANTIS_SOCKET"` |
| [mantis_ctrl_torque_disable.cpp](control/mantis_ctrl_torque_disable.cpp) | 释放四轴力矩，采用 RELEASE | `./mantis_ctrl_torque_disable "$MANTIS_SOCKET"` |
| [mantis_ctrl_torque_enable.cpp](control/mantis_ctrl_torque_enable.cpp) | 使能四轴力矩，采用 HOLD_ACTUAL | `./mantis_ctrl_torque_enable "$MANTIS_SOCKET"` |

### 维护与配置（`maintenance/`，需连接设备）

可执行文件目录：`cd build/examples/maintenance`

| 源文件 | 功能 | 运行命令 |
| --- | --- | --- |
| [mantis_maint_open_start_if_missing.cpp](maintenance/mantis_maint_open_start_if_missing.cpp) | 按需启动守护进程并回收自有实例 | `./mantis_maint_open_start_if_missing "$MANTIS_SOCKET"` |
| [mantis_maint_raw_json.cpp](maintenance/mantis_maint_raw_json.cpp) | 执行单条维护白名单 JSON 命令 | `./mantis_maint_raw_json "$MANTIS_SOCKET" '{"T":409,"cmd":0}'` |
| [mantis_maint_reset_fault.cpp](maintenance/mantis_maint_reset_fault.cpp) | 使用当前令牌执行故障复位 | `./mantis_maint_reset_fault "$MANTIS_SOCKET"` |
| [mantis_maint_set_gripper_profile.cpp](maintenance/mantis_maint_set_gripper_profile.cpp) | 写入夹爪持久化型号 | `./mantis_maint_set_gripper_profile "$MANTIS_SOCKET" GRIPPER_A_V1` |

### 离线运动学（`kinematics/`，无需设备）

可执行文件目录：`cd build/examples/kinematics`

| 源文件 | 功能 | 运行命令 |
| --- | --- | --- |
| [mantis_kinematics_fk.cpp](kinematics/mantis_kinematics_fk.cpp) | 离线正解及旋转矩阵 | `./mantis_kinematics_fk` |
| [mantis_kinematics_ik_all.cpp](kinematics/mantis_kinematics_ik_all.cpp) | 全部离散逆解与解数量 | `./mantis_kinematics_ik_all` |
| [mantis_kinematics_ik_nearest.cpp](kinematics/mantis_kinematics_ik_nearest.cpp) | 最近种子逆解与正解回代 | `./mantis_kinematics_ik_nearest` |
| [mantis_kinematics_info_and_limits.cpp](kinematics/mantis_kinematics_info_and_limits.cpp) | 查询 ABI、两种模型与三轴限位 | `./mantis_kinematics_info_and_limits` |

### 离线协议工具（`protocol/`，无需设备）

可执行文件目录：`cd build/examples/protocol`

| 源文件 | 功能 | 运行命令 |
| --- | --- | --- |
| [mantis_protocol_codec.cpp](protocol/mantis_protocol_codec.cpp) | 目标编码、快照解码与结果映射 | `./mantis_protocol_codec` |
| [mantis_protocol_line_reader.cpp](protocol/mantis_protocol_line_reader.cpp) | 分片接收、超长行和非法字节恢复 | `./mantis_protocol_line_reader` |

### 组合工作流（`workflow/`，需连接设备）

可执行文件目录：`cd build/examples/workflow`

| 源文件 | 功能 | 运行命令 |
| --- | --- | --- |
| [mantis_workflow_cartesian_move.cpp](workflow/mantis_workflow_cartesian_move.cpp) | tool_0 沿 base_link 的 Z 方向增加 5 mm | `./mantis_workflow_cartesian_move "$MANTIS_SOCKET"` |
| [mantis_workflow_pick_and_place_demo.cpp](workflow/mantis_workflow_pick_and_place_demo.cpp) | Gripper-A 空载抓放八步骤演示 | `./mantis_workflow_pick_and_place_demo "$MANTIS_SOCKET"` |

## 控制与维护边界

- 运动前要求设备 `READY`、反馈和诊断新鲜、四轴力矩已使能且已停稳。守护进程负责控制准入、目标限位和运行保护。真实机械臂须可靠固定，工作区和完整运动路径已确认，急停可用。
- `write()` 是非阻塞单槽覆盖提交。`mantis_ctrl_move_j`、`mantis_ctrl_move_j_relative` 和 `mantis_ctrl_gripper` 使用 5 s 租约和未来 4 s 的目标截止时间，提交后等待 50 ms，检查 `last_write_result()`、会话编号和 `sent_sequence()`，然后输出“目标已发送”并 `release()`。释放会话会保持当前位置，发送成功不保证目标到位；需要等待到位时参考 `workflow/`。
- 两个工作流使用 5 s 租约，每段目标有效期 4 s，发送及到位等待上限 3.5 s。每轮约 20 ms 检查反馈并续约，以提交后的新采样、发送序号、关节误差不大于 `0.015 rad` 和速度不大于 `0.05 rad/s` 判断到位。正常结束时调用 `hold()` 和 `release()`。
- Servo 示例以约 50 Hz 提交目标，每轮调用 `keep_alive()`，目标有效期为 500 ms；J1 振幅为 `0.03 rad`，周期为 4 s。续约示例单独演示 1 s 租约与每 250 ms 续约。运动示例中的 `speed_native=300`、`acceleration_native=20` 是舵机原生参数，不是 rad/s 和 rad/s²。
- 保持会使设备留在停止状态；后续运动前由操作者确认条件、执行故障复位并等待 `READY`。模式切换遵循 `hold()` → 查询 `hold_confirmed()` → `set_mode(expected, target)`。模式属于会话，释放会话后结束。
- 力矩、复位、夹爪配置和原始维护示例各调用一次对应 API，失败时输出原因并退出。遇到 `BUSY` 时，先确认当前操作已结束再运行；复位使用本次查询的 `fault_nonce`，故障变化后应重新检查原因。力矩释放前应可靠支撑机械臂与负载。
- 原始维护命令由守护进程校验白名单，允许 `hardwared/src/runtime.rs` 中的 `T=200..208`、`220..231`、`401..410`、`107`、`108`、`109`、`112`、`501`、`502`、`506`、`600..605`。具体参数、副作用与型号支持由固件定义。表格中的 `T409,cmd=0` 会选择串口控制源。
- 夹爪配置示例写入指定型号并查询 `restart_required`，之后应查询 `stored_gripper_profile` 并按设备要求重启，同时核对主机硬件 YAML。`GRIPPER_A_V1` 和 `LEGACY_GRIPPER_V1` 都以 `0 rad` 表示闭合，角度增大表示张开。
- 笛卡尔流程只求位置逆解并执行关节目标，不保证末端走直线、保持姿态或避障；最近逆解各轴变化上限为 `0.15 rad`，到位后 FK 位置残差上限为 `0.01 m`。抓放流程使用八组空载点位，要求 Gripper-A 且初始前三轴接近 `{0,0,2.618}` rad，各轴偏差最多 `0.10 rad`。接触工件可能无法达到闭合角，点位到位不等于抓取成功；实际抓取前必须重新示教并增加接触、力和碰撞处理。

## 伪终端仿真

### 1. 启动固件夹具

终端 1：

```bash
python3 tests/fake_firmware.py
```

记下输出的 `/dev/pts/N`。夹具提供位置渐进反馈和主要握手、保持、复位、力矩、夹爪配置、控制源命令，用于验证 IPC、序号和生命周期，不模拟真实碰撞或夹持力；其他维护命令可能返回 `E_UNSUPPORTED`。

### 2. 启动守护进程

终端 2 创建仅当前用户可访问的目录，并准备明确关闭启动姿态运动的仿真配置：

```bash
install -d -m 700 /tmp/mantis-examples
cat > /tmp/mantis-examples/hardware.yaml <<'YAML'
schema_version: 1
link3: 200
gripper: gripper_a
camera: orbbec_astra_stereo_s_u3
startup_ready_pose_enabled: false
simulation: true
YAML
./build/mantis-hardwared \
  --serial /dev/pts/N \
  --socket /tmp/mantis-examples/hardware.sock \
  --hardware /tmp/mantis-examples/hardware.yaml \
  --config config/hardwared.yaml
```

### 3. 运行示例

终端 3：

```bash
export MANTIS_SOCKET=/tmp/mantis-examples/hardware.sock
./build/examples/read/mantis_read_status_loop "$MANTIS_SOCKET"
```

观察到 `READY`、`fresh=1` 和 `diagnostics_fresh=1` 后按 `Ctrl+C` 结束查询。夹具默认已使能力矩，初始位置为 `{0,0,2.618,0}` rad，可继续运行：

```bash
./build/examples/read/mantis_read_joint_state_once "$MANTIS_SOCKET"
./build/examples/read/mantis_read_diagnostic_once "$MANTIS_SOCKET"
./build/examples/maintenance/mantis_maint_raw_json "$MANTIS_SOCKET" '{"T":409,"cmd":0}'
./build/examples/workflow/mantis_workflow_pick_and_place_demo "$MANTIS_SOCKET"
```

位置控制、会话续约或保持示例退出后设备处于保持状态。再次执行运动前显式复位并观察恢复就绪：

```bash
./build/examples/maintenance/mantis_maint_reset_fault "$MANTIS_SOCKET"
./build/examples/read/mantis_read_status_loop "$MANTIS_SOCKET"
```

状态恢复 `READY` 且反馈新鲜后按 `Ctrl+C`，再单独选择一个控制程序，例如：

```bash
./build/examples/control/mantis_ctrl_move_j_relative "$MANTIS_SOCKET"
```

同样的复位、观察步骤适用于随后运行 `mantis_ctrl_servo_stream`、`mantis_ctrl_switch_mode` 或 `mantis_workflow_cartesian_move`。Servo 用 `Ctrl+C` 结束；切换模式示例只演示切换流程。修改夹爪配置和释放力矩会改变后续控制前提，应分别确认配置匹配、重启要求和力矩状态。

### 4. 按需启动示例

结束终端 2 的守护进程，保留终端 1 的固件夹具，然后运行：

```bash
./build/examples/maintenance/mantis_maint_open_start_if_missing \
  /tmp/mantis-examples/hardware.sock \
  ./build/mantis-hardwared \
  /tmp/mantis-examples/hardware.yaml \
  /dev/pts/N \
  config/hardwared.yaml
```

示例优先连接已有实例；实例缺失时启动自己的守护进程，最多等待 20 s 就绪，退出时由 SDK 回收自有子进程。默认配置可能启用启动姿态运动，真机运行前需先核查硬件 YAML。最后对固件夹具按 `Ctrl+C` 退出。

## 离线验证

```bash
for program in ./build/examples/kinematics/* ./build/examples/protocol/*; do
  "$program" || exit 1
done
```

运动学示例分别演示 `140 mm` 和 `200 mm` Link3；最近逆解示例要求 FK 回代残差不超过 `1e-9 m`。逐行协议示例预期收到 2 行、丢弃 2 行。关闭 `MANTIS_BUILD_KINEMATICS` 时仅运行 `build/examples/protocol/` 下的程序。
