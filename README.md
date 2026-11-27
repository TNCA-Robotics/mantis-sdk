# mantis-sdk

![Linux](https://img.shields.io/badge/Linux-x86__64%20%7C%20ARM64-FCC624?logo=linux&logoColor=black) ![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white) ![Rust](https://img.shields.io/badge/Rust-1.85%2B-000000?logo=rust&logoColor=white) ![CMake](https://img.shields.io/badge/CMake-3.16%2B-064F8C?logo=cmake&logoColor=white) ![License](https://img.shields.io/badge/License-AGPL--3.0--or--later-blue)

[English](README_EN.md) | 中文

Mantis 机械臂的 Linux 设备基础层，包含串口守护进程 `mantis-hardwared`、C++ 设备客户端库、命令行工具 `mantisctl` 与解析运动学库。

在 Mantis 系统主链路（`mantis-web-frontend → mantis-web-backend → mantis-ros2-app → mantis-ros2 → mantis-sdk (hardwared) → mantis-firmware`，视觉由 `mantis-vision` 统一持有相机与媒体资源）中，本仓库负责独占管理机械臂串口、维护设备状态机与安全保护，并向上层（`mantis-ros2` 或独立 C++/C/Rust 应用）提供稳定的本地 IPC 与解析正逆运动学接口。本仓库可完全脱离其他组件独立编译、测试与使用，面向需要直接控制 Mantis 机械臂或开发自定义上层系统的开发者。

## 目录

- [核心能力](#核心能力) — 守护进程、C++ 客户端库、`mantisctl` 与解析运动学库概览
- [核心概念](#核心概念) — 串口守护进程分层架构与 Link3 插入量说明
- [环境与依赖](#环境与依赖) — 操作系统、编译工具链与依赖包
- [构建与安装](#构建与安装) — 本地编译产物、按需安装方式与 CMake 选项
- [快速开始](#快速开始) — 无硬件仿真体验与连接真实机械臂步骤
- [验证与测试](#验证与测试) — 自动化测试、只读检查与分类示例入口
- [常用配置与接口](#常用配置与接口) — `mantis-hardwared` 参数、`hardwared.yaml` 阈值与 `mantisctl` 命令
- [二次开发](#二次开发) — CMake 集成、Link3 插入量运动学与设备控制生命周期
- [常见问题与排错](#常见问题与排错) — 目录权限、串口发现与离线测试排错
- [相关组件](#相关组件) — Mantis 系统其他仓库说明
- [License](#license) — 版权与开源协议

## 核心能力

- **串口守护进程（`mantis-hardwared`，Rust）**：以 `115200 8N1` 独占打开串口（`flock` + `TIOCEXCL`），支持 `/dev/serial/by-id` 唯一设备自动发现；维护设备生命周期状态机、单写入会话租约（TTL）仲裁、双肩舵机同步误差与温压流保护，并通过 Unix Domain Socket 提供同 UID 校验的 Protobuf IPC 服务（状态推送 `1–100 Hz`）。
- **C++ 设备客户端库（`libmantis_device`）**：提供 `mantis::Device`（支持连接已有守护进程或按需拉起）、后台状态缓存、非阻塞单槽覆盖写入 `write()`、同步控制与维护 RPC，以及 `mantis::protocol` 固件 JSON-v1 编解码工具。
- **命令行工具（`mantisctl`）**：用于设备信息与配置查询、实时状态订阅、故障复位、力矩开关、夹爪型号切换与底层维护命令下发。
- **解析运动学库（`libmantis_kinematics`，Rust 编写并导出 C ABI）**：无第三方 crate 依赖，提供 `base_link → tool_0` 的 3 自由度解析正运动学与全解逆运动学，支持 `140 mm` 与 `200 mm` 两种 Link3 规格。

## 核心概念

### 串口守护进程（`mantis-hardwared`）

主机与机械臂本体之间的通信分层如下：

```text
用户程序 / mantisctl / mantis-ros2
        │  本地 Unix Domain Socket (Protobuf IPC)
        ▼
  mantis-hardwared（串口守护进程）
        │  USB 串口 (115200 8N1，独占访问)
        ▼
  机械臂本体（板载 ESP32 固件 + 舵机总线）
```

- **职责与本体关系**：机械臂本体由板载 ESP32 固件驱动舵机，并通过 USB 串口连接到 Linux 主机。`mantis-hardwared` 运行在主机后台，独占管理该串口；上层程序（示例代码、`mantisctl`、`mantis-ros2` 等）不直接访问 `/dev/ttyUSB*`，统一通过本地 Socket（`.sock`）与守护进程通信。
- **存在意义**：
  1. **多读单写仲裁**：允许多个只读客户端并发订阅实时状态（如运行控制程序的同时使用 `mantisctl watch` 监控），而写入控制权由守护进程通过带超时（TTL）的单会话租约统一分配，避免串口抢占与指令冲突。
  2. **断连保护与持续监测**：客户端异常退出或失联时，守护进程仍在后台运行，可在租约超时后自动触发保持（`hold`），并持续监测反馈超时、双肩同步误差及温压流等安全条件。

### Link3 插入量（`link3_insertion_mm`）

- Mantis 机械臂的第三连杆（Link3）采用碳纤维管，名义规格（`link3`）为 `140 mm` 或 `200 mm`。
- 装配时碳管两端会插入结构件一定深度，不同单机可能存在毫米级装配差异。该缩进量以 `link3_insertion_mm`（单位 mm，默认 `0.0`）表示。
- 运动学与机器人模型统一按 **有效长度 = 名义长度（`link3`） − 插入量（`link3_insertion_mm`）** 计算，使解析正逆运动学（`libmantis_kinematics`）与 URDF/MoveIt 使用一致的实际几何长度。

## 环境与依赖

- **操作系统**：Linux。
- **编译工具链**：CMake ≥ 3.16、C/C++17 编译器、Rust ≥ 1.85 与 Cargo。
- **系统开发包**（Ubuntu 示例）：

  ```bash
  sudo apt install build-essential cmake protobuf-compiler libprotobuf-dev nlohmann-json3-dev python3-protobuf curl
  ```

- **安装 Rust ≥ 1.85**（Ubuntu 默认软件源中的 `rustc` 版本通常过旧，请通过官方 `rustup` 安装，完成后刷新环境变量）：

  ```bash
  curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
  source "$HOME/.cargo/env"
  rustc --version   # 确认输出 >= 1.85.0
  ```

- **可选依赖**：如需运行 URDF 运动学交叉验证测试，需安装 `xacro` 并提供 `mantis_description` 源码路径。

## 构建与安装

### 1. 编译

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
```

所有产物均位于当前仓库的 `build/` 目录下。主要编译产物如下：

- `build/mantis-hardwared`：串口守护进程可执行文件
- `build/mantisctl`：命令行查询与维护工具
- `build/libmantis_device.so`：C++ 设备客户端动态链接库
- `build/libmantis_kinematics.so`（软链接至 `libmantis_kinematics.so.1`）：解析运动学 C ABI 动态链接库
- `build/examples/<分类>/`：31 个分类示例程序（`MANTIS_BUILD_EXAMPLES=ON` 时生成）

### 2. 安装（可选）

如果只是本地体验、运行示例或执行测试，**无需安装**。

如果需要将本 SDK 安装到本机，供 `mantis-ros2` 或外部 C/C++ 项目通过 `find_package(mantis)` 调用，可以执行（推荐安装到用户目录 `$HOME/.local`，无需 `sudo`，也不会污染系统目录）：

```bash
cmake --install build --prefix "$HOME/.local"
```

安装后会在 `<prefix>` 下生成：
- `bin/`：`mantis-hardwared`、`mantisctl`
- `lib/`：`libmantis_device.so`、`libmantis_kinematics.so`（及 `libmantis_kinematics.so.1`）
- `include/mantis/`：`device.hpp`、`protocol.hpp`、`kinematics.h`、`hardware.pb.h`
- `lib/cmake/mantis/`：供下游 `find_package(mantis 1.0 CONFIG REQUIRED)` 使用的 CMake 配置文件
- `share/mantis-sdk/`：`proto/hardware.proto`、`config/` 示例配置与 `README.md`

> 下游项目（如 `mantis-ros2`）编译时可通过 `-DCMAKE_PREFIX_PATH="$HOME/.local"`（或环境变量 `CMAKE_PREFIX_PATH`）找到已安装的 SDK；运行期若未写入 `RPATH`，可设置 `LD_LIBRARY_PATH="$HOME/.local/lib:$LD_LIBRARY_PATH"`。

### 常用 CMake 选项

| 选项 | 默认值 | 说明 |
| --- | --- | --- |
| `MANTIS_BUILD_EXAMPLES` | `ON` | 是否编译 `examples/` 下的分类示例程序（仅输出到 `build/examples/`，不随 `install` 安装） |
| `MANTIS_BUILD_KINEMATICS` | `ON` | 是否编译并安装 `libmantis_kinematics`（供 `mantis-ros2` 运动学插件及外部用户使用） |
| `BUILD_TESTING` | `ON` | 是否编译单元测试与集成测试 |
| `MANTIS_DESCRIPTION_SOURCE` | `../mantis-ros2/src/mantis_description` | 可选，用于运动学与 URDF 交叉验证测试 |
| `MANTIS_XACRO_EXECUTABLE` | 自动查找 | 可选，指定 `xacro` 可执行文件路径 |

离线构建提示：`kinematics` 零外部依赖，默认离线构建；`hardwared` 如需完全离线编译，可先在联网环境执行 `cargo fetch --locked --manifest-path hardwared/Cargo.toml`，构建时设置 `CARGO_NET_OFFLINE=true`。

## 快速开始

### 方式一：无硬件仿真体验（推荐首次上手）

本仓库内置固件模拟器 `tests/fake_firmware.py`，无需真实机械臂即可完整运行守护进程与客户端：

1. **启动固件模拟器**（终端 1，记下输出的伪终端路径如 `/dev/pts/N`）：

   ```bash
   python3 tests/fake_firmware.py
   ```

2. **创建受保护的 Socket 目录并启动 `mantis-hardwared`**（终端 2）：

   守护进程要求 Socket 父目录归属当前用户且权限为 `0700`（`install -d -m 700` 用于创建并设置该权限）。将命令中的 `/dev/pts/N` 替换为终端 1 实际打印出的路径（例如 `/dev/pts/4`）：

   ```bash
   install -d -m 700 /tmp/mantis-sim
   ./build/mantis-hardwared \
     --serial /dev/pts/N \
     --socket /tmp/mantis-sim/hardware.sock \
     --hardware config/hardware.example.yaml \
     --config config/hardwared.yaml
   ```

3. **使用 `mantisctl` 或示例程序查询状态**（终端 3）：

   ```bash
   ./build/mantisctl --socket /tmp/mantis-sim/hardware.sock info
   ./build/mantisctl --socket /tmp/mantis-sim/hardware.sock status
   ./build/mantisctl --socket /tmp/mantis-sim/hardware.sock watch 10
   ./build/examples/read/mantis_read_joint_state_once /tmp/mantis-sim/hardware.sock
   ```

   也可直接运行无需连接设备或守护进程的离线运动学示例：

   ```bash
   ./build/examples/kinematics/mantis_kinematics_fk
   ```

### 方式二：连接真实机械臂

1. **准备硬件配置文件**：

   复制示例配置并按当前机械臂的真实硬件修改（不要直接改仓库内的 `config/hardware.example.yaml`）：

   ```bash
   cp config/hardware.example.yaml hardware.yaml
   ```

   重点核对 `hardware.yaml` 中的字段：
   - `simulation`：改为 `false`（真机模式）。
   - `link3`：第三连杆名义规格，填 `140` 或 `200`（单位 mm）。
   - `link3_insertion_mm`：管子插入量（单位 mm，默认 `0.0`，有效长度 = `link3 - link3_insertion_mm`）。
   - `gripper`：`gripper_a` 或 `legacy_gripper`。
   - `camera`：`orbbec_astra_stereo_s_u3`（默认）或 `realsense_d405`。
   - `startup_ready_pose_enabled`：`true` 或 `false`，控制上电初始化时是否允许自动运动到就绪姿态。

2. **配置串口访问权限（`dialout` 用户组）**：

   Linux 下 USB 串口默认只允许 `root` 和 `dialout` 组成员读写。可先运行 `groups` 查看输出中是否包含 `dialout`；若没有，执行以下命令将当前用户加入该组，然后**注销并重新登录系统**（或重启电脑）使权限生效：

   ```bash
   sudo usermod -aG dialout "$USER"
   ```

   插入机械臂 USB 线后，运行 `ls -l /dev/serial/by-id/` 可查看固定不变的串口设备路径（比 `/dev/ttyUSB0` 更稳定）。

3. **创建受保护的 Socket 父目录**：

   `mantis-hardwared` 通过本地 Unix Domain Socket（`.sock` 文件）向客户端提供接口。出于安全限制，守护进程会强制检查 Socket 所在父目录：必须归属当前用户且权限严格为 `0700`（仅自己可访问，阻止其他用户连接控制机械臂），否则会拒绝启动。执行：

   ```bash
   install -d -m 700 /run/user/$(id -u)/mantis
   ```

   命令各部分含义：
   - `install -d`：创建目录（类似 `mkdir -p`，目录已存在时会确保其权限符合要求）。
   - `-m 700`：将目录权限设为 `0700`（仅当前用户可读、可写、可进入）。
   - `/run/user/$(id -u)/mantis`：Linux 为当前登录用户提供的运行时临时目录（`$(id -u)` 会自动展开为当前用户的 UID，例如 `1000`），存放在内存中、关机自动清理，适合放置 `.sock` 这类运行时通信文件。

4. **启动守护进程**：

   省略 `--serial` 时，如果 `/dev/serial/by-id/` 下恰好只有 1 个串口设备，会自动发现；存在多个串口设备时请显式指定：

   ```bash
   ./build/mantis-hardwared \
     --serial /dev/serial/by-id/<YOUR_DEVICE> \
     --socket /run/user/$(id -u)/mantis/hardware.sock \
     --hardware ./hardware.yaml \
     --config config/hardwared.yaml
   ```

   启动后可在另一个终端用 `./build/mantisctl --socket /run/user/$(id -u)/mantis/hardware.sock status` 或 `build/examples/` 下的示例程序读取设备状态。

## 验证与测试

- **运行自动化测试套件**（包含 C++ 协议单测、Rust 守护进程单测、基于 `fake_firmware.py` 的串口到 UDS 端到端集成测试，以及运动学 C ABI/Rust 测试）：

  ```bash
  ctest --test-dir build --output-on-failure
  ```

- **只读检查运行中设备**（如已安装到 `PATH`，可省略 `./build/`）：

  ```bash
  ./build/mantisctl --socket <SOCKET_PATH> info
  ./build/mantisctl --socket <SOCKET_PATH> config
  ./build/mantisctl --socket <SOCKET_PATH> status
  ./build/mantisctl --socket <SOCKET_PATH> faults
  ```

- **运行内置示例**：

  ```bash
  ./build/examples/read/mantis_read_joint_state_once <SOCKET_PATH>
  ./build/examples/kinematics/mantis_kinematics_fk
  ```

  完整的 31 个分类示例、参数说明、控制前提与伪终端仿真步骤见 [examples/README.md](examples/README.md)。分类目标输出到 `build/examples/<分类>/`；运动学示例和笛卡尔运动流程由 `MANTIS_BUILD_KINEMATICS` 控制。

## 常用配置与接口

### `mantis-hardwared` 命令行参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--serial PATH` | 自动发现 | 串口设备路径；省略时要求 `/dev/serial/by-id` 下恰好存在 1 个设备 |
| `--socket PATH` | `/run/tnca-mantis/hardware.sock` | UDS 路径；父目录必须归属当前 UID 且权限为 `0700` |
| `--hardware FILE` | `/etc/tnca-mantis/hardware.yaml` | 硬件规格文件（`schema_version: 1`、`link3`、`link3_insertion_mm`、`gripper`、`camera`、`startup_ready_pose_enabled`、`simulation`） |
| `--config FILE` | 内置默认值 | 运行时保护阈值配置（参考 `config/hardwared.yaml`） |

### `hardwared.yaml` 关键参数

所有字段均需在 `schema_version: 1` 下配置，未知字段会被拒绝：

- `state_timeout_ms`（默认 `1000`，范围 `50–5000`）：测量状态超时阈值。
- `diagnostic_period_ms`（默认 `2000`，范围 `500–2000`）与 `diagnostic_timeout_ms`（默认 `5000`，范围 `1000–5000`）：诊断轮询周期与超时。
- `host_init_timeout_ms`（默认 `15000`，范围 `1000–60000`）：上电主机初始化超时。
- `arrival_tolerance_rad`（默认 `0.02`）、`stop_velocity_rad_s`（默认 `0.05`）、`stop_settle_ms`（默认 `100`）：到位与停稳判定。
- `shoulder_error_ticks`（默认 `40`）：双肩舵机最大允许同步误差。
- `max_temperature_c`、`max_motor_current_a`、`min_supply_voltage_v`、`max_supply_voltage_v`、`max_tracking_error_rad`（均默认 `0` 表示关闭）：可选安全阈值。

### `mantisctl` 常用子命令

- 只读查询：`info`、`config`、`status`、`raw`、`faults`、`watch [HZ]`（默认 `10`，范围 `1–100`）。
- 维护控制（自动申请 `MAINTENANCE` 会话）：`stop`、`reset`、`torque on|off`、`profile GRIPPER_A_V1|LEGACY_GRIPPER_V1`、`maintenance 'JSON'`。

## 二次开发

### CMake 集成（外部独立项目）

安装后通过 `find_package` 引入（如安装到自定义前缀，传入 `-DCMAKE_PREFIX_PATH=<PREFIX>`）：

```cmake
find_package(mantis 1.0 CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE mantis::device mantis::kinematics)
```

导出目标包括 `mantis::device`、`mantis::kinematics` 与可执行目标 `mantis::mantis-hardwared`；安装目录同时提供头文件（`include/mantis/device.hpp`、`protocol.hpp`、`kinematics.h`、`hardware.pb.h`）与协议定义（`share/mantis-sdk/proto/hardware.proto`）。

### Link3 插入量与运动学

`link3` 表示 `140`/`200` mm 名义规格；设备配置中的 `link3_insertion_mm` 表示管子插入量，默认 `0.0`，有效长度为两者之差。直接使用 SDK 时，调用 `mantis_kinematics_fk_with_insertion`、`mantis_kinematics_ik_all_with_insertion` 或 `mantis_kinematics_ik_with_insertion`，前两个参数分别为名义长度和插入量（均为 mm）；Rust 使用 `Model::with_insertion(link3_mm, link3_insertion_mm)`。原有 FK/IK 接口和 `Model::new` 等价于插入量为零，C ABI 保持兼容。运动学库由调用方传入设备几何，`hardwared` 继续负责关节控制。

### 设备控制生命周期要点

1. 使用 `mantis::Device::open(options)` 连接 UDS（`OpenPolicy::ConnectOnly` 或 `OpenPolicy::StartIfMissing`）。
2. 通过 `acquire(client, mode, ttl_ms)` 获取控制会话（TTL 范围 `100–5000 ms`，默认 `500 ms`），并由调用方定期 `keep_alive()`（库不会自动续约）。
3. 通过 `write(q, deadline_mono_ns, speed_native, acceleration_native)` 下发 4 关节目标；该方法为非阻塞单槽覆盖写入，建议检查 `state().sent_sequence` 与 `last_write_result()`。
4. 切换控制模式需遵循 `hold() → 等待 state().hold_confirmed() → set_mode(expected, target)` 流程。保持后恢复运动需要显式 `reset_fault(nonce)` 并等待设备就绪；结束控制时保持并 `release()`，维护会话完成后也须释放。
5. 跨语言集成可直接基于 `proto/hardware.proto`（`mantis.wire.v1.Envelope`）通过 4 字节大端长度前缀在 UDS 上通信；运动学也可直接调用 C ABI（`include/mantis/kinematics.h`）或 Rust crate `mantis-kinematics`。

## 常见问题与排错

- **启动 `mantis-hardwared` 报错目录权限不安全**：Socket 父目录必须归属当前用户且权限严格为 `0700`（使用 `install -d -m 700 <DIR>` 创建）；UDS 同样拒绝跨 UID 连接。
- **未传 `--serial` 时启动失败**：自动发现仅在 `/dev/serial/by-id` 存在唯一串口设备时生效；多设备环境请显式指定 `--serial`。
- **串口被占用**：`mantis-hardwared` 使用 `flock` 与 `TIOCEXCL` 独占串口，启动前请确认无其他串口监视器或旧进程占用。
- **离线环境下 `ctest` 中 `hardwared` 测试失败**：`tests/CMakeLists.txt` 对 `hardwared` 测试启用了 `--offline`，需确保 Cargo 依赖已提前拉取到本地缓存。

## 相关组件

- `mantis-release`：整机 Debian 安装包（`tnca-mantis`）发布、版本说明与整机安装指南
- `mantis-web-frontend`：基于 Vue 3 + Vite 的浏览器控制前端（实时视频、点选抓取、点动控制）
- `mantis-web-backend`：浏览器接入后端（`mantis-web` HTTP/WebSocket 网关与 `mantis-video-gateway` WebRTC 视频网关）
- `mantis-ros2-app`：产品控制 gRPC 网关（`mantis_control_gateway`）、视觉 ROS 2 适配器与应用启动编排
- `mantis-ros2`：ROS 2 Humble 机械臂模型、`ros2_control` 硬件接口、MoveIt 2 规划与实时 Servo
- `mantis-vision`：相机采集守护进程（`mantis-visiond`）、深度定位、感知与 H.264 视频编码
- `mantis-firmware`：ESP32 底层控制固件（舵机总线驱动、上电自检、保护机制与串口/HTTP JSON 协议）

## License

Copyright (C) 2026 TNCA

This project is licensed under the GNU Affero General Public License version 3 or, at your option, any later version (`AGPL-3.0-or-later`).
