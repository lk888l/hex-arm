# hex-arm

面向上层 Rust 应用的 Firefly Y6 机械臂驱动。应用可直接调用关节运动、TCP 点到点或直线运动、重力补偿保持，以及 GP80 平行夹爪和 GR80 旋转夹爪的开合。离线使用 `ArmModel` 规划，连接 Meow Motor 时通过 `ArmBus` 和 `Servo` 执行。每个控制周期按实测关节姿态和当前工具负载计算重力前馈，电机执行 MIT 位置与速度反馈控制。

产品测试使用 Firefly Y6 v2.0.0、GP80 v0.2.0 和 GR80 v0.0.1 的 URDF，验证裸臂和带夹爪时的 TCP 点到点与直线规划。内存 CAN 测试覆盖六轴运动和夹爪开合。当前 Rust 驱动在实体机械臂上的带载运动仍待标定和验收。

## 架构与数据流

```text
建模    机械臂 URDF → Description → ArmModel，可在法兰挂接独立的 ToolModel
点到点  关节目标或 TCP 逆解 → Ruckig → 同步关节轨迹
直线    TCP 直线与最短转动 → 连续种子逆解 → Ruckig 分段定时 → 路径与限位校验
夹爪    张开、闭合、GP80 全宽或 GR80 单爪角 → 夹爪电机位置模式 → 位置、速度与力矩反馈
反馈    电机反馈（TPDO）→ hex-motor → 输出轴转数 → 实测关节位置 → 重力前馈
下发    轨迹参考位置和速度 + Kp/Kd + 重力前馈 + 起动时的静摩擦前馈 → 共享命令帧（压缩 MIT，RPDO）→ 各关节电机
```

例如，把夹爪的目标设在当前 TCP 沿基座 X 正向 25 mm 处，`ArmModel::plan_to` 对安装后的 TCP 求出目标关节位置，再规划各轴如何同时到达。运行时，`Servo::tick` 按经过的时间采样这条轨迹，用当前编码器读数计算支撑机械臂所需的力矩。即使实际位置还在追赶参考位置，重力补偿仍对应实际姿态。

## 技术栈与依赖

本库采用 Rust 2024 edition，Cargo 包名为 `hex-arm`，代码中以 `hex_arm` 导入。下表列出直接依赖的版本要求，当前解析到的精确版本见锁文件。[Cargo.toml](Cargo.toml) · [Cargo.lock](Cargo.lock)

| 包及版本 | 在本库中承担的工作 |
| --- | --- |
| `hex-arm-dynamics` 0.1.1 | 直接计算 Firefly Y6 的法兰正解和各轴重力矩，支持指定基座重力及在法兰上合并工具与工件。 |
| `fastrand` 2 | 在局部逆解失败后生成可复现的限位内初值。 |
| `urdf-rs` 0.10 | 把 URDF XML 解析为连杆、关节、惯性参数、限位和随动关系。 |
| `serde` 1、`serde_yaml` 0.9 | 用 `Deserialize` 从产品清单读取模型路径、根连杆、末端连杆和关节顺序。 |
| `nalgebra` 0.34 | 用刚体变换和单位四元数表示位姿，用动态矩阵构造雅可比并求解逆运动学。库根也导出 `Isometry3`、`Point3` 和 `Vector3`。 |
| `rsruckig` 3.1 | 用 Ruckig 按模型的实际轴数计算受速度、加速度和跃度约束的连续时间轨迹。 |
| `hex-motor` 0.3.3 | 提供 `MeowMotorManager`、CANopen 节点识别与配置、反馈解码和压缩 MIT 命令编码。与 GUI 共用 crates.io 发布的 0.3.3，避免混用路径版和 registry 版驱动。 |
| `can-transport` 0.1.4 | 提供 `CanBus` 接口、总线能力查询和 CAN/CAN FD 帧。Linux 调试示例通过它的 `socketcan` 后端打开接口。 |
| `tokio` 1、`futures` 0.3 | Tokio 提供异步运行时、超时和伺服定时器。`futures::future::join_all` 用于并发预检或失能多个节点。 |
| `thiserror` 2 | 将 URDF、清单、运动学、轨迹、电机和总线错误统一为 `hex_arm::Error`，批量操作可保留逐节点失败原因。 |
| `async-trait` 0.1（开发依赖） | 在测试中为内存总线实现异步的 `CanBus` 和 `CanRx`。开发构建另外启用 Tokio 多线程运行时，Linux 示例启用 SocketCAN。 |

Firefly 的运行时使用 Rust 库，部署可以沿用现有 Cargo 和 CAN 工具链。轨迹测试使用上游 C++ Ruckig 的时长及中间状态做回归。应用需要环境建模、避障和多段任务编排时，可以在上层接入 MoveIt 2。[Ruckig](https://github.com/pantor/ruckig) · [MoveIt 2](https://moveit.picknik.ai/main/index.html)

## 源码结构

| 文件 | 主要职责与入口 |
| --- | --- |
| [src/lib.rs](src/lib.rs) | 库的公共入口，重导出模型、求解器参数和轨迹类型，定义 `Result` 与 `Error`。本 README 也是 crate 首页文档。 |
| [src/description.rs](src/description.rs) | `Description` 读取模型，内部的 `Tree` 校验拓扑、建立关节索引并计算各连杆的变换。`JointSpec` 保存各轴限值。 |
| [src/model.rs](src/model.rs) | `ArmModel`、`ToolModel` 管理法兰、TCP、工具和载荷，计算正运动学、雅可比与静态重力补偿。 |
| [src/serial.rs](src/serial.rs) | 将校验过的串联主链适配到 `hex-arm-dynamics`，缓存当前工具与工件的合并模型。 |
| [src/ik.rs](src/ik.rs) | 定义 `CartesianTarget` 和 `IkOptions`，实现 `ArmModel::inverse`。 |
| [src/trajectory.rs](src/trajectory.rs) | `plan_to`、`plan_joints` 将起始状态和目标交给 Ruckig，`JointTrajectory` 提供时长与采样接口。 |
| [src/linear.rs](src/linear.rs) | `plan_linear` 生成和校验 TCP 直线运动，`LinearOptions` 指定速度与路径容差。 |
| [src/hardware/gripper.rs](src/hardware/gripper.rs) | GP80 的全宽控制、GR80 的角度控制，以及编码器反馈、到位判断和单独失能。 |
| [src/hardware/mod.rs](src/hardware/mod.rs) | `BusConfig`、`ArmBus` 管理节点和 PDO 配置、会话与反馈检查、工具编码器和显式失能。 |
| [src/hardware/servo.rs](src/hardware/servo.rs) | `AxisControl` 描述各轴标定，`enable_hold` 进入保持，`Servo` 处理目标变更和周期命令下发，`CycleReport` 返回本周期数据。 |
| [src/hardware/firefly_y6_bare.rs](src/hardware/firefly_y6_bare.rs) | 封装直立空载 Firefly Y6 的增益、重力前馈限幅和规划限值，复用通用伺服实现。 |
| [examples/plan.rs](examples/plan.rs) · [examples/commission.rs](examples/commission.rs) | 前者离线规划并输出 TCP 终点误差，后者在 Linux 上配置实际节点并读回 PDO 与 Disabled 状态。 |
| [tests/mechanics.rs](tests/mechanics.rs) · [tests/common/mod.rs](tests/common/mod.rs) | 用内置 URDF 验证力学和规划，包括用解析解核对重力矩、用位姿的数值差分核对雅可比。 |
| [tests/can_runtime.rs](tests/can_runtime.rs) | 用内存 CAN 总线模拟心跳、SDO 和 PDO，覆盖初始化重试、MIT 保持帧、反馈过期、工具反馈与六轴参数。 |
| [tests/products.rs](tests/products.rs) | 使用产品 URDF 检查 GP80 开合、卸载对重力矩的影响，以及裸臂和带夹爪时的 TCP 点到点与直线规划。 |

## 接入项目

```toml
[dependencies]
hex-arm = { path = "../hex-arm" }
# 上层使用 Linux SocketCAN 时启用这个后端
can-transport = { version = "0.1.4", features = ["socketcan"] }
tokio = { version = "1", features = ["macros", "rt-multi-thread", "time"] }
```

电机驱动从 crates.io 解析并由 Cargo.lock 固定；构建不要求同级 `../hex-motor` 源码。离线规划直接调用同步 Rust 接口。真机应用另外选择实现 `CanBus` 的后端，将其作为 `Arc<dyn CanBus>` 传给 `ArmBus::new`。

产品描述可放在任意路径。`Description::from_product_dir` 读取产品目录下的 `model.yaml`。以 `meow-descriptions/products/firefly_y6` 为例，本库使用以下四个字段，`urdf` 路径相对于该产品目录。

```yaml
urdf: urdf/xpkg_urdf_firefly_y6.urdf
root_link: base_link
tip_link: link_6
joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6]
```

`joint_names` 必须恰好列出每个独立关节一次。关节状态、各轴运动限值和硬件标定都按此顺序排列。也可用 `Description::from_file` 或 `from_urdf` 指定根连杆和末端连杆。直接加载 URDF 时，独立关节采用从根连杆逐层遍历的顺序，可用 `ArmModel::joints()` 查看。

## 模型、坐标与工具

所有笛卡尔目标均在机械臂基座坐标系中表达，目标点指当前 TCP。长度用 m，角度用 rad，转动关节力矩用 N·m，移动关节的力用 N。

建模时，库从根连杆开始建立父连杆在前的树，校验父子关系、关节轴、限位、质量与质心。模型支持固定、转动、连续转动和移动关节。主臂的所有活动关节都必须独立且位于基座到法兰的路径上，固定侧支也计入质量。工具有自己的关节树，`mimic` 随动关系可逐级换算为独立关节坐标的倍数与偏移。

| 安装状态 | 用作 TCP 的连杆或变换 |
| --- | --- |
| 裸臂 | URDF 清单中的法兰 `link_6` |
| 安装 GP80 或 GR80 | 从 `link_6` 接到夹爪的 `base_link`，使用夹爪的 `tcp`。示例按产品安装约定传入 `Isometry3::identity()`，使法兰与夹爪根坐标系重合 |
| 其他工具或转接板 | 选该工具 URDF 的末端连杆，传入实际的法兰到工具根坐标系变换。实测 TCP 修正可通过 `ToolModel::set_tcp_offset` 设置 |

GP80 的 URDF 将抓取中心放在自身根坐标系的 +Z 方向 0.13 m。产品清单将此值标为待实测。GP80 的独立坐标 `finger_joint1` 是单侧位移，全闭为零，范围为 0 至 0.03825 m，开口变化为其两倍。另一指和齿轮的姿态来自 URDF 的 `mimic` 关系。安装 GP80 后，机械臂的逆解依然输出六个关节。

GR80 从独立产品目录 `products/gr80` 加载。`ToolModel::gr80(directory, flange_to_root, angle_rad)` 的角度对应 `jaw_joint1`。新旧模型均在 0 rad 全闭，新模型在 −0.266 rad 全开，旧版正行程模型在 +0.6 rad 全开。另一爪 `jaw_joint2` 镜像运动，`gear_joint` 按 URDF 的随动倍率旋转，均由工具模型计算。机械臂按六轴求解夹爪 TCP。GR80 v0.0.1 是试验模型，TCP 沿夹爪根坐标系 +Z 偏移 0.13 m，质量、质心和惯量均为占位值。

### 正运动学与重力补偿

Firefly Y6 的六个转动关节由 `hex-arm-dynamics::ArmDynamics` 建模。`flange_pose(q)` 使用 `link_poses` 的末端结果，`tcp_pose(q)` 叠加工具安装变换、工具姿态和 TCP 修正。`jacobian(q)` 给出基座系下的几何雅可比，前三行对应 TCP 线速度，后三行对应角速度。该雅可比和逆解迭代采用双精度。具有移动关节、固定侧支或非链序关节索引的通用模型继续使用双精度树形计算。

`gravity_effort(q)` 给出平衡当前姿态重力所需的各轴力矩或力。工具树按实测开度计算各连杆质心，再与工件一起换算到法兰系。Firefly 路径调用 `with_tip_payload` 合并质量与质心，调用 `gravity_torque_with` 计算重力矩。安装、拆卸、工件或开度变化时更新模型。`set_payload(mass_kg, com_tcp)` 的质心以当前 TCP 表示。默认重力为基座系 `[0, 0, -9.80665]` m/s²，倾斜安装时可用 `set_gravity` 指定实测方向。拆卸工具会同时清除抓取载荷。

## 逆运动学与轨迹规划

`ArmModel::inverse` 从给定关节姿态出发。`CartesianTarget::Position` 只约束 XYZ，使用雅可比的前三行。`CartesianTarget::Pose` 还将目标与当前姿态的相对旋转转为轴角误差，按 `orientation_weight_m` 加权。求解器用 Cholesky 分解求阻尼最小二乘步长，结合关节限位、回溯线搜索和自适应阻尼更新姿态。先尝试调用方初值，再按需尝试两个靠近关节区间中心的初值和四个可复现的限位内初值。这个策略参考了 TRAC-IK 处理关节限位局部极值的做法，收敛后用公开的 TCP 正解复核误差。默认容差为位置 `1e-5 m`、姿态 `1e-4 rad`，最终未收敛时 `Error::Ik` 携带位置和角度残差。[TRAC-IK 的求解策略](https://moveit.picknik.ai/main/doc/how_to_guides/trac_ik/trac_ik_tutorial.html)

`plan_to` 先用起点关节位置做逆解，再调用 `plan_joints`。已有目标关节坐标时，可以直接调用 `plan_joints`。两者均从 `JointState` 的位置、速度和加速度起步，规划各轴同步到达、末态静止的关节空间点到点运动。笛卡尔目标约束的是终点，中途的 TCP 路径由各关节的同步运动决定。需要让 TCP 沿指定线段移动时，使用 `plan_linear`，几何定义参考 Pilz LIN，平移在基座系走直线，姿态沿两个四元数间的最短转动插值。规划器分段求逆解，交给本地 `rsruckig` 生成连续关节轨迹，检查关节跳变、沿途位置极值、TCP 线速度与角速度上界，并结合速度界校验整段路径的位姿偏差。`LinearOptions` 的默认路径容差为 1 mm 和 0.01 rad。不可达、超出容差或细分预算时返回错误。使用 `plan_stop` 可从给定位置、速度和加速度生成限跃度制动轨迹。环境碰撞与自碰撞检测由上层完成。[Pilz LIN](https://moveit.picknik.ai/main/doc/how_to_guides/pilz_industrial_motion_planner/pilz_industrial_motion_planner.html#the-lin-motion-command) · [MoveIt 笛卡尔路径与关节跳变](https://moveit.picknik.ai/main/api/html/classmoveit_1_1core_1_1CartesianInterpolator.html)

每轴的 `AxisLimits` 指定速度、加速度和跃度（加速度对时间的变化率）。规划取请求值与 URDF 限值的交集，其中加速度还受 URDF 减速度上限约束。Ruckig 算出连续轨迹后，库检查每轴沿途的位置极值，能发现带初速度时的越限过冲。`JointTrajectory::sample(t)` 返回同一时刻所有关节的位置、速度、加速度，超出时长时返回静止终点。[urdf-rs 文档](https://docs.rs/urdf-rs/0.10.0/urdf_rs/) · [Ruckig Rust 接口](https://docs.rs/rsruckig/3.1.2/rsruckig/)

下面的示例挂接 GP80 和工件，规划一次位置目标。将 `products` 指向本机的产品目录。

```rust,no_run
use hex_arm::{ArmModel, AxisLimits, CartesianTarget, Description, IkOptions,
              Isometry3, JointState, Point3, ToolModel};

fn main() -> hex_arm::Result<()> {
    let products = std::path::Path::new("../meow-descriptions/products");
    let mut arm = ArmModel::new(Description::from_product_dir(products.join("firefly_y6"))?)?;
    let gp80 = ToolModel::gp80(products.join("gp80"), Isometry3::identity(), 0.030)?;
    arm.set_tool(Some(gp80));
    // 如已抓取工件，其质心以当前 TCP 为原点。
    arm.set_payload(0.2, Point3::new(0.0, 0.0, 0.03))?;

    let start = JointState::at_rest(&[0.1, -0.5, -0.37, 0.1, -0.2, 0.2]);
    let mut xyz = Point3::from(arm.tcp_pose(&start.position)?.translation.vector);
    xyz.x += 0.025;
    let limits = vec![AxisLimits { velocity: 0.5, acceleration: 1.0, jerk: 4.0 }; arm.dof()];
    let path = arm.plan_to(&start, CartesianTarget::Position(xyz), &limits, IkOptions::default())?;
    let endpoint = path.sample(path.duration_s())?;
    println!("q = {:?}, gravity = {:?}", endpoint.position, arm.gravity_effort(&endpoint.position)?);
    Ok(())
}
```

## CAN 通信与 PDO 初始化

`ArmBus` 通过 CANopen 的 SDO 读写电机对象字典，通过 NMT 切换节点的通信状态。周期数据走 PDO，从电机的角度看，TPDO 发送反馈，RPDO 接收主机指令。`BusConfig::arm_nodes` 的顺序决定每轴在共享帧中的位置。通用配置接受 1～8 个关节节点，`ArmBus::new` 会校验 ID 冲突和总线帧容量。Firefly 六轴的默认配置使用 CAN FD，并启用数据段速率切换（BRS）。

`ArmBus::initialize` 先并发等待所有指定节点的心跳，核对身份，并通过 SDO 读取模式和故障码。所有节点均为 Disabled 且无故障后，主臂首次初始化按 `arm_nodes` 顺序调用 `initialize_many_with_shared_pdo`，工具使用自己的 `pdo_host_id` 单独成组。每组先在 NMT Pre-operational 下并发配置 TPDO 周期、压缩 MIT 量程、RPDO 映射和心跳策略。整组配置结束后，驱动让配置成功的节点进入 NMT Operational，并逐台确认新收到的 TPDO1、TPDO2 和 Disabled 状态。

批次部分失败时，`Error::Batch` 列出失败节点及原因。同一 `ArmBus` 重试时会重新预检所有节点。若部分关节已就绪，其余关节通过 `initialize_with_options` 按原槽位和整臂节点数恢复共享 PDO 映射。`inventory()` 查看识别结果，`node_status(id)` 查看单个设备的状态。初始化成功时记录每个节点的会话和 NMT 版本，后续伺服读取还会核对这些标识、在线状态及两类 TPDO 的新鲜度。

机械臂的 CANopen 节点 ID 按下表分配，表中数值为十进制。

| kind | node-id band |
| --- | --- |
| arm | `1–9` |
| host (controller) | `10` |

Firefly 的关节节点默认为 `0x01–0x06`，主机节点默认为十进制 `10`（`0x0A`）。下表使用 `BusConfig::firefly_y6(Some(0x0F))` 的默认配置，工具使用独立的 PDO 生产者 ID `0x11`。

| 方向（以电机为参照） | COB-ID | 数据与节拍 |
| --- | --- | --- |
| 关节或工具 → 主机，TPDO1 | `0x180 + node` | 输出轴位置、设备时间戳和力矩反馈（千分比），事件定时器 4 ms。 |
| 关节或工具 → 主机，TPDO2 | `0x280 + node` | 模式、故障码和温度，事件定时器 20 ms。 |
| 主机 → 六个关节，RPDO1 / RPDO2 | `0x18A` / `0x28A` | 运动命令每轴 8 字节，六轴共用一帧 48 字节。模式命令每轴 1 字节。 |
| 主机 → 工具，独立 RPDO1 / RPDO2 | `0x191` / `0x291` | 工具节点独立配置。两款夹爪开合均使用带读回校验的 SDO 配置及位置目标，六轴 MIT 指令继续通过主臂 PDO 下发。 |

Firefly 默认启用 `manage_heartbeat`。主机每 50 ms 发送一次心跳（默认 COB-ID 为 `0x70A`）。初始化时，驱动通过 SDO 将主机节点 ID 和 250 ms 超时写入每个关节电机和所选工具电机的 `0x1016:01`。若同一条 CAN 线上已有其他组件管理心跳，可将 `manage_heartbeat` 设为 `false`，保留设备已有的消费者配置。应用负责为同一条 CAN 线分配独占的主站 PDO 标识和心跳生产者。

```rust,no_run
#[cfg(target_os = "linux")]
async fn prepare(joint_units_per_rev: f64, joint_at_encoder_zero: f64)
    -> hex_arm::Result<hex_arm::hardware::ArmBus> {
    use std::sync::Arc;
    use can_transport::socketcan::SocketCanBus;
    use hex_arm::hardware::{ArmBus, BusConfig, ToolEncoder};
    let mut config = BusConfig::firefly_y6(Some(0x0F));
    config.tool.as_mut().unwrap().encoder = Some(ToolEncoder {
        joint_index: 0,
        units_per_rev: joint_units_per_rev,
        offset: joint_at_encoder_zero,
    });
    let mut arm = ArmBus::new(Arc::new(SocketCanBus::open("can0")?), config)?;
    arm.initialize().await?;
    Ok(arm)
}
```

## 运行时重力补偿与运动控制

### 关节标定与使能

CAN 伺服要求主臂采用转动关节，每个关节与一个电机输出轴一一对应。`AxisControl` 将 URDF 关节名绑定到节点 ID，顺序须与模型和 `BusConfig::arm_nodes` 一致。位置换算为 `q_rad = zero_offset_rad + direction × 2π × encoder_rev`，其中 `direction` 取 +1 或 −1。关节方向、零偏和基座安装方向须取自实际安装。Firefly Y6 v2.0.0 将第三轴模型原点转 90°，默认主机 J3 零偏为 0；不能再叠加旧 1.x 使用的 π/2。该坐标约定将电机单圈 ±0.5 Rev 的跨界点移出折叠工作区，避免首次读取之前跨界造成歧义。可用已知姿态和同一时刻读取的编码器值反算安装零偏。

Kp 的输入单位为 N·m/rad，Kd 为 N·m·s/rad。`raw_nm_per_nm` 是实际力矩到驱动器原始力矩单位的比例，可通过 `ArmBus::factory_calibration` 读取设备提供的标定数据。通用 `ArmBus::enable_hold` 使用调用方传入的增益和标定。`enable_hold_limited` 还接受每轴实测工况适用的重力前馈上限（N·m），同时作用于首帧和后续保持与运动。带夹爪或工件时可用这个入口配置各轴限幅。

初始化时，驱动按节点读取并缓存所有主臂电机的出厂标定。SDO 通信失败时，初始化返回失败节点和原因，可在通信恢复后重试。采用出厂力矩系数时，在应用的 `Cargo.toml` 中加入 `hex-motor = "0.3.3"` 以匹配标定结果。下例从当前会话的缓存获取系数，若标定不可用则返回原因。应用也可在使能前为指定轴传入手动系数。重新初始化会重读标定，也可在释放 `Servo` 后调用 `refresh_factory_calibration(node_id)` 更新指定轴的缓存。

```rust,no_run
use hex_arm::{ArmModel, Error, Result, hardware::{ArmBus, AxisControl, Servo}};
use hex_motor::meow_motor::MeowFactoryCalibration;

async fn start_with_factory_calibration(
    bus: &mut ArmBus,
    model: ArmModel,
    mut axes: Vec<AxisControl>,
) -> Result<Servo<'_>> {
    for axis in &mut axes {
        axis.raw_nm_per_nm = match bus.cached_factory_calibration(axis.node_id)? {
            MeowFactoryCalibration::Valid(calibration) => calibration.torque.factor,
            MeowFactoryCalibration::Missing { reason, .. } => {
                return Err(Error::Node {
                    node: axis.node_id,
                    reason: format!("出厂标定不可用（{reason}）"),
                });
            }
        };
    }
    bus.enable_hold(model, axes).await
}
```

`ArmBus::enable_hold` 先用**实测姿态**预装保持目标、零目标速度和重力前馈，再通过模式帧向关节电机请求 MIT 模式。各轴都以新的 TPDO2 确认后，返回借用该总线的 `Servo`。若只有部分关节确认，可以通过 `node_status` 查看，并从 Disabled 与已进入 MIT 的混合状态重试。

主臂关节的编码器读数越过 URDF 上限或下限不超过 `0.003 rad`（约 0.172°）时，伺服取最近的限位作为初始保持目标，并用它计算重力补偿和运动起点。例如，下限为 `-1.57 rad` 时，实测 `-1.5729 rad` 可直接启动，并从 `-1.57 rad` 向内运动。`CycleReport::measured_q` 和到位判断使用实际读数。反馈越界超过容差或读数非有限时，伺服在发送本次控制目标前返回错误。运动目标和轨迹极值仍按 URDF 限位检查。

`ToolNode` 的 `encoder` 字段可绑定一个工具关节，将独立工具电机的实测输出轴转数按 `q = offset + units_per_rev × encoder_rev` 换算。提供此标定后，伺服会在使能、规划和周期更新前刷新工具 TCP 与质心。默认使用建模时传入的工具姿态，也可用 `Servo::set_tool_positions` 提供多关节工具的测量值。两款夹爪都绑定 `joint_index: 0`。GP80 的比例为单指位移（m/rev），对外给出两指全宽。GR80 的比例为单爪角度（rad/rev），零偏为编码器读零时的单爪角度（rad）。方向、比例和零偏取自本机标定。两款夹爪的反馈超过产品行程及一个编码器计数的舍入余量时均返回错误。

### 接入上位轨迹控制器

ROS 2 的关节轨迹控制器或其他外部规划器可以在自己的时钟上插值，在每个执行周期把关节位置、速度直接传给 `Servo::track_reference`。位置以 rad 表示，速度以 rad/s 表示；顺序与 `ArmModel::joints()` 一致。每条 `ExternalReference` 带进程内单调时钟 `std::time::Instant` 表示的截止时间。循环可以在截止前通过 `tick()` 重发该样本。过期会返回错误，应用在该错误或通信故障时执行自己的停机策略。

- 用 `identify_arm()` 获取按关节顺序排列的 CAN 身份，核对安装标定的序列号后调用 `initialize()`。活动与禁用状态都可通过 `checked_node_status(id)` 获取同一会话内有效的两类 PDO、时间戳、扭矩千分比和温度。故障排查可通过 `node_status(id)` 读取原始快照。
- 通过 `enable_external()` 以实测姿态预加载静止首帧，并同时指定各轴重力比例、前馈上限及编码器边界容差。后续样本可指定关节 Kp/Kd。前馈为 `None` 时库根据实测反馈计算补偿；`Some` 表示上层给出的完整物理前馈力矩（N·m）。
- 让一个工作任务持有 `Servo` 并按周期调用。结束时释放其借用，再调用 `ArmBus::shutdown()`。成功返回表示已确认各轴失能、移除本次安装的心跳消费者，并关闭主站心跳。若失能确认失败，停止本会话的心跳以触发设备端看门狗，并保留已配置的消费者，可重试失能与清理。每个实机安装需验证共享压缩 MIT 的增益、量程、力矩上限与跟踪误差。

### 目标更新与伺服周期

接入上位机 GUI 时，可以让一个后台控制任务持有 `ArmBus` 和借用它的 `Servo`。界面向该任务发送操作命令，从 `CycleReport` 读取实测关节位置和速度，通过 `at_goal(tolerance)` 判断到位。后台按控制周期持续调用 `tick()`（示例为 4 ms），包括等待下一条界面指令和终点保持期间。

1. `Servo::move_joints`、`move_to` 与 `stop` 从实测关节位置、速度和当前命令的参考加速度起步。反馈速度由底层根据相邻的有效位置与设备时间戳估算。`move_to(..., period).await` 在后台求终点逆解，期间按传入周期继续跟踪当前命令。求解完成后，驱动复核工具 TCP 变换并重新读取起点。新轨迹通过关节限位和 PDO 量程检查后才替换当前命令。规划失败或取消时，后续 `tick()` 继续执行原命令。
2. `Servo::tick` 检查各轴仍处于 MIT 模式，按单调时钟采样当前命令，并用实测关节位置计算重力前馈。主机将参考位置、速度、Kp、Kd 和前馈力矩换算到电机单位，按各轴的 8 字节槽拼成一帧发送。速度和前馈力矩按各自量程限幅，位置或增益超出编码量程会返回错误。
3. 应用可以自行调用 `tick`，也可以用 `run_until(period, predicate)` 周期运行。Tokio 定时器跳过错过的节拍，轨迹按实际经过的时间推进。到达轨迹结束时间后转入终点保持，后续每次 `tick` 继续更新重力补偿。

```rust,no_run
use std::time::Duration;
use hex_arm::{ArmModel, AxisLimits, CartesianTarget, IkOptions,
              hardware::{ArmBus, AxisControl, Servo}};

async fn start(bus: &mut ArmBus, model: ArmModel, axes: Vec<AxisControl>)
    -> hex_arm::Result<Servo<'_>> {
    bus.enable_hold(model, axes).await
}

async fn track(servo: &mut Servo<'_>, target: CartesianTarget, limits: &[AxisLimits])
    -> hex_arm::Result<()> {
    let cycle = Duration::from_millis(4);
    servo.move_to(target, limits, IkOptions::default(), cycle).await?;
    let report = servo.run_until_settled(cycle, Duration::from_secs(10),
                                        hex_arm::hardware::GoalTolerance::default()).await?;
    println!("计划终点 {:?}，实测 {:?}", report.reference.position, report.measured_q);
    Ok(())
}
```

`CycleReport::at_trajectory_end` 表示参考轨迹已走完或当前正在保持。首次成功发送终点参考帧后，每个关节都须上报新的 TPDO1，本周期报告的 `has_endpoint_feedback` 才为真。`at_goal` 和 `run_until_settled` 还要求这些样本的位置误差与速度均在容差内。初始保持和零时长轨迹也需要各自的新样本。

位置反馈的有效期为 TPDO1 配置周期的三倍，最长 200 ms，默认 4 ms 周期对应 12 ms。任一轴的位置反馈过期时，当前 `tick` 和到位等待返回该节点的错误。TPDO2 模式反馈按独立的状态超时检查。反馈持续有效但到位等待到期时，返回 `Error::MotionTimeout`。上述情况都不会自动失能主臂。应用可在反馈恢复后继续调用 `tick`，或显式调用 `ArmBus::disable_arm` 释放主臂关节。

需要平滑减速时，可发出 `stop(limits)` 并继续运行伺服直至实测停稳。`commanded_velocity_rad_s` 给出编码前的限幅速度，`requested_gravity_nm` 和 `commanded_gravity_nm` 分别给出模型重力矩与实际下发的重力分量。

### 静摩擦补偿与手拖

主臂关节只要有完整的出厂摩擦标定，就会自动在轨迹起步和换向时使用正、反向静摩擦值。参考速度越过死区、参考位置沿同向领先于实测位置，且关节仍在低速区时，伺服沿计划方向渐增加力。实测速度升高后助力衰减，达到退出速度或单次助力超时时结束。持续卡住的同向轨迹只尝试一次。使能预装、普通保持、轨迹终点和 `stop()` 制动时摩擦项为零。没有摩擦标定的轴仍可使用原有重力前馈与 PD 控制。

两个出厂幅值 `static_pos_raw_nm`、`static_neg_raw_nm` 都是正数，单位为电机命令域 N·m。驱动先按安装方向选择正向幅值或取负的反向幅值，再直接加到已换算的重力项。重力优先，合成前馈仍受原每轴上限与 PDO 量程约束。可用 `servo.commanded_friction_nm()` 和 `servo.commanded_feedforward_nm()` 查看最近一次成功发送的摩擦分量与合成值，两者均以关节侧物理 N·m 表示，取量化前的数值。

`enable_hand_guiding_with_gravity_scale` 以零位置刚度、零目标速度、调用方指定的 Kd 和实测姿态重力前馈进入手拖。GUI 的“零重力拖动”默认采用编码器微动作为意图来源。需要操作者先推动关节，伺服才会依据连续两次同向位移和速度确认方向。停止、反向或反馈中断会撤销当前助力意图。可以从夹爪接口继续操作工具，主臂要执行轨迹时重新进入位置控制。

若有独立的外力测量，上层可在手拖中选择 `HandGuidingSource::ExternalTorque`，按关节顺序传入操作者施加的有符号力矩（N·m）和采集时的单调时钟时间。持续更新越过死区的外力可触发一次零速起动助力；松手时传零，旧样本自动过期。以下是外部传感器每出一组新样本时的调用方式。

```rust,no_run
use std::time::Instant;
use hex_arm::{Result, hardware::{HandGuidingSource, Servo}};

async fn hand_guiding_sample(
    servo: &mut Servo<'_>, sampled_at: Instant, joint_torques_nm: &[f64],
) -> Result<()> {
    servo.set_hand_guiding_source(HandGuidingSource::ExternalTorque)?;
    servo.set_external_joint_torques(sampled_at, joint_torques_nm)?;
    servo.tick().await?;
    Ok(())
}
```

应用应持续按控制周期调用 `tick()`，包括等待传感器下一次采样期间。默认助力峰值为出厂幅值的 25%，渐增时间 30 ms，单次最多 200 ms。方向速度死区为 0.01 rad/s，退出速度为 0.05 rad/s，位置死区为 0.003 rad。外力矩死区为 0.1 N·m，样本有效期为 50 ms。可通过 `set_friction_options(node_id, FrictionOptions { .. })` 逐轴调节，`scale = 0.0` 可用于同一轴开关补偿的对比。上述默认值需结合本机负载和实测起步表现验收。

200 ms 时限由持续运行的伺服周期执行。位置反馈过期时，`tick()` 清除主机侧助力意图并返回错误，本次不发送 RPDO。此时电机上最后一帧的实际保持时间取决于设备的命令超时配置。

### 带夹爪执行直线和开合

裸臂启动时用 `BusConfig::firefly_y6(None)`。接上夹爪电机后，用包含工具节点和编码器标定的配置初始化总线。已装夹爪的机械臂应在使能前用 `ArmModel::set_tool(Some(tool))` 装入工具质量，使第一个保持帧也能补偿夹爪。已使能的通用 `Servo` 可以在保持状态下通过 `set_tool` 更新安装模型。六个主臂关节的顺序始终相同。

下面的函数接收已装 GP80 并已进入 MIT 保持的 `Servo`。真机接口 `move_linear` 要求机械臂处于保持状态且已确认到位。规划完成后还会复核起点和工具变换。直线规划期间和等待夹爪应答期间，库按传入的周期继续更新主臂。

GP80 和 GR80 使用独立电机的 Profile Position 模式。每次命令都读取设备当前模式和转矩上限。降低上限时，先写入并读回较低值，再设置速度、加减速度和目标位置。提高上限时，先确认位置模式并读回新目标，再写入并读回较高值。转矩上限以驱动器千分比表示，指尖夹持力需要机构和实物标定。

若取消夹爪命令，已发出的写入仍可能生效，夹爪可能继续向已接受的目标运动。重试时再次调用命令接口，驱动会按设备实际状态完整下发。需要释放工具时可显式调用 `disable_gripper`。

```rust,no_run
use std::time::Duration;
use hex_arm::{AxisLimits, IkOptions, Isometry3, LinearOptions, Result,
              hardware::{GoalTolerance, GripperLimits, GripperTarget, Servo}};

async fn approach_and_close(servo: &mut Servo<'_>, target: Isometry3<f64>,
                            axes: &[AxisLimits], grip: GripperLimits) -> Result<()> {
    let cycle = Duration::from_millis(4);
    let timeout = Duration::from_secs(10);
    let settled = GoalTolerance::default();
    let open = servo.command_gripper(GripperTarget::Open, grip, cycle).await?;
    servo.wait_gripper(open, 0.0005, 0.002, cycle, timeout).await?;

    servo.run_until_settled(cycle, timeout, settled).await?;
    servo.move_linear(target, axes, IkOptions::default(), LinearOptions::default(), cycle).await?;
    servo.run_until_settled(cycle, timeout, settled).await?;

    servo.command_gripper(GripperTarget::Closed, grip, cycle).await?;
    Ok(())
}
```

`GripperTarget::Width(0.030)` 指定 30 mm 全宽。闭合时遇到工件，实际开口可能大于零。`gripper_state()` 可读取实测宽度、速度和电机力矩，`wait_gripper` 等待指定宽度与速度容差，到期返回 `Error::GripperTimeout`。应用确认已抓住工件后调用 `set_payload` 写入工件质量与质心，继续按周期调用 `tick`。拆卸时在主臂保持且已放下工件后，先 `disable_gripper(cycle).await?`，再 `set_tool(None)?` 并断开工具，随后使用法兰 TCP。工具断电重连要重新初始化 CAN 会话。释放 `Servo` 后，也可通过 `ArmBus::disable_tool` 单独失能工具。

### GR80 单爪角控制

使能前按下面的例子挂接 GR80，再用已标定的工具节点执行开合。`Gr80Target::Open` 和 `Closed` 按挂载模型的行程方向选择端点，`Angle` 可指定行程内的角度。`Gr80Limits` 使用 rad/s、rad/s² 和电机转矩千分比。`gr80_state()` 返回实测角度、角速度、转矩千分比和模式。`wait_gr80` 以角度和角速度判断到位，超时返回 `Error::Gr80Timeout`。拆卸沿用 `disable_gripper`。

```rust,no_run
use std::{path::Path, time::Duration};
use hex_arm::{ArmModel, Isometry3, Result, ToolModel,
              hardware::{Gr80Limits, Gr80State, Gr80Target, Servo}};

fn mount_gr80(arm: &mut ArmModel, products: &Path) -> Result<()> {
    let tool = ToolModel::gr80(products.join("gr80"), Isometry3::identity(), 0.0)?;
    arm.set_tool(Some(tool));
    Ok(())
}

async fn open_jaw(servo: &mut Servo<'_>, limits: Gr80Limits) -> Result<Gr80State> {
    let cycle = Duration::from_millis(4);
    let target = servo.command_gr80(Gr80Target::Open, limits, cycle).await?;
    servo.wait_gr80(target, 0.005, 0.02, cycle, Duration::from_secs(3)).await
}
```

### Firefly Y6 裸臂参数

直立安装、法兰空载时，可通过 `hardware::firefly_y6_bare` 选用 ROS 2 替换臂的 Meow MIT 部署参数。基座系重力为 `[0, 0, -9.81]` m/s²，六轴均使用 URDF 模型计算的完整重力矩，再按各轴限幅。

| 关节侧参数 | J1 | J2 | J3 | J4 | J5 | J6 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Kp（N·m/rad） | 100 | 100 | 150 | 110 | 80 | 80 |
| Kd（N·m·s/rad） | 15 | 15 | 15 | 15 | 15 | 15 |
| 重力前馈幅值上限（N·m） | 0.2 | 5 | 5 | 1 | 0.2 | 0.1 |

首个保持帧及后续每个伺服帧，都取按本机标定换算的前馈上限与 PDO 量程的交集。`CycleReport` 中的力矩均为量化前的关节侧数值。压缩 MIT 帧中的 Kp、Kd 等于对应关节增益乘以 `raw_nm_per_nm × 2π`，所选 PDO 量程须能容纳这两个值。PD 力矩额度沿用设备配置。

六轴部署规划上限为 **2.010619 rad/s、0.9375 rad/s²**。裸臂模型同时将速度和加减速度约束到硬件参数 **2.234021 rad/s、1.256637 rad/s²** 与 URDF 限值的交集。调用方为 Ruckig 提供每轴跃度（rad/s³）。源仓库将这组较高的动态限值标为待实机复测。

使用 `BusConfig::firefly_y6(None)` 初始化总线，然后将本机六轴的方向、零偏和力矩标定按 J1～J6 顺序传入。零偏须对应当前使用的 URDF，ROS 2 的 v2 描述满足 `q3_v2 = q3_v1 - 1.57 rad`。带夹爪时使用前面的工具模型和通用 `ArmBus::enable_hold` 入口。

要限制电机内部合成的总输出力矩（PD 力矩与前馈力矩之和），在创建 `ArmBus` 时按 **CAN 节点 ID 1～6** 传入上限。取值为各电机峰值力矩的千分比 `0..=1000`。例如，`&[(0x02, 250), (0x05, 100)]` 将 J2 和 J5 分别限制在各自峰值的 25% 和 10%。未列出的电机沿用设备设置。`initialize()` 在 PDO 就绪且电机仍处于 Disabled 时，写入并回读每个指定节点的 `0x4572:00`。读写失败会返回节点 ID，排除故障后可重试初始化。要更改上限，需在失能后用新配置重新创建并初始化总线。

```rust,no_run
use hex_arm::{CartesianTarget, Description, IkOptions, Result,
              hardware::{ArmBus, BusConfig, Servo, firefly_y6_bare as bare}};

async fn prepare_bare(transport: std::sync::Arc<dyn can_transport::CanBus>, limits_by_id: &[(u8, u16)])
    -> Result<ArmBus> {
    let mut bus = ArmBus::new_with_arm_torque_limits(transport, BusConfig::firefly_y6(None), limits_by_id)?;
    bus.initialize().await?;
    Ok(bus)
}

async fn start_bare(bus: &mut ArmBus, description: Description, calibration: [bare::AxisCalibration; 6])
    -> Result<Servo<'_>> {
    bare::enable_hold(bus, description, calibration).await
}

async fn move_bare(servo: &mut Servo<'_>, target: CartesianTarget, jerk_rad_s3: [f64; 6]) -> Result<f64> {
    let cycle = std::time::Duration::from_millis(4);
    servo.move_to(target, &bare::planning_limits(jerk_rad_s3), IkOptions::default(), cycle).await
}
```

参数来源为 `hex-arm-ros2` 的 `docs/meow_replacement_deployment_cn.md`、`docs/commissioning_evidence/2026-09-29-can2-meow-upgrade.md` 和 `src/hex_arm_moveit_config/config/joint_limits_deployment.yaml`。

## 本地验证

在 `hex-arm` 目录运行以下命令。力学测试使用内置 URDF，CAN 运行时测试使用内存总线。构建依赖就绪后，两者均可离线执行。README 中标记为 `rust,no_run` 的 Rust 示例也会随文档测试进行编译检查。

```bash
cargo test --locked
```

要运行产品模型回归测试，将 `HEX_ARM_PRODUCTS` 指向含有 `firefly_y6`、`gp80` 和 `gr80` 的产品描述目录。

```bash
export HEX_ARM_PRODUCTS=../meow-descriptions/products
cargo test --locked -- --include-ignored
```

离线规划示例读取外部产品描述。将 `products` 设为本机的实际路径，可分别检查裸臂、GP80 和 GR80 的轨迹时长、关节终点、TCP 位姿残差和起点重力矩。

```bash
products=../meow-descriptions/products
cargo run --locked --example plan -- "$products/firefly_y6"
cargo run --locked --example plan -- "$products/firefly_y6" "$products/gp80"
cargo run --locked --example plan -- "$products/firefly_y6" "$products/gr80"
```

Linux 真机示例通过已配置的 SocketCAN 接口实际写入 PDO 配置，并读回各节点的反馈周期、COB-ID、编码器位置及 Disabled 状态。此处包含六个关节和节点 `0x0F` 的夹爪，省略最后一个参数时只配置六个关节。

```bash
cargo run --locked --example commission -- can0 0x0f
```
