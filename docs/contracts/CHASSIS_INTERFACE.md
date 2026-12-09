# 统一底盘接口契约（chassis abstraction）

> 分流说明：本分支 `feature/chassis-abstraction-fleet` 在保留重定位与导航全链的前提
> 下，做了两件模块化改造：**底盘通讯收敛为单一契约 topic（由底盘侧适配）** 与
> **TF 模型外置为布局 YAML**，并按 Mangersoftware（调度平台）的 rosbridge 契约补齐
> 了任务/遥测接口。

## 1. 契约话题与服务

| 接口 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `/agt/chassis/cmd_vel` | `geometry_msgs/Twist` | 栈 → 底盘 | **唯一**运动命令出口；已经过 `cmd_vel_guard` 限幅、限加速率、定位 fail-closed 与急停锁存 |
| `/agt/chassis/status` | `agt_robot_interfaces/ChassisStatus` | 底盘 → 栈 | 电池、急停、控制模式、底盘类型；遥测与平台层只读这一条 |
| `/agt/e_stop` | `std_srvs/Trigger` | 操作员 → 栈 | 软件急停**锁存**；锁存期间输出恒零 |
| `/agt/e_stop/reset` | `std_srvs/Trigger` | 操作员 → 栈 | 解锁；恢复后必须收到全新命令（不重放旧意图） |
| `/agt/e_stop/state` | `std_msgs/Bool`（latched） | 栈 → 全体 | 当前锁存状态 |
| `/agt/control/mode` | `std_msgs/String`（latched） | 栈 → 全体 | `navigation` / `manual`；`cmd_vel_guard` 为唯一权威 |
| `/agt/fleet/telemetry` | `agt_robot_interfaces/FleetTelemetry` | 栈 → 平台 | 2 Hz 聚合遥测；Mangersoftware 经 rosbridge **只订阅这一条** |

任务/定位服务（Mangersoftware 另一侧）：

- `/agt/mission/load`（`LoadMission`）：校验 mission YAML 后落地到
  `mission_upload_dir`，返回机器人本地绝对路径；
- `/agt/task/start`（Trigger）、`/agt/task/pause`（**SetBool**，true=暂停，
  false=继续）、`/agt/task/cancel`（Trigger）；
- `/agt/localization/relocalize`（Trigger）；
- 工具执行：`/agt/tool/execute`（`ExecuteTool` action，按类别实现）；
- 错误码约定：400 取消、500 急停锁存、1000 导航失败、1100 静止检测超时、
  1200 定位保持超时、1300/1301/1302 工具失败/服务不可用/目标被拒。

## 2. 新底盘接入步骤（栈不动，底盘来适配）

1. **写一个适配器节点**（参考 `agt_chassis_adapters/bunker_chassis_adapter.py`）：
   - 订阅 `/agt/chassis/cmd_vel`，翻译成厂商协议（如 `/mux/cmd_vel`）；
   - 固定频率重发（厂商看门狗），`command_timeout_sec` 内无新命令或急停锁存时
     发布零速；
   - 发布 `/agt/chassis/status`（电池未知填 -1；厂商急停并进 `e_stop`）。
2. **写布局 YAML**（见第 3 节），指向你的底盘标定值。
3. **替换入口 include**：现场入口 `rviz_field_demo.launch.py` 里的
   `bunker_chassis_adapter.launch.py` 换成你的适配器 launch；传感器会话用
   `sensor_session.launch.py chassis_layout_file:=<你的布局.yaml>`。
4. **验收**：`ros2 topic echo /agt/chassis/status` 有数据；触发 `/agt/e_stop`
   后底盘恒零且 `/agt/e_stop/state` 锁存；解锁后无旧命令重放；定位失锁后底盘
   在 0.75 s 内停。

## 3. TF 外置：底盘布局 YAML

```yaml
layout_id: my_chassis
frames:                       # 全部为 parent -> child 的静态变换
  - parent: base_link
    child: livox_frame
    xyz: [0.0, 0.0, 0.30]     # 米
    rpy_deg: [0.0, -12.0, 0.0]  # 度
```

约束：

- 只描述 `base_link` 下的传感器/执行器安装位姿；**不要**与
  `tracked_chassis_description` URDF 链同时启用（重复父帧会破坏 TF）；
- 该链是 Batch-LIO `body→base_link` 推导、重定位安装转换、障碍点云变换的
  **唯一**来源；数值错误会静默污染下游全部位姿；
- 换布局 = 换文件，不改代码。

## 4. 与 Mangersoftware 的对接面

```
rosbridge (:9090, rosbridge_lan.launch.py)
  ├─ 订阅 /agt/fleet/telemetry                （唯一遥测入口）
  ├─ 调用 /agt/mission/load → /agt/task/start （YAML 任务下发与启动）
  ├─ 调用 /agt/task/pause(SetBool) / cancel / e_stop / relocalize
  └─ 前端用 WS 快照 + 增量；机器人侧无需任何 Node.js 依赖
```

任务 YAML（`mission_schema.py`）已支持 Mangersoftware 的 `transit` 与 `tool`
块：transit 航点只在导航中穿行（不停车、不抓拍）；`tool` 块在停车稳定后经
`ExecuteTool` action 执行，必选工具失败即按 130x 错误码中止任务。
