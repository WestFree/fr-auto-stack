# FR5 当前位姿的只读 RViz 预览

## 一键启动

```bash
cd {{REPO_ROOT}}
./run_live_preview.sh
```

RViz 会显示机器人模型、已测底座包络和地面。`live:=true` 时由项目内的
`tools/fr5_joint_stream/fr5-joint-stream` 以默认 10 Hz 读取 FR5 六个关节角，
经 `fr5_live_joint_bridge` 发布 `/joint_states`，再由
`robot_state_publisher` 更新整条 TF 和机器人姿态。

读取器只调用 `RPC`、`GetActualJointPosDegree` 和 `CloseRPC`。它不调用
`Mode`、`RobotEnable`、`ServoMoveStart`、`MoveJ`、`MoveL`、`SetToolDO`
或其他写入接口，不会使能或移动机械臂。

## 运行前提

- 电脑已通过网线连接到 FR5 控制器，且 `192.0.2.2` 可达。
- 不要同时运行 `ros2_control` 真实硬件插件、`arm_control` 通信服务或其他
  占用 Fairino RPC 的程序；Fairino RPC 为独占连接。
- 该预览用于读取和标定周边碰撞物位置，不替代现场急停和示教器监护。

如果机械臂暂时未连接，可以断开节点网络后先验证 RViz 中的模型；连接恢复后
桥接节点会自动重试。若需离线拖动关节滑块：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=137 ROS_LOCALHOST_ONLY=1
ros2 launch fr_auto_stack_task site_preview.launch.py
```

## 场景数据的唯一来源

现场测量值写入 `config/site/single_bottle_scene.yaml`。当前工位物体已全部
补齐；后续测量或补充的障碍物同样写入该文件，实时预览节点会显示，正式场景
加载会拒绝仍为空值的条目。

## 夹爪安装偏航

`base_link → flange` 的姿态来自实时关节角与 FR5 运动学链，和控制器法兰姿态
一致。夹爪物理外形相对法兰的安装偏航约 `+46.6°`（绕 `flange +Z`；法兰朝下
时在俯视图中表现为顺时针约 `46.6°`），取值来自站点任务参数
`closing_axis_tool_deg`。站点 URDF 的夹爪连杆、夹指和碰撞包络均按该角度
放置；`gripper_tcp` 坐标轴保持与 `flange` 同姿态，任务目标姿态仍由
`closing_axis_tool_deg` 单独表达，不能在两处重复叠加。
