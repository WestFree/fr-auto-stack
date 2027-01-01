# FR5 只读关节流

本工具用于把 Fairino FR5 当前六轴关节角以 JSON 行实时输出，供 RViz 预览节点
转换成 ROS 2 `sensor_msgs/msg/JointState`。它只执行以下 SDK 调用：

```text
RPC(ip)
GetActualJointPosDegree(0, joints)
CloseRPC()
```

不调用 `Mode`、`RobotEnable`、`ServoMoveStart`、`MoveJ`、`MoveL`、`SetToolDO`
或其他写入接口，因此不会使能、移动机械臂或驱动夹爪。

## 使用限制

- Fairino RPC 是独占连接。不要在本工具运行时同时启动 `ros2_control` 真实硬件
  插件、`arm_control` 通信服务或其他 Fairino SDK 控制进程。
- 该工具只负责显示当前关节角，不替代现场急停、示教器监护和安全规程。
- 如果控制器网络未连接，工具会输出 `{"ok":false,...}` 并以非零码退出；
  RViz 桥接节点会自动重试。

## 命令行

启动器在源码变化或二进制不存在时会自动编译：

```bash
cd {{REPO_ROOT}}
./tools/fr5_joint_stream/fr5-joint-stream --ip 192.0.2.2 --rate-hz 10
```

仅查看 RViz 实时姿态时无需直接运行本工具，执行项目根目录的
`./run_live_preview.sh` 即可；ROS 桥接节点会自动启动和重试本工具。

正常输出每行一个 JSON 对象：

```json
{"ok":true,"joints_deg":[-64.9225,29.3838,-9.27072,-112.184,-89.5327,-71.4683]}
```

也可以显式编译：

```bash
./tools/fr5_joint_stream/build.sh
```

构建脚本不内置 SDK 路径，必须通过环境变量 `FAIRINO_SDK_ROOT` 指定 SDK 根目录。
