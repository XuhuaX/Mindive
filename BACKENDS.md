# Mindive 后端接入

每个进程只服务一个后端，浏览器没有切换到真机的开关。分别启动不同端口的进程即可并行使用。页面读取 `GET /api/status` 中的 `backend`，根据 `key`、`label`、`kind`、`operations` 和 `stream` 决定显示内容。HTTP 控制入口和遥控监听器也在服务端检查权限。

## 新增仿真器

1. 在 `backends/` 创建模块。用 `Profile` 声明支持的操作，默认没有控制权。仅在自己模块里导入具体仿真 SDK。
2. 参考 `backends/mujoco_x5.py`，通过 `Console(profile, task)` 注册任务。调用 `console.serve()` 后将 `Simulation` 传给 `console.attach()`。控制回调在执行循环内运行。MuJoCo 在工作线程推进物理，主线程从最近的快照生成图像。
3. 在 `mindive.py` 添加启动入口和测试。需要上游脚本初始化的环境可参考 `studio.sh` 和 `gpu.py`。
4. `advance(action)` 推进一个控制周期，`reset()` 恢复初始状态，`jog(command)` 下发目标并推进一个周期。周期长度由 `dt` 指定，单位秒。速度指令中的 `delta` 已按周期积分，前三项为米，后三项为弧度。
5. `capture(tick)` 返回相机名到 `(MIME 类型, 图像字节)` 的映射。用 `console.update(arms=..., simTime=...)` 发布遥测。当前可操作界面采用 left、right 双臂，六关节角度单位度，position、tcp、gap 单位毫米，opening 为开度百分比。HTTP 图像可用自定义相机名。异步渲染时 capture 可返回 None，渲染线程须用 console.publish 同批提交图像、epoch、深度和投影。深度标定格式为 (depth, K, T, table_z)，单位米。
6. 可选 `completed()` 决定任务结束时间。声明 studio 操作时，默认通过 feedback 接入 X5 的跟踪器，或提供 route_factory 创建专属执行器。执行器提供 command、step、info、busy、paused 和双臂状态。MuJoCo 的实现见 backends/mujoco_route.py。未声明 studio 的后端不会加载规划器。

## ROS 2 设备监控

在已加载 ROS 2 环境、能导入 rclpy 和 sensor_msgs 的 Python 中启动。使用已配置好的 ROS 域和话题。每个 --camera 对应一路 JPEG 格式的 CompressedImage。

```bash
python mindive.py ros2 --port 8991 --joints /joint_states \
  --camera /camera/image_raw/compressed
```

打开 http://127.0.0.1:8991/ 。页面按 JointState.name 显示原始 position 值，未假设关节类型。关节消息超过两秒未到会显示设备离线，图像独立更新。此适配器不发布动作目标、不调用机器人服务、不启动摇杆服务器。选择设备监控不等于获得控制权。

真机运动控制尚未实现。后续应按具体机器人、控制器、关节约束、坐标系、使能方式、看门狗和独立急停设计专用驱动，单独验证后再开放动作接口。
