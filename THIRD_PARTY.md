# Mindive 第三方组件

- [SuperServo](https://github.com/JIAjindou/SuperServo) 提供轨迹规划和 X5 参考代码。Mindive 在 studio.py 中适配了 Isaac Sim 的动作执行和反馈，在 index.html 中实现了网页交互。保留 [规划器许可证](superservo/LICENSE)、[声明](superservo/NOTICE)、[X5 许可证](x5/LICENSE) 和 [声明](x5/NOTICE)。
- x5/ 为参考代码与模型。X5A URDF、STL 和机器人配置来自 [RoboDojo 数据集](https://huggingface.co/datasets/RoboDojo-Benchmark/RoboDojo/tree/7289160159f99f9a65d3dc56921b053e14676326/Assets/Robots/x5)，沿用上游 Apache-2.0 许可。
- [NippleJS](https://github.com/yoannmoinet/nipplejs) 0.10.2 提供虚拟摇杆，保留 [MIT 许可证](vendor/LICENSE)。

Mindive 对 SuperServo X5 的 control.py、task.py、x5_live.py 增加了包导入支持、MuJoCo 质量矩阵 API 兼容和相机配置入口。backends/mujoco_route.py 根据上游 x5_session.py 的双臂采样、速度调整和在线编辑逻辑适配 Web 会话。

Mindive 在 `x5/challenges.py` 中调整了管件插装工位、翻转工装和评分逻辑，并在 `x5/control.py` 与 `x5/x5_live.py` 中接入工装控制和双臂准备姿态。
