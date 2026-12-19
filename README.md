# Mindive

Mindive 是基于 RoboDojo 和 NVIDIA Isaac Sim 的双臂仿真 Web 控制台。通过四路相机观察 ARX X5 双臂，使用点动、双摇杆或 SuperServo 三维航点完成 Stack Blocks 任务。

[控制台](http://127.0.0.1:8791/) · [Skydive 操作提示](SKYDIVE.md) · [第三方组件](THIRD_PARTY.md)

## 本地预览

使用 Python 3.11 在项目根目录执行。演示模式提供模拟画面，完整物理交互需要 GPU 环境。

```bash
python -m pip install -r requirements.txt
python -m unittest discover
WEB_PORT=8791 STICK_PORT=8793 python server.py
```

## GPU 部署

先在 Linux GPU 主机安装 RoboDojo、XPolicyLab、Isaac Sim 和任务资产，激活其 Python 环境，确认可运行 RoboDojo 的 X5 任务。将下方路径替换成 RoboDojo 的实际位置。configure_depth.py 会在 env_cfg 下生成相机和机器人配置。

```bash
export ROBODOJO_ROOT=/path/to/RoboDojo
export MINDIVE_ROOT="$PWD"
python -m pip install -r requirements.txt
(cd "$ROBODOJO_ROOT" && python "$MINDIVE_ROOT/configure_depth.py")
bash studio.sh
```

在同一环境的另两个终端中分别运行视频与遥控补偿服务。

```bash
BROWSER_PORT=8791 WEB_PORT=8791 VIDEO_PORT=8792 python video.py
```

```bash
BROWSER_PORT=8791 STICK_PORT=8793 BRIDGE_PORT=8794 python stick_bridge.py
```

本机配置好 SSH 主机别名后运行 `bash tunnel.sh my-gpu`，再打开 http://127.0.0.1:8791/ 。8791 提供网页和 API，8792 传输视频，8793 提供摇杆控制，8794 处理遥控延迟。

## 双摇杆遥控

在仿真暂停、无执行中路线时选择操作臂。左杆为场景 XY，右杆上下升降、左右偏航，按住俯仰或横滚按钮可叠加旋转。松杆或 Esc 停止对应运动，夹爪目标保持。抓取前建议用精细档。摇杆经过中心死区和非线性映射，每个仿真步只读取最新速度，8794 只转发新输入，拒绝未签发、重复、松杆前及往返超过 320 ms 的旧时间戳。仿真端本地心跳有效期为 240 ms，从浏览器所用的原始心跳签发算起最多 420 ms。正常松手时主动停止，真正超时需重新推杆。8794 不可用时页面可回退到 8793 直连。悬停摇杆状态可查看实际通道。正在执行的仿真步仍会完成，显示延迟受渲染和网络影响。

勾选手柄模式后使用浏览器标准映射手柄，回中并松开 LB 后，按住 LB 操作双杆。回中后按 LB+A 闭合、LB+B 张开。切臂、调速和重置仍使用页面按钮。

## SuperServo 执行速度

在 [8791 控制台](http://127.0.0.1:8791/) 切换到 SuperServo。RTF 显示本轮动作累计仿真时间除以执行时间的估算值，不计入手动暂停、提交规划和网络传输。鼠标停留可查看每步计算时间和每次四路采集时间。Speed × 只改变轨迹的规划时长。

控制间隔仍为 40 ms，每步包含 10 个 4 ms 的物理子步。双臂使用同一物理子步内的关节快照，继续调用 RoboDojo 夹爪限速器，合并目标传输。每次进入下一个物理子步都会使快照失效。保留 0.8 mm 到点判定，连续执行时降低画面采集频率并并行编码四路 JPEG。暂停和整条路线结束会刷新画面。渲染仍占用仿真线程。

4090 单次对照测试（同种子、右臂 Ready、Speed × 1，直接在服务器请求，不计浏览器网络延迟）。每行数据均为整条路线的实际耗时和最后一个点的三维距离误差。

| 路线 | 旧版 | 优化版 | 两版末端误差 |
|---|---:|---:|---:|
| 空载往返 | 9.021 s | 6.357 s | 0.439 mm |
| 空载闭合后张开 | 11.650 s | 7.492 s | 0.221 mm |

依次执行的两条路线如下，每段代码单独提交。

```
180 -240 155 0.8 stop
140 -270 125 0.8 stop
```

```
150 -260 135 0.4 close
140 -270 125 0.4 open
```

## 控制台连接

控制台默认使用 448 × 336 四路预览。SuperServo 的「高清」可切换为全分辨率 RGB，带宽不足时建议关闭。两种模式均通过同帧原始深度查询 XYZ。状态请求失败时停止手动遥控并标记画面可能过期，连接恢复后不会重放动作。连接标记悬停可检查最近的请求延迟和上一次异常。后台标签页不发送路线心跳，断开超过 5 秒后需检查路线是否暂停。

## 任务计时

三个面板和所有浏览器共享后端计时器。首条有效运动、单步、运行或 Ready 指令开始计时。计入思考、暂停和断线时长。Stack Blocks 支持任意堆叠顺序。三块积木满足任务横向对齐容差且相邻上下表面间距在 1.5 mm 内时记录用时，不要求双臂回位。检测依据几何位置，不代表长期稳定性。首次达成后冻结成绩，重置场景才会清零。服务重启后创建新场景。

## 操作

三个面板都显示头部、左右腕和斜侧四路相机。SuperServo 可突出当前操作臂或选择四格等大，绿色轮廓指示操作臂。四路都可深度取点，固定的头部和斜侧视角显示轨迹投影。启动路线前先暂停连续仿真。

- 点击任务标题或 Ctrl+1/2 换臂。点击 TCP 或 Ctrl+R 进入 Ready。等待 READY 后再运行路线。再次点击 TCP 或 Ctrl+H 会回 Home 并张开夹爪。
- Depth 开启时点击画面，等 Surface from 显示相机、像素和坐标。深度与 RGB 按帧号配对，过期时请重新点击。关闭 Depth 后禁用界面取点。桌面 Z 为 0，TCP 为第六连杆局部 X 方向 144 mm 处。Grip 是两指关节开度之和。Both contacts 表示 PhysX 检测到两指同时接触同一块积木。
- Ctrl+L 聚焦路线。每行输入 X Y Z 秒数 动作，坐标为绝对毫米值。2–64 行，每段 0.2–10 秒。pass 平滑通过，stop 停稳，open 和 close 在到达时操作夹爪。Speed × 支持 0.25–5。工作区限制见 studio.py。无自动避障。
- Ctrl+Enter 提交，Esc 暂停双臂，Resume 继续。Ctrl+K 聚焦 Patch，输入行号和完整替换行后回车。灰色行锁定，当前段剩余规划时间不足 0.25 秒时锁定。修改当前行保留原始时长。绿色曲线显示剩余路径，金色编号对应航点。
- 左右臂独立保存路线和草稿。Clear draft 仅清空当前空闲臂草稿，不影响计时。点击任意面板顶栏「重置任务」即可中止双臂路线，恢复初始场景并清零计时，无需先暂停。连续 5 秒没有可见页面心跳会暂停路线。

## 实现

采用 [SuperServo X5](https://github.com/JIAjindou/SuperServo/tree/main/x5/runtime/studio) 的 route.py、Ready 位姿、编辑规则和投影交互，保留 LICENSE 和 NOTICE。按 2 ms 网格规划，按仿真动作间隔采样。双臂使用同一帧反馈计算目标，合并为一次 Isaac 动作。SuperServo 操作后，有可见控制台心跳且未暂停时持续推进物理仿真。开合目标分别为 58 和 6 mm，保持阶段按仿真时间推进，约 0.7 秒。实际耗时受 Isaac Sim、IK 和渲染制约。未移植 MuJoCo 力矩控制器、扰动观测器和官方任务评测、录像。取景为 Stack Blocks 调整，参数见 views.py。Web 实例启动和重置后均取消动作上限，独立基准评测不受影响。开启 Depth 后，点击取点按画面帧号向后端查询原始深度，过期帧需重新取点。

