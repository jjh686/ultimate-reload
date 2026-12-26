# shoot



## 工作流程

初始化3个电机和一个舵机，包括发射的2个m3508，拨盘的m2006和弹仓盖上的舵机（双开门舵机可能要换成2个）。m2006初始化时设置为速度闭环，防止上电乱转。订阅shoot_cmd话题（robot_cmd发布的）并发布shoot_feed话题（robot_cmd会订阅）。

1. 从shoot_cmd获取消息
2. 根据工作模式确定是否急停
3. 根据CMD下发的卡弹状态执行回退、零速等待或停止输出
4. 正常拨弹时执行CMD下发的单发角度目标或连发射频
5. 根据发来的弹速数据，设定摩擦轮的参考值
6. 根据发来的弹舱数据进行开合
7. 设定反馈数据，推送到shoot_feed话题

## 防卡弹

沿用原有的“CMD检查卡弹、Shoot执行指令”分工。`RobotCMDTask` 先接收 `shoot_feed`，处理遥控输入和急停，再调用 `JAM_CHECK()`，最后发布 `shoot_cmd`。过流计时、单发目标、回退目标、恢复等待和重试计数全部由CMD维护。`ShootTask` 不判断卡弹、不切换卡弹状态，只执行指令并回传电流和角度。

消息接口：`shoot_feed.loader_current` 是有符号电流，`loader_angle` 是拨弹方向为正的转子累计角度；`shoot_cmd.jam_state` 决定执行状态，`loader_angle_ref` 提供CMD锁存的单发或回退目标，`load_mode` 和 `shoot_rate` 决定正常拨弹方式。单发完成时CMD下发 `LOAD_STOP`，Shoot不自行判断是否完成。

- `NORMAL → DOUBT`：有拨弹任务且电流绝对值超过 `JAM_CURRENT_TH`，首次记录起点；电流下降则清零，间断尖峰不会累加。
- `DOUBT → ABNORMAL`：连续过流达到 `JAM_DOUBT_TIME`（30 ms），锁存一次回退目标。输出轴回退 `JAM_BACK_ANGLE`（8°），乘减速比转换成转子角度；支持负角度和反转电机配置。
- `ABNORMAL → JAM_RECOVER`：回退进入输出轴容差 `JAM_ANGLE_TOLERANCE`（0.5°）或越过目标后，切换速度环零速，等待 `JAM_RECOVER_MS`（80 ms）再恢复。
- `JAM_LOCKED`：回退超过 `JAM_REVERSE_TIMEOUT_MS`（2000 ms）未到位，或连续自动回退 `JAM_MAX_RETRIES`（3次）后再次卡弹，关闭拨盘力矩。下发停发、零连发射频或急停可复位。
- 正常拨弹连续达到 `JAM_HEALTHY_RESET_MS`（500 ms）后清除重试计数。急停/停发优先于解卡动作，回退和等待期间不重新检测过流。

单发只在进入单发模式时锁存目标，保持单发指令不会重复发射；解卡后继续原目标。停止指令立即取消单发。单发角度和回退角度均以输出轴为单位，连发速度按 `NUM_PER_CIRCLE` 换算。

调试时在CMD中观察 `shoot_cmd_send.jam_state`、`doubt_current_time`、`jam_retry_count` 和 `shoot_fetch_data`。`RobotTask` 每轮先执行CMD，再执行Shoot，因此CMD消费上一轮的反馈；首次启动或没有新反馈时CMD下发停发，且不使用旧电流继续确认过流。

拨盘速度环 Kp/Ki 已恢复为10/1，电流环为0.7/0.1，作为实机整定初值。输出限幅仍为5000，而过流阈值为7000，需要结合实机完成PID、限流和卡弹阈值标定。位置环最大速度目前为转子200°/s，也应结合单发速度和回退超时调参。

当前未接裁判系统，`SHOOT_HEAT_LIMIT_ENABLE=0`，连发使用 `SHOOT_FIXED_RATE`（8发/秒），不受默认0热量影响。左开关2上档连发、中档停发、下档单发；右开关2上档开摩擦轮，其余档关闭。右开关1上档急停，离开上档后允许发射，上电后无需先切一次急停。裁判系统接入后将 `SHOOT_HEAT_LIMIT_ENABLE` 改为1即可恢复连发热量限制。

## 回归验证

工程根目录运行 `powershell -NoProfile -ExecutionPolicy Bypass -File tests/run_shoot_jam_test.ps1`，需要主机版 GCC（例如 MinGW，bin目录加入PATH）。测试通过消息模拟同时运行实际 `RobotCMDTask` 和 `ShootTask`，覆盖过流确认边界、尖峰、负电流、固定回退目标、等待恢复、回退超时、连续失败锁定、急停/停发、单发续接、反转配置、计时回绕和缺少新反馈。额外验证仅运行Shoot不会触发检测、回退完成或恢复切换。固定射频与热量限制配置均参与验证。完整固件使用 `make -j8 all` 编译。
