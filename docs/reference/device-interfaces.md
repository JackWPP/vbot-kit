# 设备接口速查表（V1.6.0 / foot_quadruped）

> 本文件由 `tools/vbotkit/build_catalog.py` 生成，机器可读版本见
> `packages/vbotkit/src/vbotkit/data/interface_catalog.json`。请勿手工编辑。

## 版本与来源

| 项 | 值 |
| --- | --- |
| 上游分支 | `release/V1.6.0` |
| 上游 commit | `cb0efe07c5b93f8f3f209b8cabe0c90b4f899c28` |
| 应用版本（默认） | `V1.6.0-17` |
| 支持的应用版本 | ['V1.6.0-15', 'V1.6.0-17'] |
| Schema pack | `2026.10.20`（asset aorta-edu-schema-pack-2026.10.20-v4.tar.zst） |
| ROS 2 bridge 版本 | `2026.10.21` |
| SDK release | `edu-sdk-2026.10.31`（Aorta 2026.10.20） |
| 路由统计 | 48 个 topic（50 行）、25 个 service、1 个 action；routes.json 共 76 行 |
| 枚举域 / 类型 | 88 个枚举域、169 个嵌套类型 |

## 访问级别

| 级别 | 含义 |
| --- | --- |
| L1 | 设备只读：订阅状态/遥测、查询类 service（不改变设备行为或状态） |
| L2 | 设备交互或配置：拍照、播报、显示、灯效、音量、模式切换等需要具体授权的操作 |
| L3 | 运动或可能影响运动：速度/摇杆输入、低层动作、站趴、跟随/导航、RCP 任务 |

范围：本表覆盖 `schemas/ros2/routes.json` 中全部公开路由（含 ROS bridge 派生/别名）。
发现链路不等于实机可用；字段、单位、QoS、限流与完成条件以本表 + schema 行号为准。

## Topic：只读输出（aorta_to_ros）

| Aorta topic | ROS topic | ROS 类型 | 访问 | 用途 |
| --- | --- | --- | --- | --- |
| `/raw_audio_dump` | `/raw_audio_dump` | `foxglove_msgs/msg/RawAudio` | L2 | 机身麦克风原始音频帧（foxglove.RawAudio，未编码文本） |
| `/audio/uwb_adpcm_segment` | `/audio/uwb_adpcm_segment` | `foxglove_msgs/msg/RawAudio` | L2 | UWB 遥控器语音 ADPCM 段（8 kHz 单声道压缩载荷） |
| `/display_node/status` | `/display_node/status` | `aorta_msgs/msg/DisplayStatus` | L1 | 显示节点状态（data 字符串） |
| `/locomotion/action_report` | `/locomotion/action_report` | `aorta_msgs/msg/ActionReport` | L1 | 动作终态报告（action_family/action_name/terminal_status/req_id/error_code/reason） |
| `/locomotion/body_action_status` | `/locomotion/body_action_status` | `function_msgs/msg/BodyActionStatus` | L1 | 身体动作状态（status/mode/mode_str/modify_source） |
| `/locomotion/body/task_report` | `/locomotion/body/task_report` | `aorta_msgs/msg/TaskReport` | L1 | 身体任务报告（按 req_id 关联请求与终态，含原因与可选结果） |
| `/locomotion/event` | `/locomotion/event` | `software_msgs/msg/LocomotionEvent` | L1 | 运动事件流（req_id/event_name/action/success/params） |
| `/locomotion/head_status` | `/locomotion/head_status` | `aorta_msgs/msg/HeadStatus` | L1 | 头部动作状态（state/current_action/pending_action/fault_reason） |
| `/locomotion/head/task_report` | `/locomotion/head/task_report` | `aorta_msgs/msg/TaskReport` | L1 | 头部任务报告（按 req_id 关联请求与终态） |
| `/locomotion/status` | `/locomotion/status` | `software_msgs/msg/LocomotionStatus` | L1 | 运动状态（姿态、运动状态、当前动作、来源、心跳序号、状态快照时间） |
| `/perception/detections2d` | `/perception/detections2d` | `vision_msgs/msg/Detection2DArray` | L1 | 2D 人体/目标检测数组（像素 bbox、class_id、score、源图像尺寸） |
| `/perception/poses` | `/perception/poses` | `vision_msgs/msg/PoseDetection` | L1 | 人体关键点（一人一条消息，bbox 角点 + 17 个 COCO 关键点） |
| `/rcp/trace` | `/rcp/trace` | `function_msgs/msg/TraceEvent` | L1 | RCP 事件追踪（request_id/trace_id/event_type/timestamp/payload_json） |
| `/bms_state` | `/bms_state` | `lowlevel_msg/msg/BmsState` | L1 | 电池状态（电压 mV/电流 mA/SOC/告警/充电器状态/温度与单体电压数组） |
| `/gnss/fix` | `/gnss/fix` | `sensor_msgs/msg/NavSatFix` | L1 | GNSS 原始定位（sensor_msgs/NavSatFix） |
| `/gnss/fusion` | `/gnss/fusion` | `sensor_msgs/msg/NavSatFix` | L1 | GNSS 融合定位：ROS /gnss/fusion（NavSatFix）+ /gnss/fusion_extra（Aorta 扩展）两路 |
| `/gnss/fusion` | `/gnss/fusion_extra` | `aorta_msgs/msg/GnssFusionExtra` | L1 | GNSS 融合定位：ROS /gnss/fusion（NavSatFix）+ /gnss/fusion_extra（Aorta 扩展）两路 |
| `/imu_raw` | `/imu_raw` | `sensor_msgs/msg/Imu` | L1 | 机体 IMU 数据（orientation、角速度、线加速度、协方差） |
| `/lidar_diagnostic_status` | `/lidar_diagnostic_status` | `diagnostic_msgs/msg/DiagnosticArray` | L1 | 雷达诊断状态数组（named items、OK/WARN/ERROR/STALE、kv 细节） |
| `/lidar_imu` | `/lidar_imu` | `sensor_msgs/msg/Imu` | L1 | 雷达内置 IMU（独立时间戳与坐标系，不是机体 IMU） |
| `/lidar_packets` | `/lidar_packets` | `aorta_msgs/msg/LidarPacket` | L1 | 雷达原始协议包字节（协议层数据，不是点云） |
| `/lidar_points` | `/lidar_points` | `sensor_msgs/msg/PointCloud2` | L1 | 雷达点云（sensor_msgs/PointCloud2） |
| `/lowlevel/servo_status` | `/servo/status` | `lowlevel_msg/msg/ServoStatuses` | L1 | 舵机状态（按 ID/名称的 statuses：角度 deg、角速度 deg/s、温度、电气量、有效位） |
| `/uwb/audio_done` | `/uwb/audio_done` | `aorta_msgs/msg/AudioDoneEvent` | L1 | 订阅 UWB 遥控器语音输入结束事件（传输结束，不表示 ASR 完成或播放完成） |
| `/uwb/head_touch` | `/uwb/head_touch` | `aorta_msgs/msg/HeadTouchEvent` | L1 | 订阅头部触摸事件计数（total_count 累计、since_boot_count 本次启动以来） |
| `/uwb/ranging` | `/uwb/data` | `uwb_location/msg/UWB` | L1 | 订阅 UWB 测距数据（distance/distance_filtered、angle/pitch、RSSI、pos_confidence） |
| `/uwb/state` | `/uwb/state` | `uwb_msgs/msg/Status` | L1 | 订阅 UWB 标签连接/测距状态（state、mode、远端电量、充电状态） |
| `/slam/grid_map/compressed` | `/grid_map/compressed` | `foxglove_msgs/msg/CompressedImage` | L1 | 建图界面用压缩栅格地图（foxglove CompressedImage） |
| `/odometry` | `/odometry` | `nav_msgs/msg/Odometry` | L1 | 里程计（位姿/速度/协方差，另派生 /tf 变换） |
| `/odometry` | `/tf` | `tf2_msgs/msg/TFMessage` | L1 | 里程计（位姿/速度/协方差，另派生 /tf 变换） |
| `/slam/status` | `/slam/status` | `slam_msgs/msg/SlamStatus` | L1 | SLAM 状态（运行模式、里程计/定位/地图状态、地图名、关键帧、诊断文本） |
| `/slam/static_transforms` | `/tf_static` | `tf2_msgs/msg/TFMessage` | L1 | 静态坐标系与传感器外参（ROS /tf_static，reliable + transient_local） |
| `/speech/asr_result` | `/speech/asr_result` | `aorta_msgs/msg/AsrResult` | L1 | ASR 识别结果（text + provider 输入来源） |
| `/voice/event` | `/voice/event` | `aorta_msgs/msg/VoiceEvent` | L1 | 语音事件流（唤醒/ASR/TTS/模式门等，payload_type 分支 + 可选交互上下文） |
| `/stereo_left/camera_info` | `/stereo_left/camera_info` | `sensor_msgs/msg/CameraInfo` | L1 | 左相机内参/畸变/ROI（CameraInfo），用于把像素换算到相机坐标 |
| `/image_left_raw/h265` | `/image_left_raw/h265` | `foxglove_msgs/msg/CompressedVideo` | L2 | 左目 H.265 码流（foxglove CompressedVideo，Annex B NAL） |
| `/image_left_raw/h265_half` | `/image_left_raw/h265_half` | `foxglove_msgs/msg/CompressedVideo` | L2 | 左目 H.265 半分辨率码流 |
| `/image_left_raw/h265_quarter` | `/image_left_raw/h265_quarter` | `foxglove_msgs/msg/CompressedVideo` | L2 | 左目 H.265 四分之一分辨率码流 |
| `/image_left_raw/h265_undistort` | `/image_left_raw/h265_undistort` | `foxglove_msgs/msg/CompressedVideo` | L2 | 左目 H.265 去畸变码流（仅左目有该变体） |
| `/stereo_right/camera_info` | `/stereo_right/camera_info` | `sensor_msgs/msg/CameraInfo` | L1 | 右相机内参/畸变/ROI（CameraInfo） |
| `/image_right_raw/h265` | `/image_right_raw/h265` | `foxglove_msgs/msg/CompressedVideo` | L2 | 右目 H.265 码流（foxglove CompressedVideo，Annex B NAL） |
| `/image_right_raw/h265_half` | `/image_right_raw/h265_half` | `foxglove_msgs/msg/CompressedVideo` | L2 | 右目 H.265 半分辨率码流 |
| `/image_right_raw/h265_quarter` | `/image_right_raw/h265_quarter` | `foxglove_msgs/msg/CompressedVideo` | L2 | 右目 H.265 四分之一分辨率码流 |
| `/stereo_apriltag/detection` | `/function/stereo_tag_detection` | `function_msgs/msg/StereoTagDetection` | L1 | 双目 AprilTag 检测结果（左右有效位、tag ID、决策边距、角点、相机参数） |
| `/ota_version` | `/ota_version` | `std_msgs/msg/String` | L1 | 已提交的应用 OTA 版本字符串（ROS std_msgs/String.data） |
| `/system/sm_status` | `/sm/status` | `software_msgs/msg/SystemStateMachineStatus` | L1 | 系统状态机摘要（类别、流程状态、活动状态/路径、严重度、心跳、描述） |

## Topic：控制输入（ros_to_aorta）

| Aorta topic | ROS topic | ROS 类型 | 访问 | 限流/保护 | 用途 |
| --- | --- | --- | --- | --- | --- |
| `/audio/play_pcm` | `/audio/play_pcm` | `aorta_msgs/msg/PcmPlayback` | L2 | single_writer=True, deadman=100 ms, rate=100.0/s, max=4096 B | 向设备扬声器推送 16 kHz / 16 bit / 单声道 PCM 音频帧（语音播放控制输入） |
| `/light/ear_modulation` | `/light/ear_modulation` | `aorta_msgs/msg/EarModulation` | L2 | single_writer=True, deadman=250 ms, rate=30.0/s, max=4096 B | 耳灯亮度调制输入：有限 value∈[0,1] 乘以当前耳灯亮度 |
| `/locomotion/joy` | `/joy` | `sensor_msgs/msg/Joy` | L3 | single_writer=True, deadman=250 ms, rate=50.0/s, max=4096 B | 摇杆控制输入（sensor_msgs/Joy），可能驱动机器人运动 |
| `/locomotion/velocity_command` | `/vel_cmd` | `geometry_msgs/msg/Twist` | L3 | single_writer=True, deadman=250 ms, rate=50.0/s, max=4096 B | 速度指令输入（geometry_msgs/Twist → ROS /vel_cmd），可能驱动机器人运动 |

## Service

| Aorta service | ROS service | ROS 类型 | 访问 | 超时/限流 | 用途 |
| --- | --- | --- | --- | --- | --- |
| `/display_node/display_imgs` | `/display_node/display_imgs` | `peripheral_msgs/srv/DisplayImgs` | L2 | 8000 ms, in_flight=1, rate=5.0/s, max=8388608 B | 在设备屏幕显示图片（显示内容写入） |
| `/display_node/get_supported_emotions` | `/display_node/get_supported_emotions` | `peripheral_msgs/srv/GetSupportedEmotions` | L1 | 5000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 查询设备当前安装的可用表情/显示资源 |
| `/display_node/play_emotion` | `/display_node/play_emotion` | `peripheral_msgs/srv/PlayEmotion` | L2 | 5000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 播放表情（直接服务：mode 是显示资源 ID，duration_ms=-1 恢复默认显示） |
| `/light_node/control` | `/light_node/control` | `peripheral_msgs/srv/LightControl` | L2 | 5000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 设置耳灯灯效（颜色/亮度/模式） |
| `/light_node/status` | `/light_node/status` | `peripheral_msgs/srv/GetLightStatus` | L1 | 5000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 查询耳灯当前状态（只读） |
| `/light_node/gradient` | `/light_node/gradient` | `peripheral_msgs/srv/LightGradient` | L2 | 5000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 设置耳灯渐变效果 |
| `/function/following` | `/function/following` | `function_msgs/srv/ControlFollowing` | L3 | 5000 ms, in_flight=1, rate=5.0/s, max=65536 B | 跟随/导航控制（目标状态/模式/目标位姿/语义指令，ROS ControlFollowing） |
| `/locomotion/control_enable` | `/locomotion/control_enable` | `std_srvs/srv/SetBool` | L2 | 25000 ms, in_flight=1, rate=5.0/s, max=4096 B | 暂停/恢复控制循环与电机通信（ROS std_srvs/SetBool） |
| `/locomotion/head_action` | `/head_action` | `lowlevel_msg/srv/HeadAction` | L3 | 5000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 头部动作（角度控制或流式播放） |
| `/locomotion/lowlevel_action` | `/sm/action/lowlevel` | `software_msgs/srv/LowlevelAction` | L3 | 5000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 底层身体动作（站起/趴下/安全停止/阻尼/RL 策略等） |
| `/locomotion/runtime_control` | `/locomotion/runtime_control` | `aorta_msgs/srv/RuntimeControl` | L2 | 5000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 运行时控制命令（控制器运行态参数/命令，见 RuntimeControlCommand） |
| `/locomotion/set_run_mode` | `/locomotion/set_run_mode` | `function_msgs/srv/SetRunMode` | L3 | 5000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 设置运行模式（MANUAL 等 7 种，ROS SetRunMode） |
| `/rcp/function_input` | `/function_input` | `function_msgs/srv/FunctionInput` | L3 | 8000 ms, in_flight=1, rate=2.0/s, max=262144 B | RCP 单次功能输入（request_id/source/输入表示，受理即返回） |
| `/slam/get_path_to_target` | `/slam/get_path_to_target` | `slam_msgs/srv/GetPathToTarget` | L1 | 5000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 查询到目标的路径（只读计算，不改变 SLAM 模式） |
| `/slam/query_map` | `/slam/query_map` | `slam_msgs/srv/QueryMap` | L1 | 8000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 查询地图（栅格/像素语义，只读） |
| `/slam/set_slam_mode` | `/slam/set_slam_mode` | `slam_msgs/srv/SetSlamMode` | L2 | 5000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 切换 SLAM 模式：里程计 / 建图 / 定位 / 保存地图 / 重定位 |
| `/speech/set_speak` | `/set_speak` | `function_msgs/srv/SetSpeak` | L2 | 5000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 语音播放/控制（机器语言或 TTS 播报） |
| `/speech_control` | `/speech_control` | `speech_msgs/srv/SpeechControl` | L2 | 5000 ms, in_flight=1, rate=5.0/s, max=4096 B | 语音策略控制（命令识别/闲聊/连续识别/模式门状态，request_type 1-17） |
| `/volume_control` | `/volume_control` | `speech_msgs/srv/VolumeControl` | L2 | 5000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 查询/调整设备音量 |
| `/get_jpeg_images` | `/get_jpeg_images` | `camera_msgs/srv/GetJpegImages` | L2 | 8000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 获取 JPEG 图像（请求 width/height 仅用于选择通道） |
| `/firmware_version/lidar` | `/firmware_version/lidar` | `firmware_version_msgs/srv/GetFirmwareVersion` | L1 | 5000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 查询雷达固件版本（target_device_type=LIDAR=2） |
| `/firmware_version/motor` | `/firmware_version/motor` | `firmware_version_msgs/srv/GetFirmwareVersion` | L1 | 5000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 查询电机固件版本（target_device_type=MOTOR=0） |
| `/firmware_version/servo` | `/firmware_version/servo` | `firmware_version_msgs/srv/GetFirmwareVersion` | L1 | 5000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 查询舵机固件版本（target_device_type=SERVO=1） |
| `/firmware_version/uwb` | `/firmware_version/uwb` | `firmware_version_msgs/srv/GetFirmwareVersion` | L1 | 5000 ms, in_flight=1, rate=5.0/s, max=1048576 B | 查询 UWB 固件版本（target_device_type=UWB=3） |
| `/system/power_saving/enable` | `/system/power_saving/enable` | `std_srvs/srv/SetBool` | L2 | 5000 ms, in_flight=1, rate=5.0/s, max=4096 B | 进入/退出低功耗（SetBool data=true 进入，false 退出） |

## Action

| Aorta action | ROS action | ROS 类型 | 访问 | 用途 |
| --- | --- | --- | --- | --- |
| `/rcp/execute_task` | `/rcp/execute_task` | `aorta_msgs/action/ExecuteTask` | L3 | RCP 任务执行（action；DAG spec 或 preset 引用作为 goal 输入） |

## 枚举域速查

同名数值可能属于不同枚举域；使用前先看 domain。完整值表（含 ROS 常量对照）在 JSON `enums`。

| 枚举域 | 取值 |
| --- | --- |
| `aorta.action.common.ActionReplyCode` | NONE=0, OK=1, DUPLICATE_ACCEPTED=2, SUCCEEDED=100, CANCELED=101, BUSY=200, PAYLOAD_CONFLICT=201, UNAUTHORIZED=202, NOT_FOUND=203, ALREADY_TERMINAL=204, GOAL_EXPIRED=205, HANDLER_ERROR=300, HANDLER_PANIC=301, HANDLER_COMPLETED_WITHOUT_RESULT=302, CONTEXT_DROPPED=303, SERVER_CRASH=304, CONFLICT=400 |
| `aorta.action.common.ActionStatus` | UNKNOWN=0, ACCEPTED=1, EXECUTING=2, CANCELING=3, SUCCEEDED=4, ABORTED=5, CANCELED=6 |
| `aorta.action.rcp.ExecuteTaskErrorCategory` | NONE=0, TIMEOUT=1, VALIDATION=2, SERVICE_UNAVAILABLE=3, PERMISSION_DENIED=4, RESOURCE_EXHAUSTED=5, INTERNAL_ERROR=6, PRECONDITION_FAILED=7, CANCELLED_BY_USER=8, RECOVERY_FAILED=9, ADMISSION_CHARGING_BLOCKED=10, ADMISSION_CHARGING_RESOURCE_BLOCKED=11, ADMISSION_STATE_RESTRICTED=12, ADMISSION_RESOURCE_UNAVAILABLE=13, ADMISSION_CONTEXT_SUPPRESSED=14 |
| `aorta.follow.common.FollowMode` | STOP=0, FOLLOWING=1, ROAMING=2, NAV_TO_POINT=3, COME_TO_ME=4, WALK=5, SYNC_SEMANTIC_NAV=6, ASYNC_SEMANTIC_NAV=7, ACCOMPANY=8, CIVIC_NAV=9 |
| `aorta.services.common.ServiceStatus` | SUCCESS=0, INVALID_REQUEST=1, TIMEOUT=2, UNAVAILABLE=3, INTERNAL_ERROR=4, REJECTED=5, PARTIAL_SUCCESS=6, CANCELLED=7 |
| `aorta.services.locomotion.HeadActionMode` | ANGLE_CONTROL=0, STREAM=1 |
| `aorta.services.locomotion.LowlevelActionMode` | PASSIVE=0, FIXED_STAND=1, FIXED_LAYDOWN=2, SAFE_STOP_SEQUENCE=3, SAFE_LAYDOWN_SEQUENCE=4, RL=5, RL_TROT=6, MPC=7, STREAM=8, PILOT=9, RL_RECOVERY=10, DAMPER=11, QUIET_PASSIVE=12, RL_WHEEL=13, RL_ACTION_POLICY1=100, RL_ACTION_POLICY2=101, RL_ACTION_POLICY3=102, RL_ACTION_POLICY4=103 |
| `aorta.services.locomotion.RunMode` | MANUAL=0, IDLE=1, LOCO=2, MPC=3, PILOT=4, INDOOR=5, RECENT=255 |
| `aorta.services.locomotion.RuntimeControlCommand` | UNKNOWN=0, TRY_RESUME_PILOT=1 |
| `aorta.services.locomotion.RuntimeControlOutcome` | UNSPECIFIED=0, APPLIED=1, ALREADY_APPLIED=2, NOT_APPLICABLE=3, CONFLICT=4, FAILED=5 |
| `aorta.services.rcp.BaseActionMethod` | ROTATE=0, MOVE_FORWARD=1, MOVE_BACKWARD=2, MOVE_LEFT=3, MOVE_RIGHT=4, NAVIGATE_TO=5, MOVE_HEAD=6 |
| `aorta.services.rcp.BodyMethod` | PASSIVE=0, FIXED_STAND=1, FIXED_LAYDOWN=2, SAFE_STOP_SEQUENCE=3, SAFE_LAYDOWN_SEQUENCE=4, RL=5, RL_TROT=6, MPC=7, STREAM=8, PILOT=9, RL_ACTION_POLICY1=10, RL_ACTION_POLICY2=11, RL_ACTION_POLICY3=12, RL_ACTION_POLICY4=13, RL_WHEEL=14 |
| `aorta.services.rcp.ConditionOp` | EQ=0, NE=1, GT=2, LT=3, GE=4, LE=5, CONTAINS=6, STARTS_WITH=7, ENDS_WITH=8, IN=9, NOT_IN=10 |
| `aorta.services.rcp.ConditionValueKind` | NONE=0, BOOL=1, INT64=2, FLOAT64=3, STRING=4, STRING_LIST=5 |
| `aorta.services.rcp.DisplayLayer` | UNSPECIFIED=0, AMBIENT=1, MISSION=2, INTERACTION=3, ANIMATION=4, WARNING=5, SAFETY=6 |
| `aorta.services.rcp.EmotionMethod` | UNSPECIFIED=0, BLINK_ONCE=1, WINK_10S=2, LISTEN_10S=3, SAD_10S=4, HAPPY_10S=5, HAPPY_30S=6, CONFOUND_3S=7, TIMID_15S=8, COURAGE_15S=9, COURAGE_30S=10, FEAR_10S=11, ANGRY_10S=12, DIZZY_30S=13, SURPRISE_20S=14, ANGRY=15, BLINK_MANY=16, COURAGE=17, DIZZY=18, FEAR_COURAGE=19, HAPPY=20, LISTEN=21, SHY=22, SLEEPING=23, SLEEPY=24, SWEATY=25, TALK=26, WAKEUP=27, WINK=28, WRONGED=29, STREAM=30, DOG_BARK… |
| `aorta.services.rcp.HeadMethod` | ANGLE_CONTROL=0, STREAM=1 |
| `aorta.services.rcp.LightMethod` | FIXED_COLOR=0, GRADIENT=1, BREATHING=2, FLASHING=3, CIRCLE_AND_FLASH=4, PULSE=5 |
| `aorta.services.rcp.LocomotionMethod` | SET_MODE=0, STAND_UP=1, LIE_DOWN=2, STOP=3 |
| `aorta.services.rcp.NavigateMethod` | ROTATE_IN_PLACE=0 |
| `aorta.services.rcp.NodeLifecycle` | UNSPECIFIED=0, NORMAL=1, DAEMON=2, BARRIER=3 |
| `aorta.services.rcp.PreconditionExprKind` | LEAF=0, ALL=1, ANY=2 |
| `aorta.services.rcp.ResourceId` | NONE=0, LEGS=1, HEAD=2, SCREEN=3, LIGHT=4, AUDIO_OUT=5, AUDIO_IN=6, ARMS=7, SENSORS=8, NO_EFFECT=9 |
| `aorta.services.rcp.SpeakMethod` | MACHINE_LANGUAGE=0, HUMAN_VOICE=1 |
| `aorta.services.rcp.VlnMethod` | FOLLOW=0, ROAM=1, NAV_TO_POINT=2, COME_TO_ME=3, WALK=4, STOP=5, WALK_WITH_MPC=6 |
| `aorta.services.rcp.VlnSessionMethod` | FOLLOW=0, ROAM=1, NAV_TO_POINT=2, COME_TO_ME=3, WALK=4, SYNC_SEMANTIC_NAV=5, ASYNC_SEMANTIC_NAV=6 |
| `aorta.services.slam.QueryMapErrorCode` | OK=0, INVALID_ARGUMENT=1, TIME_MISMATCH=2, NO_MAP_DATA=3, INTERNAL=4 |
| `aorta.services.slam.QueryMapMode` | FOV=0, PIXEL=1 |
| `aorta.services.speech.SpeakMode` | MACHINE_LANGUAGE=0, HUMAN_VOICE=1 |
| `aorta.services.system.DeviceType` | MOTOR=0, SERVO=1, LIDAR=2, UWB=3, BMS=4, OTHER=255 |
| `aorta.services.vln.ControlSource` | UNKNOWN=0, RCP=1, FSM=2, BASE_ACTION=3, ODOM_QR=4 |
| `aorta.topic.gnss.GnssConstellation` | UNKNOWN=0, GPS=1, GLONASS=2, BEIDOU=3, GALILEO=4, QZSS=5, SBAS=6, NAVIC=7 |
| `aorta.topic.gnss.GnssFixValidityFlag` | NONE=0, UTC_TIME=1, UTC_DATE=2, UTC_TIMESTAMP=4, GEOID_SEPARATION=8, DIFFERENTIAL_AGE=16, DOP=32, SPEED=64, COURSE=128, MAGNETIC_VARIATION=256, GST_ERROR=512, SATELLITE_SUMMARY=1024, SATELLITE_DETAILS=2048, RECEIVER_STATUS=4096 |
| `aorta.topic.gnss.NavSatCovarianceType` | UNKNOWN=0, APPROXIMATED=1, DIAGONAL_KNOWN=2, KNOWN=3 |
| `aorta.topic.gnss.NavSatService` | NONE=0, GPS=1, GLONASS=2, COMPASS=4, GALILEO=8 |
| `aorta.topic.gnss.NavSatStatus` | NO_FIX=-1, FIX=0, SBAS_FIX=1, GBAS_FIX=2 |
| `aorta.topic.gnss.SatelliteValidityFlag` | NONE=0, ELEVATION=1, AZIMUTH=2, CN0=4, SIGNAL_ID=8, HEALTH=16, CARRIER_FREQUENCY=32, PSEUDORANGE=64, PSEUDORANGE_RATE=128, CARRIER_PHASE=256, DOPPLER=512, PSEUDORANGE_UNCERTAINTY=1024 |
| `aorta.topic.speech.AsrProvider` | UNKNOWN=0, BODY=1, TAG=2 |
| `aorta.topic.task.LocomotionTaskStage` | UNKNOWN=0, PREPARE=1, EXECUTE=2 |
| `aorta.user_interaction.common.SourceEventType` | Unknown=0, UserVoiceLocal=1, UserVoiceSignaling=2, UserTouch=3, UserApp=4, UserCloud=5 |
| `aorta.uwb.UwbConnectionState` | IDLE=0, CONNECTED=1, RANGING=2 |
| `aorta.uwb.UwbMode` | BLE=0, ANCHOR=1 |
| `aorta.voice.CmdRecognitionMode` | OFF=0, SPEECH_SERVICE=1, DOUBAO_ASR=2 |
| `aorta.voice.Decision` | ALLOW=0, DENY=1, QUEUE=2, DEFER=3 |
| `aorta.voice.MachineLanguagePhase` | REGISTER=0, CREATE=1, START=2, END=3 |
| `aorta.voice.ModeGateMode` | ACTION=0, AVATAR=1, NAVIGATION=2, LOW_POWER=3 |
| `aorta.voice.ModeGateSwitchField` | ChatFunctionEnabled=0, ContinuousCmdEnabled=1, CmdRecognitionMode=2 |
| `aorta.voice.ProviderId` | UNKNOWN=0, BAIDU=1, DOUBAO=2, OFFLINE_LOCAL=3, EXTERNAL=4 |
| `aorta.voice.TtsKind` | UNKNOWN=0, CHAT=1, ACTIVE=2, OFFLINE=3, MACHINE_LANGUAGE=4 |
| `aorta.voice.TtsLink` | UNKNOWN=0, BAIDU_CHAT=1, BAIDU_ACTIVE=2, DOUBAO=3, OFFLINE_LOCAL=4, MACHINE_LANGUAGE=5 |
| `aorta.voice.VadPhase` | UNKNOWN=0, STARTED=1, ENDED=2, FINISHED=3 |
| `aorta.voice.VoiceState` | IDLE=0, LISTENING=1, THINKING=2, SPEAKING=3, INTERRUPTED=4, EXECUTING=5 |
| `aorta.voice.WakeUpDecision` | PENDING=0, NORMAL=1, ONESHOT=2 |
| `aorta.voice.WakeUpSource` | KEYWORD=0, BUTTON=1, SYSTEM=2, EXTERNAL=3 |
| `aorta_msgs/action/ExecuteTask#goal:input_type` | INPUT_TYPE_NONE=0, INPUT_TYPE_DAG_SPEC=1, INPUT_TYPE_DAG_PRESET_REF=2 |
| `aorta_msgs/msg/DagNode#message:command_type` | COMMAND_TYPE_NONE=0, COMMAND_TYPE_BARRIER_COMMAND=1, COMMAND_TYPE_BODY_COMMAND=2, COMMAND_TYPE_HEAD_COMMAND=3, COMMAND_TYPE_LIGHT_COMMAND=4, COMMAND_TYPE_EMOTION_COMMAND=5, COMMAND_TYPE_SPEAK_COMMAND=6, COMMAND_TYPE_VLN_COMMAND=7, COMMAND_TYPE_LOCOMOTION_COMMAND=8, COMMAND_TYPE_BASE_ACTION_COMMAND=9, COMMAND_TYPE_NAVIGATE_COMMAND=10, COMMAND_TYPE_SLEEP_COMMAND=11, COMMAND_TYPE_VLN_SESSION_COMMA… |
| `aorta_msgs/msg/TaskReport#message:result_type` | RESULT_TYPE_NONE=0, RESULT_TYPE_VLN_TASK_RESULT=1, RESULT_TYPE_BASE_ACTION_TASK_RESULT=2, RESULT_TYPE_LOCOMOTION_TASK_RESULT=3, RESULT_TYPE_SPEECH_TASK_RESULT=4, RESULT_TYPE_PHOTO_TASK_RESULT=5 |
| `aorta_msgs/msg/VoiceEvent#message:payload_type` | PAYLOAD_TYPE_NONE=0, PAYLOAD_TYPE_WAKE_UP_EVENT=1, PAYLOAD_TYPE_ASR_EVENT=2, PAYLOAD_TYPE_COMMAND_WORD_EVENT=3, PAYLOAD_TYPE_TTS_START_EVENT=4, PAYLOAD_TYPE_TTS_END_EVENT=5, PAYLOAD_TYPE_INTERRUPT_EVENT=6, PAYLOAD_TYPE_VOICE_STATE_EVENT=7, PAYLOAD_TYPE_ASR_ERROR_EVENT=8, PAYLOAD_TYPE_MODE_STATE_EVENT=9, PAYLOAD_TYPE_MODE_GATE_MODE_EVENT=10, PAYLOAD_TYPE_MODE_GATE_SWITCH_SET=11, PAYLOAD_TYPE_TTS… |
| `bms.ChargeState` | UNKNOWN=0, IDLE=1, CHARGING=2, FULL=3 |
| `foxglove.NumericType` | UNKNOWN=0, UINT8=1, INT8=2, UINT16=3, INT16=4, UINT32=5, INT32=6, FLOAT32=7, FLOAT64=8 |
| `function_msgs/msg/TraceEvent#message:event_type` | EVENT_TYPE_TASK_ACCEPTED=0, EVENT_TYPE_TASK_STARTED=1, EVENT_TYPE_TASK_COMPLETED=2, EVENT_TYPE_TASK_FAILED=3, EVENT_TYPE_TASK_CANCELLING=4, EVENT_TYPE_TASK_CANCELLED=5, EVENT_TYPE_TASK_REJECTED=6, EVENT_TYPE_SUBTASK_STARTED=7, EVENT_TYPE_SUBTASK_COMPLETED=8, EVENT_TYPE_SUBTASK_FAILED=9, EVENT_TYPE_SUBTASK_CANCELLED=10, EVENT_TYPE_NODE_SKIPPED=11, EVENT_TYPE_TASK_SERVICE_ACCEPTED=12 |
| `gnss.GnssCacheSaveReason` | UNKNOWN=0, GRACEFUL_SHUTDOWN=1, MOTION_STOPPED=2, PERIODIC_MOVING=3, LEGACY=4 |
| `gnss.GnssCovarianceType` | UNKNOWN=0, APPROXIMATED=1, DIAGONAL_KNOWN=2, KNOWN=3 |
| `gnss.GnssFixStatus` | NO_FIX=-1, FIX=0, SBAS_FIX=1, GBAS_FIX=2 |
| `gnss.GnssFusionSource` | NONE=0, GNSS=1, CELL=2, CACHE=3, WIFI=4, MAP_ANCHOR=5 |
| `gnss.GnssFusionState` | NO_GLOBAL=0, NETWORK_BOOTSTRAP=1, DIRECT_GNSS=2, GNSS_ANCHORED=3, MAP_ANCHORED=4, COASTING=5, FALLBACK=6, CACHE_FALLBACK=7, GNSS_TRANSLATION_ALIGNED=8 |
| `gnss.GnssNetworkInput` | NONE=0, WIFI_APS=1, SERVING_CELL=2, NEIGHBOR_CELLS=4, HISTORY_CELLS=8, IP_ONLY=16 |
| `gnss.GnssService` | NONE=0, GPS=1, GLONASS=2, COMPASS=4, GALILEO=8 |
| `gnss.GnssYawAlignmentRejectReason` | NONE=0, INSUFFICIENT_SAMPLES=1, INSUFFICIENT_DURATION=2, SHORT_BASELINE=3, FIT_FAILED=4, HIGH_RESIDUAL=5, TRANSLATION_UNCERTAIN=6, INSUFFICIENT_BLOCKS=7, INSUFFICIENT_LONG_BASELINES=8, LONG_BASELINE_INCONSISTENT=9, BLOCK_UNSTABLE=10, YAW_UNCERTAIN=11 |
| `gnss.GnssYawAlignmentSource` | NONE=0, GNSS_TRAJECTORY=1, MAP_ANCHOR=2, NETWORK_TRAJECTORY=3 |
| `gnss.GnssYawAlignmentState` | UNOBSERVED=0, CANDIDATE=1, CONFIRMED_SESSION=2, PRECISE_SESSION=3, MAP_ANCHORED=4, DEGRADED=5 |
| `locomotion.ActionFamily` | BODY=0, HEAD=1 |
| `locomotion.ActionTerminalStatus` | SUCCESS=0, FAILURE=1, CANCELLED=2 |
| `locomotion.BodyActionExecStatus` | IDLE=0, RUNNING=1 |
| `locomotion.BodyActionMode` | PASSIVE=0, FIXED_STAND=1, FIXED_LAYDOWN=2, SAFE_STOP_SEQUENCE=3, SAFE_LAYDOWN_SEQUENCE=4, RL=5, RL_TROT=6, MPC=7, STREAM=8, RL_PILOT=9, RL_RECOVERY=10, LAYDOWN=11, EXTERNAL=12, OPENTRACK=13, RECOVERY_ACTION=14, DAMPER=15, RL_ACTION_POLICY1=100, RL_ACTION_POLICY2=101, RL_ACTION_POLICY3=102, HIMLOCO_ACTION=103 |
| `locomotion.Motion` | IDLE=0, RECOVERING=1, EMERGENCY=2 |
| `locomotion.Posture` | UNKNOWN=0, STANDING=1, LYING=2, TRANSITIONING=3 |
| `slam_msgs/msg/SlamStatus#message:cloud_sync_status` | CLOUD_SYNC_IDLE=0, CLOUD_SYNC_UPLOADING=1, CLOUD_SYNC_DONE=2, CLOUD_SYNC_FAILED=3 |
| `slam_msgs/msg/SlamStatus#message:gps_align_status` | GPS_ALIGN_DISABLED=0, GPS_ALIGN_ALIGNING=1, GPS_ALIGN_ALIGNED=2 |
| `slam_msgs/msg/SlamStatus#message:loc_status` | LOC_STATUS_UNKNOWN=0, LOC_STATUS_INIT=1, LOC_STATUS_WAITING=2, LOC_STATUS_TRACKING=3, LOC_STATUS_LOST=4, LOC_STATUS_RELOC=5, LOC_STATUS_RELOC_FAILED=6 |
| `slam_msgs/msg/SlamStatus#message:map_status` | MAP_STATUS_IDLE=0, MAP_STATUS_MAPPING=1, MAP_STATUS_LOOP=2, MAP_STATUS_SAVING=3, MAP_STATUS_READY=4, MAP_STATUS_SAVE_FAILED=5 |
| `slam_msgs/msg/SlamStatus#message:odom_status` | ODOM_STATUS_UNKNOWN=0, ODOM_STATUS_INIT=1, ODOM_STATUS_TRACKING=2, ODOM_STATUS_DEGRADED=3, ODOM_STATUS_LOST=4, ODOM_STATUS_RESETTING=5 |
| `slam_msgs/msg/SlamStatus#message:operation_mode` | MODE_UNKNOWN=0, MODE_ODOMETRY=1, MODE_MAPPING=2, MODE_LOCALIZATION=3 |
| `sm.SmCategory` | State=0, OTA=1, Alert=2 |
| `sm.SmFlowStatus` | Unknown=0, Started=1, Running=2, Success=3, Failed=4, Cancelled=5 |
| `sm.SmSeverity` | Info=0, Warning=1, Error=2, Critical=3 |
| `software_msgs/srv/LowlevelAction#response:error_code` | ERROR_PRECHECK_TIMEOUT=1001, ERROR_PRECHECK_INVALID_MODE=1002, ERROR_PRECHECK_REJECTED=1003, ERROR_PRECHECK_LOAD_TRAJECTORY_FAILED=1006, ERROR_REQUEST_FAILED=1004, ERROR_RECOVERY_FAILED=1005 |
| `speech_msgs/srv/SpeechControl#request:request_type` | REQUEST_QUERY_CMD_RECOGNITION=1, REQUEST_QUERY_CHAT_FUNCTION=2, REQUEST_SET_CMD_RECOGNITION=3, REQUEST_SET_CHAT_FUNCTION=4, REQUEST_QUERY_CONTINUOUS_CMD=5, REQUEST_SET_CONTINUOUS_CMD=6 |

## 关键注意事项

- 请求被受理不等于动作完成：服务 success 只表示受理，运动/任务需按 req_id、终态报告与现场确认。
- 同一 Aorta topic 可能派生多个 ROS topic（`/odometry`→`/odometry`+`/tf`；`/gnss/fusion`→`/gnss/fusion`+`/gnss/fusion_extra`）。
- ROS bridge 的字段/属性与原生 Aorta 不完全相同：`/rcp/execute_task` 的 goal 用 `input_type` 选择 DAG 表示；`Ros msg` 的 `has_*` 字段是可选表字段守卫。
- 枚举域不可混用：`LowlevelActionMode.RL_ACTION_POLICY1=100` 与 `BodyMethod.RL_ACTION_POLICY1=10` 不同域。
- 单位：字段 `unit=null` 且标记 `unit_unresolved` 的项未在匹配版本文档中得到确认，先核对设备样本再换算。
- 权限：表中访问级别是工作区默认；L2/L3 仍需具体操作授权，运动需现场监护与停止手段。

## 未解析项

共 75 条（机器可读明细见 JSON `unresolved`）。

| 范围 | 路由 | 对象 | 原因 |
| --- | --- | --- | --- |
| field | `/bms_state` | `last_alarm` | unit_unresolved |
| field | `/bms_state` | `manufacturer_year` | unit_unresolved |
| field | `/bms_state` | `manufacturer_month` | unit_unresolved |
| field | `/bms_state` | `manufacturer_day` | unit_unresolved |
| field | `/bms_state` | `mos_charge_is_open` | unit_unresolved |
| field | `/bms_state` | `mos_discharge_is_open` | unit_unresolved |
| field | `/bms_state` | `mos_xt30_is_open` | unit_unresolved |
| field | `/bms_state` | `mos_pre_discharge_is_open` | unit_unresolved |
| field | `/bms_state` | `alarm` | unit_unresolved |
| field | `/bms_state` | `vendor_alarm` | unit_unresolved |
| field | `/bms_state` | `cycles` | unit_unresolved |
| field | `/bms_state` | `adc_global_current` | unit_unresolved |
| field | `/bms_state` | `adc_battery_voltage` | unit_unresolved |
| field | `/bms_state` | `adc_motor_voltage` | unit_unresolved |
| field | `/bms_state` | `adc_motor_current_1` | unit_unresolved |
| field | `/bms_state` | `adc_motor_current_2` | unit_unresolved |
| field | `/bms_state` | `adc_motor_current_3` | unit_unresolved |
| field | `/bms_state` | `adc_motor_current_4` | unit_unresolved |
| field | `/bms_state` | `adc_back_24v_voltage` | unit_unresolved |
| field | `/bms_state` | `adc_head_24v_voltage` | unit_unresolved |
| field | `/gnss/fix` | `fix_quality` | unit_unresolved |
| field | `/gnss/fix` | `differential_age_s` | unit_unresolved |
| field | `/gnss/fix` | `satellites_used` | unit_unresolved |
| field | `/gnss/fix` | `satellites_visible` | unit_unresolved |
| field | `/gnss/fix` | `satellites_tracked` | unit_unresolved |
| field | `/gnss/fix` | `strong_satellites` | unit_unresolved |
| field | `/gnss/fix` | `gps_satellites_used` | unit_unresolved |
| field | `/gnss/fix` | `glonass_satellites_used` | unit_unresolved |
| field | `/gnss/fix` | `beidou_satellites_used` | unit_unresolved |
| field | `/gnss/fix` | `galileo_satellites_used` | unit_unresolved |
| field | `/gnss/fix` | `pdop` | unit_unresolved |
| field | `/gnss/fix` | `hdop` | unit_unresolved |
| field | `/gnss/fix` | `vdop` | unit_unresolved |
| field | `/gnss/fix` | `satellites` | unit_unresolved |
| field | `/lidar_points` | `point_stride` | unit_unresolved |
| field | `/lidar_points` | `fields` | unit_unresolved |
| field | `/uwb/ranging` | `sync_cnt` | unit_unresolved |
| field | `/uwb/ranging` | `rssi` | unit_unresolved |
| field | `/uwb/ranging` | `rssi_len` | unit_unresolved |
| field | `/uwb/state` | `battery_percentage` | unit_unresolved |

（其余 35 条见 JSON）

