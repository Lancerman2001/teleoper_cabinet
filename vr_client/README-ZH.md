# 手柄震动接收源码

[English](README.md) | 简体中文

**目前只有源码预览。** 本次没有编译、安装或验证头显 APK。电脑端提交成功不证明手柄已经震动；所有发布配置均关闭震动、设备 ID 留空。

`TeleopHapticsReceiver.cs` 订阅 XRoboToolkit Unity Client 的 `Robot.TcpHandler.ReceiveFunctionEvent`，接收 `TeleopHapticV1`，再通过 Unity XR 向右手柄提交短震动，不控制机械臂。

1. 将脚本加入兼容的 XRoboToolkit Unity Client 工程的 `Assets` 下。运行时自动安装组件，无需修改场景。
2. 使用该工程所需 Unity 和 PICO SDK 版本构建，安装 APK 到头显。发布准备期间没有可用的 Unity 编辑器，C# 编译和集成仍未验证。
3. 独立验证震动、确认本次连接的设备 ID 后，再在私有本地配置中填写 `control.haptics.device_id`，启用 `receiver_confirmed` 和 `enabled`。历史或占位 ID 不能证明当前连接身份。

外层消息使用 `functionName=TeleopHapticV1`，`value` 为 JSON 编码字符串；内层包含 `protocol=1`、`hand=1`、`amplitude`、`duration_ms`。接收端将振幅限制为0.5，时长限制为200ms，提交间隔至少500ms。Unity 的时长支持依赖运行时，脚本另有定时协程调用 `StopHaptics`，实际时长及设备支持仍需测量。

电脑端采用独立 SDK 进程和有界队列，队列满则丢弃通知，SDK 阻塞不会在机械臂控制线程发送。J4 余量不大于12°时提醒，不大于3°时增强，并限制频率。震动关闭时终端提醒仍可用。提交回执带有 `physical_vibration_confirmed=false`。

接口参考：[XRoboToolkit Unity Client 事件源码](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/blob/main/Assets/Scripts/Network/TcpHandler.cs)、[Unity XR SendHapticImpulse](https://docs.unity3d.com/6000.0/Documentation/ScriptReference/XR.InputDevice.SendHapticImpulse.html)。需要确认实际安装客户端的 API 兼容性。
