# Controller haptics receiver source

English | [简体中文](README-ZH.md)

**Source preview only.** No headset APK has been compiled, installed or validated for this release. PC-side submission does not establish physical vibration. All published profiles keep haptics disabled and the device ID empty.

`TeleopHapticsReceiver.cs` subscribes to XRoboToolkit Unity Client's `Robot.TcpHandler.ReceiveFunctionEvent`, receives `TeleopHapticV1`, and submits a short right-controller impulse through Unity XR. It does not control the robot.

1. Add the script under `Assets` in the compatible XRoboToolkit Unity Client project. It installs its component at runtime without a scene edit.
2. Build with that project's required Unity and PICO SDK versions and install the APK on the headset. No Unity editor was available during this release preparation; C# compilation and integration remain unverified.
3. Verify vibration independently, identify the current device ID, then set `control.haptics.device_id`, `receiver_confirmed` and `enabled` in a private local configuration. A historical or placeholder ID is insufficient evidence of the current connection.

Outer messages use `functionName=TeleopHapticV1` and a JSON-encoded string in `value`. The inner payload contains `protocol=1`, `hand=1`, `amplitude` and `duration_ms`. The receiver caps amplitude at 0.5, duration at 200 ms and submissions to at least 500 ms apart. Unity's duration support depends on the runtime; a timed coroutine also requests `StopHaptics`. Actual impulse duration and device support still require measurement.

The PC uses a separate SDK process and a bounded queue. Full queues drop notifications and a blocked SDK does not send on the arm-control thread. J4 margin at or below 12 degrees generates a warning; at or below 3 degrees it uses a stronger notification, with rate limiting. Terminal warnings remain available when haptics are disabled. A submission acknowledgement carries `physical_vibration_confirmed=false`.

Interface references: [XRoboToolkit Unity Client event source](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/blob/main/Assets/Scripts/Network/TcpHandler.cs), [Unity XR SendHapticImpulse](https://docs.unity3d.com/6000.0/Documentation/ScriptReference/XR.InputDevice.SendHapticImpulse.html). The installed client must be checked for API compatibility.
