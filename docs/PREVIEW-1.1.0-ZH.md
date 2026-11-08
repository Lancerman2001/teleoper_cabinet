# v1.1.0-preview.1

[English](PREVIEW-1.1.0.md) | 简体中文

**预览版，尚待实机验证。** 默认 `main` 分支及推荐稳定版仍为 **v1.0.1**。本次功能独立保存在 `preview/1.1.0` 分支与固定标签 `v1.1.0-preview.1`。v1.0.0、v1.0.1 原下载保留。

发布标题包含 **Preview**，GitHub 的 **Latest** 指向本版本。GitHub 不允许原生 prerelease 同时成为 Latest，因此仅为实现这一显示，API 的 `prerelease` 字段设为 false。产品状态仍是预览版；正式 v1.1.0 必须经过进一步测试和改进，Latest 不代表稳定。

## 新增按键

全功能模板启用 `control.operator_stop_buttons`，其他配置按自身开关决定行为。

| 操作 | 预览版行为 |
|---|---|
| 运动中、握住 Grip 或正在停止时按右 Trigger | 请求控制器停止并锁定，禁止后续机械臂目标和新的 A/B 指令，程序继续运行 |
| 左摇杆按下 | 请求停止、确认停稳、保存录制并退出本次遥操作程序 |
| 松开右 Grip | 保留日常运动段停止功能 |
| 空闲且未锁定时按右 Trigger | 保留粗定位坐标系对齐功能 |
| 右摇杆按下 | 只在独立腕部实验中准备 J4 回退，本次按键本身不会启动运动 |

停止按键读取不依赖有效手柄位姿，已计算目标在发送前仍会检查停止键。无效、停更、倒退的按键数据不能充当新鲜的松开。Trigger 停止优先于跟随、摇杆和腕部回退，同一轮 A/B 边沿会丢弃。夹爪准备阶段也能用左摇杆停止退出。此前夹爪命令可能已送达设备，软件停止不能撤销已发生的动作。

停止锁定不会因松开 Trigger、握住 Grip 或重连而解除。恢复时先等待停稳确认，松开 Grip、Trigger、A/B 和两只摇杆按键，双杆回中，然后**重新按一次右 Trigger**。必须通过停止门禁才能对齐、重新接合；松开 Trigger 后再新按 Grip。复位回到粗定位并丢弃旧目标。停稳超时按故障处理，即使已经请求退出也不报告正常停稳。

两个按键均依赖软件、通信和控制器响应。左摇杆是受控退出，不是硬件急停；这些操作都不会自动打开夹爪，也不会把关节角度设为零。

## 独立腕部实验

普通全功能模板保持 `control.wrist_recovery.enabled: false`。独立模板启用实验，但现场确认仍关闭。应按 v1.0.1 的部署流程复制并配置本地文件，不要为了通过检查直接修改确认标志。

```bash
cp toolkit/config.wrist-recovery.template.yaml toolkit/config.wrist-recovery.local.yaml

# After completing the local site configuration, validate without device IO.
./wrist_recovery_test.sh --template "$PWD/toolkit/config.wrist-recovery.local.yaml" --prepare-only

# Real-device entry: run manually only when the site is ready.
./wrist_recovery_test.sh --template "$PWD/toolkit/config.wrist-recovery.local.yaml"
```

1. 先完成本轮已有的低速松 Grip 试停准入。
2. 小幅运动时主动验证右 Trigger 停止，确认停稳并按上述流程复位。同一轮通过此项验证后才能准备回退。
3. J4 接近软件边界时，停稳、松 Grip、双杆回中，按下并松开右摇杆以请求路径。
4. 只有路径通过后，新按住右 Grip 才执行。松 Grip、按 Trigger、按左摇杆、拨杆或按 A/B/Y 均会中止回退。
5. 完成后请求停止并保持锁定，需复位、重新对齐才能普通操作；不会自动再次回退或恢复旧目标。

| 约束 | 预览版上限 |
|---|---|
| J1～J3 | 规划路径固定不动；实测漂移过大拒绝继续 |
| J4 回退 | 每次最多3°，朝范围内部回退 |
| 关节速度 | 最多2°/s |
| 全路径工具原点位移 | 相对初始 Arm_Tip 参考点最多2mm |
| 朝向变化 | 最多5° |
| 关节跟踪误差 | 最多1° |
| 执行时长 | 最多5秒 |

J5 搜索小幅几何补偿，J6 反向配合。规划对全路径采样，并保留20%位置／朝向余量，每个执行步再次检查反馈。复用当前 FK，不做整圈跳转、自动回零或障碍避让。没有满足约束的路径则保持停止。

**Arm_Tip 尚未标定为实际夹持中心。** 模型2mm约束不能证明手指、物体或真实运动只有2mm；本预览版尚未实机测试。回退行保留诊断状态／命令，并标记 `control_mode=wrist_recovery`、`demonstration_valid=false`，不作为普通模仿学习示范段。

## 震动状态

终端 J4 余量提醒可独立使用。包含电脑发送端和 [Unity 接收源码](../vr_client/README-ZH.md)。所有发布模板的震动默认关闭、设备 ID 为空，`receiver_confirmed: false`。没有编译或安装新版头显 APK，尚未验证实际震动。

SDK 发送放在独立进程，通过有界队列提交，SDK 阻塞时不会在机械臂控制线程发送。SDK 回执明确记录 `physical_vibration_confirmed: false`。接收端编译、设备身份、API 兼容性、震动时长及手柄响应均待验证。

## 离线检查与回退

使用 [ENVIRONMENT-ZH.md](ENVIRONMENT-ZH.md) 描述的环境。以下命令会在主进程及派生的合成测试进程中禁止真实机械臂连接、头显初始化和网络连接；保留本地进程通信。

```bash
./offline_check.sh
./offline_check.sh --features-only

# Optional: inspect an existing independent backup; this creates no backup.
./offline_check.sh --rollback-root /path/to/backup
```

默认执行完整测试、两段各240行的合成示范和临时启动配置准备。发布模板的确认保持 false，仅临时模拟配置赋予确认。报告写入用户状态目录；可选回退检查还对比前后文件哈希，不验证真机或另行改变的依赖环境。

本机开发检查点通过775项测试，未改动的回退副本通过723项。发布目录还包含既有发布默认值测试，并使用合成运动学数据单独验证，结果见 [VALIDATION-ZH.md](VALIDATION-ZH.md)。发布包不含运行日志、录制、私有参数、备份及 SDK 二进制。

稳定运行请获取 [v1.0.1](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.1)，独立保留环境与本地配置。该版本不具备此次新增的停止键映射。
