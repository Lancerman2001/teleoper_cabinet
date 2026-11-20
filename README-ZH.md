# PICO4U 遥操作与 RealSense 记录

[English](README.md) | 简体中文


**仓库首页说明：**默认 main 分支保留 v1.0.1 功能代码。使用下方 v1.1.0 操作步骤前，请下载正式版，或先在克隆目录执行 `git checkout v1.1.0`。
**v1.1.0 是基于 1108 遥操作方案的正式版本。**它为六轴 RealMan 机械臂提供相对笛卡尔控制、摇杆精调、夹爪操作，以及单台 RealSense D435/D435i 的分段记录。仓库为私有仓库，下载需要仓库访问权限。

## 版本与下载

| 版本 | 下载 | 说明 |
|---|---|---|
| **v1.1.0 — 推荐稳定版 · Latest** | [源码 ZIP](https://github.com/Lancerman2001/teleoper_cabinet/archive/refs/tags/v1.1.0.zip) · [发布页](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.1.0) | 1108操作流程、启动定位与相机预热、按任务采集、摇杆控制、无限时及可选60秒配置 |
| v1.1.0-preview.1 — 历史预览版 | [原预览源码](https://github.com/Lancerman2001/teleoper_cabinet/archive/refs/tags/v1.1.0-preview.1.zip) | 保留历史预览快照及原标签 |
| v1.0.1 — 上一稳定版 | [源码 ZIP](https://github.com/Lancerman2001/teleoper_cabinet/releases/download/v1.0.1/teleoper_cabinet-1.0.1.zip) · [发布页](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.1) | 已确认的速度档、连续世界Z、反向J6映射 |
| v1.0.0 | [原始源码](https://github.com/Lancerman2001/teleoper_cabinet/releases/download/v1.0.0/teleoper_cabinet-1.0.0.zip) · [发布页](https://github.com/Lancerman2001/teleoper_cabinet/releases/tag/v1.0.0) | 最初发布的基线版本 |

v1.0.1 和 v1.0.0 的历史标签及下载保持不变。依赖安装见[环境说明](https://github.com/Lancerman2001/teleoper_cabinet/blob/v1.1.0/docs/ENVIRONMENT-ZH.md)，部署边界与检查见[验证说明](https://github.com/Lancerman2001/teleoper_cabinet/blob/v1.1.0/docs/VALIDATION-ZH.md)。

## v1.1.0 操作说明

默认全功能入口使用无限时配置；可选的60秒配置会在运动、暂停和模式切换期间共用同一时长预算。

仓库中的 YAML 是通用模板。连接真机前，请复制配置并填写本地控制器地址和工作空间，核对工具及各轴方向，并按需填写相机信息。模板使用仅供文档示例的 192.0.2.1，不填写相机序列号，现场确认项保持关闭。完成现场设置并检查实体急停前，不要启用机械臂运动。

## 本地配置

复制配置，并将单次运行配置指向本地恢复配置：

~~~bash
cp toolkit/config.full-function.unlimited.yaml toolkit/config.full-function.unlimited.local.yaml
cp toolkit/config.full-function.60s.yaml toolkit/config.full-function.60s.local.yaml
cp toolkit/config.normal-restore.yaml toolkit/config.normal-restore.local.yaml
~~~

编辑本地 YAML 以匹配部署环境。在全功能配置中，将 control.one_shot_restore_config 设为 config.normal-restore.local.yaml。请勿公开本地配置；Git 会忽略 *.local.yaml 文件。

先生成并校验一次性配置，此步骤不会连接设备；随后启动无限时配置：

~~~bash
./full_test.sh --template "$PWD/toolkit/config.full-function.unlimited.local.yaml" --prepare-only
./full_test.sh --template "$PWD/toolkit/config.full-function.unlimited.local.yaml"
~~~

需要60秒运动预算时，使用：

~~~bash
./full_test.sh --template "$PWD/toolkit/config.full-function.60s.local.yaml"
~~~

在终端确认后，从0到9选择任务。机械臂会先以5%速度移动到配置的初始关节位置，并等待到位及稳定反馈；相机预热两秒，预热图像会丢弃。这些步骤发生在遥操作之前，不占用可选的60秒运动预算。

## 手柄映射

| 输入 | 功能 |
|---|---|
| 右 Trigger | 粗定位会话对齐；操作前先松开右 Grip |
| 右 Grip | 按住允许机械臂运动；松开后请求停止 |
| 右 A / B | 打开 / 闭合夹爪；启动夹爪提示时也可按 A 处理 |
| 左 Y | 停止并将摇杆回中后，切换粗定位 / 摇杆模式 |
| 右摇杆上 / 下 | 摇杆模式下 Arm_Tip +Z / -Z |
| 右摇杆左 / 右 | J6 旋转；须在部署现场确认方向 |
| 左摇杆上 / 下 | World +Z / -Z |
| 左摇杆左 / 右 | Tool Y 方向 |
| 左 Trigger | 开始一段录制；再次按下后停止、保存并退出 |
| 左 X | 待机时循环切换 RGB、深度和 RGB＋深度 |
| 左 Grip | 不再用于开始录制 |

摇杆模式下，每只摇杆最多选择一个轴；左右摇杆可以组合。粗定位速度上限为60 mm/s、18 deg/s；摇杆模式上限为80 mm/s，J6为30 deg/s。这些是软件指令限制，不是经过认证的实体停机上限。松开 Grip 的常规停止确认仍启用。

## 录制与离线工具

每次会话归入所选任务目录。只有操作者按下左 Trigger 后才开始正式录制；录制前的关节状态不会写入 episode。会话包含元数据和事件；每段操作保存 episode 元数据、状态及所选图像流。

对已有 episode 做时间对齐，或生成回看视频：

~~~bash
./teleop.sh align-episode /path/to/session/episodes/episode
./make_review_video.sh /path/to/session/episodes/episode
~~~

离线自检不会驱动机械臂：

~~~bash
./teleop.sh verify --report /tmp/teleop-1.1.0-verification.json
~~~

离线自检不能验证实体停机性能、工作空间安全，也不能验证头显与机械臂通信。部署前请阅读[验证说明](https://github.com/Lancerman2001/teleoper_cabinet/blob/v1.1.0/docs/VALIDATION-ZH.md)。
