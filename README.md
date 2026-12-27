# Nori-Stereo-IMU

双目相机与 IMU · Windows x64 v2.2.0

[下载 Windows x64 便携版](https://github.com/Johnson-jelly/Nori-Windows-x64-v2.2.0/releases/download/v2.2.0/Nori-Windows-x64-v2.2.0.zip) · [发布文件与 SHA-256 校验值](https://github.com/Johnson-jelly/Nori-Windows-x64-v2.2.0/releases/tag/v2.2.0) · [从源码构建](BUILD.md)

## 快速开始

1. 把整个 ZIP 解压到本机可写目录，保留 `_internal`。新电脑无需安装 Python、OpenSSH 或第三方库。创建桌面快捷方式时让它指向原目录的 EXE。
2. 用记事本打开 `config.ini`，在 [board] 填写 `ip`。账号字段是 `user`，默认 pi。端口字段是 `ssh_port`，默认 22。密码可留空，或在 `password` 后按原文填写，勿加引号。保存为 UTF-8。
3. 双击 `NoriCamera.exe`。密码留空时，在登录窗口输入密码并按回车。首次连接请核对板卡 SSH 指纹，一致后再确认。自检完成后自动显示相机，控制面板在收到首帧后隐藏。
4. 默认只预览，到 300 秒自动结束。F9 开始录制，F10 停止录制，F12 安全结束采集并退出。运行中再次双击同目录的 EXE 可调出控制面板。使用新版之前先结束旧版本的采集。

从 2.0.x 升级可沿用原 `config.ini`。缺少 `[preview]` 时程序使用下方默认值。未配置 `transport` 时默认使用 SSH。无需更改 Windows 网络类别或入站防火墙规则。

密码写入配置后会以明文保存在本机。可将 `password` 留空，每次在启动窗口输入，输入不回显。请妥善保管已填写的目录，分发时使用未修改的原始 ZIP。

## 实时预览

双击 `NoriCamera.exe` 时读取同目录 `config.ini` 的以下设置。修改配置后重新启动程序即可，无需改动板卡配置。

```ini
[preview]
fps = 30
image_width = 640
image_height = 480
show_overlay = true
show_imu = true
show_attitude = true
show_curves = true
imu_refresh_fps = 10
```

| 参数 | 作用 |
|---|---|
| `fps` | 1 到 30 的整数。30 跟随相机实际帧率，低于 30 时按相机曝光时间抽取预览帧。 |
| `image_width`、`image_height` | 每只眼的预览宽度为 320 到 1280 的偶数，高度为 180 到 960。建议 640 × 480 或 800 × 600。非 4:3 的预览区域会留黑边。窗口超出桌面时自动缩小。 |
| `show_overlay` | 显示左右目标签、相机、接收和 IMU 速率以及 CRC 错误计数。 |
| `show_imu` | 显示 IMU 数值、时间戳和陀螺仪偏置。 |
| `show_attitude` | 显示 IMU 姿态坐标轴及角度。 |
| `show_curves` | 显示加速度和角速度曲线。 |
| `imu_refresh_fps` | 面板目标刷新频率，1 到 30 的整数，最高随实际预览帧率。它不改变 IMU 采样率。 |

开关可填 `true` 或 `false`。只看双目图像时将三个面板开关都设为 `false`，图像上的标签由 `show_overlay` 单独控制。录像始终保存原始 MJPG 2720 × 960 数据，含 160 像素元数据区及左右目各 1280 × 960。显示缩放、叠字和暂停不会写入录像。

程序只解码一次原始帧，通过共享内存传递预览像素。Windows 优先使用 GDI 显示。预览忙时会跳过过期画面以降低延迟，采集、IMU 解码与原始录制仍逐帧执行。窗口右上角的 GUI FPS 统计最近最多 60 个不同画面的显示速率。`gui_stats.json` 记录整个会话的平均 GUI FPS、面板刷新率和最长显示间隔。处理器负载、暂停和窗口状态都会影响实测结果。

## 操作和文件

- 默认只预览。F9 开始录制，F10 停止当前片段。待状态回到 IDLE 后可继续录制。录制盘需至少保留 2 GiB 可用空间。
- F12、Q、Esc 或关闭预览窗口会结束本次采集。控制面板右上角的关闭按钮也会请求停止。若要保留采集，请使用“隐藏面板”或最小化预览。等待程序完成传输确认和文件校验，避免用任务管理器强制结束。
- 右键系统托盘的 Nori Camera 图标，可打开控制面板、显示预览、开始或停止录制、打开目录、查看日志或停止采集。托盘不可用时可再次双击同一目录的 EXE。
- 如果预览进程意外退出，后台继续采集及已开始的录制。控制面板自动恢复，也可再次双击同目录的 EXE，选择“停止采集并退出”。已崩溃的预览不能在当前会话重建。若整个主程序异常终止，请先确认板卡上的相机发送进程已结束。
- 单实例保护范围是当前 Windows 会话中的同一安装目录。不同版本、不同目录之间不共享控制。控制面板可取消连接，正在执行的板卡自检可能需要数十秒才能结束。
- 查看 `stream_summary.json` 中的 `stop_trigger` 和 `source_stop_reason` 可区分手动停止、关闭窗口与板端时长上限。预览意外退出会标记 `gui_unexpected_exit`。预览失败时请独立核对传输和录制结果。
- P 暂停或恢复显示。S 保存当前预览截图。显示帧率可能低于采集帧率。
- 启动日志在 `logs/`。采集结果保存在 `recordings/live_日期_时间_序号/`。仅预览也会生成日志和统计，原始数据只在录制时写入 `segment_0001` 等子目录。查看 `stream_summary.json` 中的 STREAM_TRANSPORT_INTEGRITY 和 gui_status，正常为 PASS。板端运行日志在 `board.log`。
- 离线操作时先退出采集，在启动 EXE 时按住 Shift 直到控制面板出现。密码留空时也可以直接在登录页操作。点击“校验片段”或“导出 JPG + IMU”，选择包含 segment_summary.json 的目录。校验写入 strict_validation.json。导出在通过校验后写入新的 export_时间 目录，包含 cam0、cam1、frames.csv、stereo.csv、imu.csv 和 processed_summary.json。原始文件保留。

## 环境和高级设置

使用 Windows 10/11 x64、USB 3.0 相机和能互通的千兆局域网。Windows N 版需有 Media Feature Pack。

- `transport = ssh` 使用板端 SSH 服务提供的远程端口转发。程序向板端申请一个仅用于本次采集的 127.0.0.1 临时端口，沿已认证的 SSH 连接传输相机数据和停止指令，结束时释放。Windows 不在网卡上监听 9000。板端 SSH 服务需要支持远程端口转发。
- `transport = tcp` 保留旧版局域网直连，适用于板端禁止 SSH 转发且允许板卡访问 Windows 的可信专网。原始图像通过独立 TCP 明文传输。只有此模式使用 `windows_ip` 和 `tcp_port`。默认根据 SSH 出站地址选择 Windows 网卡，也可手动指定。请确保 9000 端口未占用且网络允许板卡回连。
- `max_seconds = 300` 为本次流的最长秒数，可设为 1 到 86400，例如一小时填 3600。设置仅对当前会话生效。板端自动生成临时配置，保留原有 `rig.yaml` 和 `rig_long.yaml`。
- SSH 主机指纹可在板卡可信终端用 `ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub` 核对。如使用其他密钥类型，请切换对应公钥文件。程序读取现有 OpenSSH 信任记录，首次确认的主机保存在用户目录 `.nori-camera/known_hosts`。如主机密钥变化，请先核实设备身份。

## 板端要求

已有 `~/nori_edge_v2` V2 发送端的板卡可直接使用。请在相机空闲时启动。应用会在采集前运行板端 doctor，检查 SDK、USB 速度和实际取帧。若失败，请确认相机为 DECXIN 1bcf:2d52，USB 速度为 5000M，当前用户可访问视频设备且无其他进程占用。

全新板卡需要 Ubuntu 24.04 ARM64、Python 3.12、Bash、SSH、lsusb、V4L2 及对应权限。另需取得厂商 ARM64 SDK 10.00.06。在 EXE 旁新建 edge 文件夹并放入 `libNori_Xvision_Std.so`。仅当 `~/nori_edge_v2` 不存在且 SDK 校验正确时，会通过 SSH 使用随包附带的 V2.0.0-rc1 ARM64 离线安装包创建板端环境。遇到已有但不完整的目录会停止，避免覆盖。手动部署见 `_internal/docs/INSTALL_NANOPI.md`。厂商库不在 ZIP 中。

协议、原始格式与许可见 `_internal/docs/` 和 `_internal/licenses/`。Windows 接收端版本 2.2.0，传输协议 NRT2，沿用配套 V2 发送端。
