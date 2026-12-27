# Nori Camera 2.2.0 开发与验收

正式发布包的使用方法见 README.md。开发机使用 Windows 10/11 x64 和带 Tcl/Tk 的 CPython 3.12.10 x64。在完整解压的源码目录运行 PowerShell。请保持源码包的 config.ini 为发布模板。

~~~powershell
py -3.12 -m venv .venv
$python = (Resolve-Path .\.venv\Scripts\python.exe).Path
& $python -m pip install -r requirements.txt
& $python -m pip check
.\build_release.ps1 -Python $python -Output .\dist
~~~

构建使用 PyInstaller 的目录模式和无控制台子系统。也可用 `& $python -B build.py .\dist`。如果系统的 Tcl 自动定位失效，给 build_release.ps1 传入 -TclRoot 参数指向 CPython 的 tcl 文件夹。每次构建指定新的输出目录。脚本校验板端包和空密码，输出便携目录、正式 ZIP、源码 ZIP 和两份哈希。构建不会将现有日志、录制目录或额外 SDK 加入 ZIP。

## 文件

- win/src/desktop_entry.py 在主入口调用 freeze_support，使用按安装路径命名的 Windows 事件完成单实例唤醒，并把输出写入 UTF-8 日志。
- desktop.py 的主线程管理登录、SSH 指纹确认、托盘、运行状态和离线入口。launch.py 与 board.py 在后台连接板卡。
- tcp_receiver.py 负责 NRT2、共享预览和录制。独立 GUI 进程运行 gui.py。命名管道控制文件仅在运行时保存在 logs/runtime/control.json。
- tools_ui.py 调用 validate_segment.py 和 offline/nori_raw_process_v3.py。开发模式保留原始离线 CLI 的 PNG、灰度等高级参数，运行 CLI 时请将 win/src 放入 PYTHONPATH。
- 直接从源码调试可运行 `& $python -B win\src\desktop_entry.py`。图标在打包时生成。源码调试如需托盘图标，可从正式包的 _internal 复制 camera.ico 到源码根目录。

## 测试

在发布包的副本上测试。为回放提供项目旧版 Nori-Windows-x64-v2.0.0-rc1/sample（包含 raw_frames.bin、raw_index.csv、capture_summary.json）。该样本不随新版分发。恢复测试默认从源码目录的同级旧版目录读取样本。

~~~powershell
$kit = ".\dist\Nori-Windows-x64-v2.2.0"
$sample = "..\Nori-Windows-x64-v2.0.0-rc1\sample"
& $python -B tests\check_ssh.py
& $python -B tests\check_window.py $kit
& $python -B tests\check_exe_stream.py $kit $sample
& $python -B tests\check_preview_recovery.py --gui
& $python -B tests\check_preview_fps.py --sample $sample --all
~~~

check_window 要求密码为空。check_exe_stream 在中文临时目录启动两个独立回放会话，以本机地址临时建立模拟 SSH 服务，只接收同机连接，收到的远端命令只做匹配检查。全程不连接真实板卡，模拟发送端用现有样本构造可验证的 NRT2 会话。该测试会用源码模块回读与导出 EXE 的录制结果。

仅在相机空闲且需要实机采集时运行 `& $python -B tests\check_live.py $kit`。使用全新的发布包测试副本，在 Windows 图形窗口登录。程序从首帧起第 20 至 30 秒录制，在第 90 秒请求安全停止，随后校验片段。真实采集内容保留在验收副本的 recordings，分发请使用未修改的正式 ZIP。
