# NanoPi ARM64 安装
适用当前验证的 NanoPi NEO3 Plus / Ubuntu 24.04 ARM64 / Python 3.12 / DECXIN 1bcf:2d52。
解压 nori-nanopi-aarch64-v2.0.0-rc1.tar.gz，在包目录运行：
```bash
sha256sum -c SHA256SUMS
bash install_nanopi.sh --prefix "$HOME/nori_edge_v2" --sdk /path/to/libNori_Xvision_Std.so
```
安装目录必须不存在。安装器不需要 pip 已安装，不使用旧实验目录；固定 wheel 离线安装到 prefix/python_deps。系统需提供 Python 3.12、Bash、glibc、libstdc++、SSH、V4L2 和 lsusb。不会自动升级内核/系统或写入 udev 规则。
SDK 由使用者提供，rc1 检查 ELF64 AArch64、SHA256；doctor 进一步检查实际 SDK=10.00.06、动态库、ABI、枚举、模式2和真实取帧。相机须连接 USB3 5000M，运行用户需具有对应 /dev/video* 的读写权限。原始 /dev/bus/usb 节点不可写并不等于 V4L2 SDK 不可用。
修改 config/rig.yaml 后：
```bash
~/nori_edge_v2/bin/doctor
```
健康检查会短暂打开相机，须在停止采集时执行。仅 INSTALL_FILES=PASS 不表示硬件安装验收通过。
