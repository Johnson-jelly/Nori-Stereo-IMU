# 许可与依赖
本地SDK材料没有可确认的再分发授权，因此发行tar.gz不包含libNori_Xvision_Std.so。使用者通过厂家合法获取SDK，并传入--sdk。当前验证文件SHA256为31287a04fe04de1c988b0ece1571bb7ec0cec839716be04d73a71bcd0bc3477b，版本10.00.06，AArch64。更换SDK需重新审计和实测，不能只改hash绕过验证。
项目Python原始核心/Metadata算法/ABI按原文件复制，六个冻结源文件未改。本轮新增代码不授予厂商组件任何额外权利。
Python wheel保留原wheel内部dist-info许可：NumPy BSD及其捆绑库声明，OpenCV Apache/BSD及第三方声明，Pillow HPND，PyYAML MIT，psutil BSD，pip MIT。安装后许可也保留在python_deps。分发者需同时遵守各wheel捆绑依赖条款。
Windows v2.2.0 包含 Python 3.12.10 x64、Tcl/Tk 和运行库。各依赖版本和许可文件见 _internal/licenses，Tk 许可见 _internal/_tk_data/license.terms。包内不含厂商 SDK、历史数据、主机信任记录、SSH 私钥或密码。
