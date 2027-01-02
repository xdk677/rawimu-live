# RAWIMU 惯导工作台 · rawimu-live

包含 RAWIMUSB 短帧解码与 100 Hz 预设，新增离线启动入口，避免初次试用时自动连接串口。

## 快速开始

优先运行 Start-Offline.cmd。回放前选对 IMU 型号及日志文件，图形加速异常时可继续使用 Canvas。

## 从源码验证

Windows x64 使用 Python 3.12。先创建并激活独立虚拟环境，在仓库根目录执行以下命令。便携版请完整解压，保留 _internal 目录。重新打包前先移走上次构建目录及用户数据。

~~~
python -m pip install -r requirements.txt pytest pyinstaller
python tests/run_all.py
python build_portable.py
~~~

### 本地构建
此版本基于已发布的 optimize/viewer-performance-ui 分支。运行 python build_portable.py 生成 dist/RawImuLive 后，打包脚本同时复制模板、离线启动文件、用户手册及模型授权信息。请完整保留目录。也可直接运行 python src/rawimu_live.py --no-autostart --renderer canvas。

### 可选的 Windows EXE 回归
在专用测试桌面中使用 PowerShell 执行。测试程序仅连接本机回环，启动自己的界面并对该测试窗口发送 F8 键。

~~~
python -m pip install pywinauto
$env:RAWIMU_RELEASE_EXE = (Resolve-Path dist/RawImuLive/RawImuLive.exe).Path
python tests/run_all.py
~~~

## 2027-01-02 验证记录

203 项中 198 项通过，5 项 macOS 专用渲染测试在 Windows 上跳过。已通过 EXE 示例回放、无效输入拒绝、TCP 回环录制和说明链接检查。

直接双击原版 EXE 可能自动连接默认串口。真机速率、温度换算、OpenGL 及长时录制应现场验证。

基线提交为 9badd4c7750b。请在独立目录核对本分支后再决定是否合入主分支。
