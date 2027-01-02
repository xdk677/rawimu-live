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
此版本基于已发布的 optimize/viewer-performance-ui 分支。运行 python build_portable.py 生成 dist/RawImuLive 后，请把 Start-Offline.cmd、RELEASE.md、示例 JSON、docs/protocol.md 和 LICENSE 与程序一并保留。也可直接运行 python src/rawimu_live.py --no-autostart --renderer canvas。

## 2027-01-02 验证记录

203 项中 195 项通过、8 项跳过。已打包并验证程序参数入口。

直接双击原版 EXE 可能自动连接默认串口。真机速率、温度换算、OpenGL 及长时录制应现场验证。

基线提交为 9badd4c7750b。请在独立目录核对本分支后再决定是否合入主分支。
