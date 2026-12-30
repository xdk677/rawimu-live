# RAWIMU Workbench 2026.12.15-R3 · Windows x64

支持 RAWIMUSB 二进制短帧实时显示、录制与回放。连接后按 Ctrl+4，点击“填入 RAWIMUSB · 100 Hz”，确认目标后点击“发送命令”。预设使用 ASCII 和 CRLF，发送 `LOG RAWIMUSB ONTIME 0.010000 0.000000 NOHOLD`。设备已输出时无需再次下发。

## 启动与连接

完整解压 `RawImuLive_2026.12.15-R3_Windows.zip`，保留 `RawImuLive` 文件夹内的 DLL、模型和配置模板。目标电脑无需安装 Python。

- 双击 `RawImuLive.exe` 自动连接 **COM48 / 921600 / M22P**。连接后程序依次查询 `log version`、`SETBOARDINFO`、`setinstype`，在顶部显示设备信息。
- 如需先选择端口、设备型号或网口模式，在程序目录运行 `.\RawImuLive.exe --no-autostart`。支持串口、TCP 客户端、TCP 服务端和 UDP 接收。
- 离线分析可点击“打开回放”，或运行 `.\RawImuLive.exe --imu M21 --replay "D:\data\sample.dat"`。回放时按采集设备选择 M21、M22、M22P（SMI980）或 M1633，型号会影响物理量和温度换算。
- 如果显卡无法正常显示模型，使用 `--renderer canvas`。报文格式和换算系数见[协议说明](docs/protocol.md)。

## 窗口操作

![监控总览，合成数据示例](docs/images/ui_python_status_overview.png)

顶部导航从左到右依次为监控总览、IMU 状态分析、GPIMU 分析和命令发送，可用 **Ctrl+1** 到 **Ctrl+4** 切换。左上角菜单保留文件、连接、视图、工具和帮助。窄窗口下可从“视图”恢复布局。

数据源、回放和录制集中在顶部工具栏。“极速”按解析速度回放。左侧三维姿态下方可切换 IMU 型号和姿态解算方式，执行姿态归零及重新标定。底部显示采样率、平均间隔、温度、加速度模长、帧数和 CRC 错误。

| 要做的事 | 操作 |
|---|---|
| 检查收数 | 在“监控总览”查看时间间隔与计数间隔。100 Hz 数据通常约为 10 ms，连续计数间隔为 1，255 回到 0 属于正常回绕。 |
| 定位故障 | 在[IMU 状态分析](docs/images/ui_python_status_analysis.png)右上角查看 GyroX、GyroY、GyroZ、AccX、AccY、AccZ、Temp、FUSA 八路故障电平。 |
| 分轴观察噪声 | 点击[六轴分析](docs/images/ui_python_axis_analysis.png)，分别查看三个角速度轴和三个加速度轴。 |
| 查看局部数据 | 按 **F6** 冻结显示，移动鼠标读取附近采样点，用滚轮缩放、拖动平移、双击复位。实时采集和录制仍在继续。再按 **F6** 恢复。 |
| 定位回放 | 在[回放时间轴](docs/images/ui_python_replay_timeline.png)中暂停或跳转。横轴可切换相对时间和 GPS 周内秒。 |
| 分析 GPIMU | 在[GPIMU 分析](docs/images/ui_python_gpimu_monitor.png)跟随当前数据源，或单独打开文件。M22P 对应 SMI980，类型为 1E。全零帧会单独计数。 |
| 发送命令 | 在[命令发送](docs/images/ui_python_command_view.png)查看接收内容并向当前连接发送命令。回放文件时不可下发。 |

## 录制与检查

1. 连接后点击“原始 DAT”选择保存位置，或按 **F8** 快速开始录制，再按一次停止。文件包含从串口或网络实际收到的字节，包括未识别内容。点击“记录 CSV”可同时记录解析结果。
2. 默认目录为 `%LOCALAPPDATA%\RawImuLive\Recordings`。手动另存成功后本次运行沿用所选目录。首选位置不可写时尝试程序旁的 `Recordings`，以状态栏显示的路径和字节数为准。
3. 停止录制后，通过“打开回放”验证录制内容。如需重新观察当前连接，使用“清空数据”。已保存的文件保持不变。
4. 点击“静态性能”，选择当前会话或载入 DAT / CSV，填写起止秒数和平滑窗口（例如 10 s）。先检查[选段质量与统计](docs/images/ui_python_performance_stats.png)，确认静止后再查看 [Allan 偏差](docs/images/ui_python_performance_allan.png)。[六轴平滑](docs/images/ui_python_performance_smoothing.png)仅用于观察趋势，Allan 使用原始测量值。最小 Allan 偏差不能直接作为零偏不稳定性。

## 从源码构建与验收

在 Windows 项目根目录打开 PowerShell。此版本使用 64 位 Python 3.7 和 PyInstaller 5.2 构建。仅打包机和测试机需要下列依赖，图形测试需要可交互桌面。

```powershell
python -m pip install -r requirements.txt pyinstaller pywinauto
.\build_exe.bat
python tests\run_all.py --package .\dist\release\RawImuLive_2026.12.15-R3_Windows.zip
```

首次构建生成 `dist\release\RawImuLive\RawImuLive.exe` 和同级发布目录下的 ZIP。已有目录会保留，后续构建依次使用 `release_2`、`release_3` 等。验收时用脚本输出的实际 ZIP 路径。可选的 `build_exe.bat onefile` 额外生成单文件版，需要目标电脑允许写入临时目录，交付 ZIP 仅包含目录版。

不带 `--package` 时运行源码测试。指定本地构建的 ZIP 后，测试将检查文件清单，解压到临时目录，运行三个型号的回放自检、无效输入检查和 TCP 回环录制，核对 F8 录制字节及窗口截图。串口使用模拟设备测试，网口使用本机回环。现场仍需用实际板卡确认接线、波特率、设备应答及长时间采集。

命令行 `--selftest` 能识别纯 GPIMU 和混合数据，输出各自的有效帧数及校验错误数。返回 0 表示存在可解析数据，不能证明数据无丢帧或设备性能合格。使用 `--truth` 比对姿态时必须包含 RAWIMU。
