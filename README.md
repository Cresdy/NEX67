# NEX 67 桌面互动装置

ESP32-S3 读取 8×8 ToF 深度矩阵，驱动双轴云台跟随手部。完整控制台还可控制 RGB 环灯、启动一次约一秒的雷达扫描，以及停止所有输出。

## 制作资料

1. 从 [单台电气 BOM](hardware/单台电气BOM.csv) 和 [五金清单](mechanical/五金清单.csv) 核对物料。整套结构使用 62 颗螺丝、30 颗螺母、4 片平垫和 4 根隔离柱。
2. [载板资料](hardware/) 包含 REV 0.12 KiCad PCB、自定义封装、Gerber 与钻孔包、板形 PDF 和历史 DRC 报告。carrier.sch 与 logic-overview.pdf 属于早期逻辑设计，原理图标注 REV 0.9。实际焊盘和网络请查 [REV 0.12 逐针表](hardware/REV012-pins.csv)。
3. [全 PLA 打印清单](mechanical/print/整套打印件清单.csv) 对应 45 个 STL，按行中数量共打印 54 件。[装机图册](mechanical/assembly/) 配合 [断电装配顺序](mechanical/断电装配顺序与五金.txt) 使用。机械目录另附 Blender 源文件与单台采购清单。
4. 接电前阅读 [注意事项](注意事项.txt)。固件入口为 firmware_core/desktop_unified_v110/desktop_unified_v110.ino。依赖 ESP32 Arduino Core 和 Adafruit NeoPixel。Arduino CLI 编译参数见下方。

```sh
arduino-cli compile --fqbn esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=cdc,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=opi firmware_core/desktop_unified_v110
```

## 操作与验证

Mac 双击 NEX67_FULL_v110/启动实机控制.command，选择 USB 串口。终端保持打开。手机连接同一 Wi-Fi，打开本次终端打印的配对链接。灯光、雷达和跟随分开操作。现场确认外部供电后再点击相应按钮。全部停止后按页面提示重新确认。

v110 已刷入样机并读取版本回报。跟随过程中可能暂失目标。某一轴达到 640 ms 净驱动时间限额会结束跟随，全停后限额仍保留。驱动时长不能换算成实测角度。v076 为对照版本。安装 Python 3 和 C++17 编译器后，在根目录运行 python3 records/V110_OFFLINE/replay.py 可回放 224 帧。

## 编辑外壳模型

解压完整项目，用 Blender 打开 [NEX67_v048_R1.blend](mechanical/NEX67_v048_R1.blend)。已在 macOS 的 Blender 5.2.2 LTS 中从发行 ZIP 验证。场景读出 94 个含顶点的网格对象，Blender 报告的外部文件引用为空。实际修改一个网格顶点、另存并重新打开后，顶点坐标保留了修改。其他操作系统和 Blender 版本尚未实测。送印数量请按打印清单计算，场景网格对象数包含装配展示对象。

## 复用与授权

- **软件使用 MIT**。可以修改、商用和集成固件或控制台，分发副本或实质部分时保留版权及许可声明。
- **PCB 和外壳使用 CERN-OHL-W-2.0**。可以改板、打印、代工及销售实物。交付实物时，向收件人提供对应的完整设计源文件或其获取地址。分发受覆盖的改版设计时，保留声明、记录修改日期和内容，并沿用该许可。改孔位后出售外壳的例子中，源文件应包含对应的可编辑模型。
- **原创文档和图册使用 CC BY-SA 4.0**。可以转载、翻译及商用，分享时署名、附许可链接并注明修改。发布改编作品时使用相同或兼容许可。
- 署名可写“NEX67 项目贡献者”。制作所需的工程图和参数随相应硬件设计授权。完整目录映射、第三方权利说明及许可正文见[授权说明](LICENSE.md)。
