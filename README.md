# SN65HVD230 收发器通道测试工具

用于验证「USB-TTL → SN65HVD230 → CANH/CANL 差分线 → SN65HVD230 → USB-TTL」物理收发链路是否通畅的独立 EXE 工具。

## 功能

- 自动识别本机串口，选择 A / B 两路 COM 口与波特率（8N1，无流控）
- 一键「开始测试」：A → B、B → A 轮流自动发送固定 16 字节测试帧
- A / B 左右双栏实时显示 `[TX]` 发出与 `[RX]` 收到的数据
- 右侧大字显示 **OK**（绿）/ **ERROR**（红）；采用最近 5 次结果滑动窗口判定，断线即 ERROR，重连后自动恢复 OK
- 波特率下拉支持**测试中不停止、随时切换**（1200~921600），切换后自动重开两路串口并清空判定窗口继续测
- 「自动查找波特率」：遍历常用波特率，找到双向可通的一档并自动切换

## 使用要点

1. 两路 USB-TTL 各自接一块 SN65HVD230 模块，**同名相接**：`TTL-TXD → 模块-TXD`、`TTL-RXD → 模块-RXD`（不要交叉；与两个 TTL 直连时的交叉接法相反）
2. 两块模块之间 `CANH ↔ CANH`、`CANL ↔ CANL`、`GND ↔ GND`，两端各接 120Ω 终端电阻
3. 模块需 3.3V 供电，Rs 引脚不要拉高进入待机模式
4. 总线为半双工，两端不要同时发送

## 原理边界

SN65HVD230 只是 CAN 物理层收发器，不含 CAN 控制器。本工具验证的是 **UART 字节经差分总线的透明透传**，不生成 CAN 帧（SOF/ID/CRC/ACK），因此任何串口助手、任意内容、任意一致波特率均可直接收发；但无法用它模拟 CAN 节点与带 CAN 控制器的 MCU 对话，那种场景需要 USB-CAN 适配器。

## 文件说明

| 文件 | 说明 |
|---|---|
| `can_transceiver_tester.py` | 主程序源码（Python 3.12 + tkinter + pyserial） |
| `CAN收发器通道测试工具.exe` | 打包后的单文件可执行程序（由 .gitignore 排除，见 `测试方法.zip`） |
| `测试说明.txt` | 硬件连接与测试方法说明 |
| `测试方法.zip` | 档案包：含测试说明与 EXE 成品 |

## 打包方式

```bash
python -m venv .venv
.venv\Scripts\pip install pyserial pyinstaller
.venv\Scripts\pyinstaller --onefile --noconsole --name "CAN收发器通道测试工具" can_transceiver_tester.py
```

佳文电子 版权所有
