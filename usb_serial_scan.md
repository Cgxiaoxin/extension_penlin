# USB 串口扫描记录

扫描时间：2026-12-14  
主机：Linux（内核 6.8.0-149-generic）

## `ls -l /dev/ttyUSB0` 是什么

这是 Linux 查看**设备节点**属性的命令：

| 部分 | 含义 |
|------|------|
| `ls` | 列出文件/目录 |
| `-l` | 长格式：权限、属主、属组、大小、时间、路径 |
| `/dev/ttyUSB0` | USB 转串口在系统里暴露出的设备文件 |

典型输出示例：

```text
crw-rw---- 1 root dialout 188, 0 Dec 14 15:27 /dev/ttyUSB0
```

字段解读：

- `c`：字符设备（串口属于这一类）
- `rw-rw----`：root 与 dialout 组可读写，其他人无权限
- `root dialout`：属主 / 属组
- `188, 0`：主设备号 / 次设备号
- 时间：节点创建或最近变更时间

**自己看这个串口**可直接执行：

```bash
ls -l /dev/ttyUSB0
ls -l /dev/serial/by-id/
```

若提示权限不足，把当前用户加入 `dialout` 组后重新登录：

```bash
sudo usermod -aG dialout $USER
```

---

## 扫描结论

当前机器上存在 **1 个 USB 串口**（FTDI FT232R），最可能用于喷淋/开关类串口控制板。USB 描述符不会写“喷淋”，只能确认是通用 UART。

未发现 `/dev/ttyACM*` 等其他 USB 串口。

---

## 串口详情

| 项目 | 信息 |
|------|------|
| 芯片 / 产品 | FTDI FT232R USB UART |
| VID:PID | `0403:6001` |
| 设备节点 | `/dev/ttyUSB0` |
| 稳定路径（推荐） | `/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BH00JJYQ-if00-port0` |
| by-path | `/dev/serial/by-path/pci-0000:00:14.0-usb-0:4:1.0-port0` |
| 序列号 | `BH00JJYQ` |
| 驱动 | `ftdi_sio` |
| 权限 | `crw-rw----`，`root:dialout` |
| USB 拓扑 | `Bus 001`，口 `1-4` |
| 内核挂载日志 | `FTDI USB Serial Device converter now attached to ttyUSB0`（约 15:27） |

---

## 当时 `lsusb` 相关条目

```text
Bus 001 Device 007: ID 0403:6001 Future Technology Devices International, Ltd FT232 Serial (UART) IC
```

其他 USB 设备（鼠标、摄像头、蓝牙、触控等）均非串口，此处从略。

---

## 常用查看命令

```bash
# USB 设备列表
lsusb

# 串口设备节点
ls -l /dev/ttyUSB* /dev/ttyACM*

# 按厂商/序列号的稳定符号链接（插拔后路径不易变）
ls -l /dev/serial/by-id/

# 内核是否把 FTDI 挂到了 ttyUSB
journalctl -k -b | grep -iE 'ttyUSB|FTDI|FT232'
```

---

## 控制探测记录（2026-12-14）

### 关于手上的 Windows 程序

`stc-isp-v6.94L*.exe` 是 **STC 单片机 ISP 烧录器**（写 Flash / 读芯片），**不是**喷淋开关控制上位机。  
Ubuntu 下不应拿它当“开喷/关喷”程序；乱点下载有刷掉 MCU 固件的风险。

### 权限

当前用户 `vitai` 已在 `dialout` 组，可直接打开 `/dev/ttyUSB0`。

### 探测脚本

```bash
python3 /data/coding/tianji/extension_penlin/probe_relay_serial.py
```

结果摘要：

- 被动监听 9600 / 19200 / 38400 / 57600 / 115200：**无主动上报数据**
- 在 9600 8N1 下试发常见继电器帧（LCUS `A0..`、KMTronic `FF..`、聚英 `55..`、ASCII ON/OFF）：**均无回包**
- 串口节点可正常 open/write，说明 FT232 链路通；协议未命中，或板端 MCU 未跑应用固件 / 需外供电 / 实际控制程序另有协议

### 手册结论（已对齐实物）

产品：**FH-RS 系列 RS485 比例调节阀**（电动球阀）

| 项目 | 手册规定 |
|------|----------|
| 物理层 | RS485 |
| 应用层 | Modbus-RTU |
| 串口 | **9600 8N1**（手册也可选 57600；协议文档默认 9600） |
| 红 RD | DC12~24V + |
| 黑 BK | DC12~24V − |
| 黄 YW | 485 **A**（正）→ 接转换器 **TR+** |
| 蓝 BU | 485 **B**（负）→ 接转换器 **TR-** |
| 默认从站 | 示例多用地址 `01`；`0` 默认、`255/FF` 广播 |
| 开度编码 | 角度×100，如 90°=`0x2328`，0°=`0x0000` |
| 写位置 | 功能码 `0x06` 或 `0x10`，寄存器 `0x0001` |
| 读反馈 | 功能码 `0x03`，寄存器 `0x0003` |

常用帧（地址=01）：

- 关阀 0°：`01 06 00 01 00 00 D8 0A`
- 开阀 90°：`01 06 00 01 23 28 C1 24`
- 读位置：`01 03 00 03 00 01 74 0A`
