# extension_penlin

机器人喷淋系统开发

## BleUart 启动命令

```bash
env QT_FONT_DPI=72 QT_SCALE_FACTOR=1.6 /opt/BleUart/BleUart
```

## 代码同步thor 开发机

```bash
cd /data/coding/tianji/extension_penlin
# rsync
rsync -avz control_valve_ble.py control_valve.py README.md user@192.168.0.44:/data/extension_penlin/
```