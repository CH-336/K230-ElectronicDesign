# ESP32-H01 烧录与回退

## 当前板卡识别结果

```text
端口：COM3
SoC：ESP32-S3 revision 0.2
Flash：8 MB
Flash接口：quad
原厂启动模式：DIO
```

## 已保存的原厂完整备份

文件：

```text
artifacts/esp32/ESP32-H01_mjpeg_ap_only/factory_backup/
ESP32S3-Cam_factory_full_flash_8MB_20260730.bin
```

大小：`8388608`字节

SHA256：

```text
BD44CD245E628674C3D46AE0E975B9BF1963C0B69BBE09C8F102E0E3E3409E40
```

这是当前实物板读出的完整8 MB Flash，优先使用它进行原样回退。

## 候选合并固件

文件：

```text
artifacts/esp32/ESP32-H01_mjpeg_ap_only/firmware/
ESP32-H01_mjpeg_ap_only_8MB_DIO_OPI_v0.bin
```

SHA256：

```text
CAD1BA074D430A3963C7552BE16B59BB1F323E202B4079A4268F919FD3F7E52F
```

镜像已经通过esptool结构和校验哈希检查，写入偏移为`0x0000`。

## 写入候选

关闭所有串口助手后执行：

```powershell
esptool.exe --chip esp32s3 --port COM3 --baud 921600 `
  write_flash 0x0000 ESP32-H01_mjpeg_ap_only_8MB_DIO_OPI_v0.bin
```

写入完成后打开`COM3`、`115200 8N1`，保存从复位开始的完整日志。

## 完整回退

如果候选不启动、PSRAM失败、摄像头失败或性能更差，写回完整备份：

```powershell
esptool.exe --chip esp32s3 --port COM3 --baud 921600 `
  write_flash 0x0000 ESP32S3-Cam_factory_full_flash_8MB_20260730.bin
```

恢复后重新连接原厂热点：

```text
HW_ESP32S3CAM
http://192.168.5.1
```

## 证据边界

- 完整Flash读取成功不等于候选硬件测试成功；
- 候选主机编译成功不等于PSRAM、摄像头或Wi-Fi兼容；
- 只有真实烧录、出图、帧率、延迟和稳定性测试完成后才能更新状态。

