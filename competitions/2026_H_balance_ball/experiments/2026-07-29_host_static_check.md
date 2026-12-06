# K230-H01 主机侧静态检查

日期：2026-07-29

状态：`HOST STATIC CHECK ONLY / NOT HARDWARE VERIFIED`

## 检查对象

`k230/current/K230-H01_rtsp_tablet_demo.py`

## 已执行

使用工作区自带Python读取UTF-8源码并调用：

```python
compile(source, filename, "exec")
```

结果：通过。

同时在只读CanMV源码中核对到：

- `network.AP_IF`；
- `ChnAttrStr`的`bit_rate`、`gopLen`、`src_frame_rate`和
  `dst_frame_rate`参数；
- `Encoder.GetStream()`与`ReleaseStream()`；
- `rtspserver_sendvideodata_byphyaddr()`。

## 未覆盖

- CanMV MicroPython解析器差异；
- 当前K230固件是否包含对应模块；
- 摄像头和Wi-Fi硬件兼容；
- AP模式DHCP与实际IP；
- 编码帧率、延迟、温度和连续稳定性；
- 平板端显示、录屏文件和回放。

