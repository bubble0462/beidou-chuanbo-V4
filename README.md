# beidou-chuanbo-V4

V4 船舶板北斗终端固件（STM32L431 + FreeRTOS）。

## 工程说明

| 目录 | 内容 |
|------|------|
| `App/` | 业务逻辑（定位上报、围栏等） |
| `Bsp/` | 板级驱动（按键、LED、UART 传输） |
| `Core/` | CubeMX 生成的初始化与中断 |
| `Protocol/` | 北斗二代帧解析/发送 |
| `Drivers/` | STM32L4 HAL + CMSIS（精简，不含 DSP/NN） |
| `Middlewares/` | FreeRTOS |
| `MDK-ARM/` | Keil µVision 工程（不含编译产物） |
| `Tests/` | 主机侧单元测试源码 |

## 打开工程

1. 用 Keil 打开：`MDK-ARM/beidou.uvprojx`
2. Rebuild → 产物在 `MDK-ARM/beidou/`（已 gitignore）
3. 烧录生成的 `beidou.hex`

CubeMX 配置：`beidou.ioc`

## 版本管理建议

- 只提交**源码与工程配置**，不提交 `.o` / `.axf` / `.hex` 等构建产物
- 改业务优先动 `App/`、`Bsp/`、`Protocol/`；`Core/` 尽量用 Cube 重新生成后 diff 核对
- 日常回滚示例：

```bash
git log --oneline
git checkout <commit> -- App/ Bsp/ Protocol/
```
