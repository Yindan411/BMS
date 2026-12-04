# BMS — 12S 电池管理系统（STM32F103 + LTC6804）

基于 **STM32F103C8**（Cortex-M3 @72 MHz，64 KB Flash / 20 KB RAM）与 **LTC6804-1** 电池监控芯片的 12 串锂电池管理系统，实现单体电压/温度采集、被动均衡、采样线断线检测、过压/欠压/过流保护，并通过 CAN 总线上报整车仪表。

## 硬件平台

| 项目 | 说明 |
| --- | --- |
| 主控 | STM32F103C8（72 MHz，64 KB Flash / 20 KB RAM） |
| 采集 | LTC6804-1 ×2，isoSPI 菊花链，12 串/片，支持多片级联 |
| 通信 | CAN 500 kbps（PCLK 36 MHz，BS1=9 / BS2=8 / BRP=4） |
| 显示 | ILI93xx 类 TFT（16 位并口），本地实时显示各串电压与告警 |
| 存储 | 24C02 EEPROM（参数保存）、RTC |
| 其他 | 蜂鸣器告警、按键、LED、IWDG 看门狗、USART 调试 |

**isoSPI 接线**（软件 SPI）：`PB12 → CS`、`PB13 → SCK`、`PB14 → MISO`、`PB15 → MOSI`

## 功能实现

- **电芯采集**：`WAKEUP → ADCV → RDCV → ADAX → RDAX → ADSTAT` 轮询，PEC15 校验；每次读回 12 串单体电压、GPIO 通道（NTC 温度、电流传感器、VREF2）与器件状态寄存器。
- **被动均衡**：按最高单体生成 DCC 掩码，压差 >200 mV 开启；测量阶段自动关闭均衡，避免均衡电流拉低采样电压造成"上一节电压不准"。
- **断线检测**：ADOW 命令用电流源分别拉高/拉低采样线，两次采样结果比对，定位失效的单体采样通道。
- **保护逻辑**：单体 4.2 V 过压、2.8 V 欠压、2 A 过流三级阈值（带回差），直接驱动充电/放电 MOS 并蜂鸣告警。
- **SOC 估算**：当前按总压（12 串）分段查表，1% ≈ 11.5 mV/串，后续计划改为安时积分 + OCV 修正。
- **数据上报**：500 kbps CAN 周期上传单体电压、总压、电流、温度与 SOC。

## CAN 协议（与本项目自研仪表对接）

| 帧 ID | 内容 |
| --- | --- |
| `0x01` / `0x02` / `0x03` | 12 串单体电压，每帧 4 串，小端 16 bit（mV） |
| `0x0001` – `0x0007` | 遥测帧：总压、SOC、电流、温度、最高/最低单体电压、故障字 |

> 电流字段带 `−1000` 偏置（0.1 A 分辨率），仪表侧按 `value*0.1 - 1000` 还原，可表示充放电双向电流。

## 目录结构

```
USER/         main.c（主流程）、user_get.c（采集/计算/均衡/断线检测）、软件 SPI、EEPROM
HARDWARE/     LTC6804 驱动、CAN、LCD、IO_CTRL（充放电 MOS）、TIMER、IWDG、24C02
SYSTEM/       delay / sys / usart（正点原子基础库）
APP/          滤波（中位值平均）、Kalman、PID、IMU 等算法库（主流程未全部启用）
STM32F10x_FWLib/  ST 标准外设库
CORE/         CMSIS 内核文件
```

## 编译与下载

1. 用 **Keil MDK** 打开 `USER/PWM.uvprojx`（Target：`PWM`，Device：STM32F103C8）。
2. 编译生成固件，通过 ST-Link / J-Link 下载到 STM32F103C8。
3. 清理编译产物可运行 `keilkilll.bat`。

## 说明

- 仓库内源码统一以 **UTF-8** 存储（`.gitattributes` 使用 `working-tree-encoding=GBK`），本地工作区仍保持 GBK，**Keil 打开不会乱码**；GitHub 网页阅读也不会乱码。
- `APP/` 下的 Kalman、PID、IMU、NRF24L01 等模块为早期平台遗留代码，当前 BMS 主流程未调用。
- 已知不足：SOC 采用开路电压分段查表，未做安时积分与温度补偿；均衡为被动均衡，效率有限。
