# 轮腿代码

本仓库由 [My_foolish_idealism](https://github.com/baijing123122/My_foolish_idealism) 汇总，保存 `2027_Soldier_Leg` 的底盘和云台工程：

- `Chassis/`：底盘工程，Keil 入口为 `Chassis/MDK-ARM/DM_Borad.uvprojx`。
- `Gimbal/`：云台工程，Keil 入口为 `Gimbal/MDK-ARM/DM_Borad.uvprojx`。

CubeMX 配置分别在两部分的 `DM_Borad.ioc` 中。当前 Keil 工程配置的芯片为 STM32H723VGTx，工具链为 ARM Compiler 5；具体设置以工程文件为准。

本仓库从总入口原有的 `2027_Soldier_Leg/` 目录拆分，保留代码提交。源码、驱动和工程配置保持不变，未收录本地备份、编译产物和个人 IDE 缓存。本次整理未重新编译或进行实机验证。
