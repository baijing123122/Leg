# Leg

轮腿工程、MATLAB 脚本与历史版本集合。

| 目录 | 来源与内容 |
| --- | --- |
| `2027_Soldier_Leg/` | 原 `2027_Soldier_Leg` 工程，包含 `Chassis` 和 `Gimbal` |
| `LEG/` | `D:\桌面\LEG` 中的源码目录和 MATLAB 脚本 |
| `宝宝/` | `D:\桌面\开源\宝宝\宝宝`，包含 `Chassis - 副本`、`Gimbal`、`LQR.m` 和 `LQR1.m` |

`2027_Soldier_Leg` 的 Keil 工程入口分别为 `Chassis/MDK-ARM/DM_Borad.uvprojx` 和 `Gimbal/MDK-ARM/DM_Borad.uvprojx`；其他版本打开各自 `MDK-ARM` 目录中的 `.uvprojx`，CubeMX 配置见 `.ioc`。不同版本的芯片和工具链以各自工程配置为准。

## 历史压缩包

`LEG` 中的五个压缩包已解压到 `LEG/历史压缩包/`，方便直接查看源码；原有的已解压目录也分别保留，未合并不同版本。

| 解压目录 | 原压缩包位置（相对本机 LEG 目录） |
| --- | --- |
| `LEG/历史压缩包/Leg_1.1/` | `Leg_1.1.zip` |
| `LEG/历史压缩包/my_Chassis(test)/` | `CHASSIS/my_Chassis(test).zip` |
| `LEG/历史压缩包/my_Chassis(Kalman_OK)/` | `来时路/my_Chassis(Kalman_OK).zip` |
| `LEG/历史压缩包/my_Chassis(LQR_OK)/` | `来时路/my_Chassis(LQR_OK).zip` |
| `LEG/历史压缩包/my_Chassis(VMC_OK)/` | `来时路/my_Chassis(VMC_OK).zip` |

解压时去除了重复的外层包装目录，工程内的相对路径保持不变。导入的文件内容和编码保持原样；未收录编译产物、本地备份和个人 IDE 缓存，保留了所需库文件。原有提交历史保留。本次整理未重新编译或进行实机验证。
