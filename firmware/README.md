# MT1809 Custom Firmware Package (Pioneer DVR-220L / QSI DDW-243S)

For the ASUS SDRW-08D2S-U, see the [separate A814 firmware and Linux installer](asus-a814/README.md).

本目录汇总了 `optical-litho` 最新的 **Milestone 2 v2.5** 定制固件、原厂 `120605` 恢复固件以及 Windows 安全刷写工具。

> **适用型号**：仅限基于 **MediaTek MT1809** 的 `PIONEER DVD-RW DVR-220L`（OEM: `QSI DDW-243S`，基线固件 `120605`）。**切勿刷入其他型号光驱！**

## 目录内容

| 文件 | 说明 | SHA-256 |
| :--- | :--- | :--- |
| `fw_120605_milestone2_v2.5_1MB.bin` | 最新定制固件 **v2.5**（支持 `0xF1 0xE0..0xE4` 高速 DRAM 录波/遥测、Fail-Loud Canary 2D 激光功率查表、低功率禁重试、LabelFlash DVD 时钟对齐与免开仓退出；开机默认全 0 透传原厂行为） | `5BC9B91DB62F005C7FA0BF27320636068FD0C421DEFF0E6B675B38403A16731D` |
| `fw_120605_stock_DDW243S_1MB.bin` | 原厂 `120605` 完整 1 MB 恢复镜像 | `55B00888B244FAE53B52C5773B09E9A76CC827B1A0DBB2CCAB72155CCCAC8876` |
| `flash_mt1809_fw.py` | Windows SPTI 安全刷写工具（Python 3，零第三方依赖；刷前自动校验 Bootloader/NVRAM/CRC，刷后自动执行 `0xF1 0xE0` 探测） | — |
| `mt1809-cdd.exe` | 固件 CDD 压缩块 CRC-8 与整包校验和离线验证工具（由 `flash_mt1809_fw.py` 自动调用） | — |
| `flash_custom_fw.bat` | 刷入定制固件 **v2.5** 脚本（请右键“以管理员身份运行”或在管理员终端中执行，默认盘符 `F:`） | — |
| `restore_stock_fw.bat` | 刷回原厂 `120605` 固件脚本（请右键“以管理员身份运行”或在管理员终端中执行，默认盘符 `F:`） | — |

## 刷入前准备

1. **确保光驱托盘内无光盘**，并关闭占用光驱的程序（刻录软件、资源管理器等）。
2. 需要 **Windows** + **Python 3**（已加入 `PATH`）+ **管理员权限**。
3. 刷写全程约需 20~30 秒，**期间切勿断电、拔线或强制结束进程**。

## 使用方法

### 方式 A：一键脚本（推荐）

- 右键 `flash_custom_fw.bat` 选择**“以管理员身份运行”**（或在管理员终端中执行 `.\firmware\flash_custom_fw.bat F:`），按提示输入光驱盘符并确认即可。
- 如需恢复原厂固件，右键 `restore_stock_fw.bat` 选择**“以管理员身份运行”**（或在管理员终端中执行 `.\firmware\restore_stock_fw.bat F:`）。

### 方式 B：命令行直接调用

```powershell
# 1. 可选：先离线校验镜像完整性（不接触硬件）
python .\firmware\flash_mt1809_fw.py --firmware .\firmware\fw_120605_milestone2_v2.5_1MB.bin --verify-only

# 2. 以管理员权限刷入定制固件 v2.5（将 F: 替换为你的光驱盘符）
python .\firmware\flash_mt1809_fw.py --drive F: --firmware .\firmware\fw_120605_milestone2_v2.5_1MB.bin --flash

# 3. 刷完后可用 litho-core 确认光驱状态
.\target\release\litho-core.exe info F
```
