# 免刻录标定使用指南

[English](../en/zero-burn-calibration.md) | **简体中文**

[← 返回主文档](../../README.zh-CN.md)

## 功能介绍

在光盘数据面雕刻高清晰图案（例如配合 [DiscImageStudio](https://github.com/JiaFeiMiao-K-Cat/DiscImageStudio) 使用）时，必须精确掌握每款光盘的螺旋几何参数（内径、外径以及轨距变化），才能让线条跨越约 46,000 圈仍保持笔直。

传统方法需要先刻录测试盘、拍照、再手动描点微调。**免刻录标定（Zero-Burn Calibration）** 彻底省去了这一过程：

- 直接向支持的光驱中放入一张全新的**空白 DVD-R** 光盘；
- `litho-core` 在不写入任何数据的前提下，多半径无损读取空白盘的几何相位信息；
- 自动拟合光滑螺旋模型，并导出原生兼容 DiscImageStudio 的 **3 参数 JSON 预设**（`innerRadiusMm`、`outerRadiusMm`、`pitchLinear`）；
- 标定完成后，该光盘**保持 100% 空白可刻录**，可直接拿来刻录图案；
- 同一批号（同模具压制）的光盘几何高度一致，**整桶盘只需标定 1 次即可复用**。

---

## 运行环境与硬件要求

- **操作系统**：Windows（使用系统原生 SPTI 接口；视系统权限策略，可能需要管理员权限访问光驱）。
- **编译环境**（从源码编译时）：Rust 1.85+（Edition 2024）。
- **支持光驱**：MediaTek MT1809 系列 DVD 刻录机（已在 Pioneer DVR-220L 上实机验证）。
- **支持介质**：空白 DVD-R（同时提供已刻录 DVD-R 的回读标定模式）。

---

## 编译方式

```powershell
cargo build --release --bin litho-core
```

编译完成后，独立可执行文件位于 `target\release\litho-core.exe`。

---

## 使用方式

### 1. 检测光驱与光盘状态

```powershell
.\target\release\litho-core.exe info F
```

将 `F` 替换为你的光驱盘符（支持 `F`、`F:` 或 `\\.\F:`）。确认输出中 `DiscState` 显示为 `Blank` 且正确识别出 `Media ID`。

### 2. 执行默认高精度免刻录标定（推荐）

```powershell
.\target\release\litho-core.exe calibrate F --export-dis disc_preset.json
```

默认参数即为高精度模式：
- **40 个径向锚点**（内圈加密分布，显著提升 `innerRadiusMm` 稳定性）
- 每点 **3.0 秒** 采样窗口（总耗时约 2.5 分钟）
- 默认导出 **3 参数** DiscImageStudio 预设（`innerRadiusMm`、`outerRadiusMm`、`pitchLinear`，`pitchQuadratic = 0`、`pitchCubic = 0`），实测全盘误差约 `0.14°` RMS

### 3. 快速扫描模式（约 1 分钟）

如需更快完成标定（约 65 秒，精度约 `0.3°` RMS）：

```powershell
.\target\release\litho-core.exe calibrate F --anchors 25 --window 2.0 --export-dis disc_preset.json
```

### 4. 可选：已刻录光盘回读模式

如果手头已有同批次的已刻录 DVD-R，也可以直接回读标定：

```powershell
.\target\release\litho-core.exe calibrate F --mode recorded --export-dis disc_preset.json
```

*（`recorded` 模式默认采用 `25 锚点 × 1.5s`，耗时约 45 秒。）*

---

## 命令行参数详解

| 参数 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `--mode blank\|recorded` | `blank` | `blank`：空白 DVD-R 免刻录标定；`recorded`：已刻录 DVD-R 回读标定。 |
| `--anchors N` | `40`（空白）/ `25`（已刻） | 全盘径向采样锚点数量。 |
| `--window S` | `3.0`（空白）/ `1.5`（已刻） | 每个锚点的采样时长（秒），全盘严格等长。 |
| `--settle S` | `0.55`（空白）/ `0.40`（已刻） | 每次寻道后的主轴稳速等待时间（秒）。 |
| `--speed KBPS` | `2770` | 目标光驱转速（KB/s，`2770` 对应 2x DVD）。 |
| `--lba-start HEX` | `0x004000` | 标定起始 LBA。 |
| `--lba-end HEX` | `0x200000` | 标定结束 LBA。 |
| `--out PATH` | *（无）* | 将完整标定报告（所有锚点明细、残差、告警列表）保存为 JSON。 |
| `--export-dis PATH` | *（无）* | 导出兼容 DiscImageStudio 的几何预设 JSON 文件。 |
| `--fit-order 2\|3\|5` | `3` | 轨距多项式阶数：`2`（`r0, r1`）、`3`（`r0, r1, c1`，默认）、`5`（`r0, r1, c1..c3`）。 |
| `--total-sectors N` | `2295104` | 导出预设时使用的光盘总扇区数。 |
| `--channel-bit-nm F` | `133.3` | 导出预设时使用的参考通道位长（nm）。 |

---

## 导入 DiscImageStudio

通过 `--export-dis` 导出的 JSON 文件格式如下：

```json
{
  "id": "optical-litho-ume02",
  "displayName": "UME02 (optical-litho Auto-Calibrated)",
  "totalSectors": 2295104,
  "innerRadiusMm": 23.9387244,
  "outerRadiusMm": 57.9525605,
  "channelBitLengthNm": 133.3,
  "pitchLinear": -0.00000244198,
  "pitchQuadratic": 0.0,
  "pitchCubic": 0.0
}
```

将该 JSON 直接导入 DiscImageStudio 作为自定义光盘几何预设，随后即可直接在当前这张空白盘（或同批次任意空白盘）上刻录图案。

---

## 脱轨自动忽略与告警机制

标定过程中，引擎会实时监测每个锚点的信号质量，遇异常时自动忽略并输出告警，防止单点脱轨拉偏整盘结果：

| 告警类型 | 含义与自动处理方式 |
| :--- | :--- |
| `WindowDropped` | 单个锚点寻道失败或严重脱轨导致有效样本不足，已自动跳过该点。 |
| `PartialTrackLoss` | 采样窗口内出现局部脱轨，已自动裁切并保留最长连续正常段。 |
| `LowCoherence` | 单个锚点相位相干度过低（`R < 0.80`），已自动从拟合中剔除。 |
| `OutlierRejected` | 稳健 IRLS 拟合检测到粗大离群点（残差 `> 12°`），已权重归零自动忽略。 |
| `ExcessiveRpm` | 主轴实测转速超过 `7500 RPM`（光驱固件可能忽略了限速指令），可能略微增大噪声。 |
| `DegradedQuality` | 最终有效内点 RMS 超过 `3.0°` 或被剔除锚点超过 `1/3`，建议检查盘面并重扫。 |
