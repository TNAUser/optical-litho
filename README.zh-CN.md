# optical-litho

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](./LICENSE)

[English](./README.md) | **简体中文**

`optical-litho` 是一个使用 Rust 编写的高精度光盘几何标定与光学雕刻核心引擎。项目编译为独立的无头命令行程序（`litho-core`），既可直接通过命令行使用，也可被任意外部语言编写的上层界面调用。

## 项目概览

当前 **v0.1.0** 首个开源版本的核心主打功能为**空白盘免刻录标定（Zero-Burn Calibration）**：

- **零废盘、免拍照**：无需预先刻录测试盘、也无需拍照描点，直接读取全新**空白 DVD-R** 光盘即可完成全盘螺旋几何标定。
- **开箱即用的高精度**：默认采用 `40 锚点 × 3.0s` 扫描（约 2.5 分钟），默认导出原生兼容 [DiscImageStudio](https://github.com/JiaFeiMiao-K-Cat/DiscImageStudio) 的 **3 参数**（`innerRadiusMm`、`outerRadiusMm`、`pitchLinear`）几何预设，全盘实测精度可达约 `0.14°` RMS。
- **脱轨与异常点自动防护**：自动识别采样脱轨、低相干度锚点与异常高转速，自动忽略异常数据并输出清晰告警，避免单点毛刺污染整盘拟合。
- **四层模块化架构**：将传输接口、底层驱动、核心算法与命令行宿主解耦，便于未来扩展更多光驱型号与外部前端应用。

## 快速开始

```powershell
# 编译 Release 可执行文件（Windows，需要 Rust 1.85+ / Edition 2024）
cargo build --release --bin litho-core

# 查看光驱与当前放入光盘的状态
.\target\release\litho-core.exe info F

# 对空白 DVD-R 执行免刻录标定并导出 DiscImageStudio 预设 JSON
.\target\release\litho-core.exe calibrate F --export-dis my_disc_preset.json
```

## 文档目录

| 文档 | 说明 |
| :--- | :--- |
| [免刻录标定使用指南](./docs/zh-CN/zero-burn-calibration.md) | 空白盘免刻录标定原理概览、CLI 参数详解、DiscImageStudio 预设导入与告警说明。 |
| [HTML 图形界面（Web UI）](./apps/web-ui/README.md) | 零依赖浏览器图形界面，支持光驱基础信息查看、一键免刻录标定、屏幕展示与 JSON 导出。 |
| [项目架构说明](./docs/zh-CN/architecture.md) | 四层工作区目录结构以及外部前端应用对接 `litho-core` 的方式。 |

## 开源协议

本项目基于 [MIT License](./LICENSE) 开源。
