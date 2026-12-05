# 项目架构说明

[English](../en/architecture.md) | **简体中文**

[← 返回主文档](../../README.zh-CN.md)

## 四层工作区设计

`optical-litho` 采用四层 Rust Cargo 工作区结构，并在顶层预留 `apps/` 目录用于外部语言前端应用，将传输接口、光驱驱动、核心算法与宿主程序彻底解耦：

```text
optical-litho/
├── crates/
│   ├── litho-transport/   # 第 1 层（接口区）：系统 SCSI 传输与设备指令抽象
│   ├── litho-hal/         # 第 2 层（驱动区）：芯片无关的硬件能力 Trait 与具体光驱实现
│   ├── litho-engine/      # 第 3A 层（核心算法层）：螺旋几何模型、标定算法与预设导出
│   └── litho-host/        # 第 3B 层（宿主对接层）：独立无头可执行程序 `litho-core`
├── apps/                  # 第 4 层（应用层）：任意外部语言前端，仅调用 `litho-core`
└── docs/                  # 中英文双语功能与开发文档
```

### 各层职责

1. **`litho-transport`（接口区）**
   - 负责操作系统底层光驱通信（Windows 下基于零第三方依赖的原生 SPTI 实现）以及可替换的指令映射抽象。
   - 内置 `MockScsiTransport`，支持上层模块在无物理光驱环境下完成全离线单元测试。
2. **`litho-hal`（底层驱动区）**
   - 向上层暴露完全与芯片无关的 Rust Trait（如 `CalibrationHal`、`OpticalScanHal` 等）。
   - 封装具体光驱驱动逻辑与 RAII 状态守护，确保任何异常退出时都会自动恢复设备状态。
3. **`litho-engine`（基础应用 / 算法层）**
   - 纯 Rust、完全硬件无关的核心数学引擎：螺旋模型、抗脱轨与离群点剔除的锁相标定算法、结构化告警及 DiscImageStudio 预设导出。
4. **`litho-host`（宿主对接层）**
   - 将第 1 ~ 3A 层打包为单一独立可执行文件 `litho-core.exe`，对外提供稳定的命令行接口与标准 JSON 输出。
5. **`apps/`（应用层）**
   - 使用 Python、C#、Tauri、Electron 或 Web 编写的上层界面，只需以子进程方式调用 `litho-core` 并读取 JSON 结果即可，无需接触底层硬件细节。

## 离线测试与静态检查

项目内置完整的离线 Mock 集成测试，无需连接物理光驱即可运行：

```powershell
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
```
