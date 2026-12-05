# apps（第 4 层：上层应用区）

本目录用于存放任意语言编写的上层图形界面、实验脚本或创意排版工具（Python / C# / Web / Tauri 等）。

所有上层应用统一通过调用 `litho-core`（由 `crates/litho-host` 编译生成的独立可执行文件）提供的 CLI 或 JSON-RPC 接口操作光驱，不直接耦合底层光驱寄存器或 SCSI 协议。
