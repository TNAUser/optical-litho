//! MediaTek MT1809（Pioneer DVR-220L / QSI DDW-243S）已验证硬件 MMIO / XDATA 寄存器定义。
//!
//! 所有地址与常数均经 `120605 DDW-243S` 固件反汇编及物理光驱实测验证。

/// 24-bit 硬件除法器转速常数（`B04:0xDE07..0xDE44`）：`RPM = FG_RPM_NUMERATOR / fg_period`。
pub const FG_RPM_NUMERATOR: f64 = 0x0079_2230 as f64; // 7,938,608.0
/// 主轴停转时的 `FG_period` 哨兵值。
pub const FG_STOPPED_VALUE: u16 = 0x7FFF;
/// 14-bit 旋转同步定时器主频：`33.8688 MHz / 64 = 529,200.0 Hz`。
pub const SYNC_TIMER_HZ: f64 = 33_868_800.0 / 64.0;

/// DVD 数据区起始 PSN（`LBA 0` 对应 `0x030000`）。
pub const DVD_DATA_START_PSN: u32 = 0x03_0000;
/// 有效 DVD LPP PSN 范围下界。
pub const VALID_LPP_PSN_MIN: u32 = 0x02_F000;
/// 有效 DVD LPP PSN 范围上界。
pub const VALID_LPP_PSN_MAX: u32 = 0x27_0000;

// --- 主轴 FG 测速与 64 步编码器（MMIO 0x51E0..0x51E2）---
pub const REG_FG_STATUS: u16 = 0x51E0;
pub const REG_FG_PERIOD_HI: u16 = 0x51E1;
pub const REG_FG_PERIOD_LO: u16 = 0x51E2;

// --- 空白/已刻 DVD-R LPP 实时物理扇区号（MMIO 0x564B..0x565D）---
pub const REG_LPP_PSN_HI: u16 = 0x564B;
pub const REG_LPP_PSN_MID: u16 = 0x564C;
pub const REG_LPP_PSN_LO: u16 = 0x564D;
pub const REG_LPP_ECC_CNT: u16 = 0x565D;

// --- DVD 解码器 Data-ID PSN（MMIO 0x43B2..0x43B4）---
pub const REG_DEC_PSN_HI: u16 = 0x43B2;
pub const REG_DEC_PSN_MID: u16 = 0x43B3;
pub const REG_DEC_PSN_LO: u16 = 0x43B4;

// --- 写通道实时 PSN（MMIO 0x4580..0x4582）---
pub const REG_WRITE_PSN_HI: u16 = 0x4580;
pub const REG_WRITE_PSN_MID: u16 = 0x4581;
pub const REG_WRITE_PSN_LO: u16 = 0x4582;

// --- 14-bit 硬件角度定时器（MMIO 0x40D0, 0x4814, 0x4825..0x482E）---
pub const REG_SYNC_MUX: u16 = 0x40D0;
pub const REG_SYNC_FLAG: u16 = 0x4814;
pub const REG_SYNC_CNT_HI: u16 = 0x4825;
pub const REG_SYNC_CNT_LO: u16 = 0x4826;
pub const REG_SYNC_MODE: u16 = 0x482E;

// --- Servo DSP 16-bit 桥接端口（MMIO 0x5500..0x5535）---
pub const REG_DSP_WRITE_TRIG: u16 = 0x5500;
pub const REG_DSP_DATA_LO: u16 = 0x5501;
pub const REG_DSP_DATA_HI: u16 = 0x5502;
pub const REG_DSP_STATUS: u16 = 0x5503;
pub const REG_DSP_WRITE_EN: u16 = 0x5505;
pub const REG_DSP_WRITE_ADDR: u16 = 0x551A;
pub const REG_DSP_READ_TRIG: u16 = 0x551D;
pub const REG_DSP_READ_EXT_TRIG: u16 = 0x551F;
pub const REG_DSP_ACTION_CMD: u16 = 0x5530;
pub const REG_DSP_ENV_ENABLE: u16 = 0x5535;

/// `MMIO[0x5503]` 状态位定义。
pub const DSP_STATUS_DONE_BIT: u8 = 0x02;
pub const DSP_STATUS_SEEK_DONE_BIT: u8 = 0x20;
pub const DSP_STATUS_FOCUS_OK_BIT: u8 = 0x80;

/// 常用 Servo DSP 内部 16-bit 寄存器编号。
pub const DSP_REG_SBAD_DC: u8 = 0x5B;
pub const DSP_REG_READ_APC: u8 = 0xC2;
pub const DSP_REG_AUX_APC: u8 = 0xC3;
pub const DSP_REG_WRITE_BIAS: u8 = 0xCA;
pub const DSP_REG_WRITE_PEAK: u8 = 0xCC;
pub const DSP_REG_RF_ENVELOPE: u8 = 0xE6;

// --- 硬件 RF 包络与 Beta 引擎（MMIO 0x5212..0x5216，B06:0x4215..0x436A）---
pub const REG_RF_FIFO_CTRL: u16 = 0x5212;
pub const REG_RF_DATA_HI: u16 = 0x5213;
pub const REG_RF_DATA_LO: u16 = 0x5214;
pub const REG_RF_MODE: u16 = 0x5215;
pub const REG_RF_STATUS: u16 = 0x5216;
pub const RF_STATUS_READY_BIT: u8 = 0x08;
pub const RF_MIN_VALID_PP: i32 = 0x00C8; // 200

// --- WSG 脉宽硬件寄存器（MMIO 0x5015..0x5036）---
pub const REG_WSG_MARK_BASE: u16 = 0x5015; // 0x5015..0x501E (10 bytes)
pub const REG_WSG_CORE_REGS: [u16; 8] = [
    0x5025, 0x5026, 0x5029, 0x502A, 0x502B, 0x502C, 0x502D, 0x502E,
];
pub const REG_WSG_STROBE: u16 = 0x5036;

// --- 零冲突激光功率调制与 R-OPC 关闭（XDATA 0x8011..0x8CB2）---
pub const XDATA_ROPC_DISABLE_FLAG: u16 = 0x8CB2; // 置 0x01
pub const XDATA_WRITE_CTRL_FLAGS: u16 = 0x8562; // 置 |= 0x20
pub const XDATA_ROPC_STEP_A_HI: u16 = 0x85EC; // 清零 2 字节
pub const XDATA_ROPC_STEP_A_LO: u16 = 0x85ED;
pub const XDATA_ROPC_STEP_B_HI: u16 = 0x8011; // 清零 2 字节
pub const XDATA_ROPC_STEP_B_LO: u16 = 0x8012;

pub const XDATA_WRITE_BIAS_HI: u16 = 0x8441; // 16-bit BE -> DSP 0xCA
pub const XDATA_WRITE_BIAS_LO: u16 = 0x8442;
pub const XDATA_WRITE_PEAK_HI: u16 = 0x839A; // 16-bit BE -> DSP 0xCC
pub const XDATA_WRITE_PEAK_LO: u16 = 0x839B;
pub const XDATA_ACTIVE_BIAS_HI: u16 = 0x8599; // 生效镜像
pub const XDATA_ACTIVE_PEAK_HI: u16 = 0x859E; // 生效镜像
pub const XDATA_FW_WRITE_PSN_HI: u16 = 0x8A0F; // 固件 24-bit 写入 PSN
pub const XDATA_FW_WRITE_PSN_MID: u16 = 0x8A10;
pub const XDATA_FW_WRITE_PSN_LO: u16 = 0x8A11;
pub const XDATA_POWER_REFRESH_TRIG: u16 = 0x8A27; // 写 0x00 触发 8051 原子刷新

/// 15-bit 激光写功率 DAC 安全上限（`B07:0x818F` 硬件钳位值）。
pub const MAX_WRITE_POWER_DAC: u16 = 0x7F00;

// --- MID 策略索引与 6 字节倍速描述符（XDATA）---
pub const XDATA_DISC_IDX: u16 = 0x84E4;
pub const XDATA_SPEED_CLASS: u16 = 0x8192;
pub const XDATA_CACHED_DISC_IDX: u16 = 0x860D;
pub const XDATA_CACHED_SPEED_CLASS: u16 = 0x860E;
pub const XDATA_DESC_B0_SPEED_HI: u16 = 0x842B;
pub const XDATA_DESC_B1_SPEED_LO: u16 = 0x842C;
pub const XDATA_DESC_B2_CAP1: u16 = 0x8285;
pub const XDATA_DESC_B3_CAP2: u16 = 0x8286;
pub const XDATA_DESC_B4_WSG_MODE: u16 = 0x81B1;
pub const XDATA_DESC_B5_STEP_MAP: u16 = 0x81B2;
pub const XDATA_MAX_SPEED_A: u16 = 0x8FC5;
pub const XDATA_MAX_SPEED_B: u16 = 0x840F;
pub const XDATA_MAX_SPEED_C: u16 = 0x8EE1;

// --- 上游静态激光功率源变量（B15:0xE22F / B15:0xC7B4）---
pub const XDATA_BASE_POWER_HI: u16 = 0x8100;
pub const XDATA_BASE_POWER_LO: u16 = 0x8101;
pub const XDATA_OPC_DELTA_HI: u16 = 0x809C;
pub const XDATA_OPC_DELTA_LO: u16 = 0x809D;
pub const XDATA_PEAK_COEFF: u16 = 0x8359;

// --- Milestone 1 / 2 (v2.2 Fail-Loud Canary) 定制固件控制块（XDATA[0x8A60..0x8A73]，开机全 0）---
// 静态 0-xref (0x8A35..0x8A80, 76 B) ∩ 真机 READ+OPC+WRITE 0-delta (0x8A2F..0x8B01, 211 B) 正中央。
// 首尾配置 Guard Canary (0x8A60=0x5A, 0x8A73=0xA5)：一旦任意激活态钩子或 10ms TF2 巡检发现篡改，
// 立刻 Fail-Loud 置位 WD_REASON = 0xE0、WD_TRIP_CNT++、WD_FLAGS |= 0x02！
pub const XDATA_GUARD_HEAD: u16 = 0x8A60;
pub const XDATA_WD_FLAGS: u16 = 0x8A61;
pub const XDATA_WD_HEARTBEAT: u16 = 0x8A62;
pub const XDATA_WD_REASON: u16 = 0x8A63;
pub const XDATA_WD_TRIP_CNT: u16 = 0x8A64;
pub const XDATA_M2_FLAGS: u16 = 0x8A65;
pub const XDATA_PWR_SCALE_K: u16 = 0x8A66;
pub const XDATA_MAN_BIAS_HI: u16 = 0x8A67;
pub const XDATA_MAN_BIAS_LO: u16 = 0x8A68;
pub const XDATA_MAN_PEAK_HI: u16 = 0x8A69;
pub const XDATA_MAN_PEAK_LO: u16 = 0x8A6A;
pub const XDATA_LUT_DRAM_HI: u16 = 0x8A6B;
pub const XDATA_LUT_DRAM_MID: u16 = 0x8A6C;
pub const XDATA_LUT_DRAM_LO: u16 = 0x8A6D;
pub const XDATA_LUT_PSN_HI: u16 = 0x8A6E;
pub const XDATA_LUT_PSN_MID: u16 = 0x8A6F;
pub const XDATA_LUT_ROWS: u16 = 0x8A70;
pub const XDATA_RAW_DIV_0: u16 = 0x8A71;
pub const XDATA_RAW_DIV_1: u16 = 0x8A72;
pub const XDATA_GUARD_TAIL: u16 = 0x8A73;

/// Fail-Loud Guard Canary 哨兵值与故障码。
pub const CANARY_HEAD_VAL: u8 = 0x5A;
pub const CANARY_TAIL_VAL: u8 = 0xA5;
pub const WD_REASON_CANARY_CORRUPT: u8 = 0xE0;

/// 黄金安全外部 DRAM 区间起止地址（`0x14_8000..0x14_C000`，共 16 KB = 1024 条 16 B 录波样本）。
///
/// 位于 `0x147000..0x14CFFF`（24 KB 全片 0 引用 + 4 MB 流式写盘 0 变动孤岛）正中央，
/// 上下各死守 4 KB 保护带（下保护带 `0x147000..0x147FFF` 避开冷路径系统表与 `0x000000..0x13FFFF` Ring Buffer，
/// 上保护带 `0x14C000..0x14CFFF` 严防踩入 `0x14D000+` 固件日志区）。
pub const DRAM_GOLD_SAFE_START: u32 = 0x14_8000;
/// 黄金安全外部 DRAM 区间独占上界（严禁默认录波越过此地址）。
pub const DRAM_GOLD_SAFE_END: u32 = 0x14_C000;

/// 写盘期间常驻 2D LUT 的静/动双实证安全外部 DRAM 基址（`0x148000..0x14BFFF`，16 KB）。
pub const DEFAULT_SAFE_LUT_DRAM_BASE: u32 = DRAM_GOLD_SAFE_START;

/// 真机实测 256/256 字节干净的外部 DRAM 尾部页（仅限空闲/短段测试，大流量写盘会被 Ring Buffer 冲刷）。
pub const DRAM_SAFE_CANARY_PAGE: u32 = 0x0E_FF00;

/// `XDATA_WD_FLAGS (0x8A61)` 位定义。
pub const WD_FLAG_ENABLE: u8 = 0x01;
pub const WD_FLAG_TRIPPED: u8 = 0x02;
pub const WD_FLAG_CHECK_FOCUS: u8 = 0x04;
pub const WD_FLAG_CHECK_SPINDLE: u8 = 0x08;
pub const WD_FLAG_CHECK_HEARTBEAT: u8 = 0x10;

/// `XDATA_M2_FLAGS (0x8A65)` 位定义。
pub const M2_FLAG_PWR_MODE_MASK: u8 = 0x03;
pub const M2_FLAG_PWR_SCALE: u8 = 0x01;
pub const M2_FLAG_PWR_ABSOLUTE: u8 = 0x02;
pub const M2_FLAG_WRITE_F1_PASSTHROUGH: u8 = 0x04;
pub const M2_FLAG_2D_LUT_ENABLE: u8 = 0x08;
pub const M2_FLAG_RAW_BITSTREAM_ENABLE: u8 = 0x10;
/// v2.5：禁用低功率欠曝光重试 / 写中停光重同步保护（`B16:0x97F3` & `B22:0xA958` 屏蔽 `0x80C4.bit6` 并跳过 ROPC 漂移）。
pub const M2_FLAG_NO_LOW_PWR_RETRY: u8 = 0x20;
/// v2.5：将 LabelFlash WCK 后分频 `MMIO[0x486E][2:0]` 强制拉至 `/1`（`0x00`）并切高速 VCO（`0x502F=0x00`），对齐 DVD 数据通道速率。
pub const M2_FLAG_RAW_DVD_CLK: u8 = 0x40;

/// 默认安全外部 DRAM 录波基址（黄金安全区 `0x14_8000..0x14_C000`，单次最多 1024 条 16 B 样本）。
///
/// 注意：旧版 `0x08_0000` 已被真机证实读盘循迹期间会被 Ring Buffer 预读冲刷，切勿用于循迹/写盘录波。
pub const DEFAULT_SAFE_DRAM_BASE: u32 = DRAM_GOLD_SAFE_START;

/// 2D 动态功率查找表每行字节数（对应 `MMIO[0x51E0][5:0]` 64 步硬件主轴角度编码器）。
pub const POWER_LUT_ANGLES_PER_ROW: usize = 64;
