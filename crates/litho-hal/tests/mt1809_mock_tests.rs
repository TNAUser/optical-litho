//! 基于虚拟 MT1809 硬件仿真器（MockScsiTransport）的 `litho-hal` 全面单元测试。

use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use litho_hal::mt1809::regs::*;
use litho_hal::{
    CalibrationHal, LaserModulationHal, Mt1809Drive, OpticalScanHal, RawPsnAccessHal,
    RfEnvelopeMode, SampleMode,
};
use litho_transport::mock::MockScsiTransport;
use litho_transport::{DVD_ECC_BLOCK_SECTORS, DVD_SECTOR_BYTES, TransportError};

/// 离线虚拟 MT1809 硬件状态机（64 KB XDATA/MMIO + Servo DSP + RF FIFO + 14-bit 定时器 + LPP）。
struct VirtualMt1809 {
    mem: Vec<u8>,
    dsp_regs: HashMap<u8, u16>,
    dsp_ext_regs: HashMap<u8, u16>,
    rf_fifo_words: Vec<i16>,
    rf_fifo_idx: usize,
    spindle_awake: bool,
    cur_lpp_psn: u32,
    cur_timer14: u16,
    lpp_step_on_read: u32,
    timer_step_on_read: u16,
    start_stop_calls: Vec<u8>,
    seek_lbas: Vec<u32>,
    speed_calls: Vec<(u16, u16)>,
    streaming_calls: Vec<Vec<u8>>,
    reject_set_streaming: bool,
    sync_cache_calls: Vec<u8>,
    dram: HashMap<u32, Vec<u8>>,
    raw_sectors: HashMap<u32, Vec<u8>>,
    auto_ack_power_refresh: bool,
    power_ack_countdown: u8,
}

impl VirtualMt1809 {
    fn new() -> Self {
        let mut mem = vec![0u8; 65536];
        // 默认 3600 RPM: FG_period = 7,938,608 / 3600 ≈ 2205 = 0x089D
        mem[REG_FG_PERIOD_HI as usize] = 0x08;
        mem[REG_FG_PERIOD_LO as usize] = 0x9D;
        // 定时器初始原始寄存器值（用于验证 RAII Drop 恢复）
        mem[REG_SYNC_MUX as usize] = 0x15;
        mem[REG_SYNC_CNT_HI as usize] = 0x12;
        mem[REG_SYNC_CNT_LO as usize] = 0x34;
        // Servo DSP 状态：聚焦锁焦 + 操作完成
        mem[REG_DSP_STATUS as usize] = DSP_STATUS_FOCUS_OK_BIT | DSP_STATUS_DONE_BIT;
        // RF 包络引擎就绪
        mem[REG_RF_STATUS as usize] = RF_STATUS_READY_BIT;
        // MID 描述符（UME02 实测）
        mem[XDATA_DISC_IDX as usize] = 0x1D;
        mem[XDATA_SPEED_CLASS as usize] = 0x03;
        mem[XDATA_CACHED_DISC_IDX as usize] = 0x1D;
        mem[XDATA_CACHED_SPEED_CLASS as usize] = 0x03;
        mem[XDATA_DESC_B0_SPEED_HI as usize] = 0xE7;
        mem[XDATA_DESC_B1_SPEED_LO as usize] = 0xFC;
        mem[XDATA_DESC_B2_CAP1 as usize] = 0x34;
        mem[XDATA_DESC_B3_CAP2 as usize] = 0xD2;
        mem[XDATA_DESC_B4_WSG_MODE as usize] = 0x80;
        mem[XDATA_DESC_B5_STEP_MAP as usize] = 0x09;
        mem[XDATA_MAX_SPEED_A as usize] = 0x10;
        // 写入控制与实时 PSN
        mem[XDATA_WRITE_CTRL_FLAGS as usize] = 0x04;
        mem[XDATA_ROPC_STEP_A_HI as usize] = 0x11;
        mem[XDATA_ROPC_STEP_A_LO as usize] = 0x22;
        mem[XDATA_ROPC_STEP_B_HI as usize] = 0x33;
        mem[XDATA_ROPC_STEP_B_LO as usize] = 0x44;
        mem[REG_WRITE_PSN_HI as usize] = 0x04;
        mem[REG_WRITE_PSN_MID as usize] = 0x10;
        mem[REG_WRITE_PSN_LO as usize] = 0x20;
        mem[XDATA_FW_WRITE_PSN_HI as usize] = 0x04;
        mem[XDATA_FW_WRITE_PSN_MID as usize] = 0x10;
        mem[XDATA_FW_WRITE_PSN_LO as usize] = 0x30;
        mem[XDATA_POWER_REFRESH_TRIG as usize] = 0x04;

        let mut dsp_regs = HashMap::new();
        dsp_regs.insert(DSP_REG_SBAD_DC, 0x1A2B);
        dsp_regs.insert(DSP_REG_READ_APC, 0x0555);
        dsp_regs.insert(DSP_REG_RF_ENVELOPE, 0x0888);

        let mut dsp_ext_regs = HashMap::new();
        dsp_ext_regs.insert(0x8A, 0x00FF);

        Self {
            mem,
            dsp_regs,
            dsp_ext_regs,
            rf_fifo_words: vec![1200, 100, -800], // RF_PP = 2000, Beta = +400/2000 = +0.20
            rf_fifo_idx: 0,
            spindle_awake: true,
            cur_lpp_psn: 0x08_0000,
            cur_timer14: 100,
            lpp_step_on_read: 0x10,
            timer_step_on_read: 250,
            start_stop_calls: Vec::new(),
            seek_lbas: Vec::new(),
            speed_calls: Vec::new(),
            streaming_calls: Vec::new(),
            reject_set_streaming: false,
            sync_cache_calls: Vec::new(),
            dram: HashMap::new(),
            raw_sectors: HashMap::new(),
            auto_ack_power_refresh: true,
            power_ack_countdown: 0,
        }
    }

    fn sync_lpp_to_mem(&mut self) {
        let psn = if self.spindle_awake {
            self.cur_lpp_psn
        } else {
            0
        };
        self.mem[REG_LPP_PSN_HI as usize] = ((psn >> 16) & 0xFF) as u8;
        self.mem[REG_LPP_PSN_MID as usize] = ((psn >> 8) & 0xFF) as u8;
        self.mem[REG_LPP_PSN_LO as usize] = (psn & 0xFF) as u8;
    }

    fn handle_scsi(
        &mut self,
        cdb: &[u8],
        payload: &[u8],
        read_len: usize,
    ) -> litho_transport::Result<Vec<u8>> {
        match cdb[0] {
            0x00 => Ok(vec![]), // TUR
            0x12 => {
                let mut d = vec![0x20u8; read_len.max(36)];
                d[8..15].copy_from_slice(b"PIONEER");
                d[16..31].copy_from_slice(b"DVD-RW DVR-220L");
                d[32..36].copy_from_slice(b"1.01");
                Ok(d)
            }
            0x46 => {
                let mut d = vec![0u8; read_len.max(8)];
                d[6..8].copy_from_slice(&0x0011u16.to_be_bytes()); // DVD-R Sequential
                Ok(d)
            }
            0x51 => {
                let mut d = vec![0u8; read_len.max(32)];
                d[2] = 0x00; // blank disc
                Ok(d)
            }
            0xAD if cdb[7] == 0x0E => {
                let mut d = vec![0u8; read_len.max(0x44)];
                d[21..27].copy_from_slice(b"UME02\0");
                d[29..35].copy_from_slice(b"\0\0\0\0\0\0");
                Ok(d)
            }
            0xBB => {
                let r = u16::from_be_bytes([cdb[2], cdb[3]]);
                let w = u16::from_be_bytes([cdb[4], cdb[5]]);
                self.speed_calls.push((r, w));
                Ok(vec![])
            }
            0xB6 => {
                if self.reject_set_streaming {
                    return Err(TransportError::ScsiSense {
                        status: 0x02,
                        sk: 0x05,
                        asc: 0x20,
                        ascq: 0x00,
                    });
                }
                self.streaming_calls.push(payload.to_vec());
                Ok(vec![])
            }
            0x2B => {
                let lba = u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]);
                self.seek_lbas.push(lba);
                if self.spindle_awake {
                    self.cur_lpp_psn = DVD_DATA_START_PSN + lba;
                }
                self.sync_lpp_to_mem();
                Ok(vec![])
            }
            0x1B => {
                self.start_stop_calls.push(cdb[4]);
                if (cdb[4] & 0x01) != 0 {
                    self.spindle_awake = true;
                }
                Ok(vec![])
            }
            0x1E => Ok(vec![]),
            0x35 => {
                self.sync_cache_calls.push(cdb[1]);
                Ok(vec![])
            }
            0x5A if cdb.len() == 10 && cdb[2] == 0x2D => {
                let mut resp = vec![0u8; 200];
                resp[8] = 0x2D;
                resp[9] = 0xBE;
                resp[8 + 0x09] = 0x06;
                resp[8 + 0x0A] = 0x01;
                resp[8 + 0x24..8 + 0x28].copy_from_slice(&[0x05, 0xDC, 0x00, 0x01]);
                resp[8 + 0x2A..8 + 0x2E].copy_from_slice(&[0x00, 0x28, 0x00, 0x01]);
                resp[8 + 0x34..8 + 0x36].copy_from_slice(&[0x00, 0x02]);
                resp[8 + 0x4C..8 + 0x4E].copy_from_slice(&40u16.to_be_bytes());
                resp[8 + 0x54..8 + 0x5C]
                    .copy_from_slice(&[0x05, 0xDC, 0x00, 0x01, 0x00, 0x28, 0x00, 0x01]);
                Ok(resp)
            }
            0x55 if cdb.len() == 12 && payload.len() == 0xC8 && payload[0x08] == 0x2D => {
                // 仿真 MODE SELECT(10) Page 0x2D (LabelFlash 激活标志 XDATA[0x818B])
                self.mem[0x818B] = payload[0x10];
                Ok(vec![])
            }
            0xAA if cdb.len() == 12 && cdb[10] == 0x74 && cdb[11] == 0x47 => {
                let psn = ((cdb[3] as u32) << 16) | ((cdb[4] as u32) << 8) | (cdb[5] as u32);
                self.raw_sectors.insert(psn, payload.to_vec());
                Ok(vec![])
            }
            0xAA if cdb.len() == 12 && cdb[10] == 0x00 && cdb[11] == 0x00 => {
                // 仿真 LabelFlash / Phase B WRITE(12)
                let lba = u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]);
                self.raw_sectors.insert(lba, payload.to_vec());
                Ok(vec![])
            }
            0xA8 if cdb.len() == 12 && cdb[10] == 0x74 && cdb[11] == 0x47 => {
                let psn = ((cdb[3] as u32) << 16) | ((cdb[4] as u32) << 8) | (cdb[5] as u32);
                let data = self
                    .raw_sectors
                    .get(&psn)
                    .cloned()
                    .unwrap_or_else(|| vec![0u8; read_len]);
                Ok(data[..read_len.min(data.len())].to_vec())
            }
            0xF1 if cdb[1] == 0xE0 => {
                if self.mem[XDATA_GUARD_HEAD as usize] == 0xFF {
                    return Err(TransportError::ScsiSense {
                        status: 0x02,
                        sk: 0x05,
                        asc: 0x20,
                        ascq: 0x00,
                    });
                }
                let mut pkt = vec![0u8; 20];
                pkt[19] = litho_transport::CUSTOM_FW_MAGIC_TAIL;
                Ok(pkt)
            }
            0xF1 if cdb[1] == 0xE1 => {
                let addr = ((cdb[3] as u32) << 16) | ((cdb[4] as u32) << 8) | (cdb[5] as u32);
                let count = u16::from_be_bytes([cdb[6], cdb[7]]) as usize;
                let timer_armed = self.mem[REG_SYNC_MODE as usize] == 0x03
                    && (self.mem[REG_SYNC_CNT_HI as usize] & 0x40) != 0;
                let mut buf = vec![0u8; count * 16];
                for i in 0..count {
                    let base = i * 16;
                    buf[base] = 0x08;
                    buf[base + 1] = 0x9D;
                    buf[base + 2] = (i & 0x3F) as u8;
                    // 若角度定时器已开启，写入非零递增 timer14
                    if timer_armed {
                        let t14 = ((i * 10) & 0x3FFF) as u16 | 0x4000;
                        buf[base + 3] = (t14 >> 8) as u8;
                        buf[base + 4] = (t14 & 0xFF) as u8;
                    }
                    // 模拟真机 MMIO[0x51E1:0x51E2] 带 bit15=1 标志位 (0x8CD7 = 0x8000 | 3287)
                    buf[base + 5] = 0x8C;
                    buf[base + 6] = 0xD7;
                }
                self.dram.insert(addr, buf);
                Ok(vec![0xE1, 0x00, cdb[6], cdb[7], cdb[3], cdb[4], cdb[5], 0xA5])
            }
            0xF1 if cdb[1] == 0xE2 && cdb[2] == 0x00 => {
                let start = u16::from_be_bytes([cdb[4], cdb[5]]) as usize;
                let count = cdb[6] as usize;
                Ok(self.mem[start..start + count].to_vec())
            }
            0xF1 if cdb[1] == 0x05 => {
                let addr = ((cdb[3] as u32) << 16) | ((cdb[4] as u32) << 8) | (cdb[5] as u32);
                self.dram.insert(addr, payload.to_vec());
                Ok(vec![])
            }
            0xF1 if cdb[1] == 0x06 => {
                let addr = ((cdb[3] as u32) << 16) | ((cdb[4] as u32) << 8) | (cdb[5] as u32);
                let data = self
                    .dram
                    .get(&addr)
                    .cloned()
                    .unwrap_or_else(|| vec![0u8; read_len]);
                Ok(data[..read_len.min(data.len())].to_vec())
            }
            0xF1 if cdb[1] == 0x02 => {
                let addr = u16::from_be_bytes([cdb[4], cdb[5]]);
                // 仿真 8051 原子刷新回写确认
                if addr == XDATA_POWER_REFRESH_TRIG && self.power_ack_countdown > 0 {
                    self.power_ack_countdown -= 1;
                    if self.power_ack_countdown == 0 {
                        self.mem[XDATA_POWER_REFRESH_TRIG as usize] =
                            self.mem[XDATA_FW_WRITE_PSN_HI as usize];
                    }
                }
                // 仿真 LPP 推进
                if addr == REG_LPP_PSN_LO && self.spindle_awake {
                    self.cur_lpp_psn = self.cur_lpp_psn.wrapping_add(self.lpp_step_on_read);
                    self.sync_lpp_to_mem();
                }
                // 仿真 14-bit 定时器在开启状态下自动推进
                let timer_armed = self.mem[REG_SYNC_MODE as usize] == 0x03
                    && (self.mem[REG_SYNC_CNT_HI as usize] & 0x40) != 0;
                if timer_armed && addr == REG_SYNC_CNT_HI {
                    self.cur_timer14 = (self.cur_timer14 + self.timer_step_on_read) % 8820;
                    let hi = ((self.cur_timer14 >> 8) as u8 & 0x3F) | 0x40;
                    let lo = (self.cur_timer14 & 0xFF) as u8;
                    self.mem[REG_SYNC_CNT_HI as usize] = hi;
                    self.mem[REG_SYNC_CNT_LO as usize] = lo;
                }
                // 仿真 RF FIFO 连读
                if addr == REG_RF_DATA_HI {
                    let word = self
                        .rf_fifo_words
                        .get(self.rf_fifo_idx)
                        .copied()
                        .unwrap_or(0);
                    let [hi, lo] = word.to_be_bytes();
                    self.mem[REG_RF_DATA_HI as usize] = hi;
                    self.mem[REG_RF_DATA_LO as usize] = lo;
                    self.rf_fifo_idx = self.rf_fifo_idx.saturating_add(1);
                }
                let val = self.mem[addr as usize];
                Ok(vec![0, 0, 0, val])
            }
            0xF1 if cdb[1] == 0x01 => {
                let addr = u16::from_be_bytes([cdb[4], cdb[5]]);
                let val = cdb[9];
                self.mem[addr as usize] = val;
                match addr {
                    REG_DSP_READ_TRIG => {
                        let reg_val = self.dsp_regs.get(&val).copied().unwrap_or(0);
                        let [hi, lo] = reg_val.to_be_bytes();
                        self.mem[REG_DSP_DATA_HI as usize] = hi;
                        self.mem[REG_DSP_DATA_LO as usize] = lo;
                        self.mem[REG_DSP_STATUS as usize] |= DSP_STATUS_DONE_BIT;
                    }
                    REG_DSP_READ_EXT_TRIG => {
                        let reg_val = self.dsp_ext_regs.get(&val).copied().unwrap_or(0);
                        let [hi, lo] = reg_val.to_be_bytes();
                        self.mem[REG_DSP_DATA_HI as usize] = hi;
                        self.mem[REG_DSP_DATA_LO as usize] = lo;
                        self.mem[REG_DSP_STATUS as usize] |= DSP_STATUS_DONE_BIT;
                    }
                    REG_DSP_WRITE_TRIG if val == 0x80 => {
                        let reg = self.mem[REG_DSP_WRITE_ADDR as usize];
                        let wval = u16::from_be_bytes([
                            self.mem[REG_DSP_DATA_HI as usize],
                            self.mem[REG_DSP_DATA_LO as usize],
                        ]);
                        self.dsp_regs.insert(reg, wval);
                        self.mem[REG_DSP_STATUS as usize] |= DSP_STATUS_DONE_BIT;
                    }
                    REG_RF_FIFO_CTRL if val == 0x40 => {
                        self.rf_fifo_idx = 0;
                        self.mem[REG_RF_STATUS as usize] |= RF_STATUS_READY_BIT;
                    }
                    XDATA_POWER_REFRESH_TRIG if val == 0x00 && self.auto_ack_power_refresh => {
                        // 模拟 8051 在 2 次轮询内完成原子刷新并回写 0x8A0F
                        self.power_ack_countdown = 2;
                    }
                    _ => {}
                }
                Ok(vec![])
            }
            other => Err(TransportError::Io(format!("unexpected opcode 0x{other:02X}"))),
        }
    }
}

fn make_virtual_drive() -> (Arc<Mutex<VirtualMt1809>>, Mt1809Drive<MockScsiTransport>) {
    let state = Arc::new(Mutex::new(VirtualMt1809::new()));
    let st_clone = Arc::clone(&state);
    let transport = MockScsiTransport::with_handler(move |cdb, payload, read_len| {
        st_clone.lock().unwrap().handle_scsi(cdb, payload, read_len)
    });
    let mut drive = Mt1809Drive::new(transport);
    drive.set_wake_delay(Duration::ZERO);
    (state, drive)
}

#[test]
fn mmc_info_and_control_commands() {
    let (state, mut drive) = make_virtual_drive();
    assert!(drive.test_unit_ready());

    let info = drive.get_drive_info().unwrap();
    assert_eq!(info.vendor, "PIONEER");
    assert_eq!(info.product, "DVD-RW DVR-220L");
    assert_eq!(info.revision, "1.01");
    assert_eq!(info.profile_id, 0x0011);
    assert_eq!(info.profile_name, "DVD-R Sequential");
    assert!(info.is_blank());
    assert_eq!(info.media_id, "UME02");
    assert_eq!(drive.media_id().unwrap(), "UME02");

    drive.set_speed_kbps(2770, 5540).unwrap();
    drive.seek_lba(0x05_0000).unwrap();
    drive.start_stop_unit(true, false).unwrap();

    {
        let st = state.lock().unwrap();
        assert_eq!(st.speed_calls, vec![(2770, 5540)]);
        assert_eq!(st.streaming_calls.len(), 1);
        let desc = &st.streaming_calls[0];
        assert_eq!(desc.len(), 28);
        assert_eq!(desc[0], 0x00); // RDD = 0
        assert_eq!(&desc[4..8], &0u32.to_be_bytes()); // Start LBA = 0
        assert_eq!(&desc[8..12], &0x0024_0000u32.to_be_bytes()); // End LBA
        assert_eq!(&desc[12..16], &2770u32.to_be_bytes()); // Read Size
        assert_eq!(&desc[16..20], &1000u32.to_be_bytes()); // Read Time = 1000 ms
        assert_eq!(&desc[20..24], &5540u32.to_be_bytes()); // Write Size
        assert_eq!(&desc[24..28], &1000u32.to_be_bytes()); // Write Time = 1000 ms
        assert_eq!(st.seek_lbas, vec![0x05_0000]);
        assert_eq!(st.start_stop_calls, vec![0x01]);
    }

    // 设备不支持 SET STREAMING (0xB6) 时应静默忽略，不导致 set_speed_kbps 失败
    state.lock().unwrap().reject_set_streaming = true;
    drive.set_speed_kbps(1385, 2770).unwrap();
    let st = state.lock().unwrap();
    assert_eq!(st.speed_calls, vec![(2770, 5540), (1385, 2770)]);
    assert_eq!(st.streaming_calls.len(), 1);
}

#[test]
fn angle_timer_guard_arms_and_restores_on_drop() {
    let (state, mut drive) = make_virtual_drive();

    {
        let mut guard = drive.acquire_angle_timer().unwrap();
        let _ = litho_hal::mt1809::timer::read_sync_timer14(guard.bus()).unwrap();
        let st = state.lock().unwrap();
        assert_eq!(st.mem[REG_SYNC_MUX as usize], 0x15 | 0x60);
        assert_eq!(st.mem[REG_SYNC_MODE as usize], 0x03);
    } // 离开作用域自动 Drop 恢复

    let st = state.lock().unwrap();
    assert_eq!(st.mem[REG_SYNC_MODE as usize], 0x00);
    assert_eq!(st.mem[REG_SYNC_MUX as usize], 0x15 & 0x9F);
    assert_eq!(st.mem[REG_SYNC_CNT_HI as usize], 0x12);
    assert_eq!(st.mem[REG_SYNC_CNT_LO as usize], 0x34);
}

#[test]
fn sample_window_auto_wakes_spindle_and_polls_fast_3byte() {
    let (state, mut drive) = make_virtual_drive();
    {
        let mut st = state.lock().unwrap();
        st.spindle_awake = false; // 初始 LPP = 0，触发主轴自动唤醒
        st.sync_lpp_to_mem();
    }
    drive.set_max_window_samples(40);

    let samples = drive.sample_window(0x05_0000, 0.0, 0.2).unwrap();
    assert_eq!(samples.len(), 40);
    for w in samples.windows(2) {
        assert!(w[1].psn >= w[0].psn);
        assert!((0.0..1.0).contains(&w[0].angle_frac));
        assert!(w[0].rpm > 3500.0 && w[0].rpm < 3700.0);
    }

    let st = state.lock().unwrap();
    // 确认发送过 START STOP UNIT 唤醒，并且退出后定时器已恢复
    assert_eq!(st.start_stop_calls, vec![0x01]);
    assert!(st.seek_lbas.len() >= 2);
    assert_eq!(st.mem[REG_SYNC_MODE as usize], 0x00);
    assert_eq!(st.mem[REG_SYNC_MUX as usize], 0x15 & 0x9F);
}

#[test]
fn sample_window_full_24bit_recorded_mode() {
    let (state, mut drive) = make_virtual_drive();
    {
        let mut st = state.lock().unwrap();
        // 模拟已刻盘逐扇区 +1 递增，并跨越 0xFF -> 0x00 进位边界
        st.lpp_step_on_read = 1;
    }
    drive.set_sample_mode(SampleMode::Full24BitLpp);
    drive.set_max_window_samples(40);

    let samples = drive.sample_window(0x06_00F0, 0.0, 0.2).unwrap();
    assert_eq!(samples.len(), 40);
    // 初始 read_lpp_psn_safe 触发 1 次 LPP_LO 读（0x0900F1），随后 40 次 3 字节轮询从 0x0900F2 严格 +1 跨越 0x090100
    assert_eq!(samples[0].psn, 0x09_00F2);
    assert_eq!(samples[39].psn, 0x09_0119);
    for w in samples.windows(2) {
        assert_eq!(w[1].psn, w[0].psn + 1);
    }
    assert!(samples.iter().all(|s| (0.0..1.0).contains(&s.angle_frac)));

    // 验证全程使用 3 字节极速轮询（未反复读取 0x564B 高字节）且退出后定时器已恢复
    let hi_reads = drive
        .protocol()
        .transport()
        .history()
        .iter()
        .filter(|cmd| {
            cmd.cdb.len() >= 6
                && cmd.cdb[0] == 0xF1
                && cmd.cdb[1] == 0x02
                && u16::from_be_bytes([cmd.cdb[4], cmd.cdb[5]]) == REG_LPP_PSN_HI
        })
        .count();
    assert_eq!(hi_reads, 1, "recorded mode should only read 0x564B once for initial sync");

    let st = state.lock().unwrap();
    assert_eq!(st.mem[REG_SYNC_MODE as usize], 0x00);
    assert_eq!(st.mem[REG_SYNC_MUX as usize], 0x15 & 0x9F);
}

#[test]
fn servo_dsp_and_rf_envelope_engine() {
    let (_state, mut drive) = make_virtual_drive();

    assert!(drive.is_focus_locked().unwrap());
    assert_eq!(drive.read_sbad_dc().unwrap(), 0x1A2B);
    assert_eq!(drive.read_servo_dsp(DSP_REG_READ_APC).unwrap(), 0x0555);
    assert_eq!(drive.read_servo_dsp_ext(0x8A).unwrap(), 0x00FF);

    drive.write_servo_dsp(DSP_REG_WRITE_BIAS, 0x3456).unwrap();
    assert_eq!(drive.read_servo_dsp(DSP_REG_WRITE_BIAS).unwrap(), 0x3456);

    let env = drive.read_rf_envelope().unwrap();
    assert_eq!(env.rf_top, 1200);
    assert_eq!(env.rf_center, 100);
    assert_eq!(env.rf_bottom, -800);
    assert_eq!(env.rf_pp, 2000);
    assert!((env.beta - 0.20).abs() < 1e-9);
    assert!(env.valid);

    let env_plus = drive
        .read_rf_envelope_with_mode(RfEnvelopeMode::DvdPlusR)
        .unwrap();
    assert!(env_plus.valid);
}

#[test]
fn laser_modulation_safety_lock_and_atomic_control() {
    let (state, mut drive) = make_virtual_drive();

    // 默认安全锁开启：所有写入操作均必须被拒绝
    assert!(drive.disable_ropc().is_err());
    assert!(drive.set_write_power_atomic(0x1000, 0x2000, true).is_err());
    assert!(drive.force_4x_clv().is_err());
    assert!(drive.override_disc_idx(0x03).is_err());

    // 只读接口不受安全锁影响
    let desc = drive.read_disc_descriptor().unwrap();
    assert_eq!(desc.disc_idx, 0x1D);
    assert_eq!(desc.speed_class, 0x03);
    assert_eq!(desc.descriptor, [0xE7, 0xFC, 0x34, 0xD2, 0x80, 0x09]);
    let live_psn = drive.read_live_write_psn().unwrap();
    assert_eq!(live_psn.hw_psn, 0x04_1020);
    assert_eq!(live_psn.fw_psn, 0x04_1030);

    // 显式开启在线调制安全开关（设上限 0x6000）
    drive.enable_live_write_modulation(0x6000);
    drive.disable_ropc().unwrap();
    let (clamped_bias, clamped_peak) = drive.set_write_power_atomic(0x1234, 0x7FFF, true).unwrap();
    assert_eq!(clamped_bias, 0x1234);
    assert_eq!(clamped_peak, 0x6000); // 被策略上限钳位

    drive.force_4x_clv().unwrap();
    drive.override_disc_idx(0x03).unwrap();

    let st = state.lock().unwrap();
    assert_eq!(st.mem[XDATA_ROPC_DISABLE_FLAG as usize], 0x01);
    assert_eq!(st.mem[XDATA_WRITE_CTRL_FLAGS as usize], 0x04 | 0x20);
    assert_eq!(st.mem[XDATA_ROPC_STEP_A_HI as usize], 0x00);
    assert_eq!(st.mem[XDATA_ROPC_STEP_A_LO as usize], 0x00);
    assert_eq!(st.mem[XDATA_ROPC_STEP_B_HI as usize], 0x00);
    assert_eq!(st.mem[XDATA_ROPC_STEP_B_LO as usize], 0x00);
    assert_eq!(
        u16::from_be_bytes([
            st.mem[XDATA_WRITE_BIAS_HI as usize],
            st.mem[XDATA_WRITE_BIAS_LO as usize]
        ]),
        0x1234
    );
    assert_eq!(
        u16::from_be_bytes([
            st.mem[XDATA_WRITE_PEAK_HI as usize],
            st.mem[XDATA_WRITE_PEAK_LO as usize]
        ]),
        0x6000
    );
    // 已收到 8051 回写确认（0x8A27 == 0x8A0F == 0x04）
    assert_eq!(st.mem[XDATA_POWER_REFRESH_TRIG as usize], 0x04);
    // 强制 4x CLV
    assert_eq!(st.mem[XDATA_DESC_B0_SPEED_HI as usize], 0x00);
    assert_eq!(st.mem[XDATA_DESC_B1_SPEED_LO as usize], 0x04);
    assert_eq!(st.mem[XDATA_MAX_SPEED_A as usize], 0x04);
    assert_eq!(st.mem[XDATA_MAX_SPEED_B as usize], 0x04);
    assert_eq!(st.mem[XDATA_MAX_SPEED_C as usize], 0x04);
    // 策略重定向至 MCC 03RG20 (0x03)
    assert_eq!(st.mem[XDATA_DISC_IDX as usize], 0x03);
}

#[test]
fn raw_psn_tg_write_read_safety_and_dram_dma() {
    let (state, mut drive) = make_virtual_drive();
    let block_bytes = DVD_SECTOR_BYTES * DVD_ECC_BLOCK_SECTORS as usize;
    let payload = vec![0x3Cu8; block_bytes];

    // 安全下界拦截：严禁误写 PCA/RMA 校准区（PSN < 0x023000）
    assert!(drive.raw_psn_write(0x02_2000, &payload).is_err());

    // Lead-in 安全区间（0x024000）写 -> SYNCHRONIZE CACHE -> 读回闭环
    drive.raw_psn_write(0x02_4000, &payload).unwrap();
    drive.synchronize_cache(false).unwrap();
    let read_back = drive.raw_psn_read(0x02_4000, DVD_ECC_BLOCK_SECTORS).unwrap();
    assert_eq!(read_back, payload);

    // 外部 DRAM DMA（0xF1 0x05 / 0x06）写 -> 读回
    let dram_data = vec![0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC];
    drive.write_dram(0x15_8FC0, &dram_data).unwrap();
    assert_eq!(drive.read_dram(0x15_8FC0, 6).unwrap(), dram_data);

    let st = state.lock().unwrap();
    assert_eq!(st.sync_cache_calls, vec![0x00]);
    assert!(st.raw_sectors.contains_key(&0x02_4000));
}

#[test]
fn labelflash_raw_bitstream_mode_and_canary_fail_loud() {
    let (state, mut drive) = make_virtual_drive();
    let raw_bits = vec![0xAAu8; DVD_SECTOR_BYTES * 2];

    // 未解锁实时写调制安全开关时必须拒绝进入 Phase B / 写原始位流
    assert!(drive.enter_raw_bitstream_mode(0x04, 0x05).is_err());
    assert!(drive.write_raw_bitstream(0, &raw_bits).is_err());

    // 解锁后一键进入 Phase B Raw Bitstream 模式
    drive.enable_live_write_modulation(0x6000);
    drive.enter_raw_bitstream_mode(0x01, 0x02).unwrap();
    drive.check_control_block_canary().unwrap();
    drive.write_raw_bitstream(0x0000_0020, &raw_bits).unwrap();

    {
        let st = state.lock().unwrap();
        assert_eq!(st.mem[XDATA_GUARD_HEAD as usize], CANARY_HEAD_VAL);
        assert_eq!(st.mem[XDATA_GUARD_TAIL as usize], CANARY_TAIL_VAL);
        assert_eq!(st.mem[XDATA_RAW_DIV_0 as usize], 0x01);
        assert_eq!(st.mem[XDATA_RAW_DIV_1 as usize], 0x02);
        assert_eq!(
            st.mem[XDATA_M2_FLAGS as usize] & M2_FLAG_RAW_BITSTREAM_ENABLE,
            M2_FLAG_RAW_BITSTREAM_ENABLE
        );
        assert_eq!(st.mem[0x818B], 0x01); // LabelFlash 激活标志
        assert_eq!(st.raw_sectors.get(&0x0000_0020), Some(&raw_bits));
    }

    // Fail-Loud Canary 测试：模拟尾哨兵被踩踏或 WD_REASON == 0xE0 必须立刻返回 Err
    state.lock().unwrap().mem[XDATA_GUARD_TAIL as usize] = 0x00;
    assert!(drive.check_control_block_canary().is_err());
    state.lock().unwrap().mem[XDATA_GUARD_TAIL as usize] = CANARY_TAIL_VAL;
    state.lock().unwrap().mem[XDATA_WD_REASON as usize] = WD_REASON_CANARY_CORRUPT;
    assert!(drive.check_control_block_canary().is_err());

    // 安全退出 Phase B 模式
    drive.exit_raw_bitstream_mode().unwrap();
    let st = state.lock().unwrap();
    assert_eq!(st.mem[0x818B], 0x00);
    assert_eq!(
        st.mem[XDATA_M2_FLAGS as usize] & M2_FLAG_RAW_BITSTREAM_ENABLE,
        0
    );
}

#[test]
fn labelflash_complete_stream_2448_and_v25_flags() {
    let (state, mut drive) = make_virtual_drive();
    drive.enable_live_write_modulation(0x6000);

    // v2.5 禁用欠功率重试位（M2_FLAGS.bit5）
    drive.set_low_power_retry_disabled(true).unwrap();
    assert_eq!(
        state.lock().unwrap().mem[XDATA_M2_FLAGS as usize] & M2_FLAG_NO_LOW_PWR_RETRY,
        M2_FLAG_NO_LOW_PWR_RETRY
    );
    drive.set_low_power_retry_disabled(false).unwrap();

    // 完备 LabelFlash 流式进入（MODE SENSE -> 突变 -> MODE SELECT + bit4 + bit6 DVD 时钟对齐）
    let page = drive
        .enter_labelflash_stream_mode(50, Some(0), 0x01, 0x02, true)
        .unwrap();
    assert!(page.supports_labelflash());
    {
        let st = state.lock().unwrap();
        assert_eq!(st.mem[0x818B], 0x01);
        assert_eq!(
            st.mem[XDATA_M2_FLAGS as usize] & (M2_FLAG_RAW_BITSTREAM_ENABLE | M2_FLAG_RAW_DVD_CLK),
            M2_FLAG_RAW_BITSTREAM_ENABLE | M2_FLAG_RAW_DVD_CLK
        );
    }

    // 30 扇区 2448 B 自动切分为 26 + 4 两包，LBA 顺序推进
    let stream = vec![0x4Au8; litho_hal::LABELFLASH_SECTOR_BYTES * 30];
    drive.write_labelflash_stream_2448(0x0003_0000, &stream).unwrap();
    {
        let st = state.lock().unwrap();
        assert_eq!(
            st.raw_sectors.get(&0x0003_0000).map(|v| v.len()),
            Some(litho_hal::LABELFLASH_SECTOR_BYTES * 26)
        );
        assert_eq!(
            st.raw_sectors.get(&0x0003_001A).map(|v| v.len()),
            Some(litho_hal::LABELFLASH_SECTOR_BYTES * 4)
        );
    }

    // 完备退出：SYNC CACHE -> Page 0x2D (enable=0) -> 清零 bit4/bit6 -> 解锁仓门
    drive.exit_labelflash_stream_mode(&page).unwrap();
    let st = state.lock().unwrap();
    assert_eq!(st.mem[0x818B], 0x00);
    assert_eq!(
        st.mem[XDATA_M2_FLAGS as usize] & (M2_FLAG_RAW_BITSTREAM_ENABLE | M2_FLAG_RAW_DVD_CLK),
        0
    );
}

#[test]
fn record_dram_waveform_safety_guards_and_unchecked() {
    let (state, mut drive) = make_virtual_drive();

    // 1. 黄金安全区 [0x14_8000, 0x14_C000) 内且 M2_FLAGS.bit3=0 时正常放行（满 1024 点 = 16 KB）
    let samples = drive
        .record_dram_waveform(DEFAULT_SAFE_DRAM_BASE, 1024, 0x00, 0)
        .unwrap();
    assert_eq!(samples.len(), 1024);

    // 2. 越界拒绝：旧 0x08_0000（Ring Buffer）、低于 0x14_8000（下保护带）、越过 0x14_C000（上保护带/日志区）
    assert!(drive.record_dram_waveform(0x08_0000, 16, 0x00, 0).is_err());
    assert!(drive.record_dram_waveform(0x14_7FF0, 16, 0x00, 0).is_err());
    assert!(drive
        .record_dram_waveform(DRAM_GOLD_SAFE_START, 1025, 0x00, 0)
        .is_err());
    assert!(drive.record_dram_waveform(0x14_BF00, 17, 0x00, 0).is_err());

    // 3. Fail-Loud 2D LUT 重叠互斥检查（M2_FLAGS.bit3=1，LUT 占用 0x14_8000..0x14_9000 共 64 行 = 4 KB）
    {
        let mut st = state.lock().unwrap();
        st.mem[XDATA_M2_FLAGS as usize] |= M2_FLAG_2D_LUT_ENABLE;
        st.mem[XDATA_LUT_DRAM_HI as usize] = 0x14;
        st.mem[XDATA_LUT_DRAM_MID as usize] = 0x80;
        st.mem[XDATA_LUT_DRAM_LO as usize] = 0x00;
        st.mem[XDATA_LUT_ROWS as usize] = 64; // 64 * 64 = 4096 B -> [0x14_8000, 0x14_9000)
    }
    // 重叠：立即 Fail-Loud 拒绝
    let err = drive
        .record_dram_waveform(0x14_8000, 16, 0x00, 0)
        .unwrap_err();
    assert!(err.to_string().contains("FAIL-LOUD"));
    let err_edge = drive
        .record_dram_waveform(0x14_8FF0, 2, 0x00, 0)
        .unwrap_err();
    assert!(err_edge.to_string().contains("overlaps active 2D power LUT"));

    // 不重叠的后半段 [0x14_9000, 0x14_9100) 正常放行
    let disjoint = drive.record_dram_waveform(0x14_9000, 16, 0x00, 0).unwrap();
    assert_eq!(disjoint.len(), 16);

    // 满 256 行（LUT_ROWS == 0 编码为 256 行 = 16 KB -> 占满整个黄金安全区）时任意黄金区录波均拒绝
    state.lock().unwrap().mem[XDATA_LUT_ROWS as usize] = 0;
    assert!(drive.record_dram_waveform(0x14_9000, 16, 0x00, 0).is_err());

    // 4. 显式逃生口 record_dram_waveform_unchecked 可绕过边界与 LUT 互斥检查，探测高段 DRAM（0x19_0000）
    let probe = drive
        .record_dram_waveform_unchecked(0x19_0000, 32, 0x00, 0)
        .unwrap();
    assert_eq!(probe.len(), 32);
    // 仍校验基本参数范围（count == 0 或 > 4095 拒绝）
    assert!(drive
        .record_dram_waveform_unchecked(0x19_0000, 0, 0x00, 0)
        .is_err());
    assert!(drive
        .record_dram_waveform_unchecked(0x19_0000, 4096, 0x00, 0)
        .is_err());
}

#[test]
fn has_custom_firmware_hal_check() {
    let (state, mut drive) = make_virtual_drive();
    assert!(drive.has_custom_firmware());
    // 模拟原厂固件拒绝 0xF1 0xE0 (05/20/00)
    state.lock().unwrap().mem[XDATA_GUARD_HEAD as usize] = 0xFF;
    assert!(!drive.has_custom_firmware());
}

#[test]
fn record_dram_waveform_with_angle_timer_raii_and_fg_mask() {
    let (state, mut drive) = make_virtual_drive();

    // 正常组合录波：自动开启 14-bit 定时器、掩码 fg_period (0x8CD7 -> 0x0CD7)，退出后严格恢复 4 个寄存器
    let samples = drive
        .record_dram_waveform_with_angle_timer(DEFAULT_SAFE_DRAM_BASE, 16, 0x00, 0, 0)
        .unwrap();
    assert_eq!(samples.len(), 16);
    assert_eq!(samples[1].timer14, 10);
    assert_eq!(samples[0].fg_period, 0x0CD7);
    {
        let st = state.lock().unwrap();
        assert_eq!(st.mem[REG_SYNC_MODE as usize], 0x00);
        assert_eq!(st.mem[REG_SYNC_MUX as usize], 0x15 & 0x9F);
        assert_eq!(st.mem[REG_SYNC_CNT_HI as usize], 0x12);
        assert_eq!(st.mem[REG_SYNC_CNT_LO as usize], 0x34);
    }

    // 越界调用在开启定时器前即被安全护栏拒绝，寄存器保持原样
    assert!(drive
        .record_dram_waveform_with_angle_timer(0x08_0000, 16, 0x00, 0, 0)
        .is_err());
    let st = state.lock().unwrap();
    assert_eq!(st.mem[REG_SYNC_MODE as usize], 0x00);
    assert_eq!(st.mem[REG_SYNC_CNT_HI as usize], 0x12);
}
