//! 离线可编程 Mock `ScsiTransport`，供 `litho-transport` 与上层 `litho-hal` / `litho-engine` 单元测试复用。

use std::collections::VecDeque;

use crate::{Result, ScsiTransport, TransportError};

/// 记录一次 SCSI 传输调用。
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RecordedCommand {
    pub cdb: Vec<u8>,
    pub payload: Vec<u8>,
    pub expected_read_len: usize,
    pub timeout_s: u32,
}

type HandlerFn = Box<dyn FnMut(&[u8], &[u8], usize) -> Result<Vec<u8>> + Send>;

enum MockBackend {
    Queue(VecDeque<Result<Vec<u8>>>),
    Handler(HandlerFn),
}

/// 可记录 CDB 的离线 Mock 传输实现（支持队列回放与自定义状态机仿真两种模式）。
pub struct MockScsiTransport {
    backend: MockBackend,
    history: Vec<RecordedCommand>,
}

impl MockScsiTransport {
    /// 基于预置响应队列创建 Mock（每次调用依次消费一个响应）。
    pub fn from_queue<I>(responses: I) -> Self
    where
        I: IntoIterator<Item = Result<Vec<u8>>>,
    {
        Self {
            backend: MockBackend::Queue(responses.into_iter().collect()),
            history: Vec::new(),
        }
    }

    /// 基于可编程回调函数创建 Mock（用于仿真完整寄存器/状态机）。
    pub fn with_handler<F>(handler: F) -> Self
    where
        F: FnMut(&[u8], &[u8], usize) -> Result<Vec<u8>> + Send + 'static,
    {
        Self {
            backend: MockBackend::Handler(Box::new(handler)),
            history: Vec::new(),
        }
    }

    /// 返回所有已下发的命令记录。
    pub fn history(&self) -> &[RecordedCommand] {
        &self.history
    }

    /// 清空已记录的命令历史。
    pub fn clear_history(&mut self) {
        self.history.clear();
    }

    fn dispatch(&mut self, cdb: &[u8], payload: &[u8], read_len: usize, timeout_s: u32) -> Result<Vec<u8>> {
        self.history.push(RecordedCommand {
            cdb: cdb.to_vec(),
            payload: payload.to_vec(),
            expected_read_len: read_len,
            timeout_s,
        });
        match &mut self.backend {
            MockBackend::Queue(q) => q.pop_front().unwrap_or_else(|| {
                Err(TransportError::Io(format!(
                    "MockScsiTransport queue exhausted on opcode 0x{:02X}",
                    cdb.first().copied().unwrap_or(0)
                )))
            }),
            MockBackend::Handler(f) => f(cdb, payload, read_len),
        }
    }
}

impl ScsiTransport for MockScsiTransport {
    fn no_data(&mut self, cdb: &[u8], timeout_s: u32) -> Result<()> {
        self.dispatch(cdb, &[], 0, timeout_s).map(|_| ())
    }

    fn data_in(&mut self, cdb: &[u8], len: usize, timeout_s: u32) -> Result<Vec<u8>> {
        self.dispatch(cdb, &[], len, timeout_s)
    }

    fn data_out(&mut self, cdb: &[u8], payload: &[u8], timeout_s: u32) -> Result<()> {
        self.dispatch(cdb, payload, 0, timeout_s).map(|_| ())
    }
}
