//! MAVFTP 虚拟文件系统接口及其数据类型。

/// MAVLink FTP 错误码（官方 `common.xml` `MAV_FTP_ERR`）
#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FtpError {
    None = 0,
    Fail = 1,
    FailErrno = 2,
    InvalidDataSize = 3,
    InvalidSession = 4,
    NoSessionsAvailable = 5,
    Eof = 6,
    UnknownCommand = 7,
    FileExists = 8,
    FileProtected = 9,
    FileNotFound = 10,
}

/// 虚拟目录项（零堆分配，固定 32 字节文件名缓冲）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct DirEntry {
    pub is_dir: bool,
    pub name: [u8; 32],
    pub name_len: usize,
    pub size: u32,
}

impl DirEntry {
    pub fn dir(name: &str) -> Self {
        let mut buf = [0u8; 32];
        let b = name.as_bytes();
        let n = b.len().min(buf.len());
        buf[..n].copy_from_slice(&b[..n]);
        Self {
            is_dir: true,
            name: buf,
            name_len: n,
            size: 0,
        }
    }

    pub fn file(name: &str, size: u32) -> Self {
        let mut buf = [0u8; 32];
        let b = name.as_bytes();
        let n = b.len().min(buf.len());
        buf[..n].copy_from_slice(&b[..n]);
        Self {
            is_dir: false,
            name: buf,
            name_len: n,
            size,
        }
    }

    pub fn name_bytes(&self) -> &[u8] {
        &self.name[..self.name_len]
    }
}

/// 供 MAVFTP 服务端访问的纯 `no_std` 虚拟文件系统契约（只读方法必填，写方法带默认受保护实现）
pub trait VirtualFs {
    /// 按 0-based `index` 枚举目录 `path` 下的条目：
    /// - `Ok(Some(entry))`: 第 `index` 条目
    /// - `Ok(None)`: 目录存在且已到达末尾（服务端回复 `NAK(EOF)`）
    /// - `Err(FtpError::FileNotFound)`: 目录不存在
    fn list_dir_entry(&self, path: &str, index: usize) -> Result<Option<DirEntry>, FtpError>;

    /// 以只读模式打开 `path`，返回 `(file_handle, file_size_bytes)`
    fn open_read(&self, path: &str) -> Result<(u16, u32), FtpError>;

    /// 从已打开文件句柄的 `offset` 字节处读取至 `dst`，返回实际读取字节数（0 表示 EOF）
    fn read_file(&self, handle: u16, offset: u32, dst: &mut [u8]) -> Result<usize, FtpError>;

    /// 计算 `path` 文件的标准 IEEE CRC32 校验值
    fn calc_crc32(&self, path: &str) -> Result<u32, FtpError>;

    /// 创建（或截断覆写）文件并返回写文件句柄
    fn create_file(&mut self, _path: &str) -> Result<u16, FtpError> {
        Err(FtpError::FileProtected)
    }

    /// 以只写模式打开文件，默认委托给 [`VirtualFs::create_file`]
    fn open_write(&mut self, path: &str) -> Result<u16, FtpError> {
        self.create_file(path)
    }

    /// 向已打开写文件句柄的 `offset` 字节处写入 `data`，返回实际写入字节数
    fn write_file(&mut self, _handle: u16, _offset: u32, _data: &[u8]) -> Result<usize, FtpError> {
        Err(FtpError::FileProtected)
    }

    /// 删除指定路径的文件
    fn remove_file(&mut self, _path: &str) -> Result<(), FtpError> {
        Err(FtpError::FileProtected)
    }

    /// 将指定路径文件截断至 `length` 字节
    fn truncate_file(&mut self, _path: &str, _length: u32) -> Result<(), FtpError> {
        Err(FtpError::FileProtected)
    }

    /// 结束写文件会话时提交写入并触发热加载通知
    fn finish_write(&mut self, _handle: u16) -> Result<(), FtpError> {
        Ok(())
    }
}
