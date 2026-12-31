//! 单一职责：为 MAVFTP 实现 [`VirtualFs`]，暴露日志、诊断文本与 Wasm 脚本槽。

use rp_ap_compat::mavftp::{DirEntry, FtpError, VirtualFs};
use rp_params::crc32_ieee;

use super::{BlackboxStore, SCRIPT_MAX_BYTES};

const HANDLE_LOG_BIN: u16 = 1;
const HANDLE_BOARD_TXT: u16 = 2;
const HANDLE_SCRIPT_WASM: u16 = 3;

fn strip_virtual_slashes(path: &str) -> &str {
    path.trim_matches('/')
}

fn is_log_bin_path(path: &str) -> bool {
    let p = strip_virtual_slashes(path);
    p.eq_ignore_ascii_case("LOGS/00000001.BIN") || p.eq_ignore_ascii_case("APM/LOGS/00000001.BIN")
}

fn is_board_txt_path(path: &str) -> bool {
    strip_virtual_slashes(path).eq_ignore_ascii_case("SYS/BOARD.TXT")
}

fn is_script_wasm_path(path: &str) -> bool {
    let p = strip_virtual_slashes(path);
    p.eq_ignore_ascii_case("APM/SCRIPTS/MAIN.WASM")
        || p.eq_ignore_ascii_case("SCRIPTS/MAIN.WASM")
        || p.eq_ignore_ascii_case("APM/SCRIPTS/MAIN.WSM")
        || p.eq_ignore_ascii_case("SCRIPTS/MAIN.WSM")
}

impl<const RAM_CAP: usize> VirtualFs for BlackboxStore<RAM_CAP> {
    fn list_dir_entry(&self, path: &str, index: usize) -> Result<Option<DirEntry>, FtpError> {
        let p = strip_virtual_slashes(path);
        if p.is_empty() {
            match index {
                0 => Ok(Some(DirEntry::dir("LOGS"))),
                1 => Ok(Some(DirEntry::dir("SYS"))),
                2 => Ok(Some(DirEntry::dir("APM"))),
                3 => Ok(Some(DirEntry::dir("SCRIPTS"))),
                _ => Ok(None),
            }
        } else if p.eq_ignore_ascii_case("APM") {
            match index {
                0 => Ok(Some(DirEntry::dir("LOGS"))),
                1 => Ok(Some(DirEntry::dir("SCRIPTS"))),
                _ => Ok(None),
            }
        } else if p.eq_ignore_ascii_case("LOGS") || p.eq_ignore_ascii_case("APM/LOGS") {
            match index {
                0 => Ok(Some(DirEntry::file("00000001.BIN", self.ram_len as u32))),
                _ => Ok(None),
            }
        } else if p.eq_ignore_ascii_case("SYS") {
            match index {
                0 => Ok(Some(DirEntry::file(
                    "BOARD.TXT",
                    self.board_info_bytes().len() as u32,
                ))),
                _ => Ok(None),
            }
        } else if p.eq_ignore_ascii_case("SCRIPTS") || p.eq_ignore_ascii_case("APM/SCRIPTS") {
            match index {
                0 if self.script_len > 0 => {
                    Ok(Some(DirEntry::file("MAIN.WASM", self.script_len as u32)))
                }
                _ => Ok(None),
            }
        } else {
            Err(FtpError::FileNotFound)
        }
    }

    fn open_read(&self, path: &str) -> Result<(u16, u32), FtpError> {
        if is_log_bin_path(path) {
            Ok((HANDLE_LOG_BIN, self.ram_len as u32))
        } else if is_board_txt_path(path) {
            Ok((HANDLE_BOARD_TXT, self.board_info_bytes().len() as u32))
        } else if is_script_wasm_path(path) {
            if self.script_len > 0 {
                Ok((HANDLE_SCRIPT_WASM, self.script_len as u32))
            } else {
                Err(FtpError::FileNotFound)
            }
        } else {
            Err(FtpError::FileNotFound)
        }
    }

    fn read_file(&self, handle: u16, offset: u32, dst: &mut [u8]) -> Result<usize, FtpError> {
        let src: &[u8] = match handle {
            HANDLE_LOG_BIN => &self.ram_buf[..self.ram_len],
            HANDLE_BOARD_TXT => self.board_info_bytes(),
            HANDLE_SCRIPT_WASM => &self.script_buf[..self.script_len],
            _ => return Err(FtpError::InvalidSession),
        };
        let off = offset as usize;
        if off >= src.len() {
            return Ok(0);
        }
        let n = dst.len().min(src.len() - off);
        dst[..n].copy_from_slice(&src[off..off + n]);
        Ok(n)
    }

    fn calc_crc32(&self, path: &str) -> Result<u32, FtpError> {
        if is_log_bin_path(path) {
            Ok(crc32_ieee(&self.ram_buf[..self.ram_len]))
        } else if is_board_txt_path(path) {
            Ok(crc32_ieee(self.board_info_bytes()))
        } else if is_script_wasm_path(path) {
            if self.script_len > 0 {
                Ok(crc32_ieee(&self.script_buf[..self.script_len]))
            } else {
                Err(FtpError::FileNotFound)
            }
        } else {
            Err(FtpError::FileNotFound)
        }
    }

    fn create_file(&mut self, path: &str) -> Result<u16, FtpError> {
        if is_script_wasm_path(path) {
            self.script_buf.fill(0);
            self.script_len = 0;
            self.script_write_len = 0;
            self.script_dirty = true;
            Ok(HANDLE_SCRIPT_WASM)
        } else {
            Err(FtpError::FileProtected)
        }
    }

    fn write_file(&mut self, handle: u16, offset: u32, data: &[u8]) -> Result<usize, FtpError> {
        if handle != HANDLE_SCRIPT_WASM {
            return Err(FtpError::InvalidSession);
        }
        let start = offset as usize;
        let end = start
            .checked_add(data.len())
            .ok_or(FtpError::InvalidDataSize)?;
        if end > SCRIPT_MAX_BYTES {
            return Err(FtpError::InvalidDataSize);
        }
        self.script_buf[start..end].copy_from_slice(data);
        if end > self.script_write_len {
            self.script_write_len = end;
        }
        self.script_dirty = true;
        Ok(data.len())
    }

    fn remove_file(&mut self, path: &str) -> Result<(), FtpError> {
        if is_script_wasm_path(path) {
            if self.script_len == 0 && !self.script_dirty {
                return Err(FtpError::FileNotFound);
            }
            self.script_buf.fill(0);
            self.script_len = 0;
            self.script_write_len = 0;
            self.script_dirty = false;
            self.script_revision = self.script_revision.wrapping_add(1);
            Ok(())
        } else if is_log_bin_path(path) || is_board_txt_path(path) {
            Err(FtpError::FileProtected)
        } else {
            Err(FtpError::FileNotFound)
        }
    }

    fn truncate_file(&mut self, path: &str, length: u32) -> Result<(), FtpError> {
        if is_script_wasm_path(path) {
            if self.script_len == 0 && !self.script_dirty {
                return Err(FtpError::FileNotFound);
            }
            let new_len = length as usize;
            if new_len > SCRIPT_MAX_BYTES {
                return Err(FtpError::InvalidDataSize);
            }
            if new_len < self.script_len {
                self.script_buf[new_len..self.script_len].fill(0);
            } else if new_len > self.script_len {
                self.script_buf[self.script_len..new_len].fill(0);
            }
            self.script_len = new_len;
            self.script_write_len = new_len;
            self.script_dirty = false;
            self.script_revision = self.script_revision.wrapping_add(1);
            Ok(())
        } else if is_log_bin_path(path) || is_board_txt_path(path) {
            Err(FtpError::FileProtected)
        } else {
            Err(FtpError::FileNotFound)
        }
    }

    fn finish_write(&mut self, handle: u16) -> Result<(), FtpError> {
        if handle != HANDLE_SCRIPT_WASM {
            return Err(FtpError::InvalidSession);
        }
        if self.script_dirty {
            self.script_len = self.script_write_len;
            self.script_dirty = false;
            self.script_revision = self.script_revision.wrapping_add(1);
        }
        Ok(())
    }
}
