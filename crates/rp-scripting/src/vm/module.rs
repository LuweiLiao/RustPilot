//! Wasm 二进制模块解析：段头校验、静态表填充与入口导出定位。

use super::{
    host_import::HostImport,
    reader::ByteReader,
    types::{FuncDesc, FuncType, ValType},
    RustPilotWasmVm, MAX_CODE_BYTES, MAX_FUNCS, MAX_FUNC_PARAMS, MAX_GLOBALS, MAX_IMPORTS,
    MAX_LOCALS, MAX_TYPES,
};

const WASM_MAGIC_VERSION: [u8; 8] = [0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00];

impl<const MEM_BYTES: usize> RustPilotWasmVm<MEM_BYTES> {
    pub(super) fn parse_module(&mut self, bytecode: &[u8]) -> Result<(), ()> {
        self.clear_module_state();
        if bytecode.len() < 8 || bytecode[..8] != WASM_MAGIC_VERSION {
            return Err(());
        }

        let mut reader = ByteReader::new(&bytecode[8..]);
        let mut export_update: Option<u32> = None;
        let mut export_step: Option<u32> = None;
        let mut code_bodies_seen: usize = 0;

        while !reader.is_eof() {
            let section_id = reader.read_u8()?;
            let section_size = reader.read_u32_leb128()? as usize;
            let payload = reader.read_slice(section_size)?;
            let mut sec = ByteReader::new(payload);

            match section_id {
                0 => {
                    // Custom section: 安全跳过
                }
                1 => {
                    // Type section
                    let count = sec.read_u32_leb128()? as usize;
                    if count > MAX_TYPES {
                        return Err(());
                    }
                    for i in 0..count {
                        let form = sec.read_u8()?;
                        if form != 0x60 {
                            return Err(());
                        }
                        let mut ft = FuncType::empty();
                        let pcount = sec.read_u32_leb128()? as usize;
                        if pcount > MAX_FUNC_PARAMS {
                            return Err(());
                        }
                        ft.param_count = pcount as u8;
                        for p in 0..pcount {
                            ft.params[p] = ValType::from_byte(sec.read_u8()?).ok_or(())?;
                        }
                        let rcount = sec.read_u32_leb128()? as usize;
                        if rcount > 1 {
                            return Err(());
                        }
                        ft.result_count = rcount as u8;
                        if rcount == 1 {
                            ft.result = Some(ValType::from_byte(sec.read_u8()?).ok_or(())?);
                        }
                        self.types[i] = ft;
                    }
                    self.type_count = count;
                    if !sec.is_eof() {
                        return Err(());
                    }
                }
                2 => {
                    // Import section
                    let count = sec.read_u32_leb128()? as usize;
                    if count > MAX_IMPORTS {
                        return Err(());
                    }
                    for _ in 0..count {
                        let module_name = sec.read_str()?;
                        let field_name = sec.read_str()?;
                        let kind = sec.read_u8()?;
                        if kind != 0x00 {
                            // 仅允许导入受控飞控主机函数
                            return Err(());
                        }
                        let type_idx = sec.read_u32_leb128()? as usize;
                        if type_idx >= self.type_count {
                            return Err(());
                        }
                        let host =
                            HostImport::resolve(module_name, field_name, &self.types[type_idx])
                                .ok_or(())?;
                        if self.import_count >= MAX_IMPORTS {
                            return Err(());
                        }
                        self.imports[self.import_count] = host;
                        self.import_count += 1;
                    }
                    if !sec.is_eof() {
                        return Err(());
                    }
                }
                3 => {
                    // Function section
                    let count = sec.read_u32_leb128()? as usize;
                    if count > MAX_FUNCS {
                        return Err(());
                    }
                    for i in 0..count {
                        let type_idx = sec.read_u32_leb128()? as usize;
                        if type_idx >= self.type_count {
                            return Err(());
                        }
                        self.funcs[i] = FuncDesc {
                            type_idx: type_idx as u8,
                            extra_locals: 0,
                            body_offset: 0,
                            body_len: 0,
                        };
                    }
                    self.func_count = count;
                    if !sec.is_eof() {
                        return Err(());
                    }
                }
                4 | 8 | 9 => {
                    // Table / Start / Element: MVP 最小沙箱忽略非空表定义以外的空段
                }
                5 => {
                    // Memory section
                    let count = sec.read_u32_leb128()? as usize;
                    if count > 1 {
                        return Err(());
                    }
                    if count == 1 {
                        let flags = sec.read_u8()?;
                        let min_pages = sec.read_u32_leb128()?;
                        match flags {
                            0x00 => {}
                            0x01 => {
                                let max_pages = sec.read_u32_leb128()?;
                                if max_pages < min_pages {
                                    return Err(());
                                }
                            }
                            _ => return Err(()),
                        }
                        self.active_mem_bytes = if min_pages == 0 {
                            0
                        } else {
                            (min_pages as usize).saturating_mul(65_536).min(MEM_BYTES)
                        };
                    }
                    if !sec.is_eof() {
                        return Err(());
                    }
                }
                6 => {
                    // Global section
                    let count = sec.read_u32_leb128()? as usize;
                    if count > MAX_GLOBALS {
                        return Err(());
                    }
                    for i in 0..count {
                        let vtype = ValType::from_byte(sec.read_u8()?).ok_or(())?;
                        let mutability = sec.read_u8()?;
                        if mutability > 1 {
                            return Err(());
                        }
                        let init_op = sec.read_u8()?;
                        let init_bits = match (vtype, init_op) {
                            (ValType::I32, 0x41) => sec.read_i32_leb128()? as u32,
                            (ValType::F32, 0x43) => {
                                let bytes = sec.read_slice(4)?;
                                u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]])
                            }
                            _ => return Err(()),
                        };
                        if sec.read_u8()? != 0x0B {
                            return Err(());
                        }
                        self.global_inits[i] = init_bits;
                        self.globals[i] = init_bits;
                        self.global_mut[i] = mutability == 1;
                    }
                    self.global_count = count;
                    if !sec.is_eof() {
                        return Err(());
                    }
                }
                7 => {
                    // Export section
                    let count = sec.read_u32_leb128()? as usize;
                    for _ in 0..count {
                        let name = sec.read_str()?;
                        let kind = sec.read_u8()?;
                        let index = sec.read_u32_leb128()?;
                        if kind == 0x00 {
                            if name == "update" {
                                export_update = Some(index);
                            } else if name == "step" {
                                export_step = Some(index);
                            }
                        }
                    }
                    if !sec.is_eof() {
                        return Err(());
                    }
                }
                10 => {
                    // Code section
                    let count = sec.read_u32_leb128()? as usize;
                    if count != self.func_count {
                        return Err(());
                    }
                    for i in 0..count {
                        let body_size = sec.read_u32_leb128()? as usize;
                        let body_slice = sec.read_slice(body_size)?;
                        let mut br = ByteReader::new(body_slice);

                        let local_groups = br.read_u32_leb128()? as usize;
                        let mut extra_locals: usize = 0;
                        for _ in 0..local_groups {
                            let n = br.read_u32_leb128()? as usize;
                            let _ty = ValType::from_byte(br.read_u8()?).ok_or(())?;
                            extra_locals = extra_locals.checked_add(n).ok_or(())?;
                        }

                        let ft = self.types[self.funcs[i].type_idx as usize];
                        let total_locals = (ft.param_count as usize)
                            .checked_add(extra_locals)
                            .ok_or(())?;
                        if total_locals > MAX_LOCALS {
                            return Err(());
                        }

                        let instrs = br.remaining();
                        if instrs.is_empty() || instrs[instrs.len() - 1] != 0x0B {
                            return Err(());
                        }
                        if self.code_len + instrs.len() > MAX_CODE_BYTES {
                            return Err(());
                        }
                        let offset = self.code_len;
                        self.code_buf[offset..offset + instrs.len()].copy_from_slice(instrs);
                        self.code_len += instrs.len();

                        self.funcs[i].extra_locals = extra_locals as u8;
                        self.funcs[i].body_offset = offset as u16;
                        self.funcs[i].body_len = instrs.len() as u16;
                    }
                    code_bodies_seen = count;
                    if !sec.is_eof() {
                        return Err(());
                    }
                }
                11 => {
                    // Data section (支持 MVP 主动数据段初始化线性内存)
                    let count = sec.read_u32_leb128()? as usize;
                    for _ in 0..count {
                        let mem_idx = sec.read_u32_leb128()?;
                        if mem_idx != 0 {
                            return Err(());
                        }
                        if sec.read_u8()? != 0x41 {
                            return Err(());
                        }
                        let offset_i32 = sec.read_i32_leb128()?;
                        if offset_i32 < 0 || sec.read_u8()? != 0x0B {
                            return Err(());
                        }
                        let data_len = sec.read_u32_leb128()? as usize;
                        let data = sec.read_slice(data_len)?;
                        let start = offset_i32 as usize;
                        let end = start.checked_add(data_len).ok_or(())?;
                        if end > self.active_mem_bytes {
                            return Err(());
                        }
                        self.linear_mem[start..end].copy_from_slice(data);
                    }
                    if !sec.is_eof() {
                        return Err(());
                    }
                }
                _ => return Err(()),
            }
        }

        if code_bodies_seen != self.func_count {
            return Err(());
        }

        // 查找入口导出函数 "update"（回退 "step"），签名必须为 () -> i32
        let entry_global = export_update.or(export_step).ok_or(())? as usize;
        if entry_global < self.import_count {
            return Err(());
        }
        let defined_idx = entry_global - self.import_count;
        if defined_idx >= self.func_count {
            return Err(());
        }
        let entry_type = self.types[self.funcs[defined_idx].type_idx as usize];
        if !entry_type.matches(&[], Some(ValType::I32)) {
            return Err(());
        }

        self.entry_defined_idx = Some(defined_idx);
        self.loaded = true;
        Ok(())
    }
}
