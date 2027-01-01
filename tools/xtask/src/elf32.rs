#![forbid(unsafe_code)]

use std::collections::BTreeMap;

const SHT_STRTAB: u32 = 3;
const SHT_NOBITS: u32 = 8;
const PT_LOAD: u32 = 1;

#[derive(Debug)]
pub struct Section {
    pub addr: u32,
    pub size: u32,
}

#[derive(Debug)]
pub struct Elf<'a> {
    pub sections: BTreeMap<&'a str, Section>,
    loads: Vec<(u32, &'a [u8])>,
    vector: &'a [u8],
}

// These fixed offsets are only used on complete ELF32 headers (52, 40 or 32 bytes).
fn half(h: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([h[i], h[i + 1]])
}

fn word(h: &[u8], i: usize) -> u32 {
    u32::from(half(h, i)) | (u32::from(half(h, i + 2)) << 16)
}

fn bytes(file: &[u8], offset: u32, size: u32) -> Result<&[u8], String> {
    let end = offset.checked_add(size).ok_or("ELF range overflow")?;
    file.get(offset as usize..end as usize)
        .ok_or_else(|| format!("ELF range {offset:#x}..{end:#x} out of bounds"))
}

fn table(file: &[u8], offset: u32, entry: u16, count: u16, expected: u16) -> Result<&[u8], String> {
    if entry != expected || count == 0 || offset < 52 {
        return Err(format!(
            "invalid ELF table at {offset:#x}: {count} x {entry}"
        ));
    }
    bytes(file, offset, u32::from(entry) * u32::from(count))
}

impl<'a> Elf<'a> {
    pub fn parse(file: &'a [u8]) -> Result<Self, String> {
        let h = bytes(file, 0, 52)?;
        if !h.starts_with(b"\x7fELF\x01\x01") || half(h, 18) != 40 || half(h, 40) != 52 {
            return Err("expected little-endian ARM ELF32".into());
        }
        let sh = table(file, word(h, 32), half(h, 46), half(h, 48), 40)?;
        let names = sh
            .chunks_exact(40)
            .nth(half(h, 50) as usize)
            .filter(|s| word(s, 4) == SHT_STRTAB)
            .ok_or("invalid shstrtab")?;
        let strings = bytes(file, word(names, 16), word(names, 20))?;
        let mut sections = BTreeMap::new();
        let mut vector = &file[..0];
        for s in sh.chunks_exact(40) {
            let tail = strings.get(word(s, 0) as usize..).ok_or("bad sh_name")?;
            let len = tail
                .iter()
                .position(|&c| c == 0)
                .ok_or("unterminated section name")?;
            let name = std::str::from_utf8(&tail[..len]).map_err(|e| e.to_string())?;
            let size = word(s, 20);
            let addr = word(s, 12);
            addr.checked_add(size).ok_or("section VMA overflow")?;
            if word(s, 4) != SHT_NOBITS {
                let contents = bytes(file, word(s, 16), size)?;
                if name == ".vector_table" {
                    vector = contents;
                }
            } else if name == ".vector_table" {
                return Err("vector table has no file data".into());
            }
            if matches!(
                name,
                ".vector_table" | ".text" | ".rodata" | ".data" | ".bss" | ".dtcm" | ".sram4"
            ) && sections.insert(name, Section { addr, size }).is_some()
            {
                return Err(format!("duplicate section {name}"));
            }
        }
        let ph = table(file, word(h, 28), half(h, 42), half(h, 44), 32)?;
        let mut loads = Vec::new();
        for p in ph.chunks_exact(32).filter(|p| word(p, 0) == PT_LOAD) {
            let size = word(p, 16);
            if size > word(p, 20) {
                return Err("PT_LOAD filesz exceeds memsz".into());
            }
            if size != 0 {
                let addr = word(p, 12);
                addr.checked_add(size).ok_or("PT_LOAD address overflow")?;
                loads.push((addr, bytes(file, word(p, 4), size)?));
            }
        }
        loads.sort_unstable_by_key(|s| s.0);
        Ok(Self {
            sections,
            loads,
            vector,
        })
    }

    pub fn flat_image(&self, origin: u32, capacity: u32) -> Result<Vec<u8>, String> {
        let mut image = Vec::new();
        for &(addr, data) in &self.loads {
            let offset = addr
                .checked_sub(origin)
                .ok_or("PT_LOAD below Flash origin")? as usize;
            if offset < image.len() {
                return Err(format!("overlapping PT_LOAD at {addr:#x}"));
            }
            if offset
                .checked_add(data.len())
                .is_none_or(|end| end > capacity as usize)
            {
                return Err(format!("PT_LOAD at {addr:#x} exceeds Flash"));
            }
            image.resize(offset, 0xff);
            image.extend_from_slice(data);
        }
        if image.is_empty() {
            return Err("no file-backed PT_LOAD".into());
        }
        if self.loads[0].0 != origin || !image.starts_with(self.vector) {
            return Err("PT_LOAD does not place the vector table at Flash origin".into());
        }
        Ok(image)
    }
}
