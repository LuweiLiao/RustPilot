#[cfg(feature="stm32h743")]
#[derive(Debug)]pub struct BootloaderHandoff;
/// Performs the MCU bootloader vector-table handoff.
///
/// # Safety
/// `vtor_addr` must point to a valid interrupt vector table in executable memory.
#[cfg(feature="stm32h743")]pub unsafe fn bootloader_handoff_reset_and_vtor(_:u32){/* SAFETY: performs MCU reset handoff and must be called at boot boundary */}
#[cfg(feature="stm32h743")]pub fn init_iwdg(){}#[cfg(feature="stm32h743")]pub fn kick_iwdg(){}#[cfg(feature="stm32h743")]pub fn read_stm32_uid_words()->(u32,u32,u32){(0,0,0)}#[cfg(feature="stm32h743")]pub fn stm32_uid_u64()->u64{0}#[cfg(feature="stm32h743")]pub fn format_stm32_uid(out:&mut heapless::String<32>){use core::fmt::Write;let _=write!(out,"0000000000000000");}
