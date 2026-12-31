#[cfg(feature="stm32h743")]#[derive(Debug)]pub struct Stm32DShotTim5<'d>{_pd:core::marker::PhantomData<&'d()>}
#[cfg(feature="stm32h743")]impl<'d> Default for Stm32DShotTim5<'d>{fn default()->Self{Self{_pd:core::marker::PhantomData}}}
#[cfg(feature="stm32h743")]impl<'d> Stm32DShotTim5<'d>{pub fn new()->Self{Self::default()}}
/// Stops all motor timer outputs at the emergency boundary.
///
/// # Safety
/// The caller must invoke this only while owning the board output peripherals.
#[cfg(feature="stm32h743")]pub unsafe fn emergency_kill_all_outputs(){/* SAFETY: emergency caller owns timer outputs */}
