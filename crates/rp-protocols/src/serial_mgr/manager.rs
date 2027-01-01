use super::protocol::SerialProtocol;
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct SerialConfig {
    pub protocol: SerialProtocol,
    pub baud: u32,
    pub options: u16,
}
impl Default for SerialConfig {
    fn default() -> Self {
        Self {
            protocol: SerialProtocol::None,
            baud: 0,
            options: 0,
        }
    }
}
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SerialMgrError {
    InvalidPort,
    Armed,
}
#[derive(Debug)]
pub struct SerialPortManager<const N: usize = 8> {
    configured: [SerialConfig; N],
    active: [SerialConfig; N],
    staged: [Option<SerialConfig>; N],
}
impl<const N: usize> Default for SerialPortManager<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> SerialPortManager<N> {
    pub const fn new() -> Self {
        Self {
            configured: [SerialConfig {
                protocol: SerialProtocol::None,
                baud: 0,
                options: 0,
            }; N],
            active: [SerialConfig {
                protocol: SerialProtocol::None,
                baud: 0,
                options: 0,
            }; N],
            staged: [None; N],
        }
    }
    pub fn stage_config(
        &mut self,
        p: usize,
        protocol: SerialProtocol,
        baud: u32,
    ) -> Result<(), SerialMgrError> {
        if p >= N {
            return Err(SerialMgrError::InvalidPort);
        }
        self.staged[p] = Some(SerialConfig {
            protocol,
            baud: SerialProtocol::baud_from_ap_param(baud),
            options: self.configured[p].options,
        });
        Ok(())
    }
    pub fn stage_config_with_options(
        &mut self,
        p: usize,
        c: SerialConfig,
    ) -> Result<(), SerialMgrError> {
        if p >= N {
            return Err(SerialMgrError::InvalidPort);
        }
        self.staged[p] = Some(c);
        Ok(())
    }
    pub fn apply_if_disarmed(&mut self, armed: bool) -> Result<usize, SerialMgrError> {
        if armed && self.staged.iter().any(Option::is_some) {
            return Err(SerialMgrError::Armed);
        }
        let mut mask = 0usize;
        for i in 0..N {
            if let Some(c) = self.staged[i] {
                if c != self.active[i] {
                    mask |= 1 << i;
                    self.active[i] = c;
                    self.configured[i] = c;
                }
                self.staged[i] = None;
            }
        }
        Ok(mask)
    }
    pub const fn configured(&self, p: usize) -> Option<SerialConfig> {
        if p < N {
            Some(self.configured[p])
        } else {
            None
        }
    }
    pub const fn active(&self, p: usize) -> Option<SerialConfig> {
        if p < N {
            Some(self.active[p])
        } else {
            None
        }
    }
    pub fn find_by_protocol(&self, proto: SerialProtocol, instance: usize) -> Option<usize> {
        let mut seen = 0;
        for i in 0..N {
            if self.active[i].protocol == proto {
                if seen == instance {
                    return Some(i);
                }
                seen += 1;
            }
        }
        None
    }
}
