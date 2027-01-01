mod manager;
mod protocol;
pub use manager::{SerialConfig, SerialMgrError, SerialPortManager};
pub use protocol::SerialProtocol;

#[cfg(test)]
mod tests;
