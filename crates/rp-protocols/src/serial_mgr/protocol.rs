#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[repr(i8)]
pub enum SerialProtocol {
    None = -1,
    Mavlink1 = 1,
    Mavlink2 = 2,
    FrskyD = 3,
    FrskySPort = 4,
    Gps = 5,
    AlexmosGimbal = 7,
    Gimbal = 8,
    Rangefinder = 9,
    FrskyPassthrough = 10,
    Lidar360 = 11,
    RcIn = 23,
    Scripting = 28,
    CrossfireVtx = 29,
    Msp = 32,
    MspDisplayPort = 42,
}
impl SerialProtocol {
    pub const fn from_ap_value(v: i8) -> Option<Self> {
        match v {
            -1 => Some(Self::None),
            1 => Some(Self::Mavlink1),
            2 => Some(Self::Mavlink2),
            3 => Some(Self::FrskyD),
            4 => Some(Self::FrskySPort),
            5 => Some(Self::Gps),
            7 => Some(Self::AlexmosGimbal),
            8 => Some(Self::Gimbal),
            9 => Some(Self::Rangefinder),
            10 => Some(Self::FrskyPassthrough),
            11 => Some(Self::Lidar360),
            23 => Some(Self::RcIn),
            28 => Some(Self::Scripting),
            29 => Some(Self::CrossfireVtx),
            32 => Some(Self::Msp),
            42 => Some(Self::MspDisplayPort),
            _ => None,
        }
    }
    pub const fn to_ap_value(self) -> i8 {
        self as i8
    }
    pub const fn baud_from_ap_param(v: u32) -> u32 {
        match v {
            57 => 57_600,
            115 => 115_200,
            230 => 230_400,
            460 => 460_800,
            921 => 921_600,
            x => x,
        }
    }
}
