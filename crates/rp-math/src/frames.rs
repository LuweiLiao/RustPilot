//! 坐标系与 SI 量纲的零大小类型标记。

/// 机体坐标系：前-右-下（Front-Right-Down）
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct BodyFrd;

/// 导航坐标系：北-东-地（North-East-Down）
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct WorldNed;

/// 外部视觉/ROS 坐标系：东-北-天（East-North-Up）
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct WorldEnu;

/// 固定翼气流坐标系
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct WindFrame;

/// SI 国际单位制量纲标记
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Dimensionless;
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Meters;
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Mps;
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Mps2;
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Radians;
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct RadPerSec;
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Newtons;
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct NewtonMeters;
