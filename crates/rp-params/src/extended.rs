//! `ExtendedParams<N>`：扩展参数的定长数组存储及按索引/名称读写。

use crate::extended_params::EXTENDED_PARAM_TABLE;
use crate::{ParamError, ParamMeta};

/// ArduPilot 兼容扩展参数存储。
///
/// 核心控制参数仍然直接映射到 [`CoreParams`](crate::CoreParams) 字段。其余参数保存在这块固定大小
/// 的数组中，供 Mission Planner/QGroundControl 读写和 SITL 回归使用。这样不会把
/// 字符串查找放进控制热路径，也不会为了地面站兼容破坏原有的无堆内核。
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ExtendedParams<const N: usize = 768> {
    values: [f32; N],
}

impl<const N: usize> ExtendedParams<N> {
    pub const fn const_default() -> Self {
        let mut values = [0.0; N];
        let count = if N < EXTENDED_PARAM_TABLE.len() {
            N
        } else {
            EXTENDED_PARAM_TABLE.len()
        };
        let mut i = 0;
        while i < count {
            values[i] = EXTENDED_PARAM_TABLE[i].default_ap;
            i += 1;
        }
        Self { values }
    }

    pub fn new() -> Self {
        Self::const_default()
    }

    #[inline]
    pub const fn capacity(&self) -> usize {
        N
    }

    #[inline]
    pub const fn count(&self) -> usize {
        if N < EXTENDED_PARAM_TABLE.len() {
            N
        } else {
            EXTENDED_PARAM_TABLE.len()
        }
    }

    pub fn find_index(name: &str) -> Option<usize> {
        EXTENDED_PARAM_TABLE
            .iter()
            .position(|meta| meta.ap_name == name)
    }

    pub fn get_ap_by_index(&self, index: usize) -> Option<(&'static ParamMeta, f32)> {
        let meta = EXTENDED_PARAM_TABLE.get(index)?;
        let value = *self.values.get(index)?;
        Some((meta, value))
    }

    pub fn set_ap_by_index(&mut self, index: usize, value: f32) -> Result<(), ParamError> {
        let meta = EXTENDED_PARAM_TABLE
            .get(index)
            .ok_or(ParamError::NotFound)?;
        if !value.is_finite() {
            return Err(ParamError::NonFinite);
        }
        if value < meta.min || value > meta.max {
            return Err(ParamError::OutOfRange);
        }
        let slot = self.values.get_mut(index).ok_or(ParamError::NotFound)?;
        *slot = value;
        Ok(())
    }

    pub fn set_ap_by_name(&mut self, name: &str, value: f32) -> Result<usize, ParamError> {
        let index = Self::find_index(name).ok_or(ParamError::NotFound)?;
        self.set_ap_by_index(index, value)?;
        Ok(index)
    }
}

impl<const N: usize> Default for ExtendedParams<N> {
    fn default() -> Self {
        Self::new()
    }
}
