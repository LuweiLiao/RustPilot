//! `ScriptEngine` 实现与沙箱生命周期（复位、正常结束、故障隔离）。

use crate::{ScriptCommand, ScriptEngine, ScriptReadSnapshot, ScriptStepOutcome};

use super::RustPilotWasmVm;

impl<const MEM_BYTES: usize> RustPilotWasmVm<MEM_BYTES> {
    pub(super) fn clear_module_state(&mut self) {
        self.val_stack.fill(0);
        self.locals.fill(0);
        self.globals.fill(0);
        self.global_inits.fill(0);
        self.global_mut.fill(false);
        self.global_count = 0;
        self.linear_mem.fill(0);
        self.active_mem_bytes = 0;
        self.type_count = 0;
        self.import_count = 0;
        self.func_count = 0;
        self.code_len = 0;
        self.entry_defined_idx = None;
        self.loaded = false;
        self.faulted = false;
        self.step_cmds.fill(None);
        self.step_cmd_count = 0;
        self.last_statustext = None;
    }

    pub(super) fn finish_entry(
        &mut self,
        val_sp: usize,
        fuel_used: u32,
        out_cmd: &mut Option<ScriptCommand>,
    ) -> ScriptStepOutcome {
        if val_sp != 1 {
            return self.mark_fault(fuel_used, out_cmd);
        }
        let ret = self.val_stack[0] as i32;
        self.last_fuel_used = fuel_used;
        self.step_count = self.step_count.saturating_add(1);
        if ret < 0 {
            ScriptStepOutcome::Halted
        } else {
            ScriptStepOutcome::Yielded {
                next_delay_ms: ret as u32,
                fuel_used,
            }
        }
    }

    pub(super) fn mark_fault(
        &mut self,
        fuel_used: u32,
        out_cmd: &mut Option<ScriptCommand>,
    ) -> ScriptStepOutcome {
        self.faulted = true;
        self.last_fuel_used = fuel_used;
        self.fault_count = self.fault_count.saturating_add(1);
        *out_cmd = None;
        self.step_cmds.fill(None);
        self.step_cmd_count = 0;
        self.last_statustext = None;
        ScriptStepOutcome::Faulted
    }
}

impl<const MEM_BYTES: usize> ScriptEngine for RustPilotWasmVm<MEM_BYTES> {
    fn load_module(&mut self, bytecode: &[u8]) -> Result<(), ScriptStepOutcome> {
        if self.parse_module(bytecode).is_ok() {
            Ok(())
        } else {
            self.clear_module_state();
            self.fault_count = self.fault_count.saturating_add(1);
            Err(ScriptStepOutcome::Faulted)
        }
    }

    fn step(
        &mut self,
        snapshot: &ScriptReadSnapshot,
        fuel_budget: u32,
        out_cmd: &mut Option<ScriptCommand>,
    ) -> ScriptStepOutcome {
        *out_cmd = None;
        self.step_cmds.fill(None);
        self.step_cmd_count = 0;
        self.last_statustext = None;

        if self.faulted {
            self.last_fuel_used = 0;
            return ScriptStepOutcome::Faulted;
        }
        if !self.loaded {
            self.last_fuel_used = 0;
            return ScriptStepOutcome::Halted;
        }

        self.execute_entry(snapshot, fuel_budget, out_cmd)
    }

    fn reset_sandbox(&mut self) {
        self.clear_module_state();
        self.last_fuel_used = 0;
        self.step_count = 0;
        self.fault_count = 0;
    }
}
