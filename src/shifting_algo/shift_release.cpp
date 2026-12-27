#include "shift_release.h"
#include <egs_calibration/calibration_structs.h>
#include "nvs/eeprom_config.h"
#include "nvs/module_settings.h"
#include "pressure_manager.h"
#include "tcu_maths.h"

const DRAM_ATTR uint8_t PHASE_BLEED = 0;
const DRAM_ATTR uint8_t PHASE_FILL_AND_RELEASE = 1;
const DRAM_ATTR uint8_t PHASE_OVERLAP = 2;
const DRAM_ATTR uint8_t PHASE_MAX_PRESSURE = 3;
const DRAM_ATTR uint8_t PHASE_END_CONTROL = 4;

ReleasingShift::ReleasingShift(ShiftInterfaceData* data) : ShiftingAlgorithm(data) {
    this->trq_req_timer = 1; // 100ms for torque request down ramp
    this->cycles_high_filling = data->prefill_info.fill_cycles;
    if (data->adaptation_mgr) {
        int8_t offset = data->adaptation_mgr->get_prefill_cycles_offset(sid->inf.map_idx);
        if (((int16_t)(this->cycles_high_filling) + offset) > 1) {
            this->cycles_high_filling += offset;
        } else {
            this->cycles_high_filling = 1;
        }
    }
    this->cycles_ramp_filling = 3;
    this->cycles_low_filling = 5;

    this->cycles_mod_ramp_to_sync = 4;
    this->cycles_mod_hold_sync = 4;

    if (data->chars.extra_speed) {
        this->spc_ramp_val = 8;
    } else {
        this->spc_ramp_val = 5;
    }


    this->release_minimum_mod_reduction_trq = (-VEHICLE_CONFIG.engine_drag_torque / 10.0)*2.2;// 2.2x Drag trq
}

ReleasingShift::~ReleasingShift() {
}

uint8_t ReleasingShift::max_shift_stage_id() {
    return PHASE_END_CONTROL;
}

uint16_t ReleasingShift::calc_threshold_rpm_2() {
    int ret = 0;
    if ((sid->shift_flags & SHIFT_FLAG_COAST) == 0) {
        float torque_avg = (this->freeing_trq + this->trq_at_apply_clutch) / 2;
        float torque_min = MIN(this->freeing_trq, torque_avg);
        float torque = torque_min + this->trq_at_apply_clutch;
        // Number of EGS cycles (20ms):
        // 1 20ms. Calc Trq req
        // 2 20ms. Tx Trq re
        // 3 20ms. Engine to implement Trq req
        float cycles_can = 3.0;
        float inertia = ShiftHelpers::get_shift_intertia(sid->inf.map_idx);
        float threshold = torque * (float)(this->cycles_mod_ramp_to_sync + (cycles_can * 2)) * (float)MECH_PTR->turbine_drag[sid->inf.map_idx] / inertia;
        ret = MAX(threshold, REL_CURRENT_SETTINGS.clutch_stationary_rpm);
    }
    else if ((sid->shift_flags & SHIFT_FLAG_COAST_32_21) == 0) {
        ret = REL_CURRENT_SETTINGS.clutch_stationary_rpm;
    }
    else {
        ret = 25;
    }
    return MAX(0, ret);
}

uint8_t ReleasingShift::step_internal(
    bool stationary,
    bool is_upshift
) {
    uint8_t ret = STEP_RES_CONTINUE;
    // Freeing torque, multiplied by scalar based on pedal position
    this->freeing_trq = MIN(abs_input_trq, (float)pm->find_freeing_torque(sid->change, abs_input_trq, sd->output_rpm) * this->calculate_freeing_trq_multiplier());

    if (phase_id == PHASE_BLEED) {
        ret = this->phase_bleed(pm);
    }
    else if (phase_id == PHASE_FILL_AND_RELEASE) {
        this->phase_fill_release_spc();
        ret = this->phase_fill_release_mpc();
    }
    else if (phase_id == PHASE_OVERLAP) {
        ret = this->phase_overlap();
    }
    else if (phase_id == PHASE_MAX_PRESSURE) {
        ret = this->phase_maxp(sd);
    }
    else if (phase_id == PHASE_END_CONTROL) {
        ret = this->phase_end_ctrl();
    }
    else {
        ret = STEP_RES_END_SHIFT; // WTF? Should never happen
    }

    // Do torque request stuff here
    this->torque_req_out = 0;
    int idx = sid->inf.map_idx;
    if (idx >= 4) {
        idx -= 4;
    }
    this->trq_req_max_trq_off_clutch = MECH_PTR->max_torque_off_clutch[idx];
    this->trq_req_max_trq_on_clutch = MECH_PTR->max_torque_on_clutch[idx];
    if (sd->indicated_torque > VEHICLE_CONFIG.engine_drag_torque/5.0) {
        // LIMIT TORQUE - Max torque clutch exceeded
        bool emergency_limit = false;
        int intervension_out = 0;

        if (this->phase_id == PHASE_FILL_AND_RELEASE && this->subphase_mod < 5 && abs_input_trq > this->trq_req_max_trq_off_clutch) {
            emergency_limit = true;
            intervension_out = (abs_input_trq - this->trq_req_max_trq_off_clutch) / sd->tcc_trq_multiplier;
        }
        else if (this->trq_req_down_ramp) { // Toggled to on when torque request started
            // Rest of fill and release, or overlap / max P phase
            float protection = 0;
            if (abs_input_trq > this->trq_req_max_trq_on_clutch) {
                protection = (abs_input_trq - this->trq_req_max_trq_on_clutch);
                this->trq_req_protection_active = true;
            } else {
                this->trq_req_protection_active = false;
            }
            const float factors[8] = { 1.0, 1.0, 1.0, 1.0, 0.8, 0.8, 1.0, 1.0 };
            float freeing = this->freeing_trq * factors[sid->inf.map_idx];
            intervension_out = MAX(freeing, protection) / sd->tcc_trq_multiplier;
            if (sd->indicated_torque * 0.8 < intervension_out) {
                intervension_out = sd->indicated_torque * 0.8;
            }
        }

        if (emergency_limit) {
            this->torque_req_out = intervension_out;
        }
        else if (trq_req_down_ramp) {
            if (trq_req_up_ramp) {
                this->torque_req_val = linear_ramp_with_timer(this->torque_req_val, 0, this->trq_req_timer);
            } else {
                this->torque_req_val = linear_ramp_with_timer(this->torque_req_val, intervension_out, this->trq_req_timer);
            }
            if (this->trq_req_timer > 0) {
                this->trq_req_timer -= 1;
            }
        } else {
            this->torque_req_val = 0;
        }
        this->torque_req_out = MAX(this->torque_req_out, this->torque_req_val);
    }

    if (sid->trq_req_en) {
        this->emergency_trq_val = this->torque_req_out;
    } else {
        this->emergency_trq_val = 0;
    }

    // Output to CAN
    if (0 != torque_req_out && sid->trq_req_en) {
        torque_req_out = MIN(torque_req_out, sd->indicated_torque);
        sid->ptr_w_trq_req->amount = sd->indicated_torque - torque_req_out;
        sid->ptr_w_trq_req->bounds = TorqueRequestBounds::LessThan;
        sid->ptr_w_trq_req->ty = this->trq_req_up_ramp ? TorqueRequestControlType::BackToDemandTorque : TorqueRequestControlType::NormalSpeed;
    }
    else {
        // No request
        sid->ptr_w_trq_req->ty = TorqueRequestControlType::None;
        sid->ptr_w_trq_req->amount = 0;
        sid->ptr_w_trq_req->bounds = TorqueRequestBounds::LessThan;
    }

    return ret;
}

void ReleasingShift::phase_fill_release_spc() {
    uint16_t high_filling_p = this->calc_high_filling_p();
    uint16_t low_filling_p = this->calc_low_filling_p();
    this->threshold_rpm = calc_threshold_rpm_2();
    if (0 == this->subphase_shift) {
        // Var set
        this->timer_shift = this->cycles_high_filling;
        this->subphase_shift += 1;
    }
    else if (1 == this->subphase_shift) {
        // high
        this->trq_at_apply_clutch = 0;
        this->p_apply_clutch = this->set_p_apply_clutch_with_spring(high_filling_p);
        if (0 == this->timer_shift) {
            this->timer_shift = this->cycles_ramp_filling;
            this->subphase_shift += 1;
        }
    }
    else if (2 == this->subphase_shift) {
        // Ramp to low filling
        this->trq_at_apply_clutch = 0;
        int targ = this->set_p_apply_clutch_with_spring(low_filling_p);
        this->p_apply_clutch = linear_ramp_with_timer(this->p_apply_clutch, targ, this->timer_shift);
        if (0 == this->timer_shift) {
            this->timer_shift = this->cycles_low_filling;
            this->subphase_shift += 1;
        }
    }
    else if (3 == this->subphase_shift) {
        // Low filling pressure.
        this->trq_at_apply_clutch = 0;
        this->p_apply_clutch = this->set_p_apply_clutch_with_spring(low_filling_p);
        if (0 == this->timer_shift) {
            this->subphase_shift += 1; // Next subphase has no time!
        }
    }
    else if (4 == this->subphase_shift) {
        // Wait
        this->p_apply_clutch = this->set_p_apply_clutch_with_spring(low_filling_p);
        this->trq_at_apply_clutch = this->calc_max_trq_on_clutch(this->p_apply_clutch, CoefficientTy::Sliding);
        if (
            // On clutch has been fully applied
            sid->ptr_r_clutch_speeds->on_clutch_speed < REL_CURRENT_SETTINGS.clutch_stationary_rpm ||
            // off clutch is not let go (And we have released the amount of torque it should need)
            (abs(sid->ptr_r_clutch_speeds->off_clutch_speed) < REL_CURRENT_SETTINGS.clutch_stationary_rpm) ||
            // Coasting (32/21)
            (sid->shift_flags & SHIFT_FLAG_COAST_32_21) != 0
        ) {
            this->subphase_shift += 1;
            this->spc_step_adder = 0;
        }

    }
    else if (5 == this->subphase_shift) {
        // Ramping until RPM threshold
        this->spc_step_adder += this->spc_ramp_val;
        this->p_apply_clutch = this->set_p_apply_clutch_with_spring(low_filling_p) + this->spc_step_adder;
        this->p_apply_clutch = MIN(this->p_apply_clutch, sid->SPC_MAX);
        this->trq_at_apply_clutch = this->calc_max_trq_on_clutch(this->p_apply_clutch, CoefficientTy::Sliding);
        if (
            (abs(sid->ptr_r_clutch_speeds->off_clutch_speed) > REL_CURRENT_SETTINGS.clutch_stationary_rpm && ((sid->shift_flags & SHIFT_FLAG_COAST_32_21) == 0)) ||
            (sid->ptr_r_clutch_speeds->on_clutch_speed < this->threshold_rpm)
        ) {
            this->subphase_shift += 1;
            this->spc_wait_adder = 0;
        }
    }
    else if (6 == this->subphase_shift) {
        this->p_apply_clutch = this->set_p_apply_clutch_with_spring(low_filling_p) + this->spc_step_adder;
        this->p_apply_clutch = MIN(this->p_apply_clutch, sid->SPC_MAX);
        this->trq_at_apply_clutch = this->calc_max_trq_on_clutch(this->p_apply_clutch, CoefficientTy::Sliding);
        int mod_trq = (((int)abs_input_trq + this->trq_adder) - this->freeing_trq) - this->loss_torque;
        if (mod_trq <= release_minimum_mod_reduction_trq) {
            this->spc_wait_adder += this->spc_ramp_val/2;
        }
        this->p_apply_clutch += this->spc_wait_adder;
        this->p_apply_clutch = MIN(this->p_apply_clutch, sid->SPC_MAX);
    }
    // Write pressure
    this->shift_sol_pressure = this->correct_shift_shift_pressure(this->p_apply_clutch);
}

uint8_t ReleasingShift::phase_fill_release_mpc() {
    uint8_t ret = STEP_RES_CONTINUE;
    if (nullptr != sid->adaptation_mgr) {
        if (this->upshifting) {
            this->trq_adder = sid->adaptation_mgr->get_pushing_torque_offset(sid->inf.map_idx, this->input_rpm_trq_adapt_map, this->abs_load_percentage);
        } else {
            this->trq_adder = sid->adaptation_mgr->get_pulling_torque_offset(sid->inf.map_idx, this->input_rpm_trq_adapt_map, this->abs_load_percentage);
        }
    }
    if (0 == this->subphase_mod) {
        // Var setting
        if ((sid->shift_flags & SHIFT_FLAG_COAST) != 0) {
            this->timer_emergency = 5000 / 20; // 5 second timeout when coasting
        }
        else {
            this->timer_emergency = 2500 / 20; // 2.5 seconds when not coasting
        }
        this->timer_mod = this->calc_cycles_mod_phase1();
        this->subphase_mod += 1;
    }
    else if (1 == this->subphase_mod) {
        this->trq_at_release_clutch = this->filling_torque;
        int p = MAX(0, this->calc_release_clutch_p_signed(trq_at_release_clutch, CoefficientTy::Release) + (int)sid->release_spring_off_clutch - this->centrifugal_force_off_clutch);
        this->mod_sol_pressure = this->calc_mpc_sol_shift_ps(this->p_apply_clutch, p);
        if (0 == this->timer_mod || sid->ptr_r_clutch_speeds->on_clutch_speed < REL_CURRENT_SETTINGS.clutch_stationary_rpm) {
            this->timer_mod = this->calc_cycles_mod_phase2();
            this->subphase_mod += 1;
        }
    }
    else if (2 == this->subphase_mod) {
        this->trq_at_release_clutch = MAX(0, (abs_input_trq - this->freeing_trq + this->trq_adder));
        int p = MAX(0, this->calc_release_clutch_p_signed(trq_at_release_clutch, CoefficientTy::Sliding) + (int)sid->release_spring_off_clutch - this->centrifugal_force_off_clutch);
        int targ = this->calc_mpc_sol_shift_ps(this->p_apply_clutch, p);

        this->mod_sol_pressure = linear_ramp_with_timer(this->mod_sol_pressure, targ, this->timer_mod);
        if (
            (0 == this->timer_mod) ||
            (sid->ptr_r_clutch_speeds->off_clutch_speed > REL_CURRENT_SETTINGS.clutch_stationary_rpm &&
                sid->ptr_r_clutch_speeds->on_clutch_speed < this->threshold_rpm)
            ) {
            // Next phase
            this->subphase_mod += 1;
            this->loss_torque = 0;
            this->loss_torque_tmp = 0;
        }
    }
    else if (3 == this->subphase_mod) {
        // Reducing until off clutch releases
        float loss_per_step = interpolate_float(sid->chars.target_shift_time, 1.0, 2.5, 500, 100, InterpType::Linear);
        // Fixed value addition
        float weight = interpolate_float(sid->chars.target_shift_time, 5.0, 10.0, 500, 100, InterpType::Linear);
        float reduction = this->calculate_freeing_trq_multiplier() * (loss_per_step * 2 + (weight*(float)this->loss_torque_tmp)/100.0);
        this->loss_torque_tmp += reduction;
        this->loss_torque = this->loss_torque_tmp / 2.0;

        this->trq_at_release_clutch = (((int)this->abs_input_trq - (int)this->freeing_trq) + this->trq_adder) - (int)this->loss_torque;
        int p = MAX(0, this->calc_release_clutch_p_signed(trq_at_release_clutch, CoefficientTy::Sliding) + (int)sid->release_spring_off_clutch - this->centrifugal_force_off_clutch);
        this->mod_sol_pressure = this->calc_mpc_sol_shift_ps(this->p_apply_clutch, p);
        if (
            sid->ptr_r_clutch_speeds->off_clutch_speed > REL_CURRENT_SETTINGS.clutch_stationary_rpm ||
            this->trq_at_release_clutch <= release_minimum_mod_reduction_trq ||
            sid->ptr_r_clutch_speeds->on_clutch_speed < REL_CURRENT_SETTINGS.clutch_stationary_rpm
        ) {
            this->subphase_mod += 1;
            this->target_turbine_speed = sd->input_rpm;
            this->momentum_start_output_rpm = sd->output_rpm;
            this->momentum_ctrl = this->freeing_trq + this->trq_at_apply_clutch;
            this->momentum_ctrl_filtered = this->momentum_ctrl;
            this->trq_adapt_engine_load_percent = this->abs_load_percentage;
            this->correction_trq = 0;
            if (sid->n3_rpm != 0) {
                n3_moving = true;
            }
        }
    }
    else if (4 == this->subphase_mod) {
        // PID Correction to ramp the disengaging clutch at a sensible rate
        this->momentum_ctrl = this->freeing_trq + this->trq_at_apply_clutch;
        this->momentum_ctrl_filtered = linear_interp_with_percentage(80, this->momentum_ctrl, this->momentum_ctrl_filtered);
        this->correction_trq = this->calc_correction_trq(this->upshifting ? ShiftStyle::Release_Up : ShiftStyle::Release_Dn, this->momentum_ctrl_filtered);
        this->trq_at_release_clutch = (int)this->abs_input_trq - (int)this->freeing_trq + this->trq_adder - (int)this->loss_torque + this->correction_trq;
        if (this->trq_at_release_clutch < release_minimum_mod_reduction_trq) {
            this->trq_at_release_clutch = release_minimum_mod_reduction_trq;
        }
        int p = MAX(0, this->calc_release_clutch_p_signed(this->trq_at_release_clutch, CoefficientTy::Sliding) + (int)sid->release_spring_off_clutch - this->centrifugal_force_off_clutch);
        this->mod_sol_pressure = this->calc_mpc_sol_shift_ps(this->p_apply_clutch, p);
        if (sid->ptr_r_clutch_speeds->on_clutch_speed <= this->threshold_rpm) {
            // Start torque request to prevent clutch burn up on merge
            this->timer_mod = this->cycles_mod_ramp_to_sync;
            this->subphase_mod += 1;
        }

    }
    else if (5 == this->subphase_mod) {
        // Sync. phase
        short res = this->calc_shifting_momentum();
        this->momentum_ctrl = linear_ramp_with_timer(this->momentum_ctrl, res, timer_mod);
        this->momentum_ctrl_filtered = linear_interp_with_percentage(80, this->momentum_ctrl, this->momentum_ctrl_filtered);
        this->correction_trq = this->calc_correction_trq(this->upshifting ? ShiftStyle::Release_Up : ShiftStyle::Release_Dn, this->momentum_ctrl_filtered);
        uint16_t targ = this->calc_sync_mod_pressure();
        this->mod_sol_pressure = linear_ramp_with_timer(this->mod_sol_pressure, targ, this->timer_mod);
        if (0 == this->timer_mod) {
            this->timer_mod = this->cycles_mod_hold_sync;
            this->subphase_mod += 1;
        }
    }
    else if (6 == this->subphase_mod) {
        this->momentum_ctrl = this->calc_shifting_momentum();
        this->momentum_ctrl_filtered = linear_interp_with_percentage(80, this->momentum_ctrl, this->momentum_ctrl_filtered);
        this->correction_trq = this->calc_correction_trq(this->upshifting ? ShiftStyle::Release_Up : ShiftStyle::Release_Dn, this->momentum_ctrl_filtered);
        uint16_t targ = this->calc_sync_mod_pressure();
        this->mod_sol_pressure = linear_ramp_with_timer(this->mod_sol_pressure, targ, this->timer_mod);
        if (0 == this->timer_mod) {
            ret = PHASE_OVERLAP;
        }
    }
    if (!this->trq_req_down_ramp && sid->ptr_r_clutch_speeds->on_clutch_speed <= this->threshold_rpm) {
        this->trq_req_down_ramp = true;
        this->trq_req_timer = 1;
    }
    if (this->subphase_mod > 1) {
        if (((sid->shift_flags & SHIFT_FLAG_COAST_32_21) == 0) && sid->ptr_r_clutch_speeds->on_clutch_speed < REL_CURRENT_SETTINGS.clutch_stationary_rpm) {
            // Coasting threshold
            ret = PHASE_OVERLAP;
        }
        if (((sid->shift_flags & SHIFT_FLAG_COAST_32_21) != 0) && sid->ptr_r_clutch_speeds->on_clutch_speed <= 25) {
            // Coasting threshold
            ret = PHASE_OVERLAP;
        }
    }

    return ret;
}

const uint8_t OVERLAP_TIMES[4] = { 17, 15, 15, 6 };
const uint8_t OVERLAP_TIMES_FAST[4] = { 10, 7, 6, 5 };
uint8_t ReleasingShift::phase_overlap() {
    uint8_t ret = STEP_RES_CONTINUE;
    uint16_t low_filling_p = this->calc_low_filling_p();
    if (0 == this->subphase_shift) {
        // Variable set
        this->p_apply_overlap_begin = this->p_apply_clutch + centrifugal_force_on_clutch;
        int idx = sid->inf.map_idx;
        if (idx >= 4) {
            idx -= 4;
        }
        this->timer_shift = OVERLAP_TIMES[idx];
        if (sid->chars.extra_speed) {
          this->timer_shift = OVERLAP_TIMES_FAST[idx];
        }
        this->timer_mod = 3;

        // Use direct PM call since we don't need to factor in Spring or centrifugal force
        this->trq_at_apply_clutch = pm->calc_max_torque_for_clutch(sid->targ_g, sid->applying, low_filling_p, CoefficientTy::Release);
        this->overlap_torque = (sd->tcc_trq_multiplier * this->torque_req_val) + this->trq_at_apply_clutch;
        if (this->overlap_torque > this->freeing_trq) {
            this->overlap_torque = this->freeing_trq;
        }
        this->subphase_shift += 1;
    }
    int end = this->set_p_apply_clutch_with_spring(pm->p_clutch_with_coef(sid->targ_g, sid->applying, abs_input_trq, CoefficientTy::Release));
    this->p_apply_clutch = MAX(linear_ramp_with_timer(this->p_apply_clutch, end, this->timer_shift), this->p_apply_overlap_begin - centrifugal_force_on_clutch);
    this->shift_sol_pressure = this->correct_shift_shift_pressure(this->p_apply_clutch);
    if (sid->change == GearChange::_4_3) {
        if (0 == this->timer_mod) {
            this->overlap_torque = linear_ramp_with_timer(this->overlap_torque, abs_input_trq, this->timer_shift);
        }
        else {
            this->trq_at_apply_clutch = pm->calc_max_torque_for_clutch(sid->targ_g, sid->applying, low_filling_p, CoefficientTy::Release);
            this->overlap_torque = (sd->tcc_trq_multiplier * this->torque_req_val) + this->trq_at_apply_clutch;
            if (this->overlap_torque > this->freeing_trq) {
                this->overlap_torque = this->freeing_trq;
            }
        }
    }
    else {
        this->trq_at_apply_clutch = this->calc_max_trq_on_clutch(this->p_apply_clutch, CoefficientTy::Release);
        this->overlap_torque = (sd->tcc_trq_multiplier * this->torque_req_val) + this->trq_at_apply_clutch;
    }
    this->mod_sol_pressure = this->calc_mod_overlap();

    int p_mod_min = MAX(0, pm->p_clutch_with_coef_signed(sid->targ_g, sid->applying, (this->trq_adder + this->correction_trq) - this->loss_torque, CoefficientTy::Sliding) + sid->release_spring_off_clutch - this->centrifugal_force_off_clutch);
    p_mod_min = this->calc_mpc_sol_shift_ps(this->p_apply_clutch, p_mod_min);

    if ((
        // p_mod_min in range, but we are NOT protecting the on clutch
        (p_mod_min > this->mod_sol_pressure && !trq_req_protection_active) ||
        // End of overlap
        this->timer_shift == 0)
    && !this->trq_req_up_ramp) {
        this->trq_req_up_ramp = true;
        this->trq_req_timer = 8;
    }


    if (this->timer_shift == 0) {
        this->mark_end_torque_adapt();
        ret = PHASE_MAX_PRESSURE;
    }
    return ret;
}

uint16_t ReleasingShift::calc_mod_overlap() {
    if (sid->change == GearChange::_3_2 || sid->change == GearChange::_2_1) {
        int trq_req = (this->emergency_trq_val * sd->tcc_trq_multiplier);
        if (((sid->shift_flags & SHIFT_FLAG_COAST) != 0) && sd->pedal_pos < 15) {
            int trq = MAX(this->trq_adder + this->correction_trq - this->loss_torque - trq_req, this->release_minimum_mod_reduction_trq);
            float p_mod = pm->p_clutch_with_coef_signed(sid->curr_g, sid->releasing, trq, CoefficientTy::Sliding) + sid->release_spring_off_clutch - centrifugal_force_off_clutch;
            p_mod = MAX(p_mod, 0);
            p_mod *= 0.8;
            int p_shift = MAX(0, this->p_apply_overlap_begin - centrifugal_force_on_clutch);
            return this->calc_mpc_sol_shift_ps(p_shift, p_mod);
        }
        else {
            int trq = MAX(0, abs_input_trq + this->trq_adder + this->correction_trq - this->loss_torque - trq_req);
            float p_mod = pm->p_clutch_with_coef_signed(sid->curr_g, sid->releasing, trq, CoefficientTy::Sliding) + sid->release_spring_off_clutch - centrifugal_force_off_clutch;
            p_mod *= 0.7;
            int p_shift = MAX(0, this->p_apply_overlap_begin - centrifugal_force_on_clutch);
            return this->calc_mpc_sol_shift_ps(p_shift, p_mod);
        }
    }
    else {
        int trq = MAX(0, abs_input_trq + this->trq_adder + this->correction_trq - loss_torque - overlap_torque);
        int p = pm->p_clutch_with_coef_signed(sid->curr_g, sid->releasing, trq, CoefficientTy::Sliding) + sid->release_spring_off_clutch - centrifugal_force_off_clutch;
        p = MAX(0, p);
        return this->calc_mpc_sol_shift_ps(this->p_apply_clutch, p);
    }

}

uint16_t ReleasingShift::max_p_mod_pressure() {
    if (sid->change == GearChange::_2_1 || sid->change == GearChange::_3_2) {
        int t = (abs_input_trq + 0 + this->correction_trq) - this->loss_torque;
        int trq_val = sd->tcc_trq_multiplier * this->torque_req_val;
        if (t < trq_val) {
            trq_val = 0;
        }
        else {
            trq_val = pm->p_clutch_with_coef(sid->curr_g, sid->releasing, (t - trq_val), CoefficientTy::Release);
        }
        float p = MAX(0, trq_val + sid->release_spring_off_clutch - centrifugal_force_off_clutch);
        p *= 0.8; // field_1f
        int spc = MAX(0, sid->release_spring_on_clutch - this->centrifugal_force_on_clutch);
        return MIN(sid->MOD_MAX, this->calc_mpc_sol_shift_ps(spc, p));
    }
    else {
        float p_spc = pm->p_clutch_with_coef(sid->targ_g, sid->applying, abs_input_trq, CoefficientTy::Release);
        p_spc = MIN(sid->SPC_MAX, MAX(0, p_spc + sid->release_spring_on_clutch - centrifugal_force_on_clutch));
        p_spc *= sid->inf.pressure_multi_spc_int;
        p_spc /= 1000.0;
        float adder = 0;
        if (centrifugal_force_off_clutch < sid->release_spring_off_clutch) {
            adder = (sid->release_spring_off_clutch - centrifugal_force_off_clutch) * (float)sid->inf.pressure_multi_mpc_int;
            adder /= 1000.0;
        }
        float pressure = p_spc + adder + sid->inf.mpc_pressure_spring_reduction;
        return MIN(pressure, sid->MOD_MAX);
    }
}

const uint8_t momentum_factors[8] = { 100, 100, 100, 100, 80, 80, 100, 100 }; // RELEASE_CAL->field20_0x16

uint16_t ReleasingShift::calc_sync_mod_pressure() {
    // Freeing torque factored with momentum
    float raw = MAX(0, abs_input_trq + this->correction_trq + this->trq_adder);
    float freeing = (this->freeing_trq * momentum_factors[sid->inf.map_idx]) / 100.0;

    float tmp = ((pm->release_coefficient() * (float)this->trq_at_apply_clutch) / pm->sliding_coefficient());
    tmp += (this->emergency_trq_val * sd->tcc_trq_multiplier);
    tmp += this->freeing_trq;
    tmp -= freeing;

    tmp = MIN(this->freeing_trq, tmp);
    if (raw < tmp) {
        this->trq_at_release_clutch = 0;
    } else {
        this->trq_at_release_clutch = raw - tmp;
    }
    float p_mod = MAX(0, this->calc_release_clutch_p_signed(this->trq_at_release_clutch, CoefficientTy::Sliding) + sid->release_spring_off_clutch - this->centrifugal_force_off_clutch);

    return this->calc_mpc_sol_shift_ps(this->p_apply_clutch, p_mod);
}

short ReleasingShift::calc_shifting_momentum() {
    short ret = 0;
    float calc = ((pm->release_coefficient() * (float)this->trq_at_apply_clutch) / pm->sliding_coefficient());
    calc += (this->emergency_trq_val * sd->tcc_trq_multiplier);
    calc += this->freeing_trq;
    calc -= (this->freeing_trq * momentum_factors[sid->inf.map_idx]) / 100.0;

    float min = MIN(this->freeing_trq, calc);

    float reduction = this->torque_req_out * sd->tcc_trq_multiplier;

    return MAX(0, (min + this->trq_at_apply_clutch) - reduction);
    return ret;
}

int16_t ReleasingShift::calc_release_clutch_p_signed(int trq, CoefficientTy coef) {
    return pm->p_clutch_with_coef_signed(sid->curr_g, sid->releasing, trq, coef);
}

float ReleasingShift::calculate_freeing_trq_multiplier() {
    float output = 1.0;
    if (!this->upshifting) {
        if (sd->pedal_delta_per_second < 0) {
            output = 1.0;
        } else {
            output = interpolate_float(sd->pedal_delta_per_second, 1.0, 2.5, 20, 300, InterpType::Linear);
        }
        if (manual == sid->profile) {
            output = MIN(2.5, output * 1.25);
        } else if (sid->chars.extra_speed) {
            output = MIN(3.0, output * 1.5);
        }
    }
    if (output < this->freeing_torque_multi) {
        output = this->freeing_torque_multi;
    }
    this->freeing_torque_multi = output;
    return output;
}

uint16_t ReleasingShift::calc_cycles_mod_phase1() {
    uint16_t ret = 0;
    // 2->1 and 3->2 are set to 0 always
    if (sid->change != GearChange::_2_1 && sid->change != GearChange::_3_2) {
        float max_cycles = this->cycles_high_filling + this->cycles_ramp_filling + this->cycles_low_filling;
        float rpm_on_abs = abs(sid->ptr_r_clutch_speeds->on_clutch_speed);
        float calc = (rpm_on_abs * ShiftHelpers::get_shift_intertia(sid->inf.map_idx) / (float)MECH_PTR->turbine_drag[sid->inf.map_idx]);
        if (this->freeing_trq != 0) {
            calc /= this->freeing_trq;
        }
        ret = MAX(0, max_cycles - calc);
        if (sid->chars.extra_speed) {
            ret = (float)ret * interpolate_float(sd->input_rpm, 1.0, 0.5, 1000, 4000, InterpType::Linear);
        }
        if (sd->atf_temp < 30 && ret <= this->cycles_high_filling) {
            ret = this->cycles_high_filling;
        }
    }
    this->fill_1_mpc_cycles = ret;
    return ret;
}

uint16_t ReleasingShift::calc_cycles_mod_phase2() {
    uint16_t ret = 5;
    if (!this->upshifting) {
        if (sid->chars.extra_speed) {
            ret = (float)ret * interpolate_float(sd->input_rpm, 1.0, 0.5, 1000, 4000, InterpType::Linear);
        }
    } else {
        int max = this->cycles_high_filling + this->cycles_ramp_filling;
        ret = MAX(5, max - this->fill_1_mpc_cycles);
    }
    return ret;
}
