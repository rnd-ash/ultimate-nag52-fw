#include "s_algo.h"
#include <egs_calibration/calibration_structs.h>
#include "adaptation/shift_adaptation.h"
#include "common_structs.h"
#include "esp_log_level.h"
#include "nvs/module_settings.h"
#include "shifting_algo/shift_flags.h"
#include "stored_map.h"

void ShiftingAlgorithm::reset_all_subphase_data() {
    this->subphase_mod = 0;
    this->subphase_shift = 0;
    this->timer_mod = 0;
    this->timer_shift = 0;
    this->timer_emergency = -1; // Disable emergency timer unless required
}

ShiftAlgoFeedback ShiftingAlgorithm::get_diag_feedback(uint8_t phase_id) {
    return ShiftAlgoFeedback{
        .active = 1, // True
        .shift_phase = phase_id, // Report the actual algorithm phase
        .subphase_shift = this->subphase_shift,
        .subphase_mod = this->subphase_mod,
        .sync_rpm = this->threshold_rpm,
        .pid_torque = (int16_t)this->correction_trq,
        .adder_torque = (int16_t)this->trq_adder,
        .p_on = (uint16_t)this->p_apply_clutch,
        .p_off = (uint16_t)this->mod_sol_pressure,
        .s_off = (int16_t)this->sid->ptr_r_clutch_speeds->off_clutch_speed,
        .s_on = (int16_t)this->sid->ptr_r_clutch_speeds->on_clutch_speed,
        .s_turbine = (int16_t)this->sd->input_rpm,
        .s_targ = (int16_t)this->target_turbine_speed
    };
}

ShiftingAlgorithm::ShiftingAlgorithm(ShiftInterfaceData* data)  {
    this->sid = data;
}

uint8_t ShiftingAlgorithm::step(
    uint8_t phase_id,
    uint16_t abs_input_torque,
    bool stationary,
    bool is_upshift,
    uint16_t phase_elapsed,
    uint16_t total_elapsed,
    PressureManager* pm,
    SensorData* sd
) {


    this->upshifting = is_upshift;
    // update EGS compatibility vars
    this->phase_id = phase_id;
    // Vars that are updated every cycle
    this->centrifugal_force_on_clutch = pm->calculate_centrifugal_force_for_clutch(sid->applying, sd->input_rpm, abs(sid->ptr_r_clutch_speeds->rear_sun_speed));
    this->centrifugal_force_off_clutch = pm->calculate_centrifugal_force_for_clutch(sid->releasing, sd->input_rpm, abs(sid->ptr_r_clutch_speeds->rear_sun_speed));
    // EGS compatibility vars updated every cycle
    this->abs_input_trq = abs_input_torque;
    // ABS_LOAD is done via Engine torque! - Not input torque. This discounts torque multiplication used
    // in the torque converter. Adaptation will use this as its more stable vs input torque
    this->abs_load_percentage = abs(((int)sd->converted_torque * 100) / sid->max_gb_trq);
    this->input_rpm_trq_adapt_map = (uint16_t)((float)sd->output_rpm * sid->ratio_old_gear); // Input RPM adjusted based on old gear
    this->pm = pm;
    this->sd = sd;

    if (this->first_run) {
        float engine_trq = abs(sd->indicated_torque - sid->tcc->get_measured_stationary_trq());
        float tcc_trq = (sd->tcc_trq_multiplier * (float)sd->pump_torque);
        tcc_trq = (tcc_trq + engine_trq) - sd->pump_torque;
        this->first_order_pump_trq_filter = tcc_trq;

        this->old_engine_rpm = sd->engine_rpm;
        this->old_input_trq = sd->input_torque;
        this->first_run = false;
    }

    if (abs(sd->input_torque - this->old_input_trq) > VEHICLE_CONFIG.engine_drag_torque/20.0) { // 1/2 drag torque
        this->torque_jumped = true;
    }

    // Decrease our timers
    if (this->timer_mod > 0) {
        this->timer_mod -= 1;
    }
    if (this->timer_shift > 0) {
        this->timer_shift -= 1;
    }
    if (this->timer_emergency > 0) {
        this->timer_emergency -= 1;
    }
    this->filling_torque = MAX(abs_input_torque, VEHICLE_CONFIG.engine_drag_torque/10.0);
    // Continuously check shift flags
    ShiftHelpers::calc_shift_flags(this->sid, this->sd, this->phase_id == 0, sid->manual_shift);

    // Sequence the inner shift logic
    uint8_t step_res = this->step_internal(stationary, is_upshift);
    this->adaptation_step();

    // -1 means not in use, 0 means timeout!
    if (this->timer_emergency == 0) {
        // Only if we are continuing the same phase (Stuck)
        // do we override with this
        if (step_res == STEP_RES_CONTINUE) {
            step_res = STEP_RES_NEXT;
        }
    }

    if (STEP_RES_CONTINUE != step_res) {
        // We have switched phases, reset the timers
        this->reset_all_subphase_data();
    }

    // SPC reduction logic (EGS52 0xD490)
    // Reduce MPC based on active shift pressure to avoid pressure flare/spikes during overlap
    if (sid->inf.pressure_multi_spc_int != 0) {
        this->mpc_trq_reducer = (this->shift_sol_pressure * sid->inf.pressure_multi_spc_int) / 1000;
    } else {
        this->mpc_trq_reducer = 0;
    }

    // Update output variables
    sid->ptr_w_pressures->shift_sol_req = this->shift_sol_pressure;
    sid->ptr_w_pressures->mod_sol_req = this->mod_sol_pressure;
    if (phase_id != 0 && phase_id != this->max_shift_stage_id()) {
        sid->ptr_w_pressures->on_clutch = this->p_apply_clutch;
    }
    else {
        sid->ptr_w_pressures->on_clutch = 0;
    }
    this->old_engine_rpm = sd->engine_rpm;
    this->old_input_trq = sd->input_torque;

    return step_res;
}

uint8_t ShiftingAlgorithm::phase_bleed(PressureManager* pm) {
    uint8_t ret = STEP_RES_CONTINUE;
    uint16_t high_fill_p = this->calc_high_filling_p();
    int targ_spc = this->set_p_apply_clutch_with_spring(high_fill_p);
    if (0 == this->subphase_mod) {
        // Initial variables set
        this->subphase_mod += 1;
        // Release downshift only (EGS53)
        if (this->is_release_shift() && !upshifting) {
            this->timer_mod = interpolate_float(sd->atf_temp, 5, 4, 70, 80, InterpType::Linear);
        }
        else if (sid->tcc->get_current_state() == 0) { // Open TCC
            this->timer_mod = 5;
        }
        else {
            this->timer_mod = 4;
        }
        if (sid->chars.extra_speed) {
            this->timer_mod += 1;
        }
        this->p_apply_clutch = sid->SPC_MAX;
        sid->tcc->shift_start(this->upshifting, this->is_release_shift());
    }
    if (1 == this->subphase_mod) {
        // End of phase!
        if (0 == this->timer_mod) {
            // Open the shift circuit
            pm->set_shift_circuit(sid->inf.shift_circuit, true);
            this->reset_for_next_phase();
            ret = STEP_RES_NEXT;
        }
    }
    else {
        // Invalid state!
        ret = STEP_RES_FAILURE;
        goto calc_mod;
    }
    this->p_apply_clutch = linear_ramp_with_timer(this->p_apply_clutch, targ_spc, this->timer_mod);
    this->shift_sol_pressure = this->correct_shift_shift_pressure(p_apply_clutch);

calc_mod:
    if (this->is_release_shift()) {
        if (GearChange::_2_3 == sid->change) {
            targ_spc *= 1.993;
        }
        this->mod_sol_pressure = this->calc_mod_with_filling_trq(targ_spc);
    }
    else {
        uint16_t mod_with_freewheeling = this->calc_mod_with_filling_trq_and_freewheeling(targ_spc);
        // Pass the RAW filling pressure: calc_mod_min_abs_trq adds
        // release_spring_on_clutch itself, and targ_spc already includes it.
        uint16_t uVar3 = this->calc_mod_min_abs_trq(high_fill_p);
        this->mod_sol_pressure = MAX(mod_with_freewheeling, uVar3);
    }
    return ret;
}

uint8_t ShiftingAlgorithm::phase_maxp(SensorData* sd) {
    uint8_t ret = STEP_RES_CONTINUE;
    uint16_t targ_mpc = this->max_p_mod_pressure();
    if (0 == this->subphase_shift) {
        this->timer_emergency = -1; // Disable emergency timer for this and end phase
        // Var set
        this->timer_shift = 5; // 100ms for ramp
        this->timer_mod = 5 + interpolate_float(sd->atf_temp, 40, 5, 0, 40, InterpType::Linear);
        this->subphase_shift += 1;
    }
    else if (1 == this->subphase_shift) {
        this->p_apply_clutch = linear_ramp_with_timer(this->p_apply_clutch, sid->SPC_MAX, this->timer_shift);
        if (this->timer_mod == 0) {
            ret = STEP_RES_NEXT;
            // End of max pressure (Shut of shift valve)
            pm->set_shift_circuit(sid->inf.shift_circuit, false);
            sid->tcc->shift_end();
        }
    }
    this->shift_sol_pressure = this->correct_shift_shift_pressure(this->p_apply_clutch);
    this->mod_sol_pressure = linear_ramp_with_timer(this->mod_sol_pressure, targ_mpc, this->timer_mod);
    return ret;
}

uint8_t ShiftingAlgorithm::phase_end_ctrl() {
    uint8_t ret = STEP_RES_CONTINUE;
    // TODO
    if (0 == this->subphase_shift) {
        this->timer_shift = interpolate_float(sd->atf_temp, 75, 5, -20, 30, InterpType::Linear);
        this->subphase_shift += 1;
    }
    this->p_apply_clutch = sid->SPC_MAX;
    this->shift_sol_pressure = this->correct_shift_shift_pressure(this->p_apply_clutch);
    this->mod_sol_pressure = this->max_p_mod_pressure();
    if (this->timer_shift == 0) {
        ret = STEP_RES_END_SHIFT;
    }
    return ret;
}

uint16_t ShiftingAlgorithm::calc_max_trq_on_clutch(uint16_t pressure, CoefficientTy coef) {
    uint16_t ret = 0;
    short p_corrected = pressure + this->centrifugal_force_on_clutch - sid->release_spring_on_clutch;
    if (p_corrected > 0) {
        ret = pm->calc_max_torque_for_clutch(sid->targ_g, sid->applying, p_corrected, coef);
    }
    return ret;
}

uint16_t ShiftingAlgorithm::calc_mod_with_filling_trq_and_freewheeling(int p_shift) {
    int p = pm->p_clutch_with_coef(sid->curr_g, sid->releasing, this->filling_torque, CoefficientTy::Release) + sid->release_spring_off_clutch;
    p = MAX(0, p - this->centrifugal_force_off_clutch);
    p *= sid->inf.centrifugal_factor_off_clutch_int;
    p /= 100;
    return this->calc_mpc_sol_shift_ps(p_shift, p);
}

uint16_t ShiftingAlgorithm::calc_mod_with_filling_trq(int p_shift) {
    uint16_t p = pm->p_clutch_with_coef(sid->curr_g, sid->releasing, this->filling_torque, CoefficientTy::Release) + sid->release_spring_off_clutch;
    if (p > this->centrifugal_force_off_clutch) {
        p -= this->centrifugal_force_off_clutch;
    }
    else {
        p = 0;
    }
    return this->calc_mpc_sol_shift_ps(p_shift, p);
}

uint16_t ShiftingAlgorithm::calc_mpc_sol_shift_ps(int p_shift, int p_mod) {
    int p = ((int)p_shift * (int)HYDR_PTR->overlap_circuit_factor_spc[sid->inf.map_idx]) / 1000;
    p += (((int)p_mod * (int)HYDR_PTR->overlap_circuit_factor_mpc[sid->inf.map_idx]) / 1000);
    p += (int)HYDR_PTR->overlap_circuit_spring_pressure[sid->inf.map_idx];
    return MIN(MAX(0, p), sid->MOD_MAX);
}

uint16_t ShiftingAlgorithm::calc_mod_min_abs_trq(int p_shift) {
    int p_shift_abs = pm->p_clutch_with_coef(sid->targ_g, sid->applying, this->abs_input_trq, CoefficientTy::Sliding) + sid->release_spring_on_clutch;
    p_shift_abs = MAX(0, p_shift_abs - this->centrifugal_force_on_clutch);

    if (this->centrifugal_force_on_clutch < p_shift + sid->release_spring_on_clutch) {
        p_shift = p_shift + sid->release_spring_on_clutch - centrifugal_force_on_clutch;
    }
    p_shift = MIN(MAX(p_shift_abs, p_shift), sid->SPC_MAX);

    int p_mod = 0;
    if (this->centrifugal_force_off_clutch < sid->release_spring_off_clutch) {
        p_mod = (sid->release_spring_off_clutch - this->centrifugal_force_off_clutch) * sid->inf.centrifugal_factor_off_clutch_int;
        p_mod /= 100;
    }
    return this->calc_mpc_sol_shift_ps(p_shift, p_mod);
}

void ShiftingAlgorithm::reset_for_next_phase() {
    this->subphase_mod = 0;
    this->subphase_shift = 0;
}

uint16_t ShiftingAlgorithm::set_p_apply_clutch_with_spring(int p) {
    short res = MAX(0, p + sid->release_spring_on_clutch - this->centrifugal_force_on_clutch);
    return MIN(res, sid->SPC_MAX);
}

uint16_t ShiftingAlgorithm::calc_low_filling_p() {
    uint16_t ret = 0;
    if (this->is_release_shift() && (GearChange::_3_2 == sid->change || GearChange::_2_1 == sid->change)) {
        ret = 0;
    }
    else {
        ret = sid->prefill_info.low_fill_pressure_on_clutch;
        if (this->upshifting && !this->is_release_shift() && sid->chars.extra_speed) {
            // Crossover upshift - Add pressure based on torque and RPM
            int rpm_adder = interpolate_float(sd->engine_rpm, 0, 100, 1200, 6000, InterpType::Linear);
            int torque_adder = interpolate_float(sd->input_torque,  0, 100, VEHICLE_CONFIG.engine_drag_torque/5.0, VEHICLE_CONFIG.engine_drag_torque, InterpType::Linear);
            ret += rpm_adder + torque_adder;
        }
        if ((sid->shift_flags & SHIFT_FLAG_COAST_54_43) != 0) {
            if (sid->targ_g == GearboxGear::Third) {
                // 4-3
                ret = MAX(0, ret - 250);
            } else {
                // 5-4
                ret = MAX(0, ret - 200);
            }
        }
        if (this->is_release_shift() && this->upshifting) {
            // Relax coasting upshifts
            ret = MAX(0, ret - 200);
        }
    }
    return ret;
}

uint16_t ShiftingAlgorithm::calc_high_filling_p() {
    uint16_t ret = 0;
    // Release downshift and 2-1/3-2
    if (this->is_release_shift() && (GearChange::_3_2 == sid->change || GearChange::_2_1 == sid->change)) {
        ret = 0;
    }
    else {
        uint16_t adder_1 = 0;
        if (sd->atf_temp < -10) {
            // Very cold filling
            adder_1 = 500;
        }
        ret = sid->prefill_info.fill_pressure_on_clutch + adder_1;
        if ((sid->shift_flags & SHIFT_FLAG_COAST_54_43) != 0 && sid->targ_g == GearboxGear::Third && sd->atf_temp >= 70) {
            ret = 800;
        }

        ret = MIN(sid->SPC_MAX, ret);
    }
    return ret;
}

uint8_t ShiftingAlgorithm::adapt_p_map_idx() {
    uint8_t cell_id = 0;
    if (sid->change == GearChange::_1_2 || sid->change == GearChange::_2_1) {
        // Adapting result from 1-2
        cell_id = 0;
    } else if (sid->change == GearChange::_2_3 || sid->change == GearChange::_3_2) {
        // Adapting result from 2-3
        cell_id = 1;
    } else if (sid->change == GearChange::_3_4) {
        // Adapting result from 3-4
        cell_id = 2;
    } else if (sid->change == GearChange::_4_5 || sid->change == GearChange::_5_4) {
        // Adapting result from 4-5
        cell_id = 3;
    } else if (sid->change == GearChange::_4_3) {
        // Adapting result from 3-4
        cell_id = 6;
    }
    return cell_id;
}

uint16_t ShiftingAlgorithm::correct_shift_shift_pressure(int16_t pressure) {
    // TODO - Move max_p to global constant so it can be referred in other functions
    uint16_t max_p = pm->get_max_shift_pressure(sid->inf.map_idx);
    // Corrections (See below at adapting system for more details why we transform the map idx)

    if (sid->adaptation_mgr) {
        pressure += sid->adaptation_mgr->get_adapt_spc_offset(this->adapt_p_map_idx());
    }

    if (pressure <= 0) {
        pressure = 0;
    } else if (pressure >= max_p) {
        pressure = max_p;
    }
    // P*1000 as shift_spc_gain is *1000
    return (uint16_t)(((pressure * 1000) / HYDR_PTR->shift_spc_gain[sid->inf.map_idx]) + HYDR_PTR->shift_reg_spring_pressure);
}


short ShiftingAlgorithm::calc_correction_trq(ShiftStyle style, short momentum) {
    short inertia = ShiftHelpers::get_shift_intertia(sid->inf.map_idx);
    if (this->upshifting) {
        this->target_turbine_speed -= ((momentum * 20) / inertia);
        this->target_turbine_speed = MAX(0, this->target_turbine_speed);
    }
    else {
        this->target_turbine_speed += ((momentum * 20) / inertia);
    }
    short p = 0;
    short i = 0;
    short d = 0;
    //short t = 0;
    switch (style) {
    case ShiftStyle::Crossover_Up:
        p = CRS_CURRENT_SETTINGS.pid_p_val_upshift;
        i = CRS_CURRENT_SETTINGS.pid_i_val_upshift;
        d = CRS_CURRENT_SETTINGS.pid_d_val_upshift;
        break;
    case ShiftStyle::Crossover_Dn:
        p = CRS_CURRENT_SETTINGS.pid_p_val_downshift;
        i = CRS_CURRENT_SETTINGS.pid_i_val_downshift;
        d = CRS_CURRENT_SETTINGS.pid_d_val_downshift;
        break;
    case ShiftStyle::Release_Up:
        p = REL_CURRENT_SETTINGS.pid_p_val_upshift;
        i = REL_CURRENT_SETTINGS.pid_i_val_upshift;
        d = 0;
        break;
    case ShiftStyle::Release_Dn:
        p = REL_CURRENT_SETTINGS.pid_p_val_downshift;
        i = REL_CURRENT_SETTINGS.pid_i_val_downshift;
        d = 0;
        break;
    }

    if (ShiftStyle::Crossover_Up == style) {
        if (sid->ptr_r_clutch_speeds->off_clutch_speed < CRS_CURRENT_SETTINGS.clutch_stationary_rpm && sid->change == GearChange::_1_2 && sd->atf_temp > 20) {
            i = 0;
            d = 0;
        }
    }

    int16_t error = ((int16_t)sd->input_rpm - this->target_turbine_speed);

    int32_t p_v = (p * error) / 1000;
    momentum_pid[1] += error;
    momentum_pid[1] = MAX(INT16_MIN, MIN(INT16_MAX, momentum_pid[1]));

    // TODO - EGS has no anti-windup logic for its PID algorithm
    int32_t i_v = (i * momentum_pid[1]) / 1000;
    this->pid_err_i = i_v;
    int32_t d_v = (d * (error - momentum_pid[0])) / 1000;
    momentum_pid[0] = error;

    int32_t ret = MAX(INT16_MIN, MIN(INT16_MAX, p_v + i_v + d_v));
    // Correction torque calculations

    if (!n3_moving && sid->n3_rpm != 0) {
        n3_moving = true;
    }

    if (n3_moving) {
        if (this->is_release_shift()) {
            this->pid_count += 1;
            int div = MAX(this->pid_count, 20);
            int adder = (inertia*error) / (div*20);
            this->trq_adapt_rpm += adder;
            // Check if min torque is reached
            if ((((int)abs_input_trq + this->trq_adder) - this->freeing_trq) - this->loss_torque < this->release_minimum_mod_reduction_trq) {
                trq_adapt_below_min_trq |= true;
            }

        } else {
            int last_filling_p = this->p_apply_overlap_begin - this->centrifugal_force_on_clutch;
            if (this->p_apply_clutch <= last_filling_p) {
                // Pressure fell below filling pressure, problem is with filling pressure!
                trq_adapt_below_min_trq |= true;
            }

            if (this->p_apply_clutch < sid->SPC_MAX && pid_count < 40) {
                this->pid_count += 1;
                int div = MAX(this->pid_count, 20);
                int adder = (inertia*error) / (div*20);
                this->trq_adapt_rpm += adder;
            }
        }
    }
    return (short)ret;
}

void ShiftingAlgorithm::adaptation_step() {
    // Fill timer adaptation (Rest is handled by Crossover algorithm)
    if (0 == this->fill_time_adaptation_stage) {
        if (Clutch::K1 == sid->applying) {
            this->do_fill_time_adaptation = ADP_CURRENT_SETTINGS.prefill_adapt_k1;
        } else if (Clutch::K2 == sid->applying) {
            this->do_fill_time_adaptation = ADP_CURRENT_SETTINGS.prefill_adapt_k2;
        } else if (Clutch::K3 == sid->applying) {
            this->do_fill_time_adaptation = ADP_CURRENT_SETTINGS.prefill_adapt_k3;
        } else if (Clutch::B1 == sid->applying) {
            this->do_fill_time_adaptation = ADP_CURRENT_SETTINGS.prefill_adapt_b1;
        } else if (Clutch::B2 == sid->applying) {
            this->do_fill_time_adaptation = ADP_CURRENT_SETTINGS.prefill_adapt_b2;
        } else {
            this->do_fill_time_adaptation = false;
        }

        if (sid->manual_shift && !ADP_CURRENT_SETTINGS.adaptation_when_manual_shifting) {
            this->do_fill_time_adaptation = false;
        }
        if (sid->chars.extra_speed) {
            this->do_fill_time_adaptation = false;
        }

        if (sd->atf_temp > ADP_CURRENT_SETTINGS.max_atf_temp || sd->atf_temp < ADP_CURRENT_SETTINGS.min_atf_temp) {
            this->do_fill_time_adaptation = false;
        }

        this->fill_time_adaptation_stage += 1;
    } else if (this->do_fill_time_adaptation) {
        if (this->torque_jumped) {
            this->do_fill_time_adaptation = false;
        }
    }

    // Fill pressure adaptation (Done for all algorithms)

    //float engine_trq = abs(sd->indicated_torque - sid->tcc->get_measured_stationary_trq());
    float tcc_trq = (sd->tcc_trq_multiplier * (float)sd->pump_torque) * 100;
    //tcc_trq = (tcc_trq + engine_trq) - sd->pump_torque;
    //int tcc_trq_mul = tcc_trq * 100;

    if ((sid->shift_flags & SHIFT_FLAG_COAST_54_43) != 0) {
        this->first_order_pump_trq_filter = first_order_filter(2, tcc_trq, this->first_order_pump_trq_filter*100);
    } else {
        this->first_order_pump_trq_filter = first_order_filter(8, tcc_trq, this->first_order_pump_trq_filter*100);
    }
    this->first_order_pump_trq_filter /= 100.0;
    // Stages
    if (0 == fill_pressure_adaptation_stage) {
        // Init (Same base conditions)
        // Normal EGS just adapts for 1-2, 2-3, and 4-3. It uses the 2-3 adapt result for corrections
        // of 2-3, 3-2, 4-5, 5-4. Since flaring is such an issue on 722.6 lets see how adapting
        // upshifts separately affects things (4-3 is still adapted separately due to its special
        // behaviour)
        // This way we have the following corrections for the shift circuits (Overlap circuits)
        //
        // 1-2 -> 1-2 and 2-1
        // 2-3 -> 2-3 and 3-2
        // 3-4 -> 3-4
        // 4-5 -> 4-5 and 5-4
        // 4-3 -> 4-3
        uint8_t allowed_crossover_shifts[8] = {1,1,1,1,0,0,1,0};
        this->do_fill_pressure_adaptation = this->do_fill_time_adaptation;
        if (this->is_release_shift() || allowed_crossover_shifts[sid->inf.map_idx] == 0) {
            this->do_fill_pressure_adaptation = false;
        }
        this->fill_pressure_adaptation_stage = 1;
    } else if (1 == fill_pressure_adaptation_stage && this->do_fill_pressure_adaptation) {
        // Waiting for clutch release
        if (sid->ptr_r_clutch_speeds->off_clutch_speed > 100) {
            fill_pressure_adaptation_stage = 2;
            this->timer_p_adapt = 1; // Stabilization first (1 cycle)
            this->adapting_p_adapt_trq = 0;
            this->p_adapting_turbine_spd_start = sd->input_rpm;
        }
    } else if (2 == fill_pressure_adaptation_stage && this->do_fill_pressure_adaptation) {
       this->timer_p_adapt -= 1;
       if (this->timer_p_adapt == 0) {
         this->fill_pressure_adaptation_stage = 3;
       }
    } else if (3 == fill_pressure_adaptation_stage && this->do_fill_pressure_adaptation) {
        // Analysis running (Monitoring realtime torque capability of the clutch vs pressure capability)
        if (sid->ptr_r_clutch_speeds->off_clutch_speed <= CRS_CURRENT_SETTINGS.clutch_stationary_rpm) {
            fill_pressure_adaptation_stage = 1; // Clutch jumped back, reset to waiting
        } else if (this->timer_p_adapt == 0xFF) {
            // Time expired. Cancel adaptation
            ESP_LOGW("ADAPT", "Pressure adapt cancelled. Timer expired");
            this->do_fill_pressure_adaptation = false;
        } else {
            if (this->phase_id > 3 || sid->ptr_r_clutch_speeds->on_clutch_speed <= CRS_CURRENT_SETTINGS.clutch_stationary_rpm) {
                // On clutch is applied or we moved to boost pressure phase in crossover shift.
                // (Jump to analysis)
                fill_pressure_adaptation_stage = 4;
            } else {
                // Add up turbine torque (AVG calculated later)
                this->timer_p_adapt += 1;
                int theoretical_p = MAX(0, this->p_apply_clutch + this->centrifugal_force_on_clutch - sid->release_spring_on_clutch);
                int theoretical_t = pm->calc_max_torque_for_clutch(sid->targ_g, sid->applying, theoretical_p, CoefficientTy::Sliding);
                this->adapting_p_adapt_trq += (theoretical_t - this->first_order_pump_trq_filter);
                this->p_adapting_turbine_spd_end = sd->input_rpm;
            }
        }
    } else if (4 == fill_pressure_adaptation_stage) {
        if (this->timer_p_adapt > 1 && this->p_adapting_turbine_spd_start != 0 && this->p_adapting_turbine_spd_end != 0) {
            int avg_trq = this->adapting_p_adapt_trq / this->timer_p_adapt; // AVG Trq/20ms cycle
            int d_inertia = ((MECH_PTR->intertia_torque[sid->inf.map_idx]) * (this->p_adapting_turbine_spd_start - this->p_adapting_turbine_spd_end)) / (this->timer_p_adapt*20);
            int correction_p = 0;
            if (this->upshifting) {
                correction_p = pm->p_clutch_with_coef_signed(sid->targ_g, sid->applying, avg_trq - d_inertia, CoefficientTy::Sliding);
            } else {
                correction_p = pm->p_clutch_with_coef_signed(sid->targ_g, sid->applying, avg_trq + d_inertia, CoefficientTy::Sliding);
            }
            correction_p = MAX(-200, MIN(correction_p, 60));
            if (0 != correction_p) {
                if (sid->adaptation_mgr) {
                    int old_v = sid->adaptation_mgr->get_adapt_spc_offset(this->adapt_p_map_idx());

                    float scalar = interpolate_float(this->timer_p_adapt, 0.1, 0.5, 5, 20, InterpType::Linear);
                    int new_v = (int)((float)old_v + (float)correction_p * scalar);
                    int lim = (2000*sid->inf.pressure_multi_spc_int)/1000;
                    if (new_v > lim) {
                        ESP_LOGW("P_ADAPT", "Pressure adaptation hit upper limit. Adjust your filling map manually");
                        new_v = lim;
                    } else if (new_v < -lim) {
                        ESP_LOGW("P_ADAPT", "Pressure adaptation hit lower limit. Adjust your filling map manually");
                        new_v = -lim;
                    }
                    ESP_LOGI("ADAPT", "P_ADAPT end. Res: %d mBar (Timer = %d, Torque required = %d Nm, Theoretically required %d Nm)", correction_p, this->timer_p_adapt, avg_trq, d_inertia);
                    sid->adaptation_mgr->offset_spc_pressure(this->adapt_p_map_idx(), new_v-old_v);
                }
                fill_pressure_adaptation_stage = 5;
            } else {
                ESP_LOGI("ADAPT", "Pressure adapt ended - No change needed");
                fill_pressure_adaptation_stage = 5;
            }
        } else {
            fill_pressure_adaptation_stage = 5;
        }
    }
    if (this->do_fill_pressure_adaptation) {
        if (abs_input_trq > this->adapting_trq_limit && this->phase_id < 3) {
            this->do_fill_pressure_adaptation = false;
            ESP_LOGI("ADAPT", "Pressure adapt cancelled (Engine torque too high) %d > %d", abs_input_trq, this->adapting_trq_limit);
        }
        // Check the TCC
        bool tcc_slip_ok =
          (upshifting && sd->engine_rpm > sd->input_rpm + 10) ||
           (!upshifting && sd->engine_rpm < sd->input_rpm - 10);
        if(
            !tcc_slip_ok && this->fill_pressure_adaptation_stage > 1 && this->fill_pressure_adaptation_stage < 4
        ) {
            ESP_LOGI("ADAPT", "Pressure adapt cancelled (TCC not open)");
            this->do_fill_pressure_adaptation = false;
        }
        if (sd->engine_rpm > ADP_CURRENT_SETTINGS.max_input_rpm) {
            ESP_LOGI("ADAPT", "Pressure adapt cancelled (Engine RPM too high)");
            this->do_fill_pressure_adaptation = false;
        }
        if (this->torque_jumped) {
            this->do_fill_pressure_adaptation = false;
        }
        if (!this->upshifting && !this->is_release_shift() && sd->pedal_pos > 15) {
            // Coast 4-3 adapt, cancel if pedal is pressed
            this->do_fill_pressure_adaptation = false;
        }

        if (!this->do_fill_pressure_adaptation) {
            this->fill_pressure_adaptation_stage = 4; // Jump to analysis if cancelled early
        }
    }
    if (this->fill_pressure_adaptation_stage >= 1) {
      sid->tcc->set_shift_prefill_adapting(this->do_fill_pressure_adaptation);
    }

    if (0 == this->torque_adaptation_stage) {
        if (GearChange::_1_2 == sid->change) {
            this->do_torque_adaptation = ADP_CURRENT_SETTINGS.adapt_trq_1_2;
        } else if (GearChange::_2_3 == sid->change) {
            this->do_torque_adaptation = ADP_CURRENT_SETTINGS.adapt_trq_2_3;
        } else if (GearChange::_3_4 == sid->change) {
            this->do_torque_adaptation = ADP_CURRENT_SETTINGS.adapt_trq_3_4;
        } else if (GearChange::_4_5 == sid->change) {
            this->do_torque_adaptation = ADP_CURRENT_SETTINGS.adapt_trq_4_5;
        } else if (GearChange::_2_1 == sid->change) {
            this->do_torque_adaptation = ADP_CURRENT_SETTINGS.adapt_trq_2_1;
        } else if (GearChange::_3_2 == sid->change) {
            this->do_torque_adaptation = ADP_CURRENT_SETTINGS.adapt_trq_3_2;
        } else if (GearChange::_4_3 == sid->change) {
            this->do_torque_adaptation = ADP_CURRENT_SETTINGS.adapt_trq_4_3;
        } else if (GearChange::_5_4 == sid->change) {
            this->do_torque_adaptation = ADP_CURRENT_SETTINGS.adapt_trq_5_4;
        } else {
            this->do_torque_adaptation = false;
        }

        if (sd->atf_temp > ADP_CURRENT_SETTINGS.max_atf_temp || sd->atf_temp < ADP_CURRENT_SETTINGS.min_atf_temp) {
            this->do_torque_adaptation = false;
        }

        this->torque_adaptation_stage += 1;
        if (sid->chars.extra_speed) {
            this->do_fill_pressure_adaptation = false;
            this->do_fill_time_adaptation = false;
            this->do_torque_adaptation = false;
        }

        ESP_LOGI("ADAPT", "Start adaptation flags: %d %d %d", do_fill_time_adaptation, do_fill_pressure_adaptation, do_torque_adaptation);
    }
    if (this->do_torque_adaptation) {
        // Cancel checks
        if (sd->input_rpm < 900) {
            this->do_torque_adaptation = false;
        }
        if ((sid->shift_flags & SHIFT_FLAG_COAST_54_43) != 0 || (sid->shift_flags & SHIFT_FLAG_COAST_32_21) != 0 ) {
            ESP_LOGW("TRQ_ADAPT","Torque adaptation cancelled (Coasting)");
            this->do_torque_adaptation = false;
        }
        // Dynamics check
        if (
            this->phase_id != 0 && // Not init phase
                ((this->is_release_shift() && this->phase_id < 3) ||
            (!this->is_release_shift() && this->phase_id < 4))
        ) {
            int pps = abs(sd->pedal_delta_per_second);
            if (pps > 100) {
                ESP_LOGW("TRQ_ADAPT","Torque adaptation cancelled due to pedal movement");
                this->do_torque_adaptation = false;
            }
        }
    }
}

void ShiftingAlgorithm::mark_end_torque_adapt() {
    // Called at end of algo
    if (this->do_torque_adaptation) {
        if (this->pid_count > 0) {
            float rpm_step = (float)this->trq_adapt_rpm * 0.9 / (float)(this->pid_count);
            int corr = 0;
            // Set torque based on algo used
            if ((is_release_shift() && this->upshifting) || (!is_release_shift() && !this->upshifting)) {
                // Coasting shifts
                corr = ((this->loss_torque * 0.35) + rpm_step) - ((float)this->pid_err_i * 0.2);
            } else {
                // Power shifts
                corr = (rpm_step - (this->loss_torque * 0.35)) + ((float)this->pid_err_i * 0.2);
            }
            if (nullptr != sid->adaptation_mgr) {
                StoredMap* map = nullptr;
                if (is_release_shift()) {
                    if (this->upshifting) {
                        map = sid->adaptation_mgr->get_pushing_torque_map(sid->inf.map_idx);
                    } else {
                        map = sid->adaptation_mgr->get_pulling_torque_map(sid->inf.map_idx);
                    }
                } else {
                    if (this->upshifting) {
                        map = sid->adaptation_mgr->get_pulling_torque_map(sid->inf.map_idx);
                    } else {
                        map = sid->adaptation_mgr->get_pushing_torque_map(sid->inf.map_idx);
                    }
                }
                if (this->trq_adapt_below_min_trq) {
                    corr = 0;
                }
                int old = map->get_value(this->input_rpm_trq_adapt_map, this->trq_adapt_engine_load_percent);
                corr += old;
                if (corr > 200 || corr < -200) {
                    ESP_LOGW("TRQ_ADAPT", "Torque limit hit %d Nm, clamping", corr);
                    corr = MIN(200, MAX(-200, corr));
                } else {
                    ESP_LOGI("TRQ_ADAPT", "%d Nm - %d RPM - %d load", (int)corr, this->input_rpm_trq_adapt_map, this->trq_adapt_engine_load_percent);
                }
                map->add_value(corr, this->input_rpm_trq_adapt_map, this->trq_adapt_engine_load_percent, 10.0);
                if (!is_release_shift() && upshifting) {
                    // Faster adaptation (Exp.)
                    for (int i = 0; i < 4; i++) {
                        int rpm = TRQ_ADAPT_X[i];
                        int old_value =  map->get_value(rpm, this->trq_adapt_engine_load_percent);
                        // EG: Looking at 1000RPM cell value, but the shift happened at 1500RPM
                        // Lower RPM should be a lower value theoretically
                        if (this->input_rpm_trq_adapt_map > rpm) {
                            old_value = MIN(old_value, corr);
                        } else {
                            old_value = MAX(old_value, corr);
                        }
                        map->add_value(old_value, rpm, this->trq_adapt_engine_load_percent, 10.0);
                    }
                    for (int i = 0; i < 5; i++) {
                        int trq = TRQ_ADAPT_Y_PULL[i];
                        int old_value =  map->get_value(this->input_rpm_trq_adapt_map, trq);
                        // EG: Looking at 10% load cell value, but the shift happened at 15% load
                        // Lower load should be a lower value theoretically
                        if (this->trq_adapt_engine_load_percent > trq) {
                            old_value = MIN(old_value, corr);
                        } else {
                            old_value = MAX(old_value, corr);
                        }
                        map->add_value(old_value, this->input_rpm_trq_adapt_map, trq, 10.0);
                    }
                }
            }
        } else {
            ESP_LOGI("TRQ_ADAPT", "Too few PID runs to get a result (%d)", this->pid_count);
        }
        this->do_torque_adaptation = false;
    }
}
