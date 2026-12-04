#include "shifter_ewm.h"
#include "canbus/can_defines.h"
#include "canbus/can_hal.h"
#include "clock.h"
#include "programselector/programselectorbuttonewm.h"
#include "programselector/programselectorswitchewm.h"
#include "programselector/programselectorSLR.h"
#include "shifter/shifter.h"

ShifterEwm::ShifterEwm(const ETS_MODULE_SETTINGS *shifter_settings)
{
	if (((uint8_t)ShifterStyle::SLR) != VEHICLE_CONFIG.shifter_style)
	{
		switch (shifter_settings->ewm_selector_type)
		{
		case EwmSelectorType::Switch:
			programselector = new ProgramSelectorSwitchEWM();
			break;
		case EwmSelectorType::Button:
			programselector = new ProgramSelectorButtonEwm();
			break;
		default:
			programselector = nullptr;
			break;
		}
	}
	else
	{
		programselector = new ProgramSelectorSLR(pcb_gpio_matrix);
	}
}

DiagProfileInputState ShifterEwm::diag_get_profile_input(void) {
	// None rather than SNV (SNV means valid configuration, but no communication)
	// None implied not configured / no program selector
	DiagProfileInputState ret = DiagProfileInputState::None;
	if (nullptr != this->programselector) {
		ret = this->programselector->get_input_raw();
	}
	return ret;
}

ShifterPosition ShifterEwm::diag_get_shifter_position(void)
{
  return egs_can_hal->internal_can_shifter_get_shifter_position(500);
}

ShifterPosition ShifterEwm::get_shifter_position(void)
{
  return this->tx_pos;
}

AbstractProfile *ShifterEwm::get_profile(void)
{
	AbstractProfile *result = nullptr;
	if (nullptr != programselector)
	{
		result = programselector->get_profile();
	} else {
		// null selector can be if the selector has no profile button (Jeep/Sprinter)
		result = profiles[VEHICLE_CONFIG.default_profile];
	}
	return result;
}

void ShifterEwm::set_program_button_pressed(const bool is_pressed, const ProfileSwitchPos pos)
{
	if (nullptr != programselector)
	{
		switch (programselector->get_type()) {
			case ProgramSelectorType::EWMButton:
				(reinterpret_cast<ProgramSelectorButtonEwm *>(programselector))->set_button_pressed(is_pressed);
				break;
			case ProgramSelectorType::EWMSwitch:
				(reinterpret_cast<ProgramSelectorSwitchEWM *>(programselector))->set_profile_switch_pos(pos);
				break;
			default:
				break;
		}
	}
}

ShifterStyle ShifterEwm::get_shifter_type() {
	return ShifterStyle::EWM;
}

void ShifterEwm::set_manual_prof_active(bool manual) {
  this->manual_prog = manual;
}

void ShifterEwm::update(void)
{
  if (nullptr != egs_can_hal) {
		this->tx_pos = egs_can_hal->internal_can_shifter_get_shifter_position(expire_time_ms);
		set_program_button_pressed(egs_can_hal->get_profile_btn_press(expire_time_ms), egs_can_hal->get_profile_switch_pos(expire_time_ms));
	}

  if (this->tx_pos == ShifterPosition::PLUS) {
    this->tx_tiptronic = PaddlePosition::Plus;
    this->tx_pos = ShifterPosition::D;
  } else if (this->tx_pos == ShifterPosition::MINUS) {
    this->tx_tiptronic = PaddlePosition::Minus;
    this->tx_pos = ShifterPosition::D;
  } else {
    this->tx_tiptronic = PaddlePosition::None;
  }
}

PaddlePosition ShifterEwm::get_tiptronic_position(void) {
  return this->tx_tiptronic;
}
