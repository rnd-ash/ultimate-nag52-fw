#ifndef SHIFTER_EWM_H
#define SHIFTER_EWM_H

#include "canbus/can_defines.h"
#include "shifter.h"
#include "esp_err.h"
#include "../nvs/module_settings.h"
#include "programselector/programselector.hpp"
#include "../../egs52_ecus/src/EWM.h"
#include <cstdint>

class ShifterEwm : public Shifter
{
public:
	ShifterEwm(const ETS_MODULE_SETTINGS* shifter_settings);
	ShifterPosition get_shifter_position(void) override;
	ShifterPosition diag_get_shifter_position(void) override;
	PaddlePosition get_tiptronic_position(void) override;
	AbstractProfile* get_profile(void) override;
	void set_program_button_pressed(const bool is_pressed, const ProfileSwitchPos pos);
	DiagProfileInputState diag_get_profile_input(void) override;
	ShifterStyle get_shifter_type(void) override;
	void update(void) override;
	void set_manual_prof_active(bool manual) override;
private:
	const uint32_t expire_time_ms = 250u;
	bool state = false;
	bool esp_toggle = false;
	bool manual_prog = false;
	ProgramSelector* programselector;
	uint8_t range_restriction = 0;
	bool tiptronic_input = false;
	uint32_t tiptronic_input_ts = 0;
	bool tiptronic_down = false;
	

	ShifterPosition tx_pos = ShifterPosition::SignalNotAvailable;
	PaddlePosition tx_tiptronic = PaddlePosition::None;

};

#endif // SHIFTER_EWM_H
