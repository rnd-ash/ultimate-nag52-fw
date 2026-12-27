// Profile code

#ifndef PROFILES_H
#define PROFILES_H

#include "canbus/can_defines.h"
#include "common_structs.h"
#include "stored_map.h"
#include <cstdint>

const uint8_t NUM_PROFILES = 6u; // S, C, W, A, M, R
const uint8_t PROFILE_IDX_S = 0u;
const uint8_t PROFILE_IDX_C = 1u;
const uint8_t PROFILE_IDX_W = 2u;
const uint8_t PROFILE_IDX_A = 3u;
const uint8_t PROFILE_IDX_M = 4u;
const uint8_t PROFILE_IDX_R = 5u;

const uint8_t SHIFT_MAP_X_SIZE = 11u;
const uint8_t SHIFT_MAP_Y_SIZE = 4u;
const int16_t shift_table_x_header[SHIFT_MAP_X_SIZE] = {0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100};
const int16_t upshift_y_headers[SHIFT_MAP_Y_SIZE] = {1,2,3,4};
const int16_t downshift_y_headers[SHIFT_MAP_Y_SIZE] = {2,3,4,5};

const int16_t shift_time_table_x_header[6] = {0, 20, 40, 60, 80, 100};

enum class GearboxProfile : uint8_t{
    // Standard (S)
    Standard = 0u,
    // Comfort (C)
    Comfort = 1u,
    // Winter (W)
    Winter = 2u,
    // Agility (A)
    Agility = 3u,
    // Manual (M)
    Manual = 4u,
    // Race (R)
    Race = 5u,
    Individual = 6u,
    // Reserved for 'no profile' (_)
    Underscore = 7u,
    // Failure (F)
    Failure = 8u
};

/**
 * A profile is designed to read the current conditions of the gearbox and request the gearbox to do something
 */
class AbstractProfile {
public:
    static const uint8_t MAX_PROFILES = 4u;

    AbstractProfile(
        bool is_diesel,
        const char* tag_id,
        const char* upshift_map_name_diesel,
        const char* downshift_map_name_diesel,
        const char* upshift_map_name_petrol,
        const char* downshift_map_name_petrol,
        const char* upshift_time_map_name,
        const char* downshift_time_map_name,
        const int16_t* def_upshift_data_diesel,
        const int16_t* def_downshift_data_diesel,
        const int16_t* def_upshift_data_petrol,
        const int16_t* def_downshift_data_petrol,
        const int16_t* def_upshift_time_data,
        const int16_t* def_downshift_time_data
    );
    // static AbstractProfile *profile_from_auto_ty(AutoProfile prof);
    void update(SensorData* sensors);
    virtual GearboxProfile get_profile(void) const = 0;
    virtual GearboxDisplayGear get_display_gear(GearboxGear target, GearboxGear actual, GearboxGear restricted) = 0;
    virtual bool should_upshift(GearboxGear current_gear, SensorData* sensors) = 0;
    virtual bool should_downshift(GearboxGear current_gear, SensorData* sensors) = 0;
    ShiftCharacteristics get_shift_characteristics(GearChange requested, SensorData* sensors);
    virtual bool extra_shift_dynamics(void) {
        return false;
    }


    StoredMap* get_upshift_map(void) {
        return this->upshift_table;
    }
    StoredMap* get_downshift_map(void) {
        return this->downshift_table;
    }
    StoredMap* get_upshift_time_map(void) {
        return this->upshift_time_map;
    }
    StoredMap* get_downshift_time_map(void) {
        return this->downshift_time_map;
    }

    uint16_t get_upshift_time(uint16_t input_rpm, float pedal_percent) {
        uint16_t result = 750u;
        if (nullptr != this->upshift_time_map) {
            result = (uint16_t)(this->upshift_time_map->get_value(pedal_percent, (float)input_rpm));
        }
        return result;
    }

    uint16_t get_downshift_time(uint16_t input_rpm, float pedal_percent) {
        uint16_t result = 750u;
        if (nullptr != this->downshift_time_map) {
            result = (uint16_t)(this->downshift_time_map->get_value(pedal_percent, (float)input_rpm));
        }
        return result;
    }

    virtual GearboxGear get_start_gear(void) const {
        return GearboxGear::First;
    }
    uint8_t get_profile_id(void) { return (uint8_t)get_profile(); }
protected:
    StoredMap* upshift_table = nullptr;
    StoredMap* downshift_table = nullptr;
    StoredMap* upshift_time_map = nullptr;
    StoredMap* downshift_time_map = nullptr;
    uint32_t last_pedal_off_time = 0;
private:
    bool is_diesel;
    const char* tag_id;
};

class AgilityProfile : public AbstractProfile {
public:
    explicit AgilityProfile(bool is_diesel);
    GearboxProfile get_profile(void) const override { return GearboxProfile::Agility; }
    GearboxDisplayGear get_display_gear(GearboxGear target, GearboxGear actual, GearboxGear restricted) override;
    bool should_upshift(GearboxGear current_gear, SensorData* sensors) override;
    bool should_downshift(GearboxGear current_gear, SensorData* sensors) override;
    bool extra_shift_dynamics(void) override {
        return true;
    }
};

class ComfortProfile : public AbstractProfile {
public:
    explicit ComfortProfile(bool is_diesel);
    GearboxProfile get_profile(void) const override { return GearboxProfile::Comfort; }
    GearboxDisplayGear get_display_gear(GearboxGear target, GearboxGear actual, GearboxGear restricted) override;
    bool should_upshift(GearboxGear current_gear, SensorData* sensors) override;
    bool should_downshift(GearboxGear current_gear, SensorData* sensors) override;
    GearboxGear get_start_gear(void) const override {
        return GearboxGear::Second;
    }
};

class WinterProfile : public AbstractProfile {
public:
    explicit WinterProfile(bool is_diesel);
    GearboxProfile get_profile(void) const override { return GearboxProfile::Winter; }
    GearboxDisplayGear get_display_gear(GearboxGear target, GearboxGear actual, GearboxGear restricted) override;
    bool should_upshift(GearboxGear current_gear, SensorData* sensors) override;
    bool should_downshift(GearboxGear current_gear, SensorData* sensors) override;
    GearboxGear get_start_gear(void) const override {
        return GearboxGear::Second;
    }
};

class StandardProfile : public AbstractProfile {
public:
    explicit StandardProfile(bool is_diesel);
    GearboxProfile get_profile(void) const override { return GearboxProfile::Standard; }
    GearboxDisplayGear get_display_gear(GearboxGear target, GearboxGear actual, GearboxGear restricted) override;
    bool should_upshift(GearboxGear current_gear, SensorData* sensors) override;
    bool should_downshift(GearboxGear current_gear, SensorData* sensors) override;
};

class ManualProfile : public AbstractProfile {
public:
    explicit ManualProfile(bool is_diesel);
    GearboxProfile get_profile(void) const override { return GearboxProfile::Manual; }
    GearboxDisplayGear get_display_gear(GearboxGear target, GearboxGear actual, GearboxGear restricted) override;
    bool should_upshift(GearboxGear current_gear, SensorData* sensors) override;
    bool should_downshift(GearboxGear current_gear, SensorData* sensors) override;
};

class RaceProfile : public AbstractProfile {
public:
    explicit RaceProfile(bool is_diesel);
    GearboxProfile get_profile(void) const override { return GearboxProfile::Race; }
    GearboxDisplayGear get_display_gear(GearboxGear target, GearboxGear actual, GearboxGear restricted) override;
    bool should_upshift(GearboxGear current_gear, SensorData* sensors) override;
    bool should_downshift(GearboxGear current_gear, SensorData* sensors) override;
    bool extra_shift_dynamics(void) override {
        return true;
    }
};

extern AgilityProfile* agility;
extern ComfortProfile* comfort;
extern WinterProfile* winter;
extern ManualProfile* manual;
extern StandardProfile* standard;
extern RaceProfile* race;

extern AbstractProfile *profiles[NUM_PROFILES];

namespace Profiles {
    void init_profiles(bool is_diesel);
}

#endif
