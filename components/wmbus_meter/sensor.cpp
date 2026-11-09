#include "sensor.h"

//*****************************************************************************
namespace esphome { namespace wmbus_meter {
//*****************************************************************************

static const char* TAG = "wmbus_meter.sensor";

//*****************************************************************************

void Sensor::handle_update()
{
    // esphome::sensor::Sensor stores value as float only
    auto val = this->parent_->get_numeric_field(this->field_handle);
    if (val.has_value())
    {
        this->publish_state(*val);
    }
    else
    {
        this->publish_state(wmbus::NOT_A_NUMBER);
    }
}

//*****************************************************************************
}}  // namespace esphome { namespace wmbus_meter {
//*****************************************************************************
