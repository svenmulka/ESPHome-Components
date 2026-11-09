#include "text_sensor.h"

//*****************************************************************************
namespace esphome { namespace wmbus_meter { 
//*****************************************************************************

static const char* TAG = "wmbus_meter.text_sensor";

//*****************************************************************************

void TextSensor::handle_update()
{
    auto val = this->parent_->get_string_field(this->field_handle);
    if (val.has_value())
    {
        this->publish_state(*val);
    }
    else
    {
        this->publish_state("");
    }
}

//*****************************************************************************
}}  // namespace esphome { namespace wmbus_meter {
//*****************************************************************************
