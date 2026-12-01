#include "base_sensor.h"
#include "esphome/core/log.h"

//*****************************************************************************
namespace esphome { namespace wmbus_meter {
//*****************************************************************************

static const char* TAG = "wmbus_meter.base_sensor";

//*****************************************************************************

void BaseSensor::set_field_name(std::string field_name)
{
    this->field_name = std::move(field_name);
    register_field();
}

//*****************************************************************************

void BaseSensor::set_parent(Meter* parent)
{
    Parented::set_parent(parent);
    this->register_field();

    this->parent_->on_telegram([this](wmbus::TelegramInfo* info)
    {
        this->register_field();
        this->handle_update();
    });
}

//*****************************************************************************

void BaseSensor::register_field()
{
    if (this->parent_ == nullptr)
        return;
    if (this->field_name.empty())
        return;
    if (this->field_handle.valid())
        return;

    this->field_handle = this->parent_->register_field(this->field_name);
}

//*****************************************************************************

void BaseSensor::dump_config()
{
    ESP_LOGCONFIG(TAG, "wM-Bus Sensor:");
    ESP_LOGCONFIG(TAG, "  Field: %s", this->field_name.c_str());
    ESP_LOGCONFIG(TAG, "  Parent meter ID: %s", this->parent_->get_meter_id().c_str());
}

//*****************************************************************************
}}  // namespace esphome { namespace wmbus_meter {
//*****************************************************************************
