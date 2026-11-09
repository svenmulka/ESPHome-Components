#pragma once
#include "esphome/core/automation.h"

#include "wmbus_meter.h"

//*****************************************************************************
namespace esphome { namespace wmbus_meter {
//*****************************************************************************

class TelegramTrigger
    : public Trigger<Meter*, wmbus::TelegramInfo*>
{
public:
    explicit TelegramTrigger(Meter *meter)
    {
        meter->on_telegram([this, meter](wmbus::TelegramInfo* info)
        {
            this->trigger(meter, info);
        });
    }
};

//*****************************************************************************
}}  // esphome { namespace wmbus_meter {
//*****************************************************************************
