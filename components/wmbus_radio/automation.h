#pragma once

#include "esphome/core/automation.h"
#include "component.h"
#include "packet.h"

//*****************************************************************************
namespace esphome { namespace wmbus_radio {
//*****************************************************************************

/******************************************************************************
 * Triggers an automation when a radio packet is received.
 */
class PacketTrigger : public Trigger<Packet*, const RadioStatistics*>
{
public:
    explicit PacketTrigger(wmbus_radio::Radio* radio)
    {
        radio->on_packet([this](Packet* packet, const RadioStatistics* statistics)
        { 
            this->trigger(packet, statistics);
        });
    }
};

//*****************************************************************************
}}  // namespace esphome { namespace wmbus_radio {
//*****************************************************************************
