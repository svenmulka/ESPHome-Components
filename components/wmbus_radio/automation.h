#pragma once

#include "esphome/core/automation.h"
#include "component.h"
#include "packet.h"

//*****************************************************************************
namespace esphome { namespace wmbus_radio {
//*****************************************************************************

/******************************************************************************
 * Triggers an automation when a wM-Bus frame is received.
 */
class FrameTrigger : public Trigger<Frame*, const RadioStatistics*>
{
public:
    explicit FrameTrigger(wmbus_radio::Radio* radio, bool mark_handled)
    {
        radio->on_frame([this, mark_handled](Frame* frame, const RadioStatistics* statistics)
        {
            this->trigger(frame, statistics);

            if (mark_handled)
                frame->mark_as_handled();
        });
    }
};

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
