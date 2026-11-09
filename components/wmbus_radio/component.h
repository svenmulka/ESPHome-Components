/******************************************************************************
 * Modified by Ingenieurbüro Sven Mulka
 * Changes:
 * 09.11.26 SM Hold RX metrics per packet / frame / telegram
 *             Hold RX metrics per meter
 *             Handle packets direct by transceiver.
 * 
 * TODO: Add more comments and hints of implementation.
 ******************************************************************************
 */
#pragma once

#include <functional>

#include "esphome/core/component.h"
#include "esphome/core/gpio.h"
#include "esphome/core/lock_free_queue.h"
#include "esphome/core/static_task.h"

#include "esphome/components/spi/spi.h"

#include "transceiver.h"

//*****************************************************************************
namespace esphome { namespace wmbus_radio {
//*****************************************************************************

/******************************************************************************
 * Runtime statistics of the wM-Bus radio receiver.
 */
struct RadioStatistics
{
    size_t cnt_packets      = 0;    // count all queued packets
    size_t cnt_frames       = 0;    // count all received frames 
    size_t cnt_err_timeout  = 0;    // count all read packet timeouts 
    size_t cnt_err_head     = 0;    // count all invalid packet heads
    size_t cnt_err_payload  = 0;    // count all payload or CRC errors
    size_t cnt_err_queue    = 0;    // count all queue errors, e.g. full.
    size_t cnt_err_fifo     = 0;    // count of FIFO overruns

    std::string as_json() const;
};

//*****************************************************************************

class Radio : public Component
{
public:
    void setup() override;
    void loop() override;
    void receive_packet();
    void receive_packet_old();

    void set_transceiver(Transceiver* transceiver) { m_transceiver = transceiver; }

    const RadioStatistics* statistics() const { return &m_statistics; }

    using FrameCallback = void(Frame*, const RadioStatistics*);
    void on_frame(std::function<FrameCallback>&& callback)
    { 
        this->on_frame_callback_manager.add(std::move(callback)); 
    }

    using PacketCallback = void(Packet*, const RadioStatistics*);
    void on_packet(std::function<PacketCallback>&& callback)
    {
        this->on_packet_callback_manager.add(std::move(callback));
    }

protected:
    static void receiver_task(Radio* arg);

    Transceiver*                m_transceiver{ nullptr };
    LockFreeQueue<Packet, 4>    m_packet_queue;
    StaticTask                  m_receiver_task;
    RadioStatistics             m_statistics;

    CallbackManager<FrameCallback>      on_frame_callback_manager;
    LazyCallbackManager<PacketCallback> on_packet_callback_manager;
};

//*****************************************************************************
}}  // namespace esphome { namespace wmbus_radio {
//*****************************************************************************
