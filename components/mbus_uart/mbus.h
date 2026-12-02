/******************************************************************************
 * ESPHome-Components
 *
 * Component:   mbus_uart
 * File:        mbus.h
 * Author:      Sven Mulka (IB-Mulka)
 * Copyright:   (c) 2026 Ingenieurbüro Mulka
 *
 * Description:
 *   ESPHome component for wired M-Bus communication via UART.
 *
 *   Provides periodic meter polling and implements the common
 *   wmbus::FrameSource interface, allowing wired M-Bus telegrams
 *   to be processed by the existing wmbus_meter infrastructure.
 *
 *****************************************************************************/

#pragma once

#include "esphome/core/component.h"
#include "esphome/components/uart/uart.h"
#include "esphome/components/wmbus_common/frame.h"

//*****************************************************************************
namespace esphome::mbus_uart {
//*****************************************************************************

/******************************************************************************
 * Provides wired M-Bus communication and received meter frames.
 */
class MBus : public PollingComponent,
             public uart::UARTDevice,
             public wmbus::FrameSource
{
public:
    void setup() override;
    void loop() override;
    void update() override;

protected:
    void run_test();

    void read_uart();
    void process_rx_byte(uint8_t value);
    void reset_rx();
    void start_rx();
    bool response_timed_out() const;
    void process_state();

    template <size_t N>
    void send_command(const uint8_t (&array)[N]);

protected:
    /**
     * State Machine
     */
    enum class State : uint8_t
    {
        Idle,
        StartMeasurement,
        RequestData,
        WaitRspUd,
        ClearMaxValues,
        WaitClearMaxAck,
        UpdateCalculations,
        WaitUpdateAck,
        WaitForIdle
    };

    /**
     * Tracks the UART receive state.
     */
    enum class RxState : uint8_t
    {
        Idle,       // waiting for data
        Receiving,  // receiving data from UART
        Ready,      // RX gap detected, response ready for further processing
        Discard     // discard all received data
    };

    static const char* to_string(State state);
    static const char* to_string(RxState state);

    void set_mbus_state(State next_state);
    void set_uart_state(RxState next_state);

    State   m_state    = State::Idle;
    RxState m_rx_state = RxState::Idle;

    uint32_t m_last_rx_ms = 0;
    uint32_t m_request_ms = 0;

    std::vector<uint8_t> m_rx_response;
};

//*****************************************************************************
}   // namespace esphome::mbus_uart {
//*****************************************************************************
