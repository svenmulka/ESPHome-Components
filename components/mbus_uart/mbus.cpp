/******************************************************************************
 * ESPHome-Components
 *
 * Component:   mbus_uart
 * File:        mbus.cpp
 * Author:      Sven Mulka (IB-Mulka)
 * Copyright:   (c) 2026 Ingenieurbüro Mulka
 *
 * Description:
 *   Implementation of wired M-Bus communication via UART.
 *
 *   Handles periodic meter requests, UART reception, response
 *   timeouts and frame publication through the common
 *   wmbus::FrameSource interface.
 *
 *   Currently implements a SensoStar U specific measurement
 *   sequence, including clearing stored maximum values and
 *   updating calculated measurement values.
 *
 *****************************************************************************/

#include "mbus.h"
#include "esphome/core/log.h"

//*****************************************************************************
// Enables the M-Bus test
#define USE_MBUS_TEST   0

//*****************************************************************************
namespace esphome::mbus_uart {
//*****************************************************************************

static const char* const TAG = "mbus";


static constexpr uint32_t RX_GAP_TIMEOUT_MS   = 100;
static constexpr uint32_t RESPONSE_TIMEOUT_MS = 2000;

// reserve max. size of M-Bus LONG frame (L = 255, plus 6 Bytes Frame)
static constexpr size_t   MAX_RX_FRAME_SIZE = 261;

/******************************************************************************
 * SensoStar U: Clear stored maximum values.
 * M-Bus long frame, primary address 0xFE (point-to-point/test address).
 * Expected response: ACK (0xE5).
 */
static constexpr uint8_t MBUS_TX_CLEAR_MAX_VALUES[] = {
    0x68, 0x08, 0x08, 0x68, 0x53, 0xFE, 0x51,
    0x0F, 0x00, 0x00, 0x00, 0x07, 0xB8, 0x16
};

/******************************************************************************
 * SensoStar U: Update calculated measurement values.
 * M-Bus long frame, primary address 0xFE (point-to-point/test address).
 * Expected response: ACK (0xE5).
 */
static constexpr uint8_t MBUS_TX_UPDATE_CALCULATIONS[] = {
    0x68, 0x08, 0x08, 0x68, 0x53, 0xFE, 0x51,
    0x0F, 0x00, 0x00, 0x00, 0x09, 0xBA, 0x16
};

/******************************************************************************
 * Request user data class 2 (REQ_UD2).
 * M-Bus short frame, primary address 0xFE (point-to-point/test address).
 * Expected response: RSP_UD (MBUS_LONG).
 */
static constexpr uint8_t MBUS_TX_REQ_UD2[] = {
    0x10, 0x7B, 0xFE, 0x79, 0x16
};

/******************************************************************************
 * Positive M-Bus acknowledgement.
 * Single-byte response to supported configuration commands.
 */
static constexpr uint8_t MBUS_RX_ACK[] = {
    0xE5
};

/******************************************************************************
 * Recorded SensoStar U M-Bus response for decoder testing.
 *
 * Source:
 *   DeviceMonitor capture: 2026-10-09 11:43
 *   Request: REQ_UD2 (10 7B FE 79 16)
 *
 * M-Bus frame:
 *   Type:              MBUS_LONG (RSP_UD)
 *   Length:            151 bytes (L = 0x91)
 *   Primary address:   0x02
 *   CI field:          0x72 (variable data, long header)
 *   Meter ID:          62357168
 *   Medium:            Heat
 *   Encryption:        None
 *   Checksum:          0xC8
 *
 * Expected decoder output (sensostar_ibm):
 *
 *   Identification:
 *     fabrication_no       03B77EB0
 *     model_version        000005
 *     meter_datetime       2026-10-09 11:43
 *     on_time_h            2880
 *
 *   Status:
 *     ERROR_FLOW_MEASUREMENT_SYSTEM_ERROR
 *     TEMPORARY_ERROR
 *
 *   Current measurements:
 *     total_kwh            0
 *     total_water_m3       0
 *     power_kw             0
 *     flow_water_m3h       0
 *     forward_c            23.00
 *     return_c             23.00
 *     difference_c         0.23
 *
 *   Tariff registers:
 *     total_tariff2_kwh    0
 *     total_tariff3_kwh    0
 *
 *   Historical values:
 *     target_date          2000-00-00
 *     target_kwh           0
 *     target_water_m3      0
 *     target_tariff2_kwh   0
 *     target_tariff3_kwh   0
 *
 *   Maximum values:
 *     power_max_kw         0
 *     flow_water_max_m3h   0
 *     forward_max_c        29.30
 *     return_max_c         28.97
 *     difference_max_c     1.61
 *
 * Notes:
 *   - Maximum values are stored meter registers and were not reset
 *     before the recorded REQ_UD2 request.
 *   - The status flags are part of the historical test telegram.
 *   - This frame is used to verify the common M-Bus telegram parser
 *     and the existing sensostar_ibm driver without UART hardware.
 *
 *****************************************************************************/

static constexpr uint8_t TEST_MBUS_RESPONSE[] = {
    0x68, 0x91, 0x91, 0x68, 0x08, 0x02, 0x72, 0x68,
    0x71, 0x35, 0x62, 0xC5, 0x14, 0x00, 0x04, 0x8D,
    0x10, 0x00, 0x00, 0x04, 0x78, 0xB0, 0x7E, 0xB7,
    0x03, 0x03, 0xFD, 0x0C, 0x05, 0x00, 0x00, 0x01,
    0xFD, 0x17, 0x10, 0x02, 0x23, 0x78, 0x00, 0x04,
    0x6D, 0x2B, 0x2B, 0x49, 0x3A, 0x04, 0x06, 0x00,
    0x00, 0x00, 0x00, 0x04, 0x13, 0x00, 0x00, 0x00,
    0x00, 0x04, 0x2B, 0x00, 0x00, 0x00, 0x00, 0x04,
    0x3B, 0x00, 0x00, 0x00, 0x00, 0x02, 0x5B, 0x17,
    0x00, 0x02, 0x5F, 0x17, 0x00, 0x02, 0x61, 0x17,
    0x00, 0x84, 0x20, 0x06, 0x00, 0x00, 0x00, 0x00,
    0x84, 0x30, 0x06, 0x00, 0x00, 0x00, 0x00, 0x42,
    0x6C, 0x00, 0x00, 0x44, 0x06, 0x00, 0x00, 0x00,
    0x00, 0x44, 0x13, 0x00, 0x00, 0x00, 0x00, 0xC4,
    0x20, 0x06, 0x00, 0x00, 0x00, 0x00, 0xC4, 0x30,
    0x06, 0x00, 0x00, 0x00, 0x00, 0x14, 0x2B, 0x00,
    0x00, 0x00, 0x00, 0x14, 0x3B, 0x00, 0x00, 0x00,
    0x00, 0x12, 0x59, 0x72, 0x0B, 0x12, 0x5D, 0x51,
    0x0B, 0x12, 0x61, 0xA1, 0x00, 0xC8, 0x16
};

static_assert(sizeof(TEST_MBUS_RESPONSE) == 151);

/******************************************************************************
 * Periodically publishes a recorded M-Bus response for decoder testing.
 */
void MBus::run_test()
{
    /**
     * Publish a test-frame
     */
    ESP_LOGI(TAG, "Publishing M-Bus frame with test data.");

    // Create a new frame from the recorded M-Bus response.
    std::vector<uint8_t> data(
        std::begin(TEST_MBUS_RESPONSE),
        std::end(TEST_MBUS_RESPONSE)
    );

    wmbus::Timestamp timestamp;
    timestamp.sample_time();

    wmbus::Frame frame(
        std::move(data),
        wmbus::FrameType::MBUS_LONG,
        timestamp
    );

    if (!frame.header().header_decoded)
    {
        ESP_LOGW(TAG, "Cannot decode M-Bus frame header.");
        return;
    }

    publish_frame(&frame);
}

//*****************************************************************************

void MBus::setup()
{
    m_rx_response.reserve(MAX_RX_FRAME_SIZE);

    ESP_LOGI(TAG, "M-Bus initialized");
}

/******************************************************************************
 * Starts a periodic M-Bus meter request.
 */
void MBus::update()
{
    if (USE_MBUS_TEST != 0)
    {
        /**
         * Test the decoding of wmbus_meter and wmbus_common without
         * UART communication.
         */
        run_test();
        return;
    }

    if (m_state == State::Idle)
    {
        ESP_LOGI(TAG, "Initiate a request on the M-Bus.");
        set_mbus_state(State::StartMeasurement);
    }
    else
    {
        ESP_LOGW(TAG, "Request on the M-Bus is skipped, because in %s and not in Idle.",
            to_string(m_state));
    }
}

/******************************************************************************
 * Processes incoming UART data and pending M-Bus responses.
 */
void MBus::loop()
{
    read_uart();
    process_state();
}

/******************************************************************************
 * Reads UART data and detects the end of a receive sequence by silence.
 */
void MBus::read_uart()
{
    while (this->available() > 0)
    {
        uint8_t value;

        if (!this->read_byte(&value))
            break;

        process_rx_byte(value);
    }

    // Detect the end of a receive sequence by UART silence.
    if (m_rx_state != RxState::Receiving
    &&  m_rx_state != RxState::Discard)
    {
        return;
    }

    if (millis() - m_last_rx_ms < RX_GAP_TIMEOUT_MS)
        return;

    if (m_rx_state == RxState::Discard)
    {
        set_uart_state(RxState::Idle);
        return;
    }

    if (m_rx_state != RxState::Receiving)
        return;

    if (!m_rx_response.empty())
    {
        ESP_LOGD(TAG, "M-Bus response ready (%u bytes).",
            static_cast<unsigned>(m_rx_response.size()));
        set_uart_state(RxState::Ready);
    }
}

/******************************************************************************
 * Collects received UART bytes without interpreting the M-Bus protocol.
 * Discards the remaining sequence if the receive buffer overflows.
 */
void MBus::process_rx_byte(uint8_t value)
{
    m_last_rx_ms = millis();

    if (m_rx_state != RxState::Receiving)
        return;

    if (m_rx_response.size() >= MAX_RX_FRAME_SIZE)
    {
        ESP_LOGW(TAG, "M-Bus receive buffer overflow.");

        m_rx_response.clear();
        set_uart_state(RxState::Discard);
        return;
    }

    m_rx_response.push_back(value);
}

/******************************************************************************
 * Discards pending UART data and resets the receive state.
 */
void MBus::reset_rx()
{
    uint8_t value;

    while (this->available() > 0)
    {
        if (!this->read_byte(&value))
            break;
    }

    m_rx_response.clear();
    set_uart_state(RxState::Discard);
}

/******************************************************************************
 * Discards pending UART data and goes in receiving state.
 */
void MBus::start_rx()
{
    reset_rx();
    m_last_rx_ms = millis();
    set_uart_state(RxState::Receiving);
}

/******************************************************************************
 * Checks whether the current M-Bus response has timed out.
 */
bool MBus::response_timed_out() const
{
    return millis() - m_request_ms >= RESPONSE_TIMEOUT_MS;
}

/******************************************************************************
 * Sends a fixed-size M-Bus command over UART.
 */
template <size_t N>
void MBus::send_command(const uint8_t (&array)[N])
{
    this->write_array(array, sizeof(array));
}

/******************************************************************************
 * Processes one step of the M-Bus request/response state machine.
 */
void MBus::process_state()
{
    State next_state = m_state;

    switch (m_state)
    {
        case State::Idle:
            break;

        case State::StartMeasurement:
            next_state = State::RequestData;
            break;

        case State::WaitClearMaxAck:
        case State::WaitUpdateAck:
        {
            if (m_rx_state == RxState::Ready)
            {
                const bool ack = (m_rx_response.size() == 1)
                              && (m_rx_response[0] == 0xE5);

                next_state = (m_state == State::WaitClearMaxAck)
                    ? State::UpdateCalculations
                    : State::WaitForIdle;

                reset_rx();

                if (!ack)
                {
                    ESP_LOGW(TAG, "Unexpected M-Bus ACK response.");
                    next_state = State::Idle;
                }
            }
            else if (response_timed_out())
            {
                ESP_LOGW(TAG, "M-Bus ACK timeout.");
                next_state = State::WaitForIdle;
                reset_rx();
            }
            break;
        }

        case State::ClearMaxValues:
            start_rx();
            send_command(MBUS_TX_CLEAR_MAX_VALUES);
            m_request_ms = millis();
            next_state = State::WaitClearMaxAck;
            break;

        case State::UpdateCalculations:
            start_rx();
            send_command(MBUS_TX_UPDATE_CALCULATIONS);
            m_request_ms = millis();
            next_state = State::WaitUpdateAck;
            break;

        case State::RequestData:
            start_rx();
            send_command(MBUS_TX_REQ_UD2);
            m_request_ms = millis();
            next_state = State::WaitRspUd;
            break;

        case State::WaitRspUd:
        {
            if (m_rx_state == RxState::Ready)
            {
                wmbus::Timestamp timestamp;
                timestamp.sample_time();

                wmbus::Frame frame(
                    m_rx_response,
                    wmbus::FrameType::MBUS_LONG,
                    timestamp
                );

                if (frame.header().header_decoded)
                {
                    publish_frame(&frame);
                }
                else
                {
                    ESP_LOGW(TAG, "Invalid M-Bus RSP_UD frame.");
                }

                next_state = State::ClearMaxValues;
                reset_rx();
            }
            else if (response_timed_out())
            {
                ESP_LOGW(TAG, "M-Bus RSP_UD timeout.");
                next_state = State::WaitForIdle;
                reset_rx();
            }
            break;
        }

        case State::WaitForIdle:
            if (m_rx_state == RxState::Idle)
                next_state = State::Idle;
    }

    set_mbus_state(next_state);
}

//*****************************************************************************

void MBus::set_mbus_state(State next_state)
{
    if (m_state != next_state)
    {
        ESP_LOGI(TAG, "M-Bus state changes from %s to %s.",
            to_string(m_state), to_string(next_state));
        m_state = next_state;
    }
}

void MBus::set_uart_state(RxState next_state)
{
    if (m_rx_state != next_state)
    {
        ESP_LOGI(TAG, "UART state changes from %s to %s.",
            to_string(m_rx_state), to_string(next_state));
        m_rx_state = next_state;
    }
}


//*****************************************************************************

//static 
const char* MBus::to_string(State state)
{
    switch (state)
    {
    case State::Idle:
        return "Idle";
    case State::StartMeasurement: 
        return "StartMeasurement";
    case State::WaitClearMaxAck:
        return "WaitClearMaxAck";
    case State::UpdateCalculations:
        return "UpdateCalculations";
    case State::WaitUpdateAck:
        return "WaitUpdateAck";
    case State::RequestData:
        return "RequestData";
    case State::WaitRspUd:
        return "WaitRspUd";
    case State::ClearMaxValues: 
        return "ClearMaxValues";
    case State::WaitForIdle:
        return "WaitForIdle";
    default: 
        return "unknown";
    }
}

//static 
const char* MBus::to_string(RxState state)
{
    switch (state)
    {
    case RxState::Idle:
        return "Idle";
    case RxState::Receiving: 
        return "Receiving";
    case RxState::Ready:
        return "Ready";
    case RxState::Discard:
        return "Discard";
    default: 
        return "unknown";
    }
}

//*****************************************************************************
}   // namespace esphome::mbus_uart {
//*****************************************************************************
