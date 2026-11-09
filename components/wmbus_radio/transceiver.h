/******************************************************************************
 * Modified by Ingenieurbüro Sven Mulka
 * Changes:
 * 23.10.26 SM Reformatting the code
 *             A continuous SPI transfer at 8 MHz may corrupt first MISO bit.
 *             In this case get_rssi() gets sometimes wrong values. 
 * 09.11.26 SM Separate TelegramInfo from MeterState
 *             Hold RX metrics per packet / frame / telegram
 *             Hold RX metrics per meter
 *             Handle packets direct by transceiver.
 *
 * TODO: Add more comments and hints of implementation.
 ******************************************************************************
 */
#pragma once

#include <cstdint>
#include <span>

#include "esphome/components/spi/spi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "packet.h"

//*****************************************************************************
namespace esphome { namespace wmbus_radio {
/******************************************************************************
 * How long a notify wait blocks before the caller gives up on more bytes.
 * 
 * At 100kHz 16 bytes are transfered in 1.28 ms
 */
static constexpr uint32_t WMBUS_NOTIFY_WAIT_MS = 2;

/******************************************************************************
 * Convert milliseconds to FreeRTOS ticks.
 *
 * Rounds up to the next full tick and adds one additional tick to compensate
 * for the unknown position within the current tick period.
 *
 * When used with vTaskDelay(), the task remains blocked for at least the
 * requested number of milliseconds (assuming a stable FreeRTOS tick rate).
 *
 * A requested delay of zero milliseconds returns zero ticks.
 * 
 * Saturate at portMAX_DELAY to prevent overflow of TickType_t.
 * 
 ***
 * Hint from: https://github.com/Kustonium/esphome-wmbus-bridge-rawonly
 * 
 * Never set this to one tick. A FreeRTOS block time is counted in ticks and
 * expires at the *next* tick interrupt, not a full period later: a one-tick
 * wait issued just before that interrupt returns almost immediately. At
 * CONFIG_FREERTOS_HZ=1000 (what ESPHome sets) "1 ms" is therefore a random
 * draw from 0-1 ms, and the give-up path fires on tick phase rather than on
 * the radio having nothing to give. Two ticks guarantee one whole period.
 *** 
 */
constexpr TickType_t ms_to_ticks_at_least(uint32_t ms)
{
    if (ms == 0)
        return 0;

    uint64_t ticks = static_cast<uint64_t>(ms);
    
    if (configTICK_RATE_HZ != 1000)
    {
        ticks *= configTICK_RATE_HZ;
        ticks += 999;
        ticks /= 1000;
    }

    if (ticks >= portMAX_DELAY)
        return portMAX_DELAY;

    return static_cast<TickType_t>(ticks + 1);
}

//*****************************************************************************

constexpr uint8_t byte(uint32_t val, uint8_t n)
{ 
    return static_cast<uint8_t>(val >> (n * 8)); 
}

//*****************************************************************************

class Transceiver
    : public Component
    , public spi::SPIDevice< spi::BIT_ORDER_MSB_FIRST, spi::CLOCK_POLARITY_LOW,
                             spi::CLOCK_PHASE_LEADING, spi::DATA_RATE_2MHZ >
{
public:
    static constexpr TickType_t SINGLE_BYTE_TIMEOUT = pdMS_TO_TICKS(WMBUS_NOTIFY_WAIT_MS);

    virtual void setup() override = 0;
    void dump_config() override;

    float get_setup_priority() const override { return setup_priority::HARDWARE - 10.0f; }

    // Called from the receiver task before its first restart_receiver().
    virtual void start_receiver(TaskHandle_t receiver_task) = 0;

    // Restart the receiver.
    virtual void restart_receiver() = 0;

    // Try to receive a complete packet from the radio.
    virtual bool receive_packet_in_task(Packet& packet, uint32_t total_wait_ms = 60000) = 0;

    // Fills the whole buffer; false when the first byte does not come 
    // within first_byte_timeout or a later one within SINGLE_BYTE_TIMEOUT.
    virtual bool read(std::span<uint8_t> buffer, TickType_t first_byte_timeout) = 0;

    virtual bool is_fifo_overrun() = 0;

    // Get the current LNA gain in dB from radio
    virtual int8_t get_lna() = 0;

    // Get the current RSSI in dBm from radio
    virtual int8_t get_rssi() = 0;

    // Get the avaraged RSSI of noise floor in dBm from radio.
    virtual int8_t get_noise_floor() = 0;

    // Get the device name.
    virtual const char* get_name() = 0;

    void set_reset_pin(InternalGPIOPin* reset_pin);
    void set_dio1_pin(InternalGPIOPin* dio1_pin);

protected:
    struct InterruptContext
    {
        TaskHandle_t task;
        uint32_t     value;
    };

    InternalGPIOPin* reset_pin_;
    InternalGPIOPin* dio1_pin_;

    void reset();
    static void IRAM_ATTR notify_interrupt(InterruptContext* context);


    static std::vector<uint8_t>& packet_data(Packet& packet) { return packet.m_data;       }
    static Timestamp& packet_timestamp(Packet& packet)       { return packet.m_timestamp;  }
    static RxMetrics& packet_metrics(Packet& packet)         { return packet.m_rx_metrics; }

    // Run a SPI transaction, means transfer the data vector and
    // store the received values in the data vector 
    void spi_transaction(std::span<uint8_t> data);
};

//*****************************************************************************
}}  // namespace esphome { namespace wmbus_radio {
//*****************************************************************************
