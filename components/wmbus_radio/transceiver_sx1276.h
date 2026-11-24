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

#include "transceiver.h"

//*****************************************************************************
namespace esphome { namespace wmbus_radio {
//*****************************************************************************

class SX1276 final : public Transceiver
{
public:
    void setup() override;

    // Called from the receiver task before its first restart_receiver().
    void start_receiver(TaskHandle_t receiver_task) override;

    // Restart the receiver.
    void restart_receiver() override;

    // Try to receive a complete packet from the radio.
    bool receive_packet_in_task(Packet& packet, uint32_t total_wait_ms) override;

    // Fills the whole buffer; false when the first byte does not come 
    // within first_byte_timeout or a later one within SINGLE_BYTE_TIMEOUT.
    bool read(std::span<uint8_t> buffer, TickType_t first_byte_timeout) override;

    bool is_fifo_overrun() override;

    // Get the current LNA gain in dB from radio
    int8_t get_lna() override;

    // Get the current RSSI in dBm from radio
    int8_t get_rssi() override;

    // Get the avaraged RSSI of noise floor in dBm from radio.
    int8_t get_noise_floor() override;

    // Get the device name.
    const char* get_name() override;

private:
    enum class Register : uint8_t;
    enum IrqFlags : uint16_t;

    // Read a single register
    uint8_t read_register(Register address);

    // Read multiple values from a register set starting at register address.
    void read_register(Register start_address, std::span<uint8_t> data);

    // Write to a single register
    void write_register(Register address, uint8_t data) 
    { 
        write_register(address, {data}); 
    }

    // Write multiple values to a register set starting at register address.
    void write_register(Register start_address, std::initializer_list<uint8_t> data);

    // Read data from FIFO
    void read_fifo(std::span<uint8_t> buffer);

    // Read IRQ flags from radio
    uint16_t read_irq_flags();

    // Read metrics from radio registers
    void read_radio_metrics(RadioMetrics& metrics);

    // Read FEI value
    int16_t read_fei_value();
    float   read_fei_hz();

    // Read AFC value
    int16_t read_afc_value();
    float   read_afc_hz();

    // internal noise floor multiple by 8
    int32_t m_noise_floor = 0;
    void smooth_noise_floor(int8_t rssi);

    // Signals that a synchronizer has been started
    bool m_synchronizer_started = false;

    InterruptContext data_ready_interrupt_;
};

//*****************************************************************************
}}  // namespace esphome { namespace wmbus_radio {
//*****************************************************************************
