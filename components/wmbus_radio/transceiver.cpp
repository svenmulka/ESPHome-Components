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
#include "transceiver.h"

#include "esphome/core/log.h"
#include "esphome/components/json/json_util.h"

//*****************************************************************************
namespace esphome { namespace wmbus_radio {
//*****************************************************************************

static const char* TAG = "wmbus.transceiver";

//*****************************************************************************

void Transceiver::set_reset_pin(InternalGPIOPin* reset_pin) { this->reset_pin_ = reset_pin; }

void Transceiver::set_dio1_pin(InternalGPIOPin* dio1_pin) { this->dio1_pin_ = dio1_pin; }

//*****************************************************************************

void Transceiver::reset()
{
    this->reset_pin_->digital_write(0);
    delay(5);
    this->reset_pin_->digital_write(1);
    delay(5);
}

//*****************************************************************************

void IRAM_ATTR Transceiver::notify_interrupt(InterruptContext* context)
{
    BaseType_t higher_priority_task_woken = pdFALSE;
    xTaskNotifyFromISR(context->task, context->value, eSetBits, &higher_priority_task_woken);
    portYIELD_FROM_ISR(higher_priority_task_woken);
}

//*****************************************************************************

void Transceiver::dump_config()
{
    ESP_LOGCONFIG(TAG, "Transceiver: %s", this->get_name());
    LOG_PIN("Reset Pin: ", this->reset_pin_);
    LOG_PIN("DIO1 Pin: ", this->dio1_pin_);
}

/******************************************************************************
 * Run a SPI transaction, means transfer the data vector and
 * store the received values in the data vector 
 */
void Transceiver::spi_transaction(std::span<uint8_t> data)
{
#if 1
    // Transfer bytes individually to allow the SX1276 sufficient
    // time to prepare the first MISO data bit after register addressing.
    // A continuous transfer at 8 MHz may corrupt bit 7.
    this->enable();
    for (uint8_t& byte : data)
    {
        byte = this->transfer_byte(byte);
    }
    this->disable();
#else
    this->enable();
    this->transfer_array(data.data(), data.size());
    this->disable();
#endif
}

//*****************************************************************************
}}  // namespace esphome { namespace wmbus_radio {
//*****************************************************************************
