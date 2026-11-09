/******************************************************************************
 * Modified by Ingenieurbüro Sven Mulka
 * Changes:
 * 23.10.26 SM Reformatting the code
 *             RSSI gets sometimes wrong values, where the MSB bit
 *             is read as zero.
 * 09.11.26 SM Hold RX metrics per packet / frame / telegram
 *             Hold RX metrics per meter
 *             Handle packets direct by transceiver.
 *
 * TODO: Add more comments and hints of implementation.
 ******************************************************************************
 */

#include "component.h"
#include "freertos/task.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/components/json/json_util.h"

//*****************************************************************************
namespace esphome { namespace wmbus_radio {
//*****************************************************************************

static const char* TAG = "wmbus";

//*****************************************************************************

void Radio::setup()
{
    if (this->m_transceiver->is_failed())
    {
        ESP_LOGE(TAG, "Transceiver failed, not starting the receiver");
        this->mark_failed();
        return;
    }

    if (!this->m_receiver_task.create(
        (TaskFunction_t)this->receiver_task, 
        "radio_recv", 3 * 1024, this, 10, false))
    {
        ESP_LOGE(TAG, "Failed to create receiver task");
        this->mark_failed();
        return;
    }

    ESP_LOGI(TAG, "Receiver task created");
}

//*****************************************************************************

void Radio::loop()
{
    std::unique_ptr<Packet> packet{ this->m_packet_queue.pop() };
    if (!packet)
    {
        this->disable_loop();
        return;
    }

    auto frame = packet->convert_to_frame();

    this->on_packet_callback_manager(packet.get(), &this->m_statistics);

    if (!frame)
    {
        this->m_statistics.cnt_err_payload++;
        ESP_LOGI(TAG, "Packet dropped (%zu bytes) %s %s", 
            packet->get_raw_data().size(), 
            packet->as_json().c_str(),
            packet->as_hex().c_str()
            );
        return;
    }

    this->m_statistics.cnt_frames++;
    ESP_LOGI(TAG, "Frame created (%zu bytes) [RSSI: %d, mode:%s%s]", 
        frame->data().size(), (int)frame->rssi_dbm(),
        toString(frame->link_mode()), 
        toString(frame->block_type()));

    this->on_frame_callback_manager(&frame.value(), &this->m_statistics);

    ESP_LOGI(TAG, "Telegram handled by %d handlers", 
        frame->frame_handlers_count());

    ESP_LOGV(TAG, "Radio statistics [packets: %zu, frames: %zu, err_timeout %zu, err_head %zu, err_payload %zu, err_queue %zu]",
        this->m_statistics.cnt_packets, this->m_statistics.cnt_frames, 
        this->m_statistics.cnt_err_timeout, this->m_statistics.cnt_err_head, 
        this->m_statistics.cnt_err_payload, this->m_statistics.cnt_err_queue);
}

//*****************************************************************************

void Radio::receive_packet_old()
{
    this->m_transceiver->restart_receiver();

    auto packet = std::make_unique<Packet>();

    // Read the header of packet, which contains the packet length.
    if (!this->m_transceiver->read(packet->head(), pdMS_TO_TICKS(60000)))
    {
        this->m_statistics.cnt_err_timeout++;
        ESP_LOGV(TAG, "Failed to read packet head (timeout)");
        return;
    }
    
    if (this->m_transceiver->is_fifo_overrun())
        this->m_statistics.cnt_err_fifo++;

    // The sampled time will be a little bit behind the real time 
    packet->m_timestamp.sample_time();

    // At this point it is save to read smoothed RSSI 
    //packet->m_rssi = this->m_transceiver->get_rssi();

    // Decode the header and get a buffer to receive the remaining packet part
    const auto rest = packet->rest();
    if (rest.empty())
    {
        this->m_statistics.cnt_err_head++;
        ESP_LOGW(TAG, "Received invalid packet head: [RSSI: %d, status: %d, mode: %s%s] %s", 
            (int)packet->rssi_dbm(), (int)packet->m_status,
            toString(packet->link_mode()), toString(packet->block_type()),
            packet->as_hex().c_str());
        return;
    }

    // Read remaining packet part
    if (!this->m_transceiver->read(rest, Transceiver::SINGLE_BYTE_TIMEOUT))
    {
        this->m_statistics.cnt_err_timeout++;
        ESP_LOGW(TAG, "Failed to read packet data (timeout)");
        return;
    }

    if (this->m_transceiver->is_fifo_overrun())
        this->m_statistics.cnt_err_fifo++;

    // Push to queue for later processing
    if (this->m_packet_queue.push(packet.get()))
    {
        this->m_statistics.cnt_packets++;
        packet.release();
        this->enable_loop_soon_any_context();
        ESP_LOGV(TAG, "Queue items: %zu", this->m_packet_queue.size());
        ESP_LOGV(TAG, "Queue send success");
    }
    else
    {
        this->m_statistics.cnt_err_queue++;
        ESP_LOGW(TAG, "Queue send failed");
    }
}

//*****************************************************************************

void Radio::receive_packet()
{
    auto packet = std::make_unique<Packet>();
    
    if (!m_transceiver->receive_packet_in_task(*packet.get(), 60000))
    {
        m_statistics.cnt_err_timeout++;
        ESP_LOGW(TAG, "Failed to read packet from radio (timeout)");
        vTaskDelay(1);
        return;
    }

    // Push to queue for later processing
    if (!m_packet_queue.push(packet.get()))
    {
        m_statistics.cnt_err_queue++;
        ESP_LOGW(TAG, "Queue send failed");
        vTaskDelay(1);
        return;
    }

    m_statistics.cnt_packets++;
    packet.release();
    enable_loop_soon_any_context();
    ESP_LOGV(TAG, "Queue send success, items: %zu", m_packet_queue.size());
}

//*****************************************************************************

void Radio::receiver_task(Radio* arg)
{
    arg->m_transceiver->start_receiver(xTaskGetCurrentTaskHandle());
    while (true)
        arg->receive_packet();
}

//*****************************************************************************

std::string RadioStatistics::as_json() const
{
    JsonDocument doc;
    JsonObject root = doc.to<JsonObject>();

    root["type"] = "radio.statistics";
    root["cnt_packets"]     = cnt_packets;
    root["cnt_frames"]      = cnt_frames;
    root["cnt_err_timeout"] = cnt_err_timeout;
    root["cnt_err_head"]    = cnt_err_head;
    root["cnt_err_payload"] = cnt_err_payload;
    root["cnt_err_queue"]   = cnt_err_queue;
    root["cnt_err_fifo"]    = cnt_err_fifo;

    std::string out;
    serializeJson(doc, out);

    return out;
}

//*****************************************************************************
}}  // namespace esphome { namespace wmbus_radio {
//*****************************************************************************
