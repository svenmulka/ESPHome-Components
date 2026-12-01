/******************************************************************************
 * Modified by Ingenieurbüro Sven Mulka
 * Changes:
 * 09.11.26 SM Hold RX metrics per packet / frame / telegram
 *             Hold RX metrics per meter
 *             Handle packets direct by transceiver.
 * 26.11.26 SM Separate Frame and Metrics to wmbus_common/frame.h/.cpp 
 * 
 * TODO: Add more comments and hints of implementation.
 ******************************************************************************
 */
#include "frame.h"
#include "records.h"

#include <cstring>
#include <ctime>

#include "esphome/components/json/json_util.h"
#include "esphome/core/alloc_helpers.h"
#include "esphome/core/helpers.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

//*****************************************************************************
namespace wmbus {
//*****************************************************************************

static const char* TAG = "wmbus";

/******************************************************************************
 * Samples the reception time using the system clock.
 *
 * The UTC timestamp remains unavailable until the system clock
 * contains a plausible calendar date.
 */
Timestamp& Timestamp::sample_time()
{
    this->ts_ms = esphome::millis();

    const std::time_t now = std::time(nullptr);

    // Reject unsynchronized system time near the Unix epoch.
    // 1704067200 == 2024-01-01 00:00:00 UTC
    this->time = (now >= 1704067200) ? now : 0;

    return *this;
}

//*****************************************************************************

const char* toString(FrameType frame_type)
{
    switch (frame_type)
    {
    // Wired M-Bus (EN 13757-2/3)
    case FrameType::MBUS_ACK:
        return "MBUS_ACK";
    case FrameType::MBUS_SHORT:
        return "MBUS_SHORT";
    case FrameType::MBUS_LONG:
        return "MBUS_LONG";

    // Wireless M-Bus (EN 13757-4)
    case FrameType::WMBUS_C1A:
        return "WMBUS_C1A";
    case FrameType::WMBUS_C1B:
        return "WMBUS_C1B";
    case FrameType::WMBUS_T1A:
        return "WMBUS_T1A";

    case FrameType::Unknown:
    default:
        return "UNKNOWN";
    }
}

//*****************************************************************************

const char* toString_SubType(FrameType frame_type)
{
    switch (frame_type)
    {
    // Wired M-Bus (EN 13757-2/3)
    case FrameType::MBUS_ACK:
        return "ACK";
    case FrameType::MBUS_SHORT:
        return "SHORT";
    case FrameType::MBUS_LONG:
        return "LONG";

    // Wireless M-Bus (EN 13757-4)
    case FrameType::WMBUS_C1A:
        return "C1A";
    case FrameType::WMBUS_C1B:
        return "C1B";
    case FrameType::WMBUS_T1A:
        return "T1A";

    case FrameType::Unknown:
    default:
        return "UNKNOWN";
    }
}

//*****************************************************************************

const char* toString_LinkMode(FrameType frame_type)
{
    switch (frame_type)
    {
    // Wireless M-Bus (EN 13757-4)
    case FrameType::WMBUS_C1A:
    case FrameType::WMBUS_C1B:
        return "C1";

    case FrameType::WMBUS_T1A:
        return "T1";

    // Wired M-Bus (EN 13757-2/3)
    case FrameType::MBUS_ACK:
    case FrameType::MBUS_SHORT:
    case FrameType::MBUS_LONG:
        return "MB";                // M-BUS

    default:
        return "XX";
    }
}

//*****************************************************************************

const char* toString_ProtocolType(FrameType frame_type)
{
    switch (frame_type)
    {
    // Wireless M-Bus (EN 13757-4)
    case FrameType::WMBUS_C1A:
    case FrameType::WMBUS_C1B:
    case FrameType::WMBUS_T1A:
        return "wmbus.frame";

    // Wired M-Bus (EN 13757-2/3)
    case FrameType::MBUS_ACK:
    case FrameType::MBUS_SHORT:
    case FrameType::MBUS_LONG:
        return "wmbus.frame";

    default:
        return "unknown.frame";
    }
}

//*****************************************************************************

bool is_wmbus(FrameType frame_type)
{
    switch (frame_type)
    {
    // Wireless M-Bus (EN 13757-4)
    case FrameType::WMBUS_C1A:
    case FrameType::WMBUS_C1B:
    case FrameType::WMBUS_T1A:
        return true;

    default:
        return false;
    }
}

bool is_mbus(FrameType frame_type)
{
    switch (frame_type)
    {
    // Wired M-Bus (EN 13757-2/3)
    case FrameType::MBUS_ACK:
    case FrameType::MBUS_SHORT:
    case FrameType::MBUS_LONG:
        return true;

    default:
        return false;
    }
}

//*****************************************************************************

Frame::Frame(
    std::vector<uint8_t> data, 
    FrameType        frame_type, 
    const Timestamp& timestamp, 
    const RxMetrics& rx_metrics
)
: m_data(std::move(data))
, m_frame_type(frame_type)
, m_timestamp(timestamp)
, m_rx_metrics(rx_metrics)
{
    wmbus::Telegram telegram;
    if (telegram.parse_envelope(frame_type, as_raw()))
    {
        m_header.header_decoded = true;
        m_header.dll_address = telegram.dll.address;
        if (telegram.ell)
            m_header.ell_address = telegram.ell->address;
        if (telegram.tpl)
            m_header.tpl_address = telegram.tpl->address;
    }
};

//*****************************************************************************

void Frame::mark_as_handled()
{
    m_frame_handlers_count++;
}

//*****************************************************************************

uint8_t Frame::frame_handlers_count()
{
    return m_frame_handlers_count;
}

//*****************************************************************************

std::vector<uint8_t>& Frame::data()
{
    return m_data;
}

std::span<const uint8_t> Frame::as_raw() const
{
    return m_data;
}

std::string Frame::as_hex()
{
    return esphome::format_hex(m_data);
}

//*****************************************************************************

std::string Frame::as_rtlwmbus()
{
    const size_t time_repr_size = sizeof("YYYY-MM-DD HH:MM:SS.00Z");
    char time_buffer[time_repr_size];
    auto t = std::time(NULL);
    std::strftime(time_buffer, time_repr_size, "%F %T.00Z", std::gmtime(&t));

    auto output = std::string{};
    output.reserve(2 + 5 + 24 + 1 + 4 + 5 + 2 * m_data.size() + 1);

    output += toString_LinkMode(m_frame_type);  // size 2
    output += ";1;1;";                          // size 5
    output += time_buffer;                      // size 24
    output += ';';                              // size 1
    output += std::to_string(this->rssi_dbm()); // size up to 4
    output += ";;;0x";                          // size 5
    output += this->as_hex();                   // size 2 * frame.size()
    output += "\n";                             // size 1

    return output;
}

//*****************************************************************************

std::string Frame::meter_id() const
{
    const wmbus::Address* address = m_header.sender();
    return address
        ? esphome::str_sprintf("%08x", (unsigned)address->id)
        : "";
}

//*****************************************************************************

std::string Frame::as_json() const
{
    JsonDocument doc;
    JsonObject root = doc.to<JsonObject>();

    root["type"]    = toString_ProtocolType(m_frame_type);
    root["subtype"] = toString_SubType(m_frame_type);

    if (m_timestamp.time.has_value())
    {
        root["timestamp"] = format_time(
            (double)*m_timestamp.time, 
            TimeFormat::TimestampUTC
        );
    }

    root["ts_ms"] = m_timestamp.ts_ms;

    if (is_wmbus(m_frame_type))
    {
        root["noise_dbm"]  = (int)m_rx_metrics.radio.noise_dbm;
        root["rssi_dbm"]   = (int)m_rx_metrics.radio.rssi_dbm;
        root["lna_db"]     = (int)m_rx_metrics.radio.lna_db;
        root["afc_valid"]  = m_rx_metrics.radio.afc_valid;
        root["afc_hz"]     = m_rx_metrics.radio.afc_hz;
        root["fei_hz"]     = m_rx_metrics.radio.fei_hz;
        root["fei_dev_hz"] = m_rx_metrics.radio.fei_dev_hz;
        root["fei_cnt"]    = m_rx_metrics.radio.fei_cnt;
        root["irq"]        = to_bcd(m_rx_metrics.radio.irq);
    }

    if (m_header.dll_address)
        root["dll_address"] = to_bcd(m_header.dll_address->id);
    if (m_header.ell_address)
        root["ell_address"] = to_bcd(m_header.ell_address->id);
    if (m_header.tpl_address)
        root["tpl_address"] = to_bcd(m_header.tpl_address->id);

    std::string out;
    serializeJson(doc, out);

    return out;
}

//*****************************************************************************
}  // namespace wmbus {
//*****************************************************************************
