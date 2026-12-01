/******************************************************************************
 * Modified by Ingenieurbüro Sven Mulka
 * Changes:
 * 24.10.26 SM Reformatting the code
 *             Separate TelegramInfo from MeterState
 * 09.11.26 SM Hold RX metrics per packet / frame / telegram
 *             Hold RX metrics per meter
 *             Handle packets direct by transceiver.
 * 
 * TODO: Add more comments and hints of implementation.
 ******************************************************************************
 */
#include "wmbus_meter.h"
#include "esphome/components/json/json_util.h"
#include "esphome/core/alloc_helpers.h"
#include "esphome/core/log.h"

#include <cmath>

//*****************************************************************************
namespace esphome { namespace wmbus_meter {
//*****************************************************************************

static const char* TAG = "wmbus_meter";

//*****************************************************************************

void Meter::set_driver(const wmbus::DriverSpec* spec)
{
    m_state.set_driver(spec);
}

void Meter::set_any_id(bool flag)
{
    m_state.set_any_id(flag);
}

void Meter::set_meter_id(uint32_t id)
{
    m_statistics.meter_id = id;
    m_state.set_meter_id(id);
}

void Meter::set_key(std::array<uint8_t, 16> key)
{
    m_state.set_key(key);
}

//*****************************************************************************

std::string Meter::get_meter_id() const 
{ 
    return str_sprintf("%08x", (unsigned)m_state.meter_id); 
}

/******************************************************************************
 * Connect with wM-Bus-Radio or M-Bus-UART
 */
void Meter::set_source(wmbus::FrameSource* source)
{
    this->m_source = source;

    m_source->on_frame([this](wmbus::Frame* frame) 
    { 
        this->handle_frame(frame); 
    });
}

//*****************************************************************************

void Meter::dump_config()
{
    ESP_LOGCONFIG(TAG, "wM-Bus Meter:");
    ESP_LOGCONFIG(TAG, "  ID: %08x", (unsigned)m_state.meter_id);
    ESP_LOGCONFIG(TAG, "  Driver: %s", m_state.driver_name());
    ESP_LOGCONFIG(TAG, "  Key: %s", m_state.key ? "***" : "not-encrypted");
}

//*****************************************************************************

void Meter::handle_frame(wmbus::Frame* frame)
{
    auto telegram_info = std::make_shared<wmbus::TelegramInfo>();

    switch (m_state.handle_frame(*telegram_info, *frame))
    {
    case wmbus::Result::NotForThisMeter:
        return;

    case wmbus::Result::NotDecoded:
        // Ours but unreadable: sensors are not refreshed with stale values.
        frame->mark_as_handled();
        ESP_LOGW(
            TAG, 
            "Telegram from %08x could not be decoded: %s",
            (unsigned)m_state.meter_id,
            m_state.last_error.c_str()
        );
        return;

    case wmbus::Result::Ok:
        frame->mark_as_handled();
        this->defer([this, telegram_info]() 
        { 
            this->update_telegram_received(telegram_info.get());
            this->on_telegram_callback_manager(telegram_info.get()); 
        });
        return;
    }
}

//*****************************************************************************

std::string Meter::as_json()
{
    return m_state.as_json();
}

//*****************************************************************************

optional<std::string> Meter::get_string_field(std::string field_name)
{
    if (!m_state.timestamp.time)
        return {};

    if (field_name == "media")
        return std::string(m_state.media_type);
    
    if (field_name == "timestamp")
        return wmbus::format_time((double)*m_state.timestamp.time, wmbus::TimeFormat::TimestampUTC);

    const wmbus::Value value = m_state.value(field_name);
    if (const double* number = std::get_if<double>(&value))
    {
        const wmbus::FieldSpec* f = m_state.find_field(field_name);
        if (f && f->json_date && !std::isnan(*number))
            return wmbus::format_time(*number, *f->json_date);
    }
    
    if (!std::holds_alternative<std::string>(value))
        return {};

    return std::get<std::string>(value);
}

//*****************************************************************************

optional<float> Meter::get_numeric_field(std::string field_name)
{
    if (!m_state.timestamp.time)
        return {};

    // RSSI and timestamp describe the reception, not the meter, so neither is a field.
    if (field_name == "rssi_dbm")
        return m_state.rssi_dbm;

    if (field_name == "timestamp")
        return *m_state.timestamp.time;

    const wmbus::Value value = m_state.value(field_name);
    if (!std::holds_alternative<double>(value))
        return {};

    const double number = std::get<double>(value);
    return std::isnan(number) ? optional<float>{} : optional<float>((float)number);
}

//*****************************************************************************

optional<std::string> Meter::get_string_field(wmbus::FieldHandle field_handle)
{
    if (!m_state.timestamp.time)
        return {};

    switch (field_handle.index)
    {
        case wmbus::FieldHandle::Timestamp:
            return wmbus::format_time((double)*m_state.timestamp.time, wmbus::TimeFormat::TimestampUTC);

        case wmbus::FieldHandle::Invalid:
            return {};

        default:
            break;
    }

    const wmbus::Value value = m_state.get_value(field_handle);
    if (const double* number = std::get_if<double>(&value))
    {
        // Special handling to convert time to string
        const wmbus::FieldSpec* f = m_state.find_field(field_handle);
        if (f && f->json_date && !std::isnan(*number))
            return wmbus::format_time(*number, *f->json_date);
    }
    
    if (!std::holds_alternative<std::string>(value))
        return {};

    return std::get<std::string>(value);
}

//*****************************************************************************

optional<float> Meter::get_numeric_field(wmbus::FieldHandle field_handle)
{
    if (!m_state.timestamp.time)
        return {};

    const wmbus::Value value = m_state.get_value(field_handle);
    if (!std::holds_alternative<double>(value))
        return {};

    const double number = std::get<double>(value);
    return std::isnan(number) ? optional<float>{} : optional<float>((float)number);
}

//*****************************************************************************

wmbus::FieldHandle Meter::register_field(const std::string& name)
{
    return m_state.register_field(name);
}

/******************************************************************************
 * Initializes periodic reception statistics monitoring.
 */
void Meter::setup()
{
    this->set_interval("statistics", 60 * 1000 /*ms*/, [this]()
    {
        this->update_statistics();
    });
}

/******************************************************************************
 * Detects extended reception gaps without modifying the
 * previously learned regular telegram period.
 */
void Meter::update_statistics()
{
    auto& stats  = m_statistics;
    auto& helper = m_statistics.m_helper;

    if (stats.state == ReceptionState::UNKNOWN
    ||  stats.state == ReceptionState::GAP_LARGE)
    {
        return;
    }

    const uint32_t elapsed_ms = millis() - helper.last_ts_ms;

    if (elapsed_ms >= 1000UL * 60 * 60 * 1000)  // 1000 hours
    {
        stats.state = ReceptionState::GAP_LARGE;
        return;
    }

    if ((stats.mean_period_ms > 0.0f)
    && (elapsed_ms >= 10.0f * stats.mean_period_ms))
    {
        stats.state = ReceptionState::GAP_SMALL;
        return;
    }

    if (elapsed_ms >= 24UL * 60 * 60 * 1000)    // 24 hours
    {
        stats.state = ReceptionState::GAP_SMALL;
        return;
    }
}

/******************************************************************************
 * Records a received telegram and updates its timing statistics.
 *
 * Reception gaps do not contribute to period estimation or
 * missing telegram counts.
 */
void Meter::update_telegram_received(const wmbus::TelegramInfo* info)
{
    uint32_t ts_ms = info->timestamp().ts_ms;
    const auto& rx_metrics = info->rx_metrics();

    auto& stats  = m_statistics;
    auto& helper = m_statistics.m_helper;

    stats.frame_type = info->frame_type();
    stats.meter_id   = info->meter_id();

    stats.noise_dbm = rx_metrics.radio.noise_dbm;
    stats.rssi_dbm  = rx_metrics.radio.rssi_dbm;
    stats.fei_hz    = (rx_metrics.radio.afc_on) 
        ? rx_metrics.radio.afc_hz
        : rx_metrics.radio.fei_hz;

    stats.cnt_telegrams++;

    // First: update the state based on elapsed time.
    update_statistics();
    update_fei();

    // Second: update the state based on current period.
    switch (stats.state)
    {
    case ReceptionState::UNKNOWN:
        {
            // First telegram establishes the reception timestamp.
            break;
        }

    case ReceptionState::RECEIVED:
        {
            stats.last_period_ms = ts_ms - helper.last_ts_ms;
            update_period();
            break;
        }

    case ReceptionState::GAP_SMALL:
    case ReceptionState::GAP_LARGE:
        {
            // Resume reception without evaluating the interrupted interval.
            helper.candidate_ms      = 0.0f;
            helper.candidate_samples = 0;
            break;
        }
    }

    // Every received telegram establishes a new reference timestamp.
    helper.last_ts_ms = ts_ms;
    stats.state = ReceptionState::RECEIVED;
}

/******************************************************************************
 * Updates the regular telegram period using a robust EMA.
 *
 * Significantly shorter intervals restart period estimation immediately.
 * Isolated longer deviations are ignored. Three consecutive similar
 * deviations establish a new regular reception period.
 *
 * Integer multiples of the expected period are interpreted as
 * missing telegrams and normalized before updating the EMA.
 */
void Meter::update_period()
{
    auto& stats  = m_statistics;
    auto& helper = m_statistics.m_helper;

    constexpr float   tolerance   = 0.20f;
    constexpr uint8_t max_samples = 8;
    constexpr uint8_t required_candidates = 3;

    const float period = static_cast<float>(stats.last_period_ms);

    if (stats.last_period_ms == 0)
        return;

    // Initialize the regular period with the first valid interval.
    if (stats.mean_period_ms <= 0.0f)
    {
        stats.mean_period_ms  = period;
        helper.period_samples = 1;
        return;
    }

    const float mean = stats.mean_period_ms;

    // A significantly shorter interval invalidates the previous estimate.
    if (period < mean * (1.0f - tolerance))
    {
        stats.mean_period_ms  = period;
        helper.period_samples = 1;

        helper.candidate_ms      = 0.0f;
        helper.candidate_samples = 0;
        return;
    }

    // Check for integer multiples of the regular period.
    const uint32_t multiple = static_cast<uint32_t>(std::round(period / mean));
    float normalized_period = period;

    if ((multiple >= 2)
    &&  (std::abs(period - multiple * mean) <= tolerance * multiple * mean))
    {
        stats.cnt_missed += multiple - 1;
        normalized_period = period / multiple;
    }

    // Accept regular intervals and recognized missing telegrams.
    if (std::abs(normalized_period - mean) <= tolerance * mean)
    {
        if (helper.period_samples < max_samples)
        {
            helper.period_samples++;
        }

        stats.mean_period_ms += (normalized_period - mean) 
                              / helper.period_samples;
    }

    if (std::abs(period - mean) > tolerance * mean)
    {
        // Collect consecutive intervals suggesting a longer regular period.
        if ((helper.candidate_samples == 0)
        ||  (std::abs(period - helper.candidate_ms) > tolerance * helper.candidate_ms))
        {
            helper.candidate_ms      = period;
            helper.candidate_samples = 1;
        }
        else
        {
            helper.candidate_samples++;

            helper.candidate_ms += (period - helper.candidate_ms)
                                 / helper.candidate_samples;
        }
    }
    else
    {
        helper.candidate_ms      = 0.0f;
        helper.candidate_samples = 0;
    }

    // Adopt the new period after three consistent observations.
    if (helper.candidate_samples >= required_candidates)
    {
        stats.mean_period_ms  = helper.candidate_ms;
        helper.period_samples = required_candidates;

        helper.candidate_ms      = 0.0f;
        helper.candidate_samples = 0;
    }
}

/******************************************************************************
 * Update FEI statistics using a valid received telegram.
 */
void Meter::update_fei()
{
    auto& stats  = m_statistics;
    const float value = stats.fei_hz;
    const float alpha = (stats.cnt_telegrams >= 16) 
        ? (1.0f / 16.0f) 
        : (1.0f / stats.cnt_telegrams)
        ;

    if (stats.cnt_telegrams <= 1)
    {
        stats.fei_mean_hz = value;
        stats.fei_dev_hz  = 0.0f;
    }
    else
    {
        stats.fei_mean_hz += alpha * (value - stats.fei_mean_hz);
        stats.fei_dev_hz  += alpha * 
            (fabsf(value - stats.fei_mean_hz) - stats.fei_dev_hz);
    }
}
//*****************************************************************************

std::string MeterStatistics::as_json(const char* name) const
{
    auto& helper = m_helper;

    JsonDocument doc;
    JsonObject root = doc.to<JsonObject>();

    root["type"]    = is_wmbus(frame_type) ? "wmbus.statistics" : "mbus.statistics";
    root["subtype"] = toString_SubType(frame_type);

    if (name)
        root["name"] = name;

    root["meter_id"] = wmbus::to_bcd(meter_id);

    if (is_wmbus(frame_type))
    {
        if (cnt_telegrams == 0)
        {
            root["noise_dbm"]   = nullptr;
            root["rssi_dbm"]    = nullptr;
            root["fei_hz"]      = nullptr;
            root["fei_mean_hz"] = nullptr;
            root["fei_dev_hz"]  = nullptr;
        }
        else
        {
            root["noise_dbm"]   = (int)noise_dbm;
            root["rssi_dbm"]    = (int)rssi_dbm;
            root["fei_hz"]      = (int)fei_hz;
            root["fei_mean_hz"] = (int)fei_mean_hz;
            root["fei_dev_hz"]  = (int)fei_dev_hz;
        }
    }

    root["cnt_telegrams"] = cnt_telegrams;
    root["cnt_missed"]    = cnt_missed;
    
    bool period_valid     = (helper.period_samples > 0);
    bool last_seen_valid  = false;

    switch (state)
    {
    case ReceptionState::GAP_SMALL:
        root["state"]   = "gap_small";
        last_seen_valid = true;
        break;

    case ReceptionState::GAP_LARGE:
        root["state"]   = "gap_large";
        last_seen_valid = false;
        break;
    
    case ReceptionState::RECEIVED:
        root["state"]   = "received";
        last_seen_valid = true;
        break;
    
    case ReceptionState::UNKNOWN:
    default:
        root["state"]   = "unknown";
        last_seen_valid = false;
        break;
    }

    if (last_seen_valid)
        root["last_seen_s"] = 0.001f * (millis() - helper.last_ts_ms);
    else
        root["last_seen_s"] = nullptr;

    if (period_valid)
    {
        root["last_period_s"] = 0.001f * last_period_ms;
        root["mean_period_s"] = 0.001f * mean_period_ms;
    }
    else
    {
        root["last_period_s"] = nullptr;
        root["mean_period_s"] = nullptr;
    }


    std::string out;
    serializeJson(doc, out);

    return out;
}

//*****************************************************************************
}}	// namespace esphome { namespace wmbus_meter {
//*****************************************************************************
