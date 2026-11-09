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
#pragma once
#include <array>
#include <optional>
#include <string>

#include "esphome/core/component.h"
#include "esphome/core/helpers.h"

#include "esphome/components/wmbus_radio/component.h"
#include "esphome/components/wmbus_common/meter.h"

//*****************************************************************************
namespace esphome { namespace wmbus_meter {
//*****************************************************************************

enum class ReceptionState : uint8_t
{
    UNKNOWN,        // No telegram received yet
    RECEIVED,       // Normal reception
    GAP_SMALL,      // Reception interrupted
    GAP_LARGE       // Elapsed time can no longer be determined reliably
};

/******************************************************************************
 * Internal state for reception period estimation.
 */
struct MeterStatisticsHelper
{
    uint32_t last_ts_ms        = 0;
    float    candidate_ms      = 0.0f;
    uint8_t  period_samples    = 0;
    uint8_t  candidate_samples = 0;
};

/******************************************************************************
 * Tracks the reception intervals of a single meter.
 */
struct MeterStatistics
{
    uint32_t meter_id         = 0;

    int8_t   noise_dbm        = 0;  // last noise floor in dBm
    int8_t   rssi_dbm         = 0;  // last RSSI in dBm
    
    int32_t  fei_hz           = 0;  // last frequency error indication in Hz
    float    fei_mean_hz      = 0;  // smoothed FEI in Hz
    float    fei_dev_hz       = 0;  // smoothed deviation of FEI in Hz

    size_t   cnt_telegrams    = 0;
    size_t   cnt_missed       = 0;

    uint32_t last_period_ms   = 0;
    float    mean_period_ms   = 0.0f;

    ReceptionState state = ReceptionState::UNKNOWN;

    std::string as_json(const char* name = nullptr) const;

private:
    friend class Meter;
    MeterStatisticsHelper m_helper;
};

//*****************************************************************************

class Meter : public Component
{
public:
    /**
     * A null spec is `type: auto`: the driver is detected 
     * from the first telegram.
     */
    void set_driver(const wmbus::DriverSpec* spec, 
                    uint32_t id, 
                    std::optional<std::array<uint8_t, 16>> key);
    void set_radio(wmbus_radio::Radio* radio);
    
    void dump_config() override;
    void setup() override;

    /**
     * Register for specific fields. Should be called by sensor 
     * at the setup phase.
     */
    wmbus::FieldHandle register_field(const std::string& name);

    /**
     * Accessors to received fields and some statistics
     */
    std::string get_id() const;
    std::string as_json();
    
    optional<std::string> get_string_field(std::string field_name);
    optional<float>       get_numeric_field(std::string field_name);

    optional<std::string> get_string_field(wmbus::FieldHandle field_handle);
    optional<float>       get_numeric_field(wmbus::FieldHandle field_handle);

    const MeterStatistics* statistics() const { return &m_statistics; }

    /**
     * Callback invoked for a successfully decoded telegram.
     * TelegramInfo is valid only during the callback invocation.
     */
    using OnTelegramCallback = void(wmbus::TelegramInfo*);
    void on_telegram(std::function<OnTelegramCallback>&& callback)
    {
        this->on_telegram_callback_manager.add(std::move(callback));
    }

protected:
    MeterStatistics         m_statistics;
    wmbus::MeterState       m_state;
    wmbus_radio::Radio*     m_radio;

    CallbackManager<OnTelegramCallback> on_telegram_callback_manager;

    virtual void handle_frame(wmbus_radio::Frame* frame);

    void update_fei();
    void update_statistics();
    void update_period();
    void update_telegram_received(const wmbus::TelegramInfo* info);
};

//*****************************************************************************
}}  // namespace esphome { namespace wmbus_meter {
//*****************************************************************************
