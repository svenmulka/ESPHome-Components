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
#pragma once
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "esphome/core/helpers.h"
#include "esphome/core/automation.h"
#include "frame_type.h"
#include "telegram.h"

//*****************************************************************************
namespace wmbus {
/******************************************************************************
 * Packet reception timestamps.
 * 
 * All timestamps are monotonic microseconds since boot.
 * A timestamp of zero indicates that the event has not occurred.
 */
struct RxTime
{
    int64_t started_us   = 0;   // First operation to receive the packet
    int64_t completed_us = 0;   // Last packet byte successfully read
    int64_t finalized_us = 0;   // Reception finished, including errors or timeout
};

/******************************************************************************
 * Radio register snapshot.
 *
 * Raw register values ​​are read and converted into meaningful units.
 */
struct RadioMetrics
{
    int64_t  sampled_us = 0;    // Timestamp of the register snapshot

    int8_t   noise_dbm  = 0;    // Noise floor in dBm
    int8_t   rssi_dbm   = 0;    // RSSI in dBm
    int8_t   lna_db     = 0;    // LNA gain in dB

    bool     afc_on     = true; // if true, then use AFC as FEI indication
    bool     afc_valid  = false;// signals successfully AFC
    float    afc_hz     = 0;    // AFC in Hz
    float    fei_hz     = 0;    // mean of FEI in Hz
    float    fei_dev_hz = 0;    // deviation of FEI in Hz
    uint8_t  fei_cnt    = 0;    // number of FEI measurements per packet
    float    fei_[8]    = {0};  // first 8 FEI samples in Hz

    uint16_t irq        = 0;    // RegIrqFlags1 (0x3E) : bits 15..8
                                // RegIrqFlags2 (0x3F) : bits  7..0
};

/******************************************************************************
 * Receive metrics for an SX1276 radio packet.
 */
struct RxMetrics
{
    RxTime       time;  // Packet reception timestamps.
    RadioMetrics radio; // Radio register snapshot.
};

/******************************************************************************
 * Reception time sampled when the radio FIFO becomes readable.
 */
struct Timestamp
{
    uint32_t              ts_ms = 0;    // ms since system boot time
    std::optional<time_t> time;

    Timestamp& sample_time();
};

/******************************************************************************
 * Optional decoded header information, e.g. address field.
 */
struct FrameHeader
{
    using Address = wmbus::Address;

    bool header_decoded = false;

    std::optional<Address> dll_address;
    std::optional<Address> ell_address;
    std::optional<Address> tpl_address;

    const Address* sender() const
    {
        if (header_decoded)
        {
            if (tpl_address)
                return &*tpl_address;

            if (ell_address)
                return &*ell_address;

            if (dll_address)
                return &*dll_address;
        }
        return nullptr;
    }
};

/******************************************************************************
 * Convert a 32 bit value in a BCD coded string with 8 characters. 
 */
inline
std::string to_bcd(uint32_t bcd_val)
{
    char buf[9];
    snprintf(buf, sizeof(buf), "%08x", (unsigned)bcd_val);
    return buf;
}

/******************************************************************************
 * Convert a 16 bit value in a BCD coded string with 4 characters. 
 */
inline
std::string to_bcd(uint16_t bcd_val)
{
    char buf[5];
    snprintf(buf, sizeof(buf), "%04x", (unsigned)bcd_val);
    return buf;
}

//*****************************************************************************

inline
uint16_t to_uint16(uint8_t v1, uint8_t v0)
{
    uint16_t val = ((uint16_t)v1 << 8) | ((uint16_t)v0);
    return val;
}

inline
uint32_t to_uint32(uint8_t v3, uint8_t v2, uint8_t v1, uint8_t v0)
{
    uint32_t val = ((uint32_t)v3 << 24) 
                 | ((uint32_t)v2 << 16)
                 | ((uint32_t)v1 << 8 )
                 | ((uint32_t)v0      );
    return val;
}

/******************************************************************************
 * Contains a valid frame received from wM-Bus radio or M-Bus UART
 */
class Frame
{
public:
    Frame(std::vector<uint8_t> data, 
        FrameType        frame_type, 
        const Timestamp& timestamp, 
        const RxMetrics& rx_metrics = {}
    );

    const Timestamp&   timestamp()  const { return m_timestamp;  }
    const RxMetrics&   rx_metrics() const { return m_rx_metrics; }
    const FrameHeader& header()     const { return m_header;     }

    FrameType frame_type() const { return m_frame_type; }
    int8_t    rssi_dbm()   const { return m_rx_metrics.radio.rssi_dbm; }

    std::vector<uint8_t>& data();
    std::span<const uint8_t> as_raw() const;
    std::string as_hex();
    std::string as_rtlwmbus();
    std::string meter_id() const;
    std::string as_json() const;

    void mark_as_handled();
    uint8_t frame_handlers_count();

protected:
    std::vector<uint8_t> m_data;

    FrameType   m_frame_type = FrameType::Unknown;
    Timestamp   m_timestamp;
    FrameHeader m_header;
    RxMetrics   m_rx_metrics;

    uint8_t     m_frame_handlers_count = 0;
};

/******************************************************************************
 * Provides validated M-Bus and wM-Bus frames to registered consumers.
 */
class FrameSource
{
public:
    using FrameCallback = void(wmbus::Frame*);

    virtual ~FrameSource() = default;

    // Registers a callback for received frames.
    void on_frame(std::function<FrameCallback> callback)
    {
        m_on_frame_callbacks.add(std::move(callback));
    }

protected:
    // Notifies all registered consumers about a received frame.
    void publish_frame(wmbus::Frame* frame)
    {
        m_on_frame_callbacks.call(frame);
    }

private:
    esphome::CallbackManager<FrameCallback> m_on_frame_callbacks;
};

/******************************************************************************
 * Triggers an automation when a wM-Bus / M-Bus frame is received.
 * Exposes received frames as an ESPHome automation trigger.
 */
class FrameTrigger : public esphome::Trigger<wmbus::Frame*>
{
public:
    explicit FrameTrigger(wmbus::FrameSource* source, bool mark_handled)
    {
        source->on_frame([this, mark_handled](wmbus::Frame* frame)
        {
            this->trigger(frame);

            if (mark_handled)
                frame->mark_as_handled();
        });
    }
};

//*****************************************************************************
}  // namespace wmbus {
//*****************************************************************************
