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
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "esphome/core/helpers.h"
#include "esphome/components/wmbus_common/telegram.h"

//*****************************************************************************
namespace esphome { namespace wmbus_radio {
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

    uint8_t  l_field = 0;
    uint8_t  c_field = 0;
    uint16_t m_field = 0;
    uint32_t a_field = 0;
    uint8_t  v_field = 0;
    uint8_t  t_field = 0;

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

enum class LinkMode
{
    UNKNOWN = 0, C1, T1
};

enum class BlockType
{
    UNKNOWN = 0, A, B
};

const char* toString(LinkMode link_mode);
const char* toString(BlockType type);

//*****************************************************************************

class FrameFormat
{
public:
    static const FrameFormat* create(BlockType type);
    virtual ~FrameFormat() = default;

    virtual BlockType type() const = 0;
    virtual size_t    frame_size(uint8_t l_field) const = 0;
    virtual bool      strip_crcs(std::vector<uint8_t>& payload) const = 0;
    virtual uint32_t  strip_crcs_with_info(std::vector<uint8_t>& payload) const = 0;
    virtual bool      is_complete(std::span<const uint8_t> data) const;

protected:
    static bool crc_ok(std::span<const uint8_t> data, std::span<const uint8_t, 2> crc_bytes);
    static bool crc_ok(std::span<const uint8_t> data_crc);
};

//*****************************************************************************

class LinkModeHandler
{
public:
    static const LinkModeHandler* create(std::span<const uint8_t> initial_bytes);
    virtual ~LinkModeHandler() = default;

    virtual LinkMode  mode() const = 0;
    virtual BlockType detect_block_type(std::span<const uint8_t> head) const = 0;
    virtual uint8_t   extract_l_field(std::span<const uint8_t> head) const = 0;
    virtual size_t    wire_size(size_t frame_size) const = 0;
    virtual bool      decode_payload(std::vector<uint8_t>& data) const = 0;
};

/******************************************************************************
 * Contains a valid frame received from radio.
 */
struct Frame
{
    friend class Packet;

public:
    Frame(std::vector<uint8_t> data, 
        LinkMode lm, BlockType bt, 
        const Timestamp&    timestamp, 
        const FrameHeader&  header,
        const RxMetrics&    rx_metrics
    );

    const Timestamp&   timestamp()  const { return m_timestamp;  }
    const RxMetrics&   rx_metrics() const { return m_rx_metrics; }
    const FrameHeader& header()     const { return m_header;     }

    LinkMode  link_mode()  const { return m_link_mode;  }
    BlockType block_type() const { return m_block_type; }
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

    LinkMode    m_link_mode;
    BlockType   m_block_type;

    Timestamp   m_timestamp;
    FrameHeader m_header;
    RxMetrics   m_rx_metrics;

    uint8_t     m_frame_handlers_count = 0;
};

/******************************************************************************
 * Contains the raw frame received from radio.
 */
struct Packet
{
    friend class Radio;
    friend class Transceiver;

public:
    static constexpr size_t HEAD_SIZE = 3;    // up to 3 bytes needed to decode L field
    static constexpr size_t HEADER_SIZE = 15; // up to 15 bytes needed to decode complete header

    Packet();

    const Timestamp&   timestamp()  const { return m_timestamp;  }
    const RxMetrics&   rx_metrics() const { return m_rx_metrics; }
    const FrameHeader& header()     const { return m_header;     }

    int32_t   status()     const { return m_status;     }
    LinkMode  link_mode()  const { return m_link_mode;  }
    BlockType block_type() const { return m_block_type; }
    int8_t    rssi_dbm()   const { return m_rx_metrics.radio.rssi_dbm; }

    std::string as_hex();
    std::string as_json() const;

    // Get the head of packet as writable span.
    std::span<uint8_t> head();

    // Empty when the head does not start a valid packet
    std::span<uint8_t> rest();

    // Get the RAW data.
    const std::vector<uint8_t>& get_raw_data() const;

    // Keep expected_size() for callers that may want it.
    size_t expected_size();

    // Parse header only to get Meter-Id
    bool parse_header();

    // Convert the packet to a fram.
    std::optional<Frame> convert_to_frame();

protected:
    std::vector<uint8_t> m_data;
    size_t m_expected_size = 0;

    int32_t     m_status     = 0;
    LinkMode    m_link_mode  = LinkMode::UNKNOWN;
    BlockType   m_block_type = BlockType::UNKNOWN;

    Timestamp   m_timestamp;
    FrameHeader m_header;
    RxMetrics   m_rx_metrics;

    const LinkModeHandler* m_mode_handler{ nullptr };
    const FrameFormat*     m_format{ nullptr };
};

//*****************************************************************************
}}  // namespace esphome { namespace wmbus_radio {
//*****************************************************************************
