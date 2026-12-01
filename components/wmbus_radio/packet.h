/******************************************************************************
 * Modified by Ingenieurbüro Sven Mulka
 * Changes:
 * 09.11.26 SM Hold RX metrics per packet / frame / telegram
 *             Hold RX metrics per meter
 *             Handle packets direct by transceiver.
 * 26.11.26 SM Separate Frame and Metrics from packet, 
 *             move it to wmbus_common/frame.h/.cpp 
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
#include "components/wmbus_common/telegram.h"
#include "components/wmbus_common/frame.h"

//*****************************************************************************
namespace esphome { namespace wmbus_radio {
//*****************************************************************************

using wmbus::RxTime;
using wmbus::RadioMetrics;
using wmbus::RxMetrics;
using wmbus::Timestamp;
using wmbus::FrameHeader;
using wmbus::Frame;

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
    std::optional<wmbus::Frame> convert_to_frame();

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
