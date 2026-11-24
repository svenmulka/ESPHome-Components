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
#include "packet.h"

#include <cstring>
#include <ctime>

#include "decode3of6.h"
#include "esphome/components/json/json_util.h"
#include "esphome/core/alloc_helpers.h"
#include "esphome/core/helpers.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include "esphome/components/wmbus_common/records.h"

//*****************************************************************************
namespace esphome { namespace wmbus_radio {
//*****************************************************************************

static const char* TAG = "wmbus";

/******************************************************************************
 * Wireless M-Bus packet structure (EN 13757-4)
 *
 * C1 mode (Format A / Format B):
 *
 *   On air:
 *
 *     55 55 55 55     Preamble (example)
 *     54 3D           Common sync pattern
 *
 *   SX1276 FIFO starts here:
 *
 *     Offset  Size    Description
 *     ------  ----    ---------------------------------------
 *       0       1     54       C-mode signaling byte
 *       1       1     CD/3D    Frame format: CD=A, 3D=B
 *       2       1     LL       L-field (length)
 *       3       1     CC       C-field (control)
 *       4       2     MM MM    M-field (manufacturer)
 *       6       4     AA AA AA AA  Meter ID (BCD, LSB first)
 *      10       1     VV       Version
 *      11       1     TT       Device type / medium
 *      12       ...   CRC / CI-field / data (format-dependent)
 *
 *   The first 10 bytes starting at the L-field form the
 *   common link-layer header:
 *
 *     L C M M ID ID ID ID Version Type
 *
 *
 * Format A (C1A / T1A):
 *
 *   L = number of bytes AFTER the L-field, EXCLUDING all CRCs.
 *
 *   CRC layout:
 *     [10 data bytes][CRC16]
 *     [16 data bytes][CRC16]
 *     [16 data bytes][CRC16]
 *     ...
 *     [remaining data bytes][CRC16]
 *
 *   The first block includes the L-field itself.
 *
 *   Total decoded frame length (including L and all CRCs):
 *
 *     1 + L + 2 * (1 + ceil((L - 9) / 16))
 *
 *   The last CRC is omitted as an additional block if the
 *   remaining data length is exactly divisible by 16.
 *
 *
 * Format B (C1B):
 *
 *   L = number of bytes AFTER the L-field, INCLUDING CRCs.
 *
 *   CRC layout:
 *     [up to 126 bytes including L][CRC16]
 *     [remaining data bytes][CRC16]  (if applicable)
 *
 *   Total decoded frame length (including L and CRCs):
 *
 *     1 + L
 *
 *
 * T1 mode (Format A only):
 *
 *   On air, data is encoded using 3-out-of-6 coding.
 *   After decoding, the frame starts directly with L:
 *
 *     Offset  Size    Description
 *     ------  ----    ---------------------------------------
 *       0       1     LL       L-field
 *       1       1     CC       C-field
 *       2       2     MM MM    Manufacturer
 *       4       4     AA AA AA AA  Meter ID
 *       8       1     VV       Version
 *       9       1     TT       Device type
 *      10       2     CRC16    First block CRC
 *      12       ...   CI-field / data / further CRC blocks
 *
 *   The L-field follows Format A rules (CRCs excluded).
 *
 * Note:
 *   All lengths above refer to decoded bytes, not the
 *   number of encoded bytes transmitted over the air.
 */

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

const char* toString(LinkMode link_mode)
{
    switch (link_mode)
    {
    case LinkMode::C1:
        return "C1";
    case LinkMode::T1:
        return "T1";
    default:
        return "xx";
    }
}

//*****************************************************************************

const char* toString(BlockType type)
{
    switch (type)
    {
    case BlockType::A:
        return "A";
    case BlockType::B:
        return "B";
    default:
        return "x";
    }
}

//*****************************************************************************

static
uint16_t to_uint16(uint8_t v1, uint8_t v0)
{
    uint16_t val = ((uint16_t)v1 << 8) | ((uint16_t)v0);
    return val;
}

static
uint32_t to_uint32(uint8_t v3, uint8_t v2, uint8_t v1, uint8_t v0)
{
    uint32_t val = ((uint32_t)v3 << 24) 
                 | ((uint32_t)v2 << 16)
                 | ((uint32_t)v1 << 8 )
                 | ((uint32_t)v0      );
    return val;
}

//*****************************************************************************

bool FrameFormat::crc_ok(std::span<const uint8_t> data, std::span<const uint8_t, 2> crc_bytes)
{
    uint16_t calc  = esphome::crc16be(data.data(), data.size(), 0x0000, 0x3D65, false, true);
    uint16_t check = esphome::encode_uint16(crc_bytes[0], crc_bytes[1]);
    return (calc == check);
}

/******************************************************************************
 *
 */
bool FrameFormat::crc_ok(std::span<const uint8_t> data_crc)
{
    // Calculation of CRC incl. the CRC bytes returns the CRC-Residuum. 
    return 0xA366 == esphome::crc16be(
        data_crc.data(), data_crc.size(), 
        0x0000, 0x3D65, false, false
    );
}

//*****************************************************************************

bool FrameFormat::is_complete(std::span<const uint8_t> data) const
{
    return data.size() >= 11 && (data[1] == 0x44 || data[1] == 0x46);
}

//*****************************************************************************
namespace {
//*****************************************************************************

class FrameFormatA final : public FrameFormat
{
public:
    BlockType type() const override
    {
        return BlockType::A;
    }

    size_t frame_size(uint8_t l_field) const override
    {
        if (l_field == 0)
            return 0;
        const size_t nr_blocks = l_field < 26 ? 2 : (l_field - 26) / 16 + 3;
        return 1 + l_field + 2 * nr_blocks;
    }

    bool strip_crcs(std::vector<uint8_t>& payload) const override
    {
        const std::span<const uint8_t> bytes{ payload };
        const size_t len = bytes.size();
        if (len < 12)
            return false;

        /***
         * Check CRCs
         */
        // CRC for header block with 10 Bytes
        if (!crc_ok(bytes.first(10), bytes.subspan(10).first<2>()))
            return false;

        // CRC for 16 byte payload 
        size_t pos = 12;
        for (; pos + 18 <= len; pos += 18)
        {
            if (!crc_ok(bytes.subspan(pos, 16), bytes.subspan(pos + 16).first<2>()))
                return false;
        }

        // Optional CRC if Tail is present.
        const size_t tail = (pos + 2 < len) ? (len - 2 - pos) : 0;
        if (tail > 0 && !crc_ok(bytes.subspan(pos, tail), bytes.subspan(pos + tail).first<2>()))
            return false;

        /***
         * Remove CRC from payload
         */
        size_t out = 10;
        for (pos = 12; pos + 18 <= len; pos += 18)
        {
            memmove(payload.data() + out, payload.data() + pos, 16);
            out += 16;
        }
        memmove(payload.data() + out, payload.data() + pos, tail);

        out += tail;
        payload.resize(out);

        // remove LEN byte
        payload[0] = static_cast<uint8_t>(out - 1);
        return true;
    }

    /***
     * Check and strip the CRC
     * 
     * Returns CRC error mask
     * 0xFFFFFFFF   length error, packet to small
     * 0x00000001   first block
     * 0x00000002   second block
     * 0x80000000   tail block (optional)
     */
    uint32_t strip_crcs_with_info(std::vector<uint8_t>& payload) const override
    {
        uint32_t crc_err_idx  = 1;
        uint32_t crc_err_mask = 0;

        const std::span<const uint8_t> bytes{ payload };
        const size_t len = bytes.size();
        if (len < 12)
            return 0xFFFFFFFF;

        /***
         * Check CRCs
         */
        // CRC for header block with 10 Bytes
        if (!crc_ok(bytes.first(12)))
            crc_err_mask |= 1;

        // CRC for 16 byte payload 
        size_t pos = 12;
        for (; pos + 18 <= len; pos += 18)
        {
            if (!crc_ok(bytes.subspan(pos, 18)))
                crc_err_mask |= 1 << crc_err_idx;
            crc_err_idx++;
        }

        // Optional CRC if Tail is present.
        const size_t tail = (pos + 2 < len) ? (len - 2 - pos) : 0;
        if ((tail > 0) && !crc_ok(bytes.subspan(pos, tail + 2)))
            crc_err_mask |= 1 << 31;

        /***
         * Remove CRC from payload
         */
        size_t out = 10;
        for (pos = 12; pos + 18 <= len; pos += 18)
        {
            memmove(payload.data() + out, payload.data() + pos, 16);
            out += 16;
        }
        
        if (tail > 0)
        {
            memmove(payload.data() + out, payload.data() + pos, tail);
            out += tail;
        }

        payload.resize(out);

        // update LEN byte
        payload[0] = static_cast<uint8_t>(out - 1);
        return crc_err_mask;
    }
};

class FrameFormatB final : public FrameFormat
{
public:
    BlockType type() const override
    {
        return BlockType::B;
    }

    size_t frame_size(uint8_t l_field) const override
    {
        if (l_field == 0)
            return 0;
        return 1 + l_field;
    }

    bool strip_crcs(std::vector<uint8_t>& payload) const override
    {
        const std::span<const uint8_t> bytes{ payload };
        const size_t len = bytes.size();
        if (len < 12)
            return false;

        size_t crc1_pos, crc2_pos;
        if (len <= 128)
        {
            crc1_pos = len - 2;
            crc2_pos = 0;
        }
        else
        {
            crc1_pos = 126;
            crc2_pos = len - 2;
        }

        if (!crc_ok(bytes.first(crc1_pos), bytes.subspan(crc1_pos).first<2>()))
            return false;
        size_t out = crc1_pos;
        if (crc2_pos > 0)
        {
            const size_t from2 = crc1_pos + 2;
            if (!crc_ok(bytes.subspan(from2, crc2_pos - from2), bytes.subspan(crc2_pos).first<2>()))
                return false;
            memmove(payload.data() + out, payload.data() + from2, crc2_pos - from2);
            out += crc2_pos - from2;
        }
        payload.resize(out);
        payload[0] = static_cast<uint8_t>(out - 1);
        return true;
    }

    /***
     * Check and strip the CRC
     * 
     * Returns CRC error mask
     * 0xFFFFFFFF   length error, packet to small
     * 0x00000001   first block
     * 0x80000000   tail block (optional)
     */
    uint32_t strip_crcs_with_info(std::vector<uint8_t>& payload) const override
    {
        uint32_t crc_err_idx  = 0;
        uint32_t crc_err_mask = 0;

        const std::span<const uint8_t> bytes{ payload };
        const size_t len = bytes.size();
        if (len < 12)
            return 0xFFFFFFFF;

        size_t crc1_pos, crc2_pos;
        if (len <= 128)
        {
            crc1_pos = len - 2;
            crc2_pos = 0;
        }
        else
        {
            crc1_pos = 126;
            crc2_pos = len - 2;
        }

        if (!crc_ok(bytes.first(crc1_pos + 2)))
            crc_err_mask |= 1;

        size_t out = crc1_pos;
        if (crc2_pos > 0)
        {
            const size_t from2 = crc1_pos + 2;
            if (!crc_ok(bytes.subspan(from2, crc2_pos - from2), bytes.subspan(crc2_pos).first<2>()))
                crc_err_mask |= 1 << 31;
            memmove(payload.data() + out, payload.data() + from2, crc2_pos - from2);
            out += crc2_pos - from2;
        }
        payload.resize(out);
        payload[0] = static_cast<uint8_t>(out - 1);
        return crc_err_mask;
    }
};

class ModeC1Handler final : public LinkModeHandler
{
public:
    static constexpr uint8_t MARK = 0x54;
    static constexpr uint8_t BLOCK_A_MARK = 0xCD;
    static constexpr uint8_t BLOCK_B_MARK = 0x3D;
    static constexpr size_t  MARKS_LEN = 2;

    LinkMode mode() const override
    {
        return LinkMode::C1;
    }

    BlockType detect_block_type(std::span<const uint8_t> head) const override
    {
        if (head.size() >= MARKS_LEN && head[0] == MARK)
        {
            if (head[1] == BLOCK_A_MARK)
                return BlockType::A;
            if (head[1] == BLOCK_B_MARK)
                return BlockType::B;
        }
        return BlockType::UNKNOWN;
    }

    uint8_t extract_l_field(std::span<const uint8_t> head) const override
    {
        return head.size() > MARKS_LEN ? head[MARKS_LEN] : 0;
    }

    size_t wire_size(size_t frame_size) const override
    {
        return MARKS_LEN + frame_size;
    }

    /***
     * Extract payload from encoded packet.
     * The payload starts with L-field.
     * For C1 mode the markers 54 CD or 54 3D are removed.
     */
    bool decode_payload(std::vector<uint8_t>& data) const override
    {
        if (data.size() < MARKS_LEN)
            return false;
        data.erase(data.begin(), data.begin() + MARKS_LEN);
        return true;
    }
};

class ModeT1Handler final : public LinkModeHandler
{
public:
    LinkMode mode() const override
    {
        return LinkMode::T1;
    }

    BlockType detect_block_type(std::span<const uint8_t> /*head*/) const override
    {
        return BlockType::A;
    }

    uint8_t extract_l_field(std::span<const uint8_t> head) const override
    {
        auto decoded = decode3of6(head);
        return (decoded && !decoded->empty()) ? (*decoded)[0] : 0;
    }

    size_t wire_size(size_t frame_size) const override
    {
        return encoded_size(frame_size);
    }

    /***
     * Extract payload from encoded packet.
     * The payload starts with L-field.
     */
    bool decode_payload(std::vector<uint8_t>& data) const override
    {
        auto decoded = decode3of6(data);
        if (!decoded)
            return false;
        data = std::move(*decoded);
        return true;
    }
};

//*****************************************************************************
}  // namespace
//*****************************************************************************

const FrameFormat* FrameFormat::create(BlockType type)
{
    switch (type)
    {
    case BlockType::A:
    {
        static const FrameFormatA format_a;
        return &format_a;
    }
    case BlockType::B:
    {
        static const FrameFormatB format_b;
        return &format_b;
    }
    default:
        return nullptr;
    }
}

//*****************************************************************************

const LinkModeHandler* LinkModeHandler::create(std::span<const uint8_t> initial_bytes)
{
    if (initial_bytes.empty())
        return nullptr;

    if (initial_bytes[0] == ModeC1Handler::MARK)
    {
        static const ModeC1Handler c1_handler;
        return &c1_handler;
    }
    static const ModeT1Handler t1_handler;
    return &t1_handler;
}

//*****************************************************************************

Packet::Packet()
{
}

//*****************************************************************************

const std::vector<uint8_t>& Packet::get_raw_data() const
{
    return m_data;
}

//*****************************************************************************

std::string Packet::as_hex()
{
    return format_hex(m_data);
}

//*****************************************************************************

std::span<uint8_t> Packet::head()
{
    if (m_data.size() < HEAD_SIZE)
        m_data.resize(HEAD_SIZE);

    return std::span(m_data).first(HEAD_SIZE);
}

//*****************************************************************************

std::span<uint8_t> Packet::rest()
{
    const auto head = this->head();
    m_status = 1;

    m_mode_handler = LinkModeHandler::create(head);
    if (!m_mode_handler)
        return {};

    m_status = 2;
    m_link_mode  = m_mode_handler->mode();
    m_block_type = m_mode_handler->detect_block_type(head);
    if (m_block_type == BlockType::UNKNOWN)
        return {};

    m_status = 3;
    m_format = FrameFormat::create(m_block_type);
    if (!m_format)
        return {};

    m_status = 4;
    const uint8_t l_field = m_mode_handler->extract_l_field(head);
    if (l_field == 0)
        return {};

    m_status = 5;
    const size_t frame_bytes = m_format->frame_size(l_field);
    const size_t total_wire_bytes = m_mode_handler->wire_size(frame_bytes);
    if (total_wire_bytes < HEAD_SIZE)
        return {};

    m_status = 6;
    m_data.resize(total_wire_bytes);
    return std::span(m_data).subspan(HEAD_SIZE);
}

/******************************************************************************
 * Keep expected_size() for callers that may want it, but RAW-only path below
 * does not require it.
 */
size_t Packet::expected_size()
{
    if (m_data.size() < HEADER_SIZE) 
        return 0;

    if (m_expected_size)
        return m_expected_size;

    if (!parse_header())
        return 0;

    return m_expected_size;
}

/******************************************************************************
 * Parse header of packet.
 * The packet must start with C1 mode marker 0x54 or with T1 mode data.
 * In T1 mode the data must be decoded from 6bit to 4bit. For that we 
 * decode 15 bytes which gets 10 bytes payload.
 */
bool Packet::parse_header()
{
    using Address = wmbus::Address;

    if (m_data.size() < HEADER_SIZE)
        return false;

    std::vector<uint8_t> header(m_data.begin(), m_data.begin() + HEADER_SIZE);

    m_mode_handler = LinkModeHandler::create(header);
    if (!m_mode_handler)
        return false;

    m_link_mode  = m_mode_handler->mode();
    m_block_type = m_mode_handler->detect_block_type(header);
    if (m_block_type == BlockType::UNKNOWN)
        return false;

    m_format = FrameFormat::create(m_block_type);
    if (!m_format)
        return false;

    m_header.header_decoded = m_mode_handler->decode_payload(header);
    if (!m_header.header_decoded)
        return false;

    // offset / size / field
    // 0    1   L
    // 1    1   C
    // 2    2   mfct
    // 4    4   address
    // 8    1   version
    // 9    1   type
    m_header.l_field = header[0];
    m_header.c_field = header[1];
    m_header.m_field = to_uint16(header[2], header[3]);
    m_header.a_field = to_uint32(header[4], header[5], header[6], header[7]);
    m_header.v_field = header[8];
    m_header.t_field = header[9];

    std::span<const uint8_t> data = header;
    m_header.dll_address = Address::parse(data.subspan(2).first<8>());

    if (m_header.l_field == 0)
        return false;
    
    if ((m_header.c_field != 0x44) && (m_header.c_field != 0x46))
        return false;

    const size_t frame_bytes = m_format->frame_size(m_header.l_field);
    const size_t total_wire_bytes = m_mode_handler->wire_size(frame_bytes);
    if (total_wire_bytes < HEAD_SIZE)
        return false;

    m_expected_size = total_wire_bytes;

    return true;
}

//*****************************************************************************

std::optional<Frame> Packet::convert_to_frame()
{
    std::vector<uint8_t> f_data = m_data;

    ESP_LOGD(TAG, "Try to make frame from packet %s%s of size %zu", 
        toString(m_link_mode),
        toString(m_block_type), 
        m_data.size());

    m_status = 7;
    size_t expected = expected_size();
    if (!expected || !m_mode_handler || !m_format)
    {
        ESP_LOGD(TAG, "Dropped a packet of %zu bytes: decode header failed", 
            f_data.size());
        return {};
    }

    m_status = 8;
    if (expected > f_data.size())
    {
        ESP_LOGD(TAG, "Dropped a packet of %zu bytes: packet size to small, expected %d bytes", 
            f_data.size(), expected);
        return {};
    }

    // shrink to expected size
    f_data.resize(expected);

    m_status = 9;
    if (!m_mode_handler->decode_payload(f_data))
    {
        ESP_LOGD(TAG, "Dropped a packet of %zu bytes: decode payload failed", 
            f_data.size());
        return {};
    }

    m_status = 10;
    uint32_t mask = m_format->strip_crcs_with_info(f_data);
    if (mask)
    {
        ESP_LOGD(TAG, "Dropped a packet of %zu bytes: bad CRC (mask %08x)", f_data.size(), (int)mask);
        return {};
    }

    m_status = 11;
    if (!m_format->is_complete(f_data))
    {
        ESP_LOGD(TAG, "Dropped a packet of %zu bytes: not a complete wM-Bus frame", 
            f_data.size());
        return {};
    }

    m_status = 12;
    return Frame(
        std::move(f_data), 
        m_link_mode, m_block_type, 
        m_timestamp, m_header, m_rx_metrics
        );
}

//*****************************************************************************

Frame::Frame(std::vector<uint8_t> data, 
    LinkMode lm, BlockType bt, 
    const Timestamp&    timestamp, 
    const FrameHeader&  header,
    const RxMetrics&    rx_metrics
)
: m_data(std::move(data))
, m_link_mode(lm), m_block_type(bt)
, m_timestamp(timestamp)
, m_header(header)
, m_rx_metrics(rx_metrics)
{
    wmbus::Telegram telegram;
    if (telegram.parse_envelope(as_raw()))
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
    return format_hex(m_data);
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

    output += toString(m_link_mode);            // size 2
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
        ? str_sprintf("%08x", (unsigned)address->id)
        : "";
}

//*****************************************************************************

std::string Frame::as_json() const
{
    using namespace wmbus;

    JsonDocument doc;
    JsonObject root = doc.to<JsonObject>();

    root["type"] = "radio.frame";

    if (m_timestamp.time.has_value())
    {
        root["timestamp"] = format_time(
            (double)*m_timestamp.time, 
            TimeFormat::TimestampUTC
        );
    }

    root["ts_ms"]      = m_timestamp.ts_ms;
    root["noise_dbm"]  = (int)m_rx_metrics.radio.noise_dbm;
    root["rssi_dbm"]   = (int)m_rx_metrics.radio.rssi_dbm;
    root["lna_db"]     = (int)m_rx_metrics.radio.lna_db;
    root["afc_valid"]  = m_rx_metrics.radio.afc_valid;
    root["afc_hz"]     = m_rx_metrics.radio.afc_hz;
    root["fei_hz"]     = m_rx_metrics.radio.fei_hz;
    root["fei_dev_hz"] = m_rx_metrics.radio.fei_dev_hz;
    root["fei_cnt"]    = m_rx_metrics.radio.fei_cnt;
    root["irq"]        = to_bcd(m_rx_metrics.radio.irq);

    root["mode"] = std::string(toString(m_link_mode))
                 + std::string(toString(m_block_type));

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

std::string Packet::as_json() const
{
    using namespace wmbus;

    JsonDocument doc;
    JsonObject root = doc.to<JsonObject>();

    root["type"] = "radio.packet";

    if (m_timestamp.time.has_value())
    {
        root["timestamp"] = format_time(
            (double)*m_timestamp.time, 
            TimeFormat::TimestampUTC
        );
    }

    root["ts_ms"]     = m_timestamp.ts_ms;
    
    root["noise_dbm"]  = (int)m_rx_metrics.radio.noise_dbm;
    root["rssi_dbm"]   = (int)m_rx_metrics.radio.rssi_dbm;
    root["lna_db"]     = (int)m_rx_metrics.radio.lna_db;
    root["afc_valid"]  = m_rx_metrics.radio.afc_valid;
    root["afc_hz"]     = m_rx_metrics.radio.afc_hz;
    root["fei_hz"]     = m_rx_metrics.radio.fei_hz;
    root["fei_dev_hz"] = m_rx_metrics.radio.fei_dev_hz;
    root["fei_cnt"]    = m_rx_metrics.radio.fei_cnt;
    
    root["fei_0"]  = m_rx_metrics.radio.fei_[0];
    root["fei_1"]  = m_rx_metrics.radio.fei_[1];
    root["fei_2"]  = m_rx_metrics.radio.fei_[2];
    root["fei_3"]  = m_rx_metrics.radio.fei_[3];
    root["fei_4"]  = m_rx_metrics.radio.fei_[4];
    root["fei_5"]  = m_rx_metrics.radio.fei_[5];
    root["fei_6"]  = m_rx_metrics.radio.fei_[6];
    root["fei_7"]  = m_rx_metrics.radio.fei_[7];

    root["irq"]    = to_bcd(m_rx_metrics.radio.irq);
    root["status"] = m_status;
    root["mode"]   = std::string(toString(m_link_mode))
                   + std::string(toString(m_block_type));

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
}}  // namespace esphome { namespace wmbus_radio {
//*****************************************************************************
