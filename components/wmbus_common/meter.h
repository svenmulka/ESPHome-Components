/******************************************************************************
 * Modified by Ingenieurbüro Sven Mulka
 * Changes:
 * 24.10.26 SM  Reformatting the code
 *              Separate TelegramInfo from MeterState
 * 09.11.26 SM  Hold RX metrics per packet / frame / telegram
 *              Hold RX metrics per meter
 *              Handle packets direct by transceiver.
 * 28.11.26 SM  Split MeterState constructor in separate setters for driver,
 *              meter_id, key and any_key.
 * 
 * TODO: Add more comments and hints of implementation.
 ******************************************************************************
 */
#pragma once

#include <cstdint>
#include <ctime>
#include <limits>
#include <span>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "records.h"
#include "telegram.h"
#include "frame.h"
#include "wmbusmeters_generated/registry.h"

//*****************************************************************************
namespace wmbus {
//*****************************************************************************
// Factor from one unit of an Any* range to the field's unit.
struct RangeFactor
{
    VifSpan range;
    double  factor;
};

//*****************************************************************************

enum class TestBit   : uint8_t { Set, NotSet };
enum class MapType   : uint8_t { BitToString, IndexToString, DecimalsToString };
enum class FieldKind : uint8_t { Numeric, Text };
enum class TextForm  : uint8_t { Hex, Readable, Reversed, Date, DateTime };

// JSON prints it as null.
inline constexpr double NOT_A_NUMBER = std::numeric_limits<double>::quiet_NaN();

// monostate: not filled yet.
using Value = std::variant<std::monostate, double, std::string>;

enum class VifScaling    : uint8_t { Auto, None };
enum class DifSignedness : uint8_t { Signed, Unsigned };

// What an ixml grammar is matched against.
enum class MatchScope : uint8_t { Entry, Payload, Frame };

enum class DVEntryCounterType : uint8_t { STORAGE_COUNTER, TARIFF_COUNTER, SUBUNIT_COUNTER };

enum class StatusRole : uint8_t
{
    None,
    Holds,    // assembled with "OK", the injected texts and the decoding errors
    Injects,  // folded into the Holds field
};

struct CounterRange
{
    int16_t from;
    int16_t to;

    constexpr bool contains(int32_t nr) const { return nr >= from && nr <= to; }
};

using MaybeRange = std::optional<CounterRange>;

//*****************************************************************************
// "Unconstrained" lives in the value: Any, an empty list, an empty range.

struct MatcherSpec
{
    const char* dif_vif_key;  // "" when not matching on a key
    // Required; without any_combinable also the only ones allowed.
    std::span<const VifSpan> combinables;
    bool        any_combinable;
    MeasurementType measurement_type;
    std::span<const VifSpan> vif_ranges;
    MaybeRange  storage;
    MaybeRange  tariff;
    MaybeRange  subunit;  // always set: upstream has no AnySubunitNr
    uint8_t     index_nr;
    bool        active;

    bool matches(const Record& e) const;
    // A status field's fallback: ignores combinables and subunit, as upstream does.
    bool matches_loosely(const Record& e) const;

private:
    bool vif_listed(uint16_t vif) const;
    bool combinable_listed(uint16_t raw) const;
};

//*****************************************************************************

struct LookupMap
{
    uint64_t    from;
    const char* to;
    TestBit     test;
};

//*****************************************************************************

struct LookupRule
{
    const char* name;
    MapType     type;
    uint64_t    mask;  // never 0: codegen fills in the bits of the map
    const char* default_message;
    std::span<const LookupMap> map;
    uint8_t     pre_shift_right{ 0 };

    std::string to_string(uint64_t bits) const;

private:
    std::string bit_to_string(uint64_t bits) const;
    std::string index_to_string(uint64_t bits) const;
    std::string decimals_to_string(uint64_t bits) const;
};

struct LookupSpec
{
    std::span<const LookupRule> rules;

    Status translate(uint64_t bits) const;
};

struct MeterState;

enum class Result : uint8_t
{
    NotForThisMeter,
    NotDecoded,  // see last_error
    Ok,
};

// A `calculate` formula compiled to C++; `dve` is null for a field without a matcher.
typedef double (*CalculateFn)(const MeterState& state, const Record* dve);

// transform_payload = tpl_aes_cbc_iv,offset,length,tpl_acc_offset
struct PayloadTransform
{
    uint16_t offset;
    uint16_t length;
    uint16_t tpl_acc_offset;
};

//*****************************************************************************

struct FieldSpec
{
    // Do not change the order of the elements.

    const char*     name;           // unit suffix included: "total_m3"
    FieldKind       kind;
    VifScaling      vif_scaling;
    DifSignedness   dif_signedness;
    StatusRole      status_role;
    bool            include_tpl_status;
    double          scale;          // force_scale times the matcher-unit-to-field-unit factor
    std::span<const RangeFactor> any_factors;
    std::optional<double> null_value;
    MatcherSpec     matcher;
    bool            extract_all_matches;  // index_nr does not apply
    const LookupSpec* lookup;
    bool            date_record;    // numeric, in seconds since the epoch
    std::optional<TimeFormat> json_date;
    TextForm        text_form;
    CalculateFn     calculate;
    uint16_t        slot;           // index into MeterState::values
};

/******************************************************************************
 * Identifies a registered value in the compact MeterState storage.
 *
 * The handle remains valid as long as the field mapping is unchanged.
 */
struct FieldHandle
{
    enum : uint16_t
    {
        Driver    = 0xFFFB,
        Media     = 0xFFFC,
        RssiDbm   = 0xFFFD,
        Timestamp = 0xFFFE,
        Invalid   = 0xFFFF
    };

    uint16_t index = Invalid;

    bool valid() const
    {
        return index != Invalid;
    }
};

//*****************************************************************************
// An XMQ field whose ixml grammar derives records for the fields to match.
struct DecoderSpec
{
    const char*         name;
    const IxmlGrammar*  grammar;
    MatchScope          scope;
    MatcherSpec         matcher;                // Entry: the records the grammar runs over
    std::optional<PayloadTransform> transform;  // Payload: a slice decrypted first
    bool                required;               // a payload the grammar turns down is a decoding error

    // Decrypts a slice of the payload in place; returns the new content length.
    std::optional<size_t> transform_payload(Key& key, Telegram& t, std::span<uint8_t> content) const;
    void note_decoding_error(Telegram& t) const;
};

//*****************************************************************************
// XMQ's `*` in an mvt's version or type.
constexpr uint8_t DETECT_ANY = 0xff;

/**
 * One `detect { mvt = APA, 05, 06 }` line; also the identity read out of a frame.
 */
struct DetectSpec
{
    /*** Do not change the order of the elements. ***/

    uint16_t mfct;
    uint8_t  version;
    uint8_t  type;

    std::string as_mvt() const;
};

//*****************************************************************************

struct DriverSpec
{
    /*** Do not change the order of the elements. ***/
    
    const char*                     name;
    std::span<const DetectSpec>     detect;
    std::span<const FieldSpec>      fields;
    std::span<const DecoderSpec>    decoders;
    uint16_t                        value_slots;
    std::span<const std::span<const uint8_t>> compact_formats;
    const LookupSpec*               tpl_status = nullptr;         // null when no field includes it
    std::optional<PayloadQuirk>     payload_quirk;
    const char*                     force_media_type = nullptr;   // null: the telegram names the media
};

/******************************************************************************
 * Holds the decoded fields of a single wM-Bus telegram.
 *
 * The data is retained only until the deferred telegram
 * callback has completed.
 */
struct TelegramInfo
{
    friend struct MeterState;
    using Timestamp = wmbus::Timestamp;
    using RxMetrics = wmbus::RxMetrics;
    using FrameType = wmbus::FrameType;

    // Serializes the fields present in this telegram.
    std::string as_json() const;

    // Returns the underlined frame type.
    FrameType frame_type() const { return m_frame_type; }

    // Returns the timestamp of this telegram.
    const Timestamp& timestamp()  const { return m_timestamp;  }
    const RxMetrics& rx_metrics() const { return m_rx_metrics; }

    // Returns the received signal strength in dBm.
    int8_t rssi_dbm() const { return m_rx_metrics.radio.rssi_dbm; }

    uint32_t meter_id()       const { return m_meter_id; }
    const char* driver_name() const { return m_driver_name; }
    const char* media_type()  const { return m_media_type; }

protected:
    // Type of received frame incl. subtypes like LinkMode, BlockType.
    FrameType m_frame_type = FrameType::Unknown;

    // Timestamp of this telegram; empty until system time is unknown.
    Timestamp m_timestamp;

    // RX metrics of this telegram
    RxMetrics m_rx_metrics;

    // Name of driver
    const char* m_driver_name = nullptr;

    // Media type
    const char* m_media_type = nullptr;

    // Meter ID as BCD code
    uint32_t m_meter_id = 0;

    // signals the flying insertion of a new field
    bool m_in_progress = false;

    // Associates a decoded value with its static field definition.
    struct Field
    {
        const FieldSpec* spec;
        Value            value;
    };

    std::vector<Field> m_fields;

    /**
     * Adds a successfully decoded field to this telegram.
     *
     * The value is moved into the internal field collection.
     */
    void add_field(const FieldSpec& field, Value value)
    {
        if (m_in_progress && !m_fields.empty())
        {
            m_fields.back() = { &field, std::move(value) };
        }
        else
        {
            m_fields.push_back({ &field, std::move(value) });
        }
        m_in_progress = true;
    }

    void start()
    {
        m_in_progress = false;
    }
};

//*****************************************************************************

struct MeterState
{
    using Timestamp = wmbus::Timestamp;
    using RxMetrics = wmbus::RxMetrics;
    using Frame     = wmbus::Frame;
    using FrameType = wmbus::FrameType;

    /**
     * Provide setters for individal initializing.
     * set_meter_id() resets also any_id to false.
     */
    void set_driver(const wmbus::DriverSpec* spec);
    void set_any_id(bool flag);
    void set_meter_id(uint32_t id); 
    void set_key(const Key& key);

    /**
     * The frame comes in without its link-layer CRCs for wM-Bus.
     * In case of wired M-Bus it is the complete frame with CRC.
     */
    Result handle_frame(TelegramInfo& info, const Frame& frame);

    /**
     * Get gathered data of the meter as JSON string.
     */
    std::string as_json() const;

    /**
     * Get drivers name.
     */
    const char* driver_name() const { return (driver != nullptr) ? driver->name : "auto"; }

    /**
     * Monostate when absent or unfilled; 
     * a STATUS field comes out assembled from the others.
     */
    Value value(const std::string& name) const;

    /**
     * NaN when the slot has none.
     */
    double field_value(uint16_t slot) const;

    /**
     * Get field specification from driver.
     */
    const FieldSpec* find_field(const std::string& name) const;
    const FieldSpec* find_field(FieldHandle handle) const;

    /**
     * Faster access to field content by FieldHandle 
     */
    Value get_value(FieldHandle handle) const;

    /**
     * Register for a specific field by name.
     */
    FieldHandle register_field(const std::string& name);

    /***** Meter specific values *****/
    /**
     * Holds the last received frame type used by meter
     * incl. subtypes like LinkMode, BlockType.
     */
    FrameType frame_type = FrameType::Unknown;

    /**
     * Holds the timestamp of last received telegram.
     */
    Timestamp timestamp;

    /**
     * Holds the signal strength in dBm of last received telegram from wM-Bus.
     */
    int8_t rssi_dbm = 0;

    /**
     * Holds a string to media type based on last received telegram.
     */
    const char* media_type = nullptr;

    /**
     * If true the disables the filtering for a specific Meter-ID.
     */
    bool any_id = true;

    /**
     * Holds the configured Meter-ID or the last received Meter-ID
     * depending on any_id flag.
     * Meter ID as BCD code.
     */
    uint32_t meter_id = 0;

    /**
     * Holds the driver specification.
     * Null means auto driver selection.
     */
    const DriverSpec* driver = nullptr;

    /**
     * Outlives the telegram: a compact frame refers to a layout learned earlier.
     */
    CompactFormats compact_formats;

    /**
     * Holds the optional AES key for telegram decryption.
     * Defaults to an empty key (no decryption key configured).
     */
    Key key;

    /**
     * Holds the last errors. 
     */
    Status      decoding_errors;
    std::string last_error;

protected:
    /**
     * General accessors to Values
     */
    Value get_value(uint16_t slot) const;
    void  set_value(uint16_t slot, const Value& value);
    void  age_values();

    enum ValueAge : uint8_t { New = 0, Unknown = 200, Unavailable = 0xFF };

    struct StoredValue
    {
        // By slot; JSON leaves monostate out and prints NaN as null.
        Value   value;
        uint8_t age = ValueAge::Unavailable;
    };

    // Maps original field slots to compact value indices.
    std::vector<FieldHandle> m_slot_to_index;

    // Stores only values requested by sensors.
    std::vector<StoredValue> m_values;

    /***
     * Helper functions
     */
    void bind_driver(const DriverSpec* new_driver);
    Value value(const FieldSpec& field) const;
    std::string status_field(const std::string& stored) const;
    void set_text_by_name(const char* field_name, const std::string& value);
    void run_decoders(Telegram& telegram);
    void process_field_extractors(Telegram& telegram, TelegramInfo& info);
    bool decode_diehl_prios(Telegram& telegram);
};

//*****************************************************************************
}  // namespace wmbus
//*****************************************************************************
