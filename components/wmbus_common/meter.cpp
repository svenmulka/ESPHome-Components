/******************************************************************************
 * Modified by Ingenieurbüro Sven Mulka
 * Changes:
 * 24.10.26 SM Reformatting the code
 *             Separate TelegramInfo from MeterState
 *             Hold RX metrics per packet / frame / telegram
 *             Hold RX metrics per meter
 *             Handle packets direct by transceiver.
 * 
 * TODO: Add more comments and hints of implementation.
 ******************************************************************************
 */
#include "meter.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "esphome/components/json/json_util.h"
#include "esphome/core/alloc_helpers.h"
#include "esphome/core/log.h"

#include "quirks.h"
#include "walk.h"

//*****************************************************************************
namespace wmbus {
//*****************************************************************************

using namespace std;
static const char* TAG = "wmbus.meter";

//*****************************************************************************
// An ambiguous mvt goes to the first match.
const DriverSpec* detect_driver(uint16_t mfct, uint8_t version, uint8_t type);

// Formula values are all doubles: an integer operator rounds, applies itself and converts back.
double counter_value(const Record* dve, DVEntryCounterType counter);
double datetime_literal(int year, int month, int day, int hour, int minute, int second);
double make_date(double year, double month, double day);

inline uint64_t as_integer(double v)
{ 
    return (uint64_t)__builtin_llround(v); 
}

inline double modulo(double l, double r)
{ 
    return r == 0.0 ? __builtin_nan("") : __builtin_fmod(l, r); 
}

inline double shift_left(double l, double r)
{
    return (r < 0.0 || r > 63.0) ? __builtin_nan("") : (double)(as_integer(l) << as_integer(r));
}

inline double shift_right(double l, double r)
{
    return (r < 0.0 || r > 63.0) ? __builtin_nan("") : (double)(as_integer(l) >> as_integer(r));
}

inline double bit_and(double l, double r) { return (double)(as_integer(l) & as_integer(r)); }
inline double bit_or(double l, double r)  { return (double)(as_integer(l) | as_integer(r)); }
inline double bit_xor(double l, double r) { return (double)(as_integer(l) ^ as_integer(r)); }

//*****************************************************************************

bool MatcherSpec::vif_listed(uint16_t vif) const
{
    return std::ranges::any_of(vif_ranges, [vif](VifSpan span) { return span.contains(vif); });
}

//*****************************************************************************

bool MatcherSpec::combinable_listed(uint16_t raw) const
{
    return std::ranges::any_of(combinables, [raw](VifSpan span) { return span.contains(raw); });
}

//*****************************************************************************

bool MatcherSpec::matches(const Record& e) const
{
    if (!active)
        return false;

    if (dif_vif_key[0] != 0)
        return e.key_equals(dif_vif_key);

    const bool range = vif_ranges.empty() || vif_listed(e.vif);
    const bool type  = measurement_type == MeasurementType::Any || e.measurement_type == measurement_type;
    const bool storage_ok = !storage || storage->contains(e.storage_nr);
    const bool tariff_ok  = !tariff  || tariff->contains(e.tariff_nr);
    const bool subunit_ok = !subunit || subunit->contains(e.subunit_nr);

    if (!(range && type && storage_ok && tariff_ok && subunit_ok))
        return false;

    if (combinables.empty() && !any_combinable)
        return e.combinables.empty();

    if (!std::ranges::all_of(combinables, [&e](VifSpan span) { return e.has_combinable_in(span); }))
        return false;

    return any_combinable || std::ranges::all_of(e.combinables, [this](uint16_t raw) { return combinable_listed(raw); });
}

//*****************************************************************************

bool MatcherSpec::matches_loosely(const Record& e) const
{
    if (dif_vif_key[0] != 0)
        return e.key_equals(dif_vif_key);

    // Any and Instantaneous both mean "unconstrained" here.
    return vif_listed(e.vif) 
        && (measurement_type == MeasurementType::Any
            || measurement_type == MeasurementType::Instantaneous
            || measurement_type == e.measurement_type)
        && (!storage || storage->from == e.storage_nr)
        && (!tariff  || tariff->from == e.tariff_nr);
}

//*****************************************************************************

static 
double any_factor(std::span<const RangeFactor> factors, uint16_t vif)
{
    const auto f = std::ranges::find_if(factors, [vif](const RangeFactor& f) 
    { 
        return f.range.contains(vif);
    });
    return f == factors.end() ? NOT_A_NUMBER : f->factor;
}

//*****************************************************************************

static
std::optional<Value> extract_numeric(
    const FieldSpec& field, 
    const Record&    dve)
{
    const std::optional<double> extracted = dve.extract_double(
        field.vif_scaling    == VifScaling::Auto, 
        field.dif_signedness == DifSignedness::Unsigned
    );
    
    if (!extracted)
        return {};

    double value = *extracted;
    if (field.date_record)
    {
        DecodedDate date = dve.extract_date();
        // An unset date (0xffff and its like) is null, not a year 2127.
        value = date.valid ? (double)mktime(&date.value) : NOT_A_NUMBER;
    }
    value *= field.scale;

    if (!field.any_factors.empty())
        value *= any_factor(field.any_factors, dve.vif);

    if (field.null_value && value == *field.null_value)
        value = NOT_A_NUMBER;
    
    return value;
}

//*****************************************************************************

static
std::optional<Value> extract_tpl_status(
    const DriverSpec* driver,
    const FieldSpec&  field, 
    const Telegram&   telegram)
{
    Status status;
    status.add("OK");
    status.add(driver->tpl_status->translate(telegram.tpl->sts));
    return status.str();
}

//*****************************************************************************

static
std::optional<Value> extract_string(
    const DriverSpec* driver,
    const FieldSpec&  field, 
    const Telegram&   telegram, 
    const Record&     dve)
{
    if (field.lookup == nullptr && field.include_tpl_status)
    {
        return extract_tpl_status(driver, field, telegram);
    }

    if (field.lookup != nullptr)
    {
        const std::optional<uint64_t> bits = dve.extract_long();
        if (!bits)
            return {};
        Status status = field.lookup->translate(*bits);
        if (field.include_tpl_status)
            status.add(driver->tpl_status->translate(telegram.tpl->sts));
        return status.str();
    }

    switch (field.text_form)
    {
    case TextForm::DateTime:
        {
            const DecodedDate date = dve.extract_date();

            // Six bytes is a date with seconds and a zone.
            const TimeFormat fmt = (dve.bytes().size() == 6)
                ? TimeFormat::DateTimeSec
                : TimeFormat::DateTime;
            return date.valid
                ? format_time(date.value, fmt)
                : "";
        }
    case TextForm::Date:
        {
            const DecodedDate date = dve.extract_date();
            return date.valid 
                ? format_time(date.value, TimeFormat::Date)
                : "";
        }
    case TextForm::Readable:
        return dve.readable_string(false);

    case TextForm::Reversed:
        return dve.readable_string(true);

    case TextForm::Hex:
        return dve.hex_string();
    }
    return {};
}

//*****************************************************************************

std::optional<Value> extract(
    const MeterState& state,
    const FieldSpec&  field, 
    const Telegram&   telegram, 
    const Record&     dve)
{
    if (field.kind == FieldKind::Text)
    {
        return extract_string(state.driver, field, telegram, dve);
    }
    else if (field.calculate != nullptr)
    {
        return field.calculate(state, &dve);
    }

    return extract_numeric(field, dve);
}

//*****************************************************************************

std::optional<size_t> DecoderSpec::transform_payload(Key& key, Telegram& t, std::span<uint8_t> content) const
{
    const PayloadTransform& pt = *transform;
    if (pt.tpl_acc_offset >= content.size() || pt.offset >= content.size())
        return {};

    size_t payload_end = content.size();
    if (pt.length > 0)
    {
        payload_end = pt.offset + pt.length;
        if (payload_end > content.size())
            return {};
    }
    if (!key)
        return {};

    t.tpl->acc = content[pt.tpl_acc_offset];

    const std::span<uint8_t> encrypted = content.subspan(pt.offset, payload_end - pt.offset);
    if (!t.aes_cbc_iv_decrypt(encrypted, key))
        return {};

    memmove(content.data(), encrypted.data(), encrypted.size());
    return encrypted.size();
}

//*****************************************************************************

void DecoderSpec::note_decoding_error(Telegram& t) const
{
    if (required)
        t.decoding_errors.add(string("DECODING_ERROR_") + name);
}

//*****************************************************************************

void MeterState::run_decoders(Telegram& t)
{
    for (const DecoderSpec& d : driver->decoders)
    {
        if (d.scope == MatchScope::Frame)
        {
            if (!t.add_ixml_records(0, t.frame, *d.grammar))
                d.note_decoding_error(t);
            continue;
        }

        if (d.scope == MatchScope::Payload)
        {
            // Records point into these bytes, so a rewritten payload must live in `derived`.
            std::span<const uint8_t> bytes = t.payload();
            if (driver->payload_quirk == PayloadQuirk::DiehlPrios)
            {
                bytes = t.derived.front();
            }
            else if (d.transform)
            {
                std::vector<uint8_t> rewritten(bytes.begin(), bytes.end());
                const std::optional<size_t> transformed = d.transform_payload(key, t, rewritten);
                if (!transformed)
                    continue;
                rewritten.resize(*transformed);
                bytes = t.derived.emplace_back(std::move(rewritten));
            }
            if (!t.add_ixml_records(t.header_size, bytes, *d.grammar))
                d.note_decoding_error(t);
            continue;
        }

        // Records this grammar adds are visited too, as upstream re-reads them.
        for_each_record(t, [&](const Record& dve)
        {
            if (!d.matcher.matches(dve))
                return;

            std::span<const uint8_t> bytes = dve.bytes();

            // A profile's point dies with the visit; the records must outlive it.
            if (!dve.computed.empty())
                bytes = t.derived.emplace_back(bytes.begin(), bytes.end());

            bool decrypted = false;
            if (driver->payload_quirk == PayloadQuirk::TryQundisDecode)
            {
                if (std::optional<vector<uint8_t>> plain = quirks::qundis_walk_by_decode(t, key, bytes))
                {
                    bytes = t.derived.emplace_back(std::move(*plain));
                    decrypted = true;
                }
            }

            if (!t.add_ixml_records(dve.offset, bytes, *d.grammar))
            {
                d.note_decoding_error(t);
                // Mode 5 has no integrity check: a wrong key decrypts into bytes the grammar rejects.
                if (decrypted)
                    t.decoding_errors.add("FAILED_DECODE");
            }
        });
    }
}

//*****************************************************************************

static 
std::optional<Record> find_loosely(const MatcherSpec& m, const Telegram& t)
{
    if (!m.active)
        return {};
    
    int nr = m.index_nr;
    std::optional<Record> found;

    for_each_record(t, [&](const Record& r)
    {
        if (!found && m.matches_loosely(r) && --nr <= 0)
            found = r;
    });
    
    return found;
}

//*****************************************************************************
namespace {
//*****************************************************************************

struct ExtractionPass
{
    static constexpr uint16_t NO_OWNER = 0xffff;

    std::vector<int>      match_nr;
    std::vector<bool>     extracted;
    std::vector<uint16_t> owner;  // by slot: the field that last wrote it

    ExtractionPass(size_t fields, size_t slots)
        : match_nr(fields, 0)
        , extracted(fields, false)
        , owner(slots, NO_OWNER)
    {
    }

    // Upstream is field-major, so of two fields sharing a slot the later one wins.
    bool claim(uint16_t slot, size_t field_index)
    {
        if (owner[slot] != NO_OWNER && owner[slot] > field_index)
            return false;
        owner[slot] = (uint16_t)field_index;
        return true;
    }
};

//*****************************************************************************
}  // namespace
//*****************************************************************************

//*****************************************************************************
// Record-major where upstream is field-major; claim() keeps the same write winning.
void MeterState::process_field_extractors(Telegram& telegram, TelegramInfo& info)
{
    const size_t field_count = driver->fields.size();

    ExtractionPass pass(field_count, driver->value_slots);

    for_each_record(telegram, [&](const Record& dve)
    {
        info.start();    // start the processing of next record-field

        for (size_t i = 0; i < field_count; ++i)
        {
            const FieldSpec& field = driver->fields[i];
            if (!field.matcher.active)
                continue;
            
            if (!field.matcher.matches(dve))
                continue;
            
            pass.match_nr[i]++;
            
            if (field.matcher.index_nr != pass.match_nr[i] && !field.extract_all_matches)
                continue;

            std::optional<Value> value = extract(*this, field, telegram, dve);
            if (!value)
                continue;

            // Preserve the decoded value for this telegram.
            info.add_field(field, *value);

            if (!pass.claim(field.slot, i))
                continue;

            // Store the decoded value in the persistent meter state.
            set_value(field.slot, std::move(*value));

            pass.extracted[i] = true;
        }
    });

    // Last, so a formula may read the values stored above.
    for (size_t i = 0; i < field_count; ++i)
    {
        const FieldSpec& field = driver->fields[i];
        if (field.matcher.active && pass.extracted[i])
            continue;

        std::optional<Value> value;

        if (field.kind == FieldKind::Text && field.include_tpl_status)
        {
            if (const std::optional<Record> loose = find_loosely(field.matcher, telegram))
                value = extract(*this, field, telegram, *loose);
            else
                value = extract_tpl_status(driver, field, telegram);
        }
        else if (!field.matcher.active && field.calculate != nullptr)
        {
            value = field.calculate(*this, nullptr);
        }
    
        if (value)
            set_value(field.slot, std::move(*value));
    }
}

//*****************************************************************************

string LookupRule::to_string(uint64_t bits) const
{
    if (this->pre_shift_right)
        bits >>= this->pre_shift_right;
    switch (type)
    {
    case MapType::BitToString:
        return bit_to_string(bits);
    case MapType::IndexToString:
        return index_to_string(bits);
    case MapType::DecimalsToString:
        return decimals_to_string(bits);
    }
    return "";
}

//*****************************************************************************

string LookupRule::bit_to_string(uint64_t bits) const
{
    string s;
    bits = bits & mask;
    for (const LookupMap& m : map)
    {
        const uint64_t from = m.from & mask;
        if (m.test == TestBit::Set)
        {
            if ((bits & from) != 0)
            {
                s += m.to;
                s += " ";
                bits = bits & ~m.from;
            }
        }
        if (m.test == TestBit::NotSet)
        {
            if ((bits & from) == 0)
            {
                s += m.to;
                s += " ";
            }
            else
            {
                bits = bits & ~m.from;
            }
        }
    }
    if (bits != 0)
        s += esphome::str_sprintf("%s_%X ", name, (unsigned)bits);
    if (s.empty())
        s = default_message;
    return s;
}

//*****************************************************************************

string LookupRule::index_to_string(uint64_t bits) const
{
    string s;
    bits = bits & mask;
    bool found = false;
    for (const LookupMap& m : map)
    {
        if (bits == (m.from & mask))
        {
            s += m.to;
            s += " ";
            found = true;
        }
    }
    if (!found)
        s += esphome::str_sprintf("%s_%X ", name, (unsigned)bits);
    return s;
}

//*****************************************************************************

string LookupRule::decimals_to_string(uint64_t bits) const
{
    string s;
    int number = bits % mask;
    if (number == 0)
        s = default_message;

    for (const LookupMap& m : map)
    {
        const int num = m.from % mask;
        if ((number - num) >= 0)
        {
            s += m.to;
            s += " ";
            number -= num;
        }
    }
    if (number > 0)
        s += esphome::str_sprintf("%s_%d ", name, number);
    return s;
}

//*****************************************************************************

Status LookupSpec::translate(uint64_t bits) const
{
    Status status;
    for (const LookupRule& r : rules)
        status.add(r.to_string(bits));
    return status;
}

//*****************************************************************************
// A filled slot always holds its field's kind, fixed at codegen.

template<typename T> 
static 
std::optional<T> value_of(const Value& slot)
{
    if (holds_alternative<monostate>(slot))
        return {};

    return get<T>(slot);
}

//*****************************************************************************

string MeterState::status_field(const string& stored) const
{
    Status status;
    status.add("OK");
    status.add(stored);
    for (const FieldSpec& g : driver->fields)
    {
        if (g.status_role != StatusRole::Injects)
            continue;

        const Value value = get_value(g.slot);
        const std::optional<string> inject = value_of<string>(value);
        if (inject)
            status.add(*inject);
    }
    // Decoding errors follow the flags unsorted, the way upstream joins them.
    const string flags = status.str();
    if (decoding_errors.empty())
        return flags;
    return flags == "OK" ? decoding_errors.str() : flags + " " + decoding_errors.str();
}

//*****************************************************************************

void MeterState::set_text_by_name(const char* field_name, const string& value)
{
    const FieldSpec* f = find_field(field_name);
    if (f != nullptr)
        set_value(f->slot, value);
}

//*****************************************************************************

const FieldSpec* MeterState::find_field(const string& name) const
{
    if (driver == nullptr)
        return nullptr;

    const auto field = std::ranges::find(driver->fields, name, &FieldSpec::name);
    return (field == driver->fields.end()) ? nullptr : &*field;
}

//*****************************************************************************

const FieldSpec* MeterState::find_field(FieldHandle handle) const
{
    if (driver == nullptr)
        return nullptr;

    if (!handle.valid())
        return nullptr;

    uint16_t slot = 0;
    for (; slot < m_slot_to_index.size(); slot++)
    {
        if (m_slot_to_index[slot].index == handle.index)
            break;
    }

    if (slot >= m_slot_to_index.size())
        return nullptr;

    const auto field = std::ranges::find(driver->fields, slot, &FieldSpec::slot);
    return (field == driver->fields.end()) ? nullptr : &*field;
}

//*****************************************************************************

Value MeterState::value(const FieldSpec& field) const
{
    const Value stored = get_value(field.slot);
    if (field.status_role == StatusRole::Holds)
    {
        const std::optional<string> text = value_of<string>(stored);
        if (text)
            return status_field(*text);
    }
    return stored;
}

//*****************************************************************************

Value MeterState::value(const string& name) const
{
    const FieldSpec* field = find_field(name);
    return (field == nullptr)
        ? Value{}
        : value(*field);
}

//*****************************************************************************

double MeterState::field_value(uint16_t slot) const 
{ 
    const Value value = get_value(slot);
    return value_of<double>(value).value_or(NOT_A_NUMBER); 
}

//*****************************************************************************
// General accessors to Values

Value MeterState::get_value(uint16_t slot) const
{
    // Translate original slot to compact storage index.
    if (slot >= m_slot_to_index.size())
        return Value{};

    FieldHandle handle = m_slot_to_index[slot];
    return get_value(handle);
}

void  MeterState::set_value(uint16_t slot, const Value& value)
{
    // Translate original slot to compact storage index.
    if (slot >= m_slot_to_index.size())
        return;

    FieldHandle handle = m_slot_to_index[slot];
    if (!handle.valid())
        return;

    if (handle.index >= m_values.size())
        return;

    m_values[handle.index].value = value;
    m_values[handle.index].age   = ValueAge::New;
}

/***
 * Aging of value database.
 * It removes old values ​​that have not been included 
 * in a telegram for a long time. 
 */
void  MeterState::age_values()
{
    for (StoredValue& val : m_values)
    {
        if (val.age < ValueAge::Unknown)
        {
            // Aging once per telegram
            val.age++;
        }
        else
        {
            // Clear the content
            val.value = {};
        }
    }
}

/***
 * Faster access to field content by FieldHandle 
 * Access compact storage directly.
 */
Value MeterState::get_value(FieldHandle handle) const
{
    switch (handle.index)
    {
        case FieldHandle::Timestamp:
            return timestamp.time ? Value{ static_cast<double>(*timestamp.time) } : Value{};

        case FieldHandle::Media:
            return media_type;

        case FieldHandle::RssiDbm:
            return static_cast<double>(rssi_dbm);

        case FieldHandle::Invalid:
            return {};

        default:
            break;
    }

    if (handle.index >= m_values.size())
        return {};

    return m_values[handle.index].value;
}

/******************************************************************************
 * Resolves a field name to a compact value index or built-in property.
 * Register for a specific field by name.
 */
FieldHandle MeterState::register_field(const std::string& name)
{
    if (name == "timestamp")
        return { FieldHandle::Timestamp };

    if (name == "rssi_dbm")
        return { FieldHandle::RssiDbm };

    if (name == "media")
        return { FieldHandle::Media };

    if (name == "driver")
        return { FieldHandle::Driver };

    const FieldSpec* field = find_field(name);
    if (field == nullptr)
        return {};

    if (field->slot >= m_slot_to_index.size())
        return {};

    FieldHandle handle = m_slot_to_index[field->slot];
    if (handle.valid())
        return handle;      // already registered 

    // Create a new Value entry at the end of database. 
    handle.index = m_values.size();
    m_values.push_back(StoredValue{});
    m_slot_to_index[field->slot] = handle;

    ESP_LOGI(TAG, "Register field %s.%08x.%s --> %d", 
        driver->name, (unsigned)meter_id, 
        name.c_str(), (unsigned)handle.index);

    return handle;
}

/******************************************************************************
 * Binds the meter driver once and initializes its field mapping.
 *
 * Not in the constructor: 
 * an auto meter learns its driver from its first telegram.
 */
void MeterState::bind_driver(const DriverSpec* new_driver)
{
    driver = new_driver;
    compact_formats.registered = driver->compact_formats;

    /***
     * Create a new database.
     */
    m_slot_to_index.assign(driver->value_slots, FieldHandle{});
}

//*****************************************************************************

void MeterState::set_driver(const wmbus::DriverSpec* spec)
{
    if (spec != nullptr)
        bind_driver(spec);
}

void MeterState::set_any_id(bool flag)
{
    this->any_id = flag; 
}

void MeterState::set_meter_id(uint32_t id)
{
    this->meter_id = id;
    this->any_id   = false;
}

void MeterState::set_key(const Key& key)
{
    this->key = key;
}

//*****************************************************************************
// Deepest layer first: behind a radio converter the meter is in the TPL header, the
// converter in the DLL, and some drivers' mvt lines match only one of the two.
static std::vector<DetectSpec> identities_of(const Telegram& t)
{
    // Bit 15 of M is reserved, but apator08 sets it (0x8614 for APT).
    constexpr uint16_t MFCT_MASK = 0x7fff;

    const auto identity = [](const Address& a)
    { 
        return DetectSpec{ (uint16_t)(a.mfct & MFCT_MASK), a.version, a.type };
    };
    
    std::vector<DetectSpec> who;
    if (t.tpl && t.tpl->address)
        who.push_back(identity(*t.tpl->address));
    who.push_back(identity(t.dll.address));
    return who;
}

//*****************************************************************************

string DetectSpec::as_mvt() const
{
    char buf[16];
    snprintf(buf, sizeof(buf), "%c%c%c,%02x,%02x", 
        (char)(((mfct >> 10) & 0x1f) + 64),
        (char)(((mfct >> 5) & 0x1f) + 64), 
        (char)((mfct & 0x1f) + 64), 
        version, 
        type);
    return buf;
}

//*****************************************************************************

bool MeterState::decode_diehl_prios(Telegram& t)
{
    if (!quirks::diehl_prios_decode(t, key))
        return false;

    if (const std::optional<quirks::SapPriosIdentity> who = quirks::sap_prios_identity(t))
    {
        set_text_by_name("prefix", who->prefix);
        set_text_by_name("serial_number", who->serial_number);
        set_text_by_name("manufacture_y", who->manufacture_y);
    }

    return true;
}

//*****************************************************************************

Result MeterState::handle_frame(
    TelegramInfo&  info,
    const Frame&   frame
    )
{
    const FrameHeader& frame_header = frame.header();

    info.m_frame_type = frame.frame_type();
    info.m_timestamp  = frame.timestamp();
    info.m_rx_metrics = frame.rx_metrics();
    info.m_meter_id   = this->meter_id;

    /***
     * Address parts already parsed in frame.
     */
    const auto names_us = [this](const auto& layer_address)
    { 
        return layer_address && (layer_address->id == this->meter_id);
    };

    if (!frame_header.header_decoded)
    {
        return Result::NotForThisMeter;
    }

    if (this->any_id)
    {
        auto* address = frame_header.sender();
        if (address == nullptr)
            return Result::NotForThisMeter;

        this->meter_id = address->id;
        info.m_meter_id = this->meter_id;
    }
    else if (!names_us(frame_header.dll_address)
         &&  !names_us(frame_header.ell_address)
         &&  !names_us(frame_header.tpl_address))
    {
        return Result::NotForThisMeter;
    }

    Telegram telegram;
    if (!telegram.parse_envelope(frame.frame_type(), frame.as_raw()))
    {
        return Result::NotForThisMeter;
    }

    /**
     * Aging of value database.
     * It removes old values ​​that have not been included 
     * in a telegram for a long time. 
     */
    age_values();

    if (this->driver == nullptr)
    {
        const DriverSpec* detected = nullptr;
        string tried;
        for (const DetectSpec& who : identities_of(telegram))
        {
            detected = detect_driver(who.mfct, who.version, who.type);
            if (detected != nullptr)
                break;
            tried += (tried.empty() ? "" : " nor ") + who.as_mvt();
        }

        if (detected == nullptr)
        {
            last_error = "no compiled driver detects " + tried;
            return Result::NotDecoded;
        }
        bind_driver(detected);
    }

    info.m_driver_name = this->driver->name;

    if (!telegram.decode(this->key, this->compact_formats, this->driver->payload_quirk)
    ||  ((this->driver->payload_quirk == PayloadQuirk::DiehlPrios) && !decode_diehl_prios(telegram)))
    {
        this->last_error = telegram.decryption_failed ? "decryption failed"
            : this->key ? "payload not understood"
            : "encrypted, no key configured";
        if (!telegram.decoding_errors.empty())
            this->last_error += " (" + telegram.decoding_errors.str() + ")";
        return Result::NotDecoded;
    }

    this->frame_type = frame.frame_type();
    this->timestamp  = frame.timestamp();
    this->rssi_dbm   = frame.rssi_dbm();

    this->media_type = (this->driver->force_media_type != nullptr) 
        ? this->driver->force_media_type 
        : telegram.media_type();
    info.m_media_type = this->media_type;

    run_decoders(telegram);

    process_field_extractors(telegram, info);

    this->decoding_errors = telegram.decoding_errors;
    this->last_error.clear();
    return Result::Ok;
}

//*****************************************************************************

string MeterState::as_json() const
{
    JsonDocument doc;
    JsonObject root = doc.to<JsonObject>();
    root["type"]    = is_wmbus(this->frame_type) ? "wmbus.meter" : "mbus.meter";
    root["subtype"] = toString_SubType(this->frame_type);

    if (this->timestamp.time.has_value())
    {
        root["timestamp"] = format_time(
            (double)*this->timestamp.time, 
            TimeFormat::TimestampUTC
        );
    }
    
    root["ts_ms"] = this->timestamp.ts_ms;

    if (is_wmbus(this->frame_type))
        root["rssi_dbm"] = (int)this->rssi_dbm;
    
    if (this->driver != nullptr)
        root["driver"] = this->driver->name;
    
    root["id"] = to_bcd(this->meter_id);

    if (this->media_type != nullptr)
        root["media"] = this->media_type;

    root["_begin_"] = "========";
    if (this->driver != nullptr)
    {
        for (const FieldSpec& f : this->driver->fields)
        {
            const Value v = value(f);
            if (holds_alternative<monostate>(v))
                continue;
            if (const double* number = get_if<double>(&v); number && f.json_date && !std::isnan(*number))
                root[f.name] = format_time(*number, *f.json_date);
            else if (number)
                root[f.name] = *number;
            else
                root[f.name] = get<string>(v);
        }
    }
    root["_end_"] = "========";

    string out;
    serializeJson(doc, out);

    return out;
}

/******************************************************************************
 * Serializes the decoded fields of a single wM-Bus telegram.
 *
 * Only fields extracted from the current telegram are included.
 * The field order corresponds to the order of the received records.
 */
std::string TelegramInfo::as_json() const
{
    JsonDocument doc;
    JsonObject root = doc.to<JsonObject>();

    root["type"]    = is_wmbus(m_frame_type) ? "wmbus.telegram" : "mbus.telegram";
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

    if (m_driver_name != nullptr)
        root["driver"] = m_driver_name;
    
    root["id"] = to_bcd(m_meter_id);

    if (m_media_type != nullptr)
        root["media"] = m_media_type;

    root["_begin_"] = "========";
    for (const Field& field : m_fields)
    {
        const FieldSpec& spec  = *field.spec;
        const Value&     value = field.value;

        if (std::holds_alternative<std::monostate>(value))
            continue;

        if (const double* number = std::get_if<double>(&value))
        {
            if (spec.json_date && !std::isnan(*number))
                root[spec.name] = format_time(*number, *spec.json_date);
            else
                root[spec.name] = *number;
        }
        else if (const std::string* text = std::get_if<std::string>(&value))
        {
            root[spec.name] = *text;
        }
    }
    root["_end_"] = "========";

    std::string out;
    serializeJson(doc, out);

    return out;
}

//*****************************************************************************

const DriverSpec* detect_driver(uint16_t mfct, uint8_t version, uint8_t type)
{
    const auto detects = [&](const DetectSpec& d)
    {
        return d.mfct == mfct 
            && (d.version == DETECT_ANY || d.version == version)
            && (d.type    == DETECT_ANY || d.type    == type);
    };

    const auto driver = std::ranges::find_if(
        registered_drivers,
        [&](const DriverSpec* s)
    { 
        return std::ranges::any_of(s->detect, detects); 
    });

    return (driver == registered_drivers.end()) ? nullptr : *driver;
}

//*****************************************************************************

double counter_value(const Record* dve, DVEntryCounterType counter)
{
    if (dve == nullptr)
        return NOT_A_NUMBER;
    switch (counter)
    {
    case DVEntryCounterType::STORAGE_COUNTER:
        return dve->storage_nr;
    case DVEntryCounterType::TARIFF_COUNTER:
        return dve->tariff_nr;
    case DVEntryCounterType::SUBUNIT_COUNTER:
        return dve->subunit_nr;
    }
    return NOT_A_NUMBER;
}

//*****************************************************************************
// A date literal converts as UTC calendar time.
double datetime_literal(int year, int month, int day, int hour, int minute, int second)
{
    struct tm t {};
    t.tm_year = year - 1900;
    t.tm_mon = month - 1;
    t.tm_mday = day;
    t.tm_hour = hour;
    t.tm_min = minute;
    t.tm_sec = second;
    t.tm_isdst = 0;
    return (double)mktime(&t);
}

//*****************************************************************************

double make_date(double year, double month, double day)
{
    int y = (int)llround(year);
    int m = (int)llround(month);
    int d = (int)llround(day);
    if (m <= 0 || d <= 0)
        return NOT_A_NUMBER;

    struct tm t {};
    t.tm_year = y - 1900;
    t.tm_mon = m - 1;
    t.tm_mday = d;
    t.tm_isdst = 0;
    return (double)mktime(&t);
}

//*****************************************************************************
}  // namespace wmbus
//*****************************************************************************
