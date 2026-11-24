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

#include "transceiver_sx1276.h"
#include "esphome/core/log.h"
#include "esp_timer.h"
#include "welford_statistics.h"

//*****************************************************************************
namespace esphome { namespace wmbus_radio {
//*****************************************************************************

static const char* TAG = "SX1276";

//*****************************************************************************

#define SX1276_USE_SYNC_0x543d54        0
#define SX1276_USE_SYNC_0x55543d        0
#define SX1276_USE_SYNC_0x55543d54      1

#define SX1276_USE_FIX_AFC_HZ           30000
#define SX1276_USE_AFC                  0
#define SX1276_USE_AGC                  1
#define SX1276_USE_PREAMBLE_DETECTOR    0
#define SX1276_USE_TRIGGER_ON_PREAMBLE  0
#define SX1276_USE_TRIGGER_ON_RSSI      1
#define SX1276_USE_RESTART_ON_COLLISION 1
#define SX1276_USE_RESTART_ON_WAIT      0

#define SX1276_USE_FIFO_LEVEL           1   // Read FIFO in chunks
#define SX1276_USE_FIFO_EMPTY           0   // if disabled read in chunks only

//*****************************************************************************

static constexpr size_t FIFO_CHUNK_SIZE = 16;

static constexpr uint32_t F_OSC_HZ      = 32000000;
static constexpr uint32_t F_RF_HZ       = 868950000;
static constexpr uint32_t F_BITRATE_HZ  = 100000;

static constexpr uint32_t RSSI_THRESHOLD_DBM = -90;
static constexpr uint32_t RSSI_COLLISION_DB  = 10;

static constexpr uint32_t TX_DEV_HZ     = 50000;
static constexpr uint32_t TX_PRE_BITS   = 32;

//*****************************************************************************

static
int16_t to_int16(uint8_t v1, uint8_t v0)
{
    uint16_t val = ((uint16_t)v1 << 8) | ((uint16_t)v0);
    return (int16_t)val;
}

static
uint16_t to_uint16(uint8_t v1, uint8_t v0)
{
    uint16_t val = ((uint16_t)v1 << 8) | ((uint16_t)v0);
    return val;
}

static
float to_freqency(uint8_t v1, uint8_t v0)
{ 
    // convert register value to Hz
    // step = ~61.035 Hz
    float val = to_int16(v1, v0);
    val *= F_OSC_HZ;
    val *= 1.0/(1 << 19);
    return val;
}

static
float to_freqency(float val)
{ 
    // convert register value to Hz
    // step = ~61.035 Hz
    val *= F_OSC_HZ;
    val *= 1.0/(1 << 19);
    return val;
}

//*****************************************************************************

enum class SX1276::Register : uint8_t
{
    FIFO            = 0x00,
    OP_MODE         = 0x01,
    BITRATE_MSB     = 0x02,
    FDEV_MSB        = 0x04,
    FRF_MSB         = 0x06,
    LNA             = 0x0C,
    RX_CONFIG       = 0x0D,
    RSSI_CONFIG     = 0x0E,
    RSSI_COLLISION  = 0x0F,     // collision threshold 
    RSSI_THRESH     = 0x10,     // RSSI Threshold
    RSSI_VALUE      = 0x11,
    RX_BW           = 0x12,
    AFC_FEI         = 0x1A,
    AFC_MSB         = 0x1B,
    AFC_LSB         = 0x1C,
    FEI_MSB         = 0x1D,
    FEI_LSB         = 0x1E,
    PREAMBLE_DETECT = 0x1F,
    RX_TIMEOUT_RSSI = 0x20,     // RSSI timeout, all timeouts in multiple of 1.28ms
    RX_TIMEOUT_PRE  = 0x21,     // Preamble timeout
    RX_TIMEOUT_SYNC = 0x22,     // SyncAddress timeout
    RX_DELAY        = 0x23,
    OSC             = 0x24,
    PREAMBLE_MSB    = 0x25,
    SYNC_CONFIG     = 0x27,
    PACKET_CONFIG1  = 0x30,
    PAYLOAD_LENGTH  = 0x32,
    FIFO_THRESH     = 0x35,
    IRQ_FLAGS1      = 0x3E,
    IRQ_FLAGS2      = 0x3F,
    DIO_MAPPING1    = 0x40,
    VERSION         = 0x42,
    BITRATE_FRAC    = 0x5D,
};

enum SX1276::IrqFlags : uint16_t
{
    LowBat       = (1 << 0),
    CrcOk        = (1 << 1),
    PayloadReady = (1 << 2),
    PacketSent   = (1 << 3),
    FifoOverrun  = (1 << 4),
    FifoLevel    = (1 << 5),
    FifoEmpty    = (1 << 6),
    FifoFull     = (1 << 7),

    SyncAddressMatch = (1 << 8),
    PreambleDetect   = (1 << 9),
    Timeout          = (1 << 10),
    Rssi             = (1 << 11),
    PllLock          = (1 << 12),
    TxReady          = (1 << 13),
    RxReady          = (1 << 14),
    ModeReady        = (1 << 15),
};

//*****************************************************************************

void SX1276::setup()
{
    this->reset_pin_->setup();
    this->dio1_pin_->setup();
    this->spi_setup();

    ESP_LOGV(TAG, "Setting up SX1276");
    ESP_LOGVV(TAG, "reset");
    this->reset();

    ESP_LOGVV(TAG, "Checking silicon revision");
    uint8_t revision = this->read_register(Register::VERSION);
    ESP_LOGVV(TAG, "Revision: %02X", revision);
    if (revision < 0x11 || revision > 0x13)
    {
        ESP_LOGE(TAG, "Invalid silicon revision: %02X", revision);
        this->mark_failed();
        return;
    }

    ESP_LOGVV(TAG, "Setting radio to standby mode, FSK-Mode, FSK-Modulation, High-Frequency");
    this->write_register(Register::OP_MODE, 0b001u);

    constexpr uint32_t frequency = F_RF_HZ;
    constexpr uint32_t frf = ((uint64_t)frequency * (1 << 19)) / F_OSC_HZ;
    ESP_LOGVV(TAG, "Setting radio frequency %d Hz", frequency);
    this->write_register(Register::FRF_MSB, { byte(frf, 2), byte(frf, 1), byte(frf, 0) });

    // FSK single-side bandwidth settings (32 MHz crystal).
    // 100.0 kHz 0x0A
    // 125.0 kHz 0x02
    // 166.7 kHz 0x11
    // 200.0 kHz 0x09
    // 250.0 kHz 0x01
    constexpr uint8_t rx_bw  = 0x11;// RX:  166.7 kHz single-side bandwidth.
    constexpr uint8_t afc_bw = 0x01;// AFC: 250.0 kHz single-side bandwidth.
    ESP_LOGVV(TAG, "setting radio and AFC bandwidth");
    this->write_register(Register::RX_BW, { rx_bw, afc_bw });

    // Modulation hub, relevant for TX only
    constexpr uint16_t freq_dev = TX_DEV_HZ;
    constexpr uint16_t frd = ((uint64_t)freq_dev * (1 << 19)) / F_OSC_HZ;
    ESP_LOGVV(TAG, "Set frequency deviation %d Hz", freq_dev);
    this->write_register(Register::FDEV_MSB, { byte(frd, 1), byte(frd, 0) });

    // Bitrate for RX/TX
    constexpr uint32_t bitrate = F_BITRATE_HZ;
    constexpr uint32_t br = (F_OSC_HZ << 4) / bitrate;  // 1/16 steps
    ESP_LOGVV(TAG, "Set bitrate %d Hz", bitrate);
    this->write_register(Register::BITRATE_FRAC, static_cast<uint8_t>(br & 0x0F));
    this->write_register(Register::BITRATE_MSB, { 
        byte(br >> 4, 1), byte(br >> 4, 0)
        });

    // relevant for TX only
    ESP_LOGVV(TAG, "Set preamble length");
    constexpr uint16_t preamble_length = TX_PRE_BITS / 8;
    this->write_register(Register::PREAMBLE_MSB, {
        byte(preamble_length, 1), byte(preamble_length, 0)
        });

    ESP_LOGVV(TAG, "Preamble detection (%d)", SX1276_USE_PREAMBLE_DETECTOR);
    constexpr uint8_t preamble_detector_on = (1 << 7);
    constexpr uint8_t preamble_detector_size_1byte = (0b00u << 5);
    constexpr uint8_t preamble_detector_size_2byte = (0b01u << 5);
    constexpr uint8_t preamble_detector_size_3byte = (0b10u << 5);
    constexpr uint8_t preamble_detector_tol = 10;
    this->write_register(Register::PREAMBLE_DETECT, 0
#if SX1276_USE_PREAMBLE_DETECTOR
        | preamble_detector_on
#endif
        | preamble_detector_size_3byte
        | preamble_detector_tol
        );

    // Start each automatic AFC measurement from the nominal RF frequency.
    ESP_LOGVV(TAG, "AFC value cleared at beginning of auto afc");
    constexpr uint8_t afc_auto_clear = 1;
    this->write_register(Register::AFC_FEI, afc_auto_clear);

    ESP_LOGVV(TAG, "Set auto afc/agc, RX trigger on preamble and RSSI");
    constexpr uint8_t rx_restart_on_collision = (1 << 7);
    constexpr uint8_t afc_auto_on = (1 << 4);
    constexpr uint8_t agc_auto_on = (1 << 3);
    constexpr uint8_t rx_trigger_preamble = 0b110u;
    constexpr uint8_t rx_trigger_rssi     = 0b001u;
    this->write_register(Register::RX_CONFIG, 0
#if SX1276_USE_RESTART_ON_COLLISION
        | rx_restart_on_collision
#endif
#if SX1276_USE_AFC
        | afc_auto_on
#endif
#if SX1276_USE_AGC
        | agc_auto_on 
#endif
#if SX1276_USE_TRIGGER_ON_PREAMBLE
        | rx_trigger_preamble 
#endif
#if SX1276_USE_TRIGGER_ON_RSSI
        | rx_trigger_rssi 
#endif
        );

    ESP_LOGVV(TAG, "Disable clock output");
    this->write_register(Register::OSC, 0b111u);

    // RX timeouts: 16 bit periods per unit (160 us at 100 kbit/s).
    // RX delay:     4 bit periods per unit ( 40 us at 100 kbit/s).
    // Zero disables the timeout feature
    ESP_LOGVV(TAG, "Set RX timeouts and delay");
    this->write_register(Register::RX_TIMEOUT_RSSI, {
        0, //100,    // 16 ms RSSI timeout
        0, //100,    // 16 ms preamble timeout
        0, //100,    // 16 ms SyncAddress timeout
        2            // 80 us delay before automatic RX restart
        });

#if (SX1276_USE_SYNC_0x543d54 == 1)
    ESP_LOGVV(TAG, "Set sync word to 0x543d54 and reverse preamble polarity");
    constexpr uint8_t reverse_preamble_sync_bytes = (1 << 5) | (1 << 4) | (3 - 1);
    this->write_register(Register::SYNC_CONFIG, { reverse_preamble_sync_bytes, 0x54, 0x3D, 0x54 });
#elif (SX1276_USE_SYNC_0x55543d == 1)
    ESP_LOGVV(TAG, "Set sync word to 0x55543d and reverse preamble polarity");
    constexpr uint8_t reverse_preamble_sync_bytes = (1 << 5) | (1 << 4) | (3 - 1);
    this->write_register(Register::SYNC_CONFIG, { reverse_preamble_sync_bytes, 0x55, 0x54, 0x3D });
#elif (SX1276_USE_SYNC_0x55543d54 == 1)
    ESP_LOGVV(TAG, "Set sync word to 0x55543d54 and reverse preamble polarity");
    constexpr uint8_t reverse_preamble_sync_bytes = (1 << 5) | (1 << 4) | (4 - 1);
    this->write_register(Register::SYNC_CONFIG, { reverse_preamble_sync_bytes, 0x55, 0x54, 0x3D, 0x54 });
#else
    ESP_LOGVV(TAG, "Set sync word to 0x543d and reverse preamble polarity");
    constexpr uint8_t reverse_preamble_sync_bytes = (1 << 5) | (1 << 4) | (2 - 1);
    this->write_register(Register::SYNC_CONFIG, { reverse_preamble_sync_bytes, 0x54, 0x3D });
#endif

    ESP_LOGVV(TAG, "Disable crc check/fixed packet length");
    this->write_register(Register::PACKET_CONFIG1, 0);

    ESP_LOGVV(TAG, "Set unlimited packet mode/zero length");
    this->write_register(Register::PAYLOAD_LENGTH, 0);

#if SX1276_USE_FIFO_LEVEL
    ESP_LOGVV(TAG, "Set fifo level flag on DIO1");
    this->write_register(Register::DIO_MAPPING1, 0b00u << 4);
#else
    ESP_LOGVV(TAG, "Set fifo empty flag on DIO1");
    this->write_register(Register::DIO_MAPPING1, 0b01u << 4);
#endif

    constexpr uint8_t fifo_treshold = (FIFO_CHUNK_SIZE - 1);
    ESP_LOGVV(TAG, "Set fifo threshold %d", (int)fifo_treshold);
    this->write_register(Register::FIFO_THRESH, (uint8_t)(1 << 7) | fifo_treshold);

    // RSSI smoothing, time response depends on rx_bw
    // Samples  time@125kHz time@200kHz
    // 32       64us        40us
    // 64       128us       80us
    // 128      256us       160us
    // 256      512us       320us
    uint8_t rssi_smothing_256 = 0b111u;
    uint8_t rssi_smothing_64  = 0b101u;
    uint8_t rssi_smothing_32  = 0b100u;
    ESP_LOGVV(TAG, "Set RSSI smoothing");
    this->write_register(Register::RSSI_CONFIG, rssi_smothing_32);

    uint8_t rssi_collision_thresh = RSSI_COLLISION_DB;
    ESP_LOGVV(TAG, "Set RSSI collision threshold to %d dB", (int)rssi_collision_thresh);
    this->write_register(Register::RSSI_COLLISION, rssi_collision_thresh);

    int rssi_thresh = RSSI_THRESHOLD_DBM;
    ESP_LOGVV(TAG, "Set RSSI threshold to %d dBm", rssi_thresh);
    this->write_register(Register::RSSI_THRESH, (uint8_t)(0 - rssi_thresh * 2));

    ESP_LOGI(TAG, "SX1276 setup done");
}

//*****************************************************************************

void SX1276::start_receiver(TaskHandle_t receiver_task)
{
    this->data_ready_interrupt_  = { receiver_task, 1 };
    this->m_synchronizer_started = false;

#if SX1276_USE_FIFO_LEVEL
    this->dio1_pin_->attach_interrupt(
        &Transceiver::notify_interrupt, 
        &this->data_ready_interrupt_,
        gpio::INTERRUPT_RISING_EDGE
    );
#else
    this->dio1_pin_->attach_interrupt(
        &Transceiver::notify_interrupt, 
        &this->data_ready_interrupt_,
        gpio::INTERRUPT_FALLING_EDGE
    );
#endif
}

//*****************************************************************************

void SX1276::restart_receiver()
{
#if 0
    // Switch to standby mode.
    this->write_register(Register::OP_MODE, 0b001u);

    // Clear flags of RSSI, PreambelDetect, SyncAddressMatch
    const uint8_t clear_rssi_peamble_syncaddr = 0b00001011;
    this->write_register(Register::IRQ_FLAGS1, clear_rssi_peamble_syncaddr);

    // Clears FIFO overrun and clears the FIFO content.
    // Flag(s) and FIFO are cleared when this bit is set. The FIFO then
    // becomes immediately available for the next transmission / reception.
    const uint8_t fifo_overrun  = 1 << 4;
    this->write_register(Register::IRQ_FLAGS2, fifo_overrun);

    // Comment from:
    // https://github.com/Kustonium/esphome-wmbus-bridge-rawonly
    // 
    // Drop notifications left by the previous arm before arming again.
    // Counted once per clear, not by the notification count: 
    // pending notifications collapse into ONE wakeup, and
    // the SX1276 leaves hundreds a minute (one per DIO edge during a frame),
    // which would say nothing about how many false wakeups were prevented.
    ulTaskNotifyTake(pdTRUE, 0);

    // Restart receiver.
    this->write_register(Register::OP_MODE, 0b101u);

    // Signals that the synchronizer has been started
    // and running in background.
    m_synchronizer_started = true;

#else
    // Ensure the receiver is in RX mode.
    uint8_t op_mode = this->read_register(Register::OP_MODE);
    if ((op_mode & 0b111u) != 0b101u)
    {
        // Leave other flags unchanged.
        op_mode &= 0b11111000u;

        // Switch to standby mode.
        constexpr uint8_t op_standby = 0b001u;
        this->write_register(Register::OP_MODE, op_mode | op_standby);

        // Start receiver.
        constexpr uint8_t op_start = 0b101u;
        this->write_register(Register::OP_MODE, op_mode | op_start);
    }

    // Restart the receiver chain, preserving AFC, AGC and RxTrigger.
    // AFC is enabled, so restart with PLL lock.
    const uint8_t rx_config = this->read_register(Register::RX_CONFIG);
    constexpr uint8_t restart_rx_without_pll_lock = 1 << 6;
    constexpr uint8_t restart_rx_with_pll_lock    = 1 << 5;
    this->write_register(Register::RX_CONFIG, 
        rx_config
#if (SX1276_USE_AFC == 1)
        | restart_rx_with_pll_lock      // use of frequency changed
#else
        | restart_rx_without_pll_lock   // because using no AFC
#endif
    );

    // Clear RSSI and PreambleDetect flags.
    const uint8_t clear_rssi_peamble = 0b00001010;
    this->write_register(Register::IRQ_FLAGS1, clear_rssi_peamble);

    // Clear FIFO and implicitly reset Timeout and SyncAddressMatch.
    // Flag(s) and FIFO are cleared when this bit is set. The FIFO then
    // becomes immediately available for the next transmission / reception.
    const uint8_t fifo_overrun  = 1 << 4;
    this->write_register(Register::IRQ_FLAGS2, fifo_overrun);

    // FIX AFC value
#if (SX1276_USE_AFC == 0)
    constexpr int32_t afc_val = SX1276_USE_FIX_AFC_HZ;
    constexpr int16_t afc_reg = ((int64_t)afc_val * (1 << 19)) / F_OSC_HZ;
    ESP_LOGVV(TAG, "Set AFC startup value %d Hz", afc_reg);
    this->write_register(Register::AFC_MSB, { byte(afc_reg, 1), byte(afc_reg, 0) });
#endif

    // FIX LNA value
#if (SX1276_USE_AGC == 0)
    constexpr uint8_t lna_gain_0db  = 0b001 << 5;   //   0 dB
    constexpr uint8_t lna_gain_6db  = 0b010 << 5;   //  -6 dB
    constexpr uint8_t lna_gain_12db = 0b011 << 5;   // -12 dB
    constexpr int16_t lna_boost_hf  = 0b11;
    ESP_LOGVV(TAG, "Set LNA gain");
    this->write_register(Register::LNA, 0
        | lna_gain_0db
        );
#endif

    // Discard pending DIO1 notifications.
    // 
    // Comment from:
    // https://github.com/Kustonium/esphome-wmbus-bridge-rawonly
    // 
    // Drop notifications left by the previous arm before arming again.
    // Counted once per clear, not by the notification count: 
    // pending notifications collapse into ONE wakeup, and
    // the SX1276 leaves hundreds a minute (one per DIO edge during a frame),
    // which would say nothing about how many false wakeups were prevented.
    ulTaskNotifyTake(pdTRUE, 0);

    // Signals that the synchronizer has been started
    // and running in background.
    m_synchronizer_started = true;
#endif
}

/******************************************************************************
 * Try to receive a complete packet from the radio.
 */
bool SX1276::receive_packet_in_task(Packet& packet, uint32_t total_wait_ms)
{
    RxMetrics rx_metrics;

    const uint32_t notify_ms = WMBUS_NOTIFY_WAIT_MS;
    const uint32_t hop_ms    = 100;
    const uint32_t rssi_ms   = 1000;

    const TickType_t notify_ticks = ms_to_ticks_at_least(notify_ms);
    const TickType_t hop_ticks    = ms_to_ticks_at_least(hop_ms);

    const uint32_t time_start = millis();

    constexpr size_t FEI_CNT = std::size(rx_metrics.radio.fei_);
    int16_t fei_first[FEI_CNT] = {0};
    int16_t fei_last[2] = {0};
    WelfordStatistics fei_stat;

    uint16_t rssi_time     = 0;
    uint16_t loop_timeouts = 0;
    uint16_t irq_flags     = 0;
    bool     got_irq       = false;

    if (!m_synchronizer_started)
        restart_receiver();

    while (millis() - time_start < total_wait_ms)
    {
        /***
         * Wait for interrupt, e.g. FIFO threshold
         */
        if (ulTaskNotifyTake(pdTRUE, hop_ticks))
        {
            got_irq = true;
            break;
        }

        /***
         * Double check for data in FIFO
         */
        irq_flags = read_irq_flags();
        if (irq_flags & IrqFlags::FifoLevel)
        {
            got_irq = true;
            break;
        }

        /***
         * Read RSSI from empty channel as noise floor.
         */
        // if (!(irq_flags & IrqFlags::Rssi))
        {
            rssi_time += hop_ms;
            if (rssi_time++ >= rssi_ms)
            {
                rssi_time = 0;
                smooth_noise_floor(get_rssi());
            }
        }

        /***
         * Restarts synchronizer once per two hops, 
         * restarts also the AGC and AFC
         * but do not restart if we are in receiving state
         */
#if SX1276_USE_RESTART_ON_WAIT && SX1276_USE_AFC
        if (((irq_flags & IrqFlags::Rssi) || (irq_flags & IrqFlags::PreambleDetect))
        &&  (irq_flags & IrqFlags::FifoEmpty)
        && !(irq_flags & IrqFlags::SyncAddressMatch))
        {
            if (loop_timeouts++ > 1)
            {
                restart_receiver();
                loop_timeouts = 0;
            }
        }
#elif SX1276_USE_RESTART_ON_WAIT
        restart_receiver();
#endif
    }

    if (!got_irq)
    {
        // timeout
        restart_receiver();
        return false;
    }

    rx_metrics.time.started_us = esp_timer_get_time();
    packet_timestamp(packet).sample_time();
    read_radio_metrics(rx_metrics.radio);

#if (SX1276_USE_SYNC_0x543d54 || SX1276_USE_SYNC_0x55543d54) 
    packet_data(packet).push_back(0x54);
#endif

    /***
     * Read the packet until we get a byte-timeout
     */
    loop_timeouts = 0;
    while (loop_timeouts < 10)
    {
        size_t chunk_size = 0;
        irq_flags = read_irq_flags();

        if (packet_data(packet).size() >= 512)
            break;

        if (irq_flags & IrqFlags::FifoLevel)
        {
            /***
             * Read N bytes up to the FIFO threshold. 
             */
            chunk_size = FIFO_CHUNK_SIZE;
        }
#if SX1276_USE_FIFO_EMPTY
        else if ((irq_flags & IrqFlags::FifoEmpty) == 0)
        {
            /***
             * Read a single byte from FIFO
             */
            chunk_size = 1;
        }
#endif
        else
        {
            /***
             * Wait for FIFO interrupt or timeout.
             */
            if (!ulTaskNotifyTake(pdTRUE, notify_ticks))
            {
                /***
                 * Stop the read loop if we receive no more data.
                 */
                loop_timeouts++;
            }
            else
            {
                /***
                 * IRQ detected
                 */
                loop_timeouts = 0;
            }

            /***
             * Read all received data from FIFO in next loop
             * or stop with loop timeout.
             */
            continue;
        }

        /***
         * Sample FEI before reading FIFO
         */
        fei_last[0] = read_fei_value();

        /***
         * Process IRQ
         * Read a chunk from FIFO appended to packet.
         */
        size_t offset = packet_data(packet).size();
        packet_data(packet).resize(offset + chunk_size);
        std::span<uint8_t> new_data(packet_data(packet).data() + offset, chunk_size);
        read_fifo(new_data);
        rx_metrics.time.completed_us = esp_timer_get_time();

        /***
         * Sample FEI after reading FIFO
         */
        fei_last[1] = read_fei_value();

        /***
         * Check for unvalid packet or end of packet.
         */
        size_t size = packet_data(packet).size();
        if (size >= Packet::HEAD_SIZE)
        {
            size_t expected_size = packet.expected_size();

            // Wrong header?
            if (expected_size == 0)
                break;

            // Packet completed?
            if (expected_size <= size)
                break;
        }


        if (fei_stat.count < FEI_CNT)
            fei_first[fei_stat.count] = fei_last[0];
        fei_stat.add(fei_last[0]);

        if (fei_stat.count < FEI_CNT)
            fei_first[fei_stat.count] = fei_last[1];
        fei_stat.add(fei_last[1]);
    }

    /***
     * Restarts Synchronizer, restarts also the AGC and AFC
     */
    restart_receiver();

    /***
     * Finalize FEI statistics
     */
    rx_metrics.radio.fei_hz     = to_freqency(fei_stat.mean);
    rx_metrics.radio.fei_dev_hz = to_freqency(fei_stat.deviation());
    rx_metrics.radio.fei_cnt    = (uint8_t)fei_stat.count;

    for (size_t i = 0; i < FEI_CNT; i++)
        rx_metrics.radio.fei_[i] = to_freqency(fei_first[i]);

    /***
     * Finalyze the packet.
     */
    rx_metrics.time.finalized_us = esp_timer_get_time();
    packet_metrics(packet) = rx_metrics;
    return true;
}

/******************************************************************************
 * Read data from FIFO
 */
void SX1276::read_fifo(std::span<uint8_t> buffer)
{
    read_register(Register::FIFO, buffer);
}

//*****************************************************************************
#if 0
bool SX1276::read(std::span<uint8_t> buffer, TickType_t first_byte_timeout)
{
    if (this->dio1_pin_->digital_read() 
    && !ulTaskNotifyTake(pdTRUE, first_byte_timeout))
    {
        return false;
    }

    // Read the remaining bytes into the receive buffer.
    // (!buffer.empty()) is eqivalent to (buffer.size() > 0)
    while (!buffer.empty())
    {
        if (this->dio1_pin_->digital_read())
        {
            if (!ulTaskNotifyTake(pdTRUE, SINGLE_BYTE_TIMEOUT))
                return false;
        }

        this->enable();
        this->transfer_byte(static_cast<uint8_t>(Register::FIFO));
        while (!buffer.empty() && !this->dio1_pin_->digital_read())
        {
            buffer.front() = this->transfer_byte(0x00);
            buffer = buffer.subspan(1);
        }
        this->disable();
    }

    return true;
}
#else 
bool SX1276::read(std::span<uint8_t> buffer, TickType_t first_byte_timeout)
{
    TickType_t ticks = first_byte_timeout;

#if (SX1276_USE_SYNC_0x543d54)
    if (buffer.size() == 3)
    {
        // reconstruct first byte of C1 header.
        buffer.front() = 0x54;
        buffer = buffer.subspan(1);
    }
#endif

    // Read the remaining bytes into the receive buffer.
    // (!buffer.empty()) is eqivalent to (buffer.size() > 0)
    while (!buffer.empty())
    {
        this->enable();
        bool fifo_empty = this->dio1_pin_->digital_read();
        if (!fifo_empty)
        {
            this->transfer_byte(static_cast<uint8_t>(Register::FIFO));
            buffer.front() = this->transfer_byte(0x00);
            buffer = buffer.subspan(1);
        }
        this->disable();

        if (fifo_empty
        &&  this->dio1_pin_->digital_read() 
        &&  !ulTaskNotifyTake(pdTRUE, ticks))
        {
            return false;   // timeout
        }

        ticks = SINGLE_BYTE_TIMEOUT;
    }

    return true;
}
#endif
//*****************************************************************************

bool SX1276::is_fifo_overrun()
{
    uint8_t val = this->read_register(Register::IRQ_FLAGS2);
    return ((val & (1 << 4)) != 0);
}

/******************************************************************************
 * Read IRQ flags from radio
 */
uint16_t SX1276::read_irq_flags()
{
    std::array<uint8_t, 2> reg_irq{ 0x00, 0x00 };
    read_register(Register::IRQ_FLAGS1, reg_irq);
    return to_uint16(reg_irq[0], reg_irq[1]);
}

/******************************************************************************
 * Read metrics from radio registers
 */
void SX1276::read_radio_metrics(RadioMetrics& metrics)
{
    metrics.noise_dbm = get_noise_floor();
    metrics.rssi_dbm  = get_rssi();
    metrics.lna_db    = get_lna();

    metrics.afc_on = (SX1276_USE_AFC == 1);

    // Preamble detection indicates that the AFC trigger condition was met.
    // This does not guarantee that AFC completed successfully.
    uint16_t irq_flags = read_irq_flags();
    metrics.afc_valid = ((irq_flags & IrqFlags::PreambleDetect) != 0);

    // FEI must read separate from AFC register pair.
    metrics.afc_hz = read_afc_hz();
    metrics.fei_hz = read_fei_hz();

    std::array<uint8_t, 2> reg_irq{ 0x00, 0x00 };
    read_register(Register::IRQ_FLAGS1, reg_irq);
    metrics.irq = to_uint16(reg_irq[0], reg_irq[1]);

    metrics.sampled_us = esp_timer_get_time();
}

//*****************************************************************************

int8_t SX1276::get_lna()
{
    uint8_t lna = read_register(Register::LNA);
    const int8_t lna_db[8] = {127, 0, -6, -12, -24, -36, -48, -127};
    return lna_db[(lna >> 5) & 0b111];
}

//*****************************************************************************

int8_t SX1276::get_rssi()
{
    uint8_t rssi = this->read_register(Register::RSSI_VALUE);
    return (int8_t)(-rssi / 2);
}

//*****************************************************************************

int8_t SX1276::get_noise_floor()
{
    int32_t val = (m_noise_floor + 8) / 16;
    if (val >= 0)
        return 0;
    if (val < -127)
        return (int8_t)(- 127);
    return (int8_t)(val);
}

//*****************************************************************************
// Read FEI value
int16_t SX1276::read_fei_value()
{
    std::array<uint8_t, 2> reg_fei{ 0x00, 0x00 };
    read_register(Register::FEI_MSB, reg_fei);
    return to_int16(reg_fei[0], reg_fei[1]);
}

float SX1276::read_fei_hz()
{
    std::array<uint8_t, 2> reg_fei{ 0x00, 0x00 };
    read_register(Register::FEI_MSB, reg_fei);
    return to_freqency(reg_fei[0], reg_fei[1]);
}

//*****************************************************************************
// Read AFC value
int16_t SX1276::read_afc_value()
{
    std::array<uint8_t, 2> reg_afc{ 0x00, 0x00 };
    read_register(Register::AFC_MSB, reg_afc);
    return to_int16(reg_afc[0], reg_afc[1]);
}

float SX1276::read_afc_hz()
{
    std::array<uint8_t, 2> reg_afc{ 0x00, 0x00 };
    read_register(Register::AFC_MSB, reg_afc);
    return to_freqency(reg_afc[0], reg_afc[1]);
}

//*****************************************************************************

void SX1276::smooth_noise_floor(int8_t rssi)
{
    int32_t val = rssi;
    if (m_noise_floor >= 0)
        m_noise_floor = 16 * val;
    else
        m_noise_floor += val - (m_noise_floor + 8) / 16; 
}

//*****************************************************************************

const char* SX1276::get_name()
{ 
    return TAG;
}

//*****************************************************************************

uint8_t SX1276::read_register(Register address)
{
    std::array<uint8_t, 2> transaction{ static_cast<uint8_t>(address), 0x00 };
    this->spi_transaction(transaction);
    return transaction[1];
}

//*****************************************************************************
// Read multiple values from a register set starting at register address.

void SX1276::read_register(Register start_address, std::span<uint8_t> data)
{
    // activate SPI-CS
    this->enable();

    // transfer the register address
    this->transfer_byte(static_cast<uint8_t>(start_address));

    // Read byte by byte
    for (uint8_t& byte : data)
    {
        byte = this->transfer_byte(0x00);
    }

    // deactivate SPI-CS
    this->disable();
}

//*****************************************************************************

void SX1276::write_register(Register address, std::initializer_list<uint8_t> data)
{
    this->enable();
    this->write_byte(static_cast<uint8_t>(address) | 0x80);
    this->write_array(data.begin(), data.size());
    this->disable();
}

//*****************************************************************************
}}  // namespace esphome { namespace wmbus_radio {
//*****************************************************************************
