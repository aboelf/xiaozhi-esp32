#include "du1906_dsp_driver.h"

#include <algorithm>
#include <cstring>

#include <cJSON.h>
#include <esp_heap_caps.h>
#include <esp_log.h>

namespace {
constexpr const char* kTag = "Du1906Dsp";

constexpr uint8_t kSpiCmdStatus = 0x0F;
constexpr uint8_t kSpiCmdReadPayload = 0x0B;
constexpr uint8_t kSpiCmdWritePayload = 0x02;

constexpr uint8_t kDspOpReadReg = 0x52;
constexpr uint8_t kDspOpWriteReg = 0x56;
constexpr uint8_t kDspOpReadBlock = 0x5A;
constexpr uint8_t kDspOpWriteBlock = 0x5E;

constexpr uint32_t kDspBootCtrlReg = 0x80003814;
constexpr uint32_t kDspBootSramReg = 0x80003818;
constexpr uint32_t kDspBootLenReg = 0x8000381C;
constexpr uint32_t kDspBootDstReg = 0x80003820;
constexpr uint32_t kDspBootRun0Reg = 0x80003824;
constexpr uint32_t kDspBootRun1Reg = 0x80003828;

constexpr uint32_t kBootCmdCopyVerify = 0x7E55AA01;
constexpr uint32_t kBootCmdRun = 0x7E55AA02;

constexpr esp_partition_subtype_t kDspPartitionSubtype = static_cast<esp_partition_subtype_t>(0x24);
constexpr size_t kMaxSpiBlkSize = 256;
constexpr size_t kDmaBufSize = 272;
constexpr size_t kDownloadChunkSize = 1024;
constexpr size_t kPcmChannelOffset = 0x500;
constexpr uint8_t kHostCmdStartWakeup = 0xA3;
constexpr uint8_t kHostCmdStopWakeup = 0xA4;

inline void EncodeAddrBigEndian(uint32_t addr, uint8_t out[4]) {
    out[0] = static_cast<uint8_t>((addr >> 24) & 0xFF);
    out[1] = static_cast<uint8_t>((addr >> 16) & 0xFF);
    out[2] = static_cast<uint8_t>((addr >> 8) & 0xFF);
    out[3] = static_cast<uint8_t>(addr & 0xFF);
}

inline void EncodeDataLittleEndian(uint32_t val, uint8_t out[4]) {
    out[0] = static_cast<uint8_t>(val & 0xFF);
    out[1] = static_cast<uint8_t>((val >> 8) & 0xFF);
    out[2] = static_cast<uint8_t>((val >> 16) & 0xFF);
    out[3] = static_cast<uint8_t>((val >> 24) & 0xFF);
}

inline uint32_t DecodeDataLittleEndian(const uint8_t in[4]) {
    return static_cast<uint32_t>(in[0]) | (static_cast<uint32_t>(in[1]) << 8) |
           (static_cast<uint32_t>(in[2]) << 16) | (static_cast<uint32_t>(in[3]) << 24);
}
}  // namespace

Du1906DspDriver::Du1906DspDriver(const Config& config) : config_(config) {
    dma_tx_buf_ = static_cast<uint8_t*>(heap_caps_malloc(kDmaBufSize, MALLOC_CAP_DMA));
    dma_rx_buf_ = static_cast<uint8_t*>(heap_caps_malloc(kDmaBufSize, MALLOC_CAP_DMA));
    dl_chunk_buf_ = static_cast<uint8_t*>(heap_caps_malloc(kDownloadChunkSize, MALLOC_CAP_8BIT));
}

Du1906DspDriver::~Du1906DspDriver() {
    ReleaseSpi();
    if (dma_tx_buf_ != nullptr) {
        heap_caps_free(dma_tx_buf_);
        dma_tx_buf_ = nullptr;
    }
    if (dma_rx_buf_ != nullptr) {
        heap_caps_free(dma_rx_buf_);
        dma_rx_buf_ = nullptr;
    }
    if (dl_chunk_buf_ != nullptr) {
        heap_caps_free(dl_chunk_buf_);
        dl_chunk_buf_ = nullptr;
    }
}

void Du1906DspDriver::ReleaseSpi() {
    StopWakeupListener();
    ready_ = false;
    if (spi_dev_ != nullptr) {
        spi_bus_remove_device(spi_dev_);
        spi_dev_ = nullptr;
    }
    if (spi_bus_owned_) {
        spi_bus_free(config_.spi_host);
        spi_bus_owned_ = false;
    }
}

uint8_t Du1906DspDriver::ProbeSpiPinout(const Config& cfg, const char* label) {
    if (cfg.miso_pin == GPIO_NUM_NC || cfg.reset_pin == GPIO_NUM_NC ||
        cfg.mosi_pin == GPIO_NUM_NC || cfg.sclk_pin == GPIO_NUM_NC || cfg.cs_pin == GPIO_NUM_NC) {
        return 0xFF;
    }

    gpio_config_t miso_cfg = {};
    miso_cfg.pin_bit_mask = 1ULL << cfg.miso_pin;
    miso_cfg.mode = GPIO_MODE_INPUT;
    miso_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    miso_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    miso_cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&miso_cfg);

    gpio_config_t rst_cfg = {};
    rst_cfg.pin_bit_mask = 1ULL << cfg.reset_pin;
    rst_cfg.mode = GPIO_MODE_OUTPUT;
    rst_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    rst_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    rst_cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&rst_cfg);

    gpio_set_level(cfg.reset_pin, 0);
    vTaskDelay(pdMS_TO_TICKS(100));
    const int miso_rst0 = gpio_get_level(cfg.miso_pin);

    gpio_set_level(cfg.reset_pin, 1);
    vTaskDelay(pdMS_TO_TICKS(100));
    const int miso_rst1 = gpio_get_level(cfg.miso_pin);

    spi_bus_config_t bus_cfg = {};
    bus_cfg.mosi_io_num = cfg.mosi_pin;
    bus_cfg.miso_io_num = cfg.miso_pin;
    bus_cfg.sclk_io_num = cfg.sclk_pin;
    bus_cfg.quadwp_io_num = -1;
    bus_cfg.quadhd_io_num = -1;
    bus_cfg.max_transfer_sz = 64;

    bool own_bus = false;
    esp_err_t ret = spi_bus_initialize(cfg.spi_host, &bus_cfg, SPI_DMA_CH_AUTO);
    if (ret == ESP_OK) {
        own_bus = true;
    } else if (ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(kTag, "Probe [%s] spi_bus_initialize failed: %s", label, esp_err_to_name(ret));
        return 0xFF;
    }

    spi_device_interface_config_t dev_cfg = {};
    dev_cfg.clock_speed_hz = cfg.clock_hz;
    dev_cfg.mode = 0;
    dev_cfg.spics_io_num = cfg.cs_pin;
    dev_cfg.queue_size = 2;
    spi_device_handle_t dev = nullptr;
    ret = spi_bus_add_device(cfg.spi_host, &dev_cfg, &dev);
    if (ret != ESP_OK) {
        ESP_LOGW(kTag, "Probe [%s] spi_bus_add_device failed: %s", label, esp_err_to_name(ret));
        if (own_bus) {
            spi_bus_free(cfg.spi_host);
        }
        return 0xFF;
    }

    auto* tx = static_cast<uint8_t*>(heap_caps_malloc(16, MALLOC_CAP_DMA));
    auto* rx = static_cast<uint8_t*>(heap_caps_malloc(16, MALLOC_CAP_DMA));
    uint8_t st_after_hdr = 0xFF;
    uint8_t st_bare = 0xFF;
    if (tx != nullptr && rx != nullptr) {
        std::memset(tx, 0, 16);
        std::memset(rx, 0, 16);
        tx[0] = 0xAA;
        tx[1] = 0x00;
        spi_transaction_t t1 = {};
        t1.length = 16;
        t1.tx_buffer = tx;
        spi_device_transmit(dev, &t1);

        tx[0] = kDspOpReadReg;
        tx[1] = 0xA0;
        tx[2] = 0x07;
        tx[3] = 0xFF;
        tx[4] = 0x00;
        spi_transaction_t t2 = {};
        t2.length = 40;
        t2.tx_buffer = tx;
        spi_device_transmit(dev, &t2);

        std::memset(tx, 0, 16);
        std::memset(rx, 0, 16);
        tx[0] = kSpiCmdStatus;
        spi_transaction_t t3 = {};
        t3.length = 16;
        t3.tx_buffer = tx;
        t3.rx_buffer = rx;
        if (spi_device_transmit(dev, &t3) == ESP_OK) {
            st_after_hdr = rx[1];
        }

        std::memset(tx, 0, 16);
        std::memset(rx, 0, 16);
        tx[0] = kSpiCmdStatus;
        spi_transaction_t t4 = {};
        t4.length = 16;
        t4.tx_buffer = tx;
        t4.rx_buffer = rx;
        if (spi_device_transmit(dev, &t4) == ESP_OK) {
            st_bare = rx[1];
        }
    }
    if (tx != nullptr) {
        heap_caps_free(tx);
    }
    if (rx != nullptr) {
        heap_caps_free(rx);
    }

    spi_bus_remove_device(dev);
    if (own_bus) {
        spi_bus_free(cfg.spi_host);
    }
    gpio_reset_pin(cfg.mosi_pin);
    gpio_reset_pin(cfg.miso_pin);
    gpio_reset_pin(cfg.sclk_pin);
    gpio_reset_pin(cfg.cs_pin);

    ESP_LOGI(kTag,
             "Probe [%s] MOSI=%d MISO=%d SCLK=%d CS=%d RST=%d: miso_rst0=%d miso_rst1=%d "
             "st_hdr=0x%02x st_bare=0x%02x",
             label, cfg.mosi_pin, cfg.miso_pin, cfg.sclk_pin, cfg.cs_pin, cfg.reset_pin, miso_rst0,
             miso_rst1, st_after_hdr, st_bare);
    return st_after_hdr;
}

bool Du1906DspDriver::InitGpioAndSpi() {
    if (dma_tx_buf_ == nullptr || dma_rx_buf_ == nullptr || dl_chunk_buf_ == nullptr) {
        ESP_LOGE(kTag, "Failed to allocate DSP driver DMA/chunk buffers");
        return false;
    }

    gpio_config_t rst_cfg = {};
    rst_cfg.pin_bit_mask = 1ULL << config_.reset_pin;
    rst_cfg.mode = GPIO_MODE_OUTPUT;
    rst_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    rst_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    rst_cfg.intr_type = GPIO_INTR_DISABLE;
    if (gpio_config(&rst_cfg) != ESP_OK) {
        ESP_LOGE(kTag, "Failed to configure DSP reset GPIO %d", config_.reset_pin);
        return false;
    }
    gpio_set_level(config_.reset_pin, 1);

    spi_bus_config_t bus_cfg = {};
    bus_cfg.mosi_io_num = config_.mosi_pin;
    bus_cfg.miso_io_num = config_.miso_pin;
    bus_cfg.sclk_io_num = config_.sclk_pin;
    bus_cfg.quadwp_io_num = -1;
    bus_cfg.quadhd_io_num = -1;
    bus_cfg.max_transfer_sz = 512;

    esp_err_t ret = spi_bus_initialize(config_.spi_host, &bus_cfg, SPI_DMA_CH_AUTO);
    if (ret == ESP_OK) {
        spi_bus_owned_ = true;
    } else if (ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(kTag, "spi_bus_initialize failed: %s", esp_err_to_name(ret));
        return false;
    }

    spi_device_interface_config_t dev_cfg = {};
    dev_cfg.clock_speed_hz = config_.clock_hz;
    dev_cfg.mode = 0;
    dev_cfg.spics_io_num = config_.cs_pin;
    dev_cfg.queue_size = 7;
    ret = spi_bus_add_device(config_.spi_host, &dev_cfg, &spi_dev_);
    if (ret != ESP_OK) {
        ESP_LOGE(kTag, "spi_bus_add_device failed: %s", esp_err_to_name(ret));
        return false;
    }

    ESP_LOGI(kTag, "SPI ready (MOSI=%d MISO=%d SCLK=%d CS=%d RST=%d IRQ=%d)", config_.mosi_pin,
             config_.miso_pin, config_.sclk_pin, config_.cs_pin, config_.reset_pin,
             config_.irq_pin);
    return true;
}

void Du1906DspDriver::Reset() {
    gpio_set_level(config_.reset_pin, 0);
    vTaskDelay(pdMS_TO_TICKS(100));
    gpio_set_level(config_.reset_pin, 1);
    vTaskDelay(pdMS_TO_TICKS(100));
}

bool Du1906DspDriver::SpiWriteRaw(const uint8_t* data, size_t len) {
    if (len == 0 || len > kDmaBufSize) {
        return false;
    }
    std::memcpy(dma_tx_buf_, data, len);
    spi_transaction_t t = {};
    t.length = len * 8;
    t.tx_buffer = dma_tx_buf_;
    return spi_device_transmit(spi_dev_, &t) == ESP_OK;
}

bool Du1906DspDriver::SpiReadRaw(const uint8_t* cmd, size_t cmd_len, uint8_t* rx, size_t rx_len) {
    const size_t total = cmd_len + rx_len;
    if (total == 0 || total > kDmaBufSize) {
        return false;
    }
    std::memset(dma_tx_buf_, 0, total);
    std::memcpy(dma_tx_buf_, cmd, cmd_len);
    std::memset(dma_rx_buf_, 0, total);

    spi_transaction_t t = {};
    t.length = total * 8;
    t.tx_buffer = dma_tx_buf_;
    t.rx_buffer = dma_rx_buf_;
    if (spi_device_transmit(spi_dev_, &t) != ESP_OK) {
        return false;
    }
    std::memcpy(rx, dma_rx_buf_ + cmd_len, rx_len);
    return true;
}

uint8_t Du1906DspDriver::GetSpiStatusLocked(uint8_t* raw_out) {
    const uint8_t cmd = kSpiCmdStatus;
    uint8_t st = 0;
    if (!SpiReadRaw(&cmd, 1, &st, 1)) {
        if (raw_out != nullptr) {
            *raw_out = 0xFF;
        }
        return 0xFF;
    }
    if (raw_out != nullptr) {
        *raw_out = st;
    }
    if (st == 0) {
        return 0xFF;
    }
    return st;
}

bool Du1906DspDriver::SpiTransferLocked(uint8_t opcode, uint32_t addr, uint8_t* data, size_t len) {
    if (spi_dev_ == nullptr || len == 0 || len > kMaxSpiBlkSize) {
        return false;
    }

    const uint8_t preamble[2] = {0xAA, 0x00};
    if (!SpiWriteRaw(preamble, sizeof(preamble))) {
        return false;
    }

    uint8_t hdr[5] = {opcode, 0, 0, 0, 0};
    EncodeAddrBigEndian(addr, hdr + 1);
    if (!SpiWriteRaw(hdr, sizeof(hdr))) {
        return false;
    }

    auto wait_status = [this, opcode, addr](auto pred) {
        uint8_t last_raw_st = 0xFF;
        for (int attempt = 0; attempt < 4; ++attempt) {
            const uint8_t st = GetSpiStatusLocked(&last_raw_st);
            if (pred(st)) {
                return true;
            }
        }
        ESP_LOGW(kTag, "DSP SPI op=0x%02x addr=0x%08lx status timeout (last_raw_st=0x%02x)",
                 opcode, static_cast<unsigned long>(addr), last_raw_st);
        return false;
    };

    switch (opcode) {
        case kDspOpReadReg: {
            if (!wait_status([](uint8_t st) { return (st & 0x01) == 0; })) {
                return false;
            }
            const uint8_t cmd = kSpiCmdReadPayload;
            return SpiReadRaw(&cmd, 1, data, 4);
        }
        case kDspOpWriteReg: {
            if (!wait_status([](uint8_t st) { return (st & 0x04) == 0; })) {
                return false;
            }
            uint8_t payload[5] = {kSpiCmdWritePayload, data[0], data[1], data[2], data[3]};
            return SpiWriteRaw(payload, sizeof(payload));
        }
        case kDspOpReadBlock: {
            if (!wait_status([](uint8_t st) { return (st & 0x03) == 0x02; })) {
                return false;
            }
            const uint8_t cmd = kSpiCmdReadPayload;
            return SpiReadRaw(&cmd, 1, data, len);
        }
        case kDspOpWriteBlock: {
            if (!wait_status([](uint8_t st) { return (st & 0x0C) == 0x08; })) {
                return false;
            }
            // Write directly into DMA staging buffer: [0x02][data...]
            dma_tx_buf_[0] = kSpiCmdWritePayload;
            std::memcpy(dma_tx_buf_ + 1, data, len);
            spi_transaction_t t = {};
            t.length = (len + 1) * 8;
            t.tx_buffer = dma_tx_buf_;
            return spi_device_transmit(spi_dev_, &t) == ESP_OK;
        }
        default:
            return false;
    }
}

bool Du1906DspDriver::ReadReg(uint32_t addr, uint32_t* value) {
    if (value == nullptr) {
        return false;
    }
    uint8_t buf[4] = {};
    {
        std::lock_guard<std::mutex> lock(spi_mutex_);
        if (!SpiTransferLocked(kDspOpReadReg, addr, buf, sizeof(buf))) {
            return false;
        }
    }
    *value = DecodeDataLittleEndian(buf);
    return true;
}

bool Du1906DspDriver::WriteReg(uint32_t addr, uint32_t value) {
    uint8_t buf[4];
    EncodeDataLittleEndian(value, buf);
    std::lock_guard<std::mutex> lock(spi_mutex_);
    return SpiTransferLocked(kDspOpWriteReg, addr, buf, sizeof(buf));
}

bool Du1906DspDriver::ReadBlock(uint32_t addr, uint8_t* dst, size_t len) {
    if (dst == nullptr || len == 0 || len > kMaxSpiBlkSize) {
        return false;
    }
    std::lock_guard<std::mutex> lock(spi_mutex_);
    return SpiTransferLocked(kDspOpReadBlock, addr, dst, len);
}

bool Du1906DspDriver::WriteBlock(uint32_t addr, const uint8_t* src, size_t len) {
    if (src == nullptr || len == 0 || len > kMaxSpiBlkSize) {
        return false;
    }
    std::lock_guard<std::mutex> lock(spi_mutex_);
    return SpiTransferLocked(kDspOpWriteBlock, addr, const_cast<uint8_t*>(src), len);
}

bool Du1906DspDriver::ReadMemory(uint32_t addr, uint8_t* dst, size_t len) {
    if (dst == nullptr) {
        return false;
    }
    size_t off = 0;
    while (off + kMaxSpiBlkSize <= len) {
        if (!ReadBlock(addr + off, dst + off, kMaxSpiBlkSize)) {
            return false;
        }
        off += kMaxSpiBlkSize;
    }
    while (off < len) {
        uint32_t word = 0;
        if (!ReadReg(addr + off, &word)) {
            return false;
        }
        uint8_t tmp[4];
        EncodeDataLittleEndian(word, tmp);
        const size_t n = std::min<size_t>(4, len - off);
        std::memcpy(dst + off, tmp, n);
        off += 4;
    }
    return true;
}

bool Du1906DspDriver::WriteMemory(uint32_t addr, const uint8_t* src, size_t len) {
    if (src == nullptr) {
        return false;
    }
    size_t off = 0;
    while (off + kMaxSpiBlkSize <= len) {
        if (!WriteBlock(addr + off, src + off, kMaxSpiBlkSize)) {
            return false;
        }
        off += kMaxSpiBlkSize;
    }
    while (off < len) {
        uint8_t tmp[4] = {};
        const size_t n = std::min<size_t>(4, len - off);
        std::memcpy(tmp, src + off, n);
        if (!WriteReg(addr + off, DecodeDataLittleEndian(tmp))) {
            return false;
        }
        off += 4;
    }
    return true;
}

bool Du1906DspDriver::RunDsp(uint32_t run0_addr, uint32_t run1_addr) {
    ESP_LOGI(kTag, "Run DSP cores: run0=0x%08lx run1=0x%08lx",
             static_cast<unsigned long>(run0_addr), static_cast<unsigned long>(run1_addr));
    return WriteReg(kDspBootRun0Reg, run0_addr) && WriteReg(kDspBootRun1Reg, run1_addr) &&
           WriteReg(kDspBootCtrlReg, kBootCmdRun);
}

bool Du1906DspDriver::DownloadSegment(const BinHeader& hdr, const esp_partition_t* part) {
    if (!WriteReg(kDspBootSramReg, hdr.sram_addr) || !WriteReg(kDspBootLenReg, hdr.len) ||
        !WriteReg(kDspBootDstReg, hdr.dst_addr)) {
        ESP_LOGE(kTag, "Failed writing boot metadata registers");
        return false;
    }

    size_t off = 0;
    while (off < hdr.len) {
        const size_t chunk = std::min(kDownloadChunkSize, static_cast<size_t>(hdr.len) - off);
        if (esp_partition_read(part, hdr.src_addr + off, dl_chunk_buf_, chunk) != ESP_OK) {
            ESP_LOGE(kTag, "Partition read error at 0x%08lx",
                     static_cast<unsigned long>(hdr.src_addr + off));
            return false;
        }
        if (!WriteMemory(hdr.sram_addr + off, dl_chunk_buf_, chunk)) {
            ESP_LOGE(kTag, "DSP SPI write error at 0x%08lx",
                     static_cast<unsigned long>(hdr.sram_addr + off));
            return false;
        }
        off += chunk;
    }

    if (!WriteReg(kDspBootCtrlReg, kBootCmdCopyVerify)) {
        ESP_LOGE(kTag, "Failed triggering DSP copy/verify");
        return false;
    }

    const uint32_t initial_wait_ms = static_cast<uint32_t>((hdr.len / 1000.0) * 0.6);
    if (initial_wait_ms > 0) {
        vTaskDelay(pdMS_TO_TICKS(initial_wait_ms));
    }

    bool copy_done = false;
    for (int i = 0; i < 100; ++i) {
        uint32_t status = 0;
        if (!ReadReg(kDspBootCtrlReg, &status)) {
            ESP_LOGE(kTag, "Failed reading boot control status");
            return false;
        }
        if (status == 1) {
            copy_done = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (!copy_done) {
        ESP_LOGE(kTag, "DSP copy/verify timed out for segment %lu",
                 static_cast<unsigned long>(hdr.index));
        return false;
    }

    uint8_t actual_md5[16] = {};
    for (size_t i = 0; i < 4; ++i) {
        uint32_t word = 0;
        const uint32_t md5_reg_addr = hdr.sram_addr + hdr.len + 4 + static_cast<uint32_t>(i * 4);
        if (!ReadReg(md5_reg_addr, &word)) {
            ESP_LOGE(kTag, "Failed reading DSP MD5 word %u", static_cast<unsigned>(i));
            return false;
        }
        EncodeDataLittleEndian(word, actual_md5 + i * 4);
    }

    if (std::memcmp(hdr.md5, actual_md5, 16) != 0) {
        ESP_LOGE(kTag, "MD5 mismatch on DSP segment %lu", static_cast<unsigned long>(hdr.index));
        return false;
    }
    return true;
}

bool Du1906DspDriver::LoadFirmwareFromPartition() {
    const esp_partition_t* part =
        esp_partition_find_first(ESP_PARTITION_TYPE_DATA, kDspPartitionSubtype, nullptr);
    if (part == nullptr) {
        ESP_LOGW(kTag, "No dsp_bin partition found (subtype 0x24)");
        return false;
    }

    Reset();

    // Clear runtime reg_info block before downloading new image.
    uint8_t zero_buf[sizeof(HostRegInfo)] = {};
    if (!WriteMemory(kRegInfoBaseAddr, zero_buf, sizeof(zero_buf))) {
        ESP_LOGW(kTag, "Failed clearing DSP reg_info; check SPI wiring / DSP power");
        return false;
    }

    size_t hdr_offset = 0;
    while (true) {
        BinHeader hdr = {};
        if (esp_partition_read(part, hdr_offset, &hdr, sizeof(hdr)) != ESP_OK) {
            ESP_LOGE(kTag, "Failed reading DSP header at 0x%x", static_cast<unsigned>(hdr_offset));
            return false;
        }

        if (hdr.index == 0xFFFFFFFF || hdr.total == 0xFFFFFFFF || hdr.header[0] != 'B' ||
            hdr.header[1] != 'D') {
            ESP_LOGW(kTag, "dsp_bin partition is empty or lacks valid DU1906 firmware header");
            return false;
        }

        ESP_LOGI(kTag, "DSP seg [%lu/%lu] type=0x%02x src=0x%lx dst=0x%08lx len=0x%lx sram=0x%08lx",
                 static_cast<unsigned long>(hdr.index), static_cast<unsigned long>(hdr.total),
                 hdr.type, static_cast<unsigned long>(hdr.src_addr),
                 static_cast<unsigned long>(hdr.dst_addr), static_cast<unsigned long>(hdr.len),
                 static_cast<unsigned long>(hdr.sram_addr));

        if (hdr.index == hdr.total) {
            return RunDsp(hdr.dst_addr, hdr.sram_addr);
        }

        if (hdr.type == 0xAA) {
            if (!RunDsp(hdr.dst_addr, hdr.sram_addr)) {
                return false;
            }
        } else {
            if (!DownloadSegment(hdr, part)) {
                return false;
            }
        }
        hdr_offset += sizeof(BinHeader);
    }
}

bool Du1906DspDriver::WaitForReadyRegInfo() {
    for (int attempt = 0; attempt < 100; ++attempt) {
        std::memset(&reg_info_, 0, sizeof(reg_info_));
        if (ReadMemory(kRegInfoBaseAddr, reinterpret_cast<uint8_t*>(&reg_info_),
                       sizeof(reg_info_)) &&
            reg_info_.magic_number == kRegInfoMagic) {
            ESP_LOGI(kTag,
                     "DSP ready! magic=0x%08lx pcm_base=0x%08lx cnt_reg=0x%08lx depth=%lu "
                     "cmd_que=0x%08lx",
                     static_cast<unsigned long>(reg_info_.magic_number),
                     static_cast<unsigned long>(reg_info_.ori_audio_base_addr),
                     static_cast<unsigned long>(reg_info_.ori_audio_counter_reg),
                     static_cast<unsigned long>(reg_info_.ori_aduio_depth),
                     static_cast<unsigned long>(reg_info_.dsp_cmd_que_addr));
            if (reg_info_.ver_base_addr != 0 && reg_info_.ver_info_len > 0 &&
                reg_info_.ver_info_len <= 256) {
                char ver_str[257] = {};
                if (ReadMemory(reg_info_.ver_base_addr, reinterpret_cast<uint8_t*>(ver_str),
                               reg_info_.ver_info_len)) {
                    ver_str[reg_info_.ver_info_len] = '\0';
                    ESP_LOGI(kTag, "DSP firmware version: %s", ver_str);
                }
            }
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    ESP_LOGW(kTag, "Timed out waiting for DSP magic 0x%08lx",
             static_cast<unsigned long>(kRegInfoMagic));
    return false;
}

bool Du1906DspDriver::Init() {
    if (ready_) {
        return true;
    }
    if (!InitGpioAndSpi()) {
        return false;
    }
    if (!LoadFirmwareFromPartition()) {
        return false;
    }
    if (!WaitForReadyRegInfo()) {
        return false;
    }
    ready_ = true;
    return true;
}

bool Du1906DspDriver::OpenPcm0() {
    if (!ready_ || reg_info_.ori_audio_base_addr == 0 || reg_info_.ori_aduio_depth == 0) {
        return false;
    }
    pcm_base_addr_ = reg_info_.ori_audio_base_addr;
    if (!ReadReg(reg_info_.ori_audio_counter_reg, &pcm_frame_cnt_)) {
        return false;
    }
    pcm_opened_ = true;
    ESP_LOGI(kTag, "PCM0 opened: base=0x%08lx start_cnt=%lu depth=%lu",
             static_cast<unsigned long>(pcm_base_addr_),
             static_cast<unsigned long>(pcm_frame_cnt_),
             static_cast<unsigned long>(reg_info_.ori_aduio_depth));
    return true;
}

int Du1906DspDriver::ReadPcm0Frame(int16_t* out_samples) {
    if (!ready_ || !pcm_opened_ || out_samples == nullptr) {
        return -1;
    }
    uint32_t dsp_cnt = 0;
    if (!ReadReg(reg_info_.ori_audio_counter_reg, &dsp_cnt)) {
        return -1;
    }
    if (pcm_frame_cnt_ >= dsp_cnt) {
        return 0;
    }

    // Resync if host fell behind by a full ring buffer wrap.
    const uint32_t depth = reg_info_.ori_aduio_depth;
    if (dsp_cnt - pcm_frame_cnt_ >= depth) {
        pcm_frame_cnt_ = dsp_cnt - 1;
    }

    const uint32_t slot = pcm_frame_cnt_ % depth;
    const uint32_t addr = pcm_base_addr_ + (slot << 11) + kPcmChannelOffset;
    if (!ReadMemory(addr, reinterpret_cast<uint8_t*>(out_samples), kPcmFrameBytes)) {
        return -1;
    }
    ++pcm_frame_cnt_;
    return static_cast<int>(kPcmFrameSamples);
}

void Du1906DspDriver::ClosePcm0() {
    pcm_opened_ = false;
    pcm_base_addr_ = 0;
    pcm_frame_cnt_ = 0;
}

bool Du1906DspDriver::SendHostCommand(uint8_t type, uint16_t len, uint32_t data_or_addr) {
    if (!ready_ || reg_info_.host_cmd_que_addr == 0 || reg_info_.host_cmd_que_depth == 0) {
        return false;
    }

    uint32_t cnt = 0;
    if (!ReadReg(reg_info_.host_cmd_cnt_reg, &cnt)) {
        return false;
    }
    ++cnt;

    const uint32_t slot = cnt % reg_info_.host_cmd_que_depth;
    const uint32_t slot_addr = reg_info_.host_cmd_que_addr + slot * reg_info_.host_cmd_que_stride;

    uint8_t pkt[16] = {};
    const uint32_t id = next_host_cmd_id_++;
    EncodeDataLittleEndian(id, pkt + 0);
    pkt[4] = type;
    pkt[10] = static_cast<uint8_t>(len & 0xFF);
    pkt[11] = static_cast<uint8_t>((len >> 8) & 0xFF);
    EncodeDataLittleEndian(data_or_addr, pkt + 12);

    if (!WriteMemory(slot_addr, pkt, sizeof(pkt))) {
        return false;
    }
    return WriteReg(reg_info_.host_cmd_cnt_reg, cnt);
}

void IRAM_ATTR Du1906DspDriver::GpioIsrHandler(void* arg) {
    auto* self = static_cast<Du1906DspDriver*>(arg);
    if (self->irq_queue_ != nullptr) {
        uint8_t ev = 1;
        BaseType_t woken = pdFALSE;
        xQueueSendFromISR(self->irq_queue_, &ev, &woken);
        if (woken == pdTRUE) {
            portYIELD_FROM_ISR();
        }
    }
}

void Du1906DspDriver::WakeupTaskEntry(void* arg) {
    auto* self = static_cast<Du1906DspDriver*>(arg);
    self->WakeupTaskLoop();
    vTaskDelete(nullptr);
}

void Du1906DspDriver::WakeupTaskLoop() {
    uint8_t ev = 0;
    bool logged_heartbeat = false;
    uint32_t irq_hits = 0;
    while (irq_running_) {
        const BaseType_t got_ev = xQueueReceive(irq_queue_, &ev, pdMS_TO_TICKS(150));
        if (!irq_running_) {
            break;
        }
        if (got_ev == pdTRUE) {
            if (ev == 0) {
                break;
            }
            ++irq_hits;
        }
        uint32_t dsp_cnt = 0;
        if (!ReadReg(reg_info_.dsp_cmd_cnt_reg, &dsp_cnt)) {
            continue;
        }
        while (sdk_read_cmd_cnt_ < dsp_cnt) {
            const uint32_t slot = sdk_read_cmd_cnt_ % reg_info_.dsp_cmd_que_depth;
            const uint32_t slot_addr =
                reg_info_.dsp_cmd_que_addr + slot * reg_info_.dsp_cmd_que_stride;
            uint8_t raw[32] = {};
            const size_t read_len = std::min<size_t>(sizeof(raw), reg_info_.dsp_cmd_que_stride);
            if (!ReadMemory(slot_addr, raw, read_len)) {
                break;
            }
            ++sdk_read_cmd_cnt_;

            const uint8_t type = raw[4];
            const uint16_t payload_len =
                static_cast<uint16_t>(raw[10]) | (static_cast<uint16_t>(raw[11]) << 8);
            const uint32_t payload_addr = DecodeDataLittleEndian(raw + 12);

            if (type == 2) {
                if (!logged_heartbeat) {
                    ESP_LOGI(kTag, "DSP heartbeat active (cnt=%lu irq_hits=%lu)",
                             static_cast<unsigned long>(dsp_cnt),
                             static_cast<unsigned long>(irq_hits));
                    logged_heartbeat = true;
                }
            } else {
                ESP_LOGI(kTag,
                         "DSP event: type=%u len=%u addr_or_val=0x%08lx (cnt=%lu irq_hits=%lu)",
                         type, payload_len, static_cast<unsigned long>(payload_addr),
                         static_cast<unsigned long>(dsp_cnt),
                         static_cast<unsigned long>(irq_hits));
            }

            if (type == 1 && on_wakeup_) {
                if (payload_len >= 5 && payload_len < 1024) {
                    char* json_buf =
                        static_cast<char*>(heap_caps_malloc(payload_len + 1, MALLOC_CAP_8BIT));
                    if (json_buf != nullptr) {
                        if (ReadMemory(payload_addr, reinterpret_cast<uint8_t*>(json_buf),
                                       payload_len)) {
                            json_buf[payload_len] = '\0';
                            std::string word = "小度小度";
                            cJSON* root = cJSON_Parse(json_buf);
                            if (root != nullptr) {
                                cJSON* wp = cJSON_GetObjectItem(root, "wakeup_words");
                                if (cJSON_IsString(wp) && wp->valuestring != nullptr &&
                                    wp->valuestring[0] != '\0') {
                                    word = wp->valuestring;
                                }
                                cJSON_Delete(root);
                            }
                            ESP_LOGI(kTag, "DSP wakeup event: %s", word.c_str());
                            on_wakeup_(word);
                        }
                        heap_caps_free(json_buf);
                    }
                } else {
                    ESP_LOGI(kTag, "DSP wakeup event (inline/default): 小度小度");
                    on_wakeup_("小度小度");
                }
            }
        }
    }
    irq_task_ = nullptr;
}

bool Du1906DspDriver::StartWakeupListener(std::function<void(const std::string&)> on_wakeup) {
    if (!ready_ || config_.irq_pin == GPIO_NUM_NC) {
        return false;
    }
    if (reg_info_.dsp_cmd_que_depth == 0 || reg_info_.dsp_cmd_que_stride < 16) {
        ESP_LOGW(kTag, "Invalid DSP cmd queue metadata (depth=%lu stride=%lu)",
                 static_cast<unsigned long>(reg_info_.dsp_cmd_que_depth),
                 static_cast<unsigned long>(reg_info_.dsp_cmd_que_stride));
        return false;
    }
    if (irq_running_) {
        return true;
    }
    on_wakeup_ = std::move(on_wakeup);

    if (!ReadReg(reg_info_.dsp_cmd_cnt_reg, &sdk_read_cmd_cnt_)) {
        ESP_LOGW(kTag, "Failed reading dsp_cmd_cnt_reg");
        return false;
    }

    irq_queue_ = xQueueCreate(32, sizeof(uint8_t));
    if (irq_queue_ == nullptr) {
        return false;
    }

    gpio_config_t irq_cfg = {};
    irq_cfg.pin_bit_mask = 1ULL << config_.irq_pin;
    irq_cfg.mode = GPIO_MODE_INPUT;
    irq_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    // Original bds_light SDK sets pull_down_en = ENABLE; ESP32 input-only pads (GPIO34-39)
    // lack internal pulldowns and ESP-IDF v6.1 gpio_config() rejects pulldown on them.
    irq_cfg.pull_down_en =
        GPIO_IS_VALID_OUTPUT_GPIO(config_.irq_pin) ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE;
    irq_cfg.intr_type = GPIO_INTR_POSEDGE;
    gpio_config(&irq_cfg);

    esp_err_t isr_ret = gpio_install_isr_service(0);
    if (isr_ret != ESP_OK && isr_ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(kTag, "gpio_install_isr_service failed: %s", esp_err_to_name(isr_ret));
        vQueueDelete(irq_queue_);
        irq_queue_ = nullptr;
        return false;
    }
    gpio_isr_handler_add(config_.irq_pin, GpioIsrHandler, this);

    irq_running_ = true;
    if (xTaskCreate(WakeupTaskEntry, "du1906_wkp", 3072, this, 5, &irq_task_) != pdPASS) {
        irq_running_ = false;
        gpio_isr_handler_remove(config_.irq_pin);
        vQueueDelete(irq_queue_);
        irq_queue_ = nullptr;
        return false;
    }

    if (!SendHostCommand(kHostCmdStartWakeup, 4, 0)) {
        ESP_LOGW(kTag, "Failed sending start-wakeup command to DSP");
    } else {
        ESP_LOGI(kTag, "Wakeup listener started (irq=GPIO%d init_dsp_cmd_cnt=%lu)",
                 config_.irq_pin, static_cast<unsigned long>(sdk_read_cmd_cnt_));
    }
    return true;
}

void Du1906DspDriver::StopWakeupListener() {
    if (!irq_running_) {
        return;
    }
    SendHostCommand(kHostCmdStopWakeup, 0, 0);
    irq_running_ = false;
    if (config_.irq_pin != GPIO_NUM_NC) {
        gpio_isr_handler_remove(config_.irq_pin);
    }
    if (irq_queue_ != nullptr) {
        uint8_t stop_ev = 0;
        xQueueSend(irq_queue_, &stop_ev, 0);
    }
    for (int i = 0; i < 20 && irq_task_ != nullptr; ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (irq_queue_ != nullptr) {
        vQueueDelete(irq_queue_);
        irq_queue_ = nullptr;
    }
}
