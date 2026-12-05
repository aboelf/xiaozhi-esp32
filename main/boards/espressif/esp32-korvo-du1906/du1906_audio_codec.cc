#include "du1906_audio_codec.h"
#include "tas5805m_reg_cfg.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include <driver/i2s_common.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace {
constexpr const char* kTag = "Du1906Codec";
constexpr uint8_t kTasRegBook = 0x00;
constexpr uint8_t kTasRegDeviceCtrl2 = 0x03;
constexpr uint8_t kTasRegMasterVol = 0x4C;
constexpr uint8_t kTasRegFaultClear = 0x78;
constexpr uint8_t kTasRegPage = 0x7F;

void DumpI2cChipRegs(i2c_master_bus_handle_t bus, uint8_t addr) {
    i2c_master_dev_handle_t dev = nullptr;
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 100000,
        .scl_wait_us = 0,
        .flags = {},
    };
    if (i2c_master_bus_add_device(bus, &dev_cfg, &dev) != ESP_OK) {
        return;
    }

    auto dump_range = [dev, addr](const char* tag, const uint8_t* regs, size_t count) {
        char line[80] = {};
        size_t p = 0;
        for (size_t i = 0; i < count && p + 4 < sizeof(line); ++i) {
            uint8_t val = 0;
            const uint8_t reg = regs[i];
            if (i2c_master_transmit_receive(dev, &reg, 1, &val, 1, 20) == ESP_OK) {
                p += static_cast<size_t>(std::snprintf(line + p, sizeof(line) - p,
                                                      i == 0 ? "%02x" : " %02x", val));
            } else {
                p += static_cast<size_t>(
                    std::snprintf(line + p, sizeof(line) - p, i == 0 ? "--" : " --"));
            }
        }
        ESP_LOGI(kTag, "I2C 0x%02x [%s]: %s", addr, tag, line);
    };

    static constexpr uint8_t kRegs00[] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
                                          0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F};
    static constexpr uint8_t kRegs10[] = {0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
                                          0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F};
    static constexpr uint8_t kRegsId[] = {0x3D, 0x3E, 0x3F, 0xF8, 0xF9, 0xFA,
                                          0xFB, 0xFC, 0xFD, 0xFE, 0xFF};
    dump_range("00-0f", kRegs00, sizeof(kRegs00));
    dump_range("10-1f", kRegs10, sizeof(kRegs10));
    dump_range("3d-3f,f8-ff", kRegsId, sizeof(kRegsId));

    i2c_master_bus_rm_device(dev);
}
}  // namespace

Du1906AudioCodec::Du1906AudioCodec(i2c_master_bus_handle_t i2c_bus, Du1906DspDriver* dsp,
                                   int input_sample_rate, int output_sample_rate,
                                   gpio_num_t bclk, gpio_num_t ws, gpio_num_t dout,
                                   gpio_num_t pa_pin, uint8_t tas5805m_addr,
                                   uint8_t es7243_linein_addr, uint8_t es7243_aecref_addr)
    : i2c_bus_(i2c_bus), dsp_(dsp), pa_pin_(pa_pin) {
    duplex_ = false;
    input_reference_ = false;
    input_sample_rate_ = input_sample_rate;
    output_sample_rate_ = output_sample_rate;
    input_channels_ = 1;
    output_channels_ = 1;

    tx_stereo_buf_.reserve(static_cast<size_t>(output_sample_rate_) / 1000 * 60 * 2);
#if CONFIG_DU1906_DSP_PINOUT_CUPID
    ProbeCupidPaEnable();
#endif
    if (pa_pin_ != GPIO_NUM_NC && (pa_pin_ == bclk || pa_pin_ == ws || pa_pin_ == dout)) {
        ESP_LOGW(kTag,
                 "Discovered PA_ENABLE GPIO%d overlaps placeholder I2S pin; skipping I2S0 TX init",
                 pa_pin_);
    } else {
        InitI2sTx(bclk, ws, dout);
    }
    // TAS5805M must receive active I2S BCLK/WS clocks before DSP/play-mode I2C writes.
    if (tx_handle_ != nullptr) {
        ESP_ERROR_CHECK(i2s_channel_enable(tx_handle_));
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    InitTas5805m(tas5805m_addr);
    if (tas5805m_ready_) {
        std::lock_guard<std::mutex> i2c_lock(i2c_mutex_);
        SetTasMute(true);
    }
    if (tx_handle_ != nullptr) {
        ESP_ERROR_CHECK(i2s_channel_disable(tx_handle_));
    }
    InitEs7243(es7243_linein_addr, "LineIn");
    InitEs7243(es7243_aecref_addr, "AecRef");
}

Du1906AudioCodec::~Du1906AudioCodec() {
    if (dsp_ != nullptr) {
        dsp_->ClosePcm0();
    }
    if (tx_handle_ != nullptr) {
        i2s_channel_disable(tx_handle_);
        i2s_del_channel(tx_handle_);
        tx_handle_ = nullptr;
    }
    if (tas5805m_dev_ != nullptr) {
        i2c_master_bus_rm_device(tas5805m_dev_);
        tas5805m_dev_ = nullptr;
    }
}

void Du1906AudioCodec::InitI2sTx(gpio_num_t bclk, gpio_num_t ws, gpio_num_t dout) {
    i2s_chan_config_t chan_cfg = {
        .id = XIAOZHI_I2S_PORT(0),
        .role = I2S_ROLE_MASTER,
        .dma_desc_num = AUDIO_CODEC_DMA_DESC_NUM,
        .dma_frame_num = AUDIO_CODEC_DMA_FRAME_NUM,
        .auto_clear_after_cb = true,
        .auto_clear_before_cb = false,
        .intr_priority = 0,
    };
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &tx_handle_, nullptr));

    i2s_std_config_t std_cfg = {
        .clk_cfg = {
            .sample_rate_hz = static_cast<uint32_t>(output_sample_rate_),
            .clk_src = I2S_CLK_SRC_DEFAULT,
#if SOC_I2S_HW_VERSION_2
            .ext_clk_freq_hz = 0,
#endif
            .mclk_multiple = I2S_MCLK_MULTIPLE_256,
        },
#if CONFIG_DU1906_DSP_PINOUT_CUPID
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT,
                                                        I2S_SLOT_MODE_STEREO),
#else
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                        I2S_SLOT_MODE_STEREO),
#endif
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = bclk,
            .ws = ws,
            .dout = dout,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_handle_, &std_cfg));
    ESP_LOGI(kTag, "I2S0 TX initialized (BCK=%d WS=%d DOUT=%d rate=%d)", bclk, ws, dout,
             output_sample_rate_);
}

bool Du1906AudioCodec::TasWriteReg(uint8_t reg, uint8_t val) {
    if (tas5805m_dev_ == nullptr) {
        return false;
    }
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(tas5805m_dev_, buf, sizeof(buf), 100) == ESP_OK;
}

bool Du1906AudioCodec::TasReadReg(uint8_t reg, uint8_t* val) {
    if (tas5805m_dev_ == nullptr || val == nullptr) {
        return false;
    }
    return i2c_master_transmit_receive(tas5805m_dev_, &reg, 1, val, 1, 100) == ESP_OK;
}

#if CONFIG_DU1906_DSP_PINOUT_CUPID
void Du1906AudioCodec::ProbeCupidPaEnable() {
    if (i2c_bus_ == nullptr) {
        return;
    }
    // Probe only currently-LOW unused output GPIOs so high power-latch/pullup pins stay untouched.
    static constexpr gpio_num_t kCandidates[] = {
        GPIO_NUM_12, GPIO_NUM_2,  GPIO_NUM_16, GPIO_NUM_25,
        GPIO_NUM_26, GPIO_NUM_32, GPIO_NUM_33,
    };
    for (gpio_num_t pin : kCandidates) {
        gpio_config_t io_conf = {};
        io_conf.pin_bit_mask = 1ULL << pin;
        io_conf.mode = GPIO_MODE_OUTPUT;
        io_conf.intr_type = GPIO_INTR_DISABLE;
        if (gpio_config(&io_conf) != ESP_OK) {
            continue;
        }
        gpio_set_level(pin, 1);
        vTaskDelay(pdMS_TO_TICKS(25));

        uint8_t discovered = 0;
        for (uint8_t a = 0x08; a <= 0x77; ++a) {
            if (a == 0x10) {
                continue;
            }
            if (i2c_master_probe(i2c_bus_, a, 15) == ESP_OK) {
                discovered = a;
                break;
            }
        }
        if (discovered != 0) {
            ESP_LOGW(kTag, ">>> Cupid PA_ENABLE found: GPIO%d -> revealed I2C 0x%02x <<<", pin,
                     discovered);
            pa_pin_ = pin;
            return;
        }
        gpio_set_level(pin, 0);
        gpio_reset_pin(pin);
    }
    ESP_LOGI(kTag, "Cupid PA_ENABLE probe: no new I2C device revealed on low candidate GPIOs");
}
#endif

void Du1906AudioCodec::InitTas5805m(uint8_t addr) {
    if (pa_pin_ != GPIO_NUM_NC) {
        gpio_config_t io_conf = {};
        io_conf.pin_bit_mask = 1ULL << pa_pin_;
        io_conf.mode = GPIO_MODE_OUTPUT;
        io_conf.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&io_conf);
        gpio_set_level(pa_pin_, 0);
        vTaskDelay(pdMS_TO_TICKS(20));
        gpio_set_level(pa_pin_, 1);
        vTaskDelay(pdMS_TO_TICKS(30));
    }

    if (i2c_bus_ == nullptr) {
        return;
    }

    char found[96] = {};
    size_t pos = 0;
    uint8_t scanned_addrs[4] = {};
    size_t scanned_count = 0;
    for (uint8_t a = 0x08; a <= 0x77; ++a) {
        if (i2c_master_probe(i2c_bus_, a, 20) == ESP_OK) {
            if (pos + 6 < sizeof(found)) {
                pos += static_cast<size_t>(std::snprintf(found + pos, sizeof(found) - pos,
                                                         pos == 0 ? "0x%02x" : " 0x%02x", a));
            }
            if (scanned_count < sizeof(scanned_addrs)) {
                scanned_addrs[scanned_count++] = a;
            }
        }
    }
    ESP_LOGI(kTag, "I2C0 7-bit scan: %s", pos == 0 ? "none" : found);
    for (size_t i = 0; i < scanned_count; ++i) {
        if (scanned_addrs[i] != addr) {
            DumpI2cChipRegs(i2c_bus_, scanned_addrs[i]);
        }
    }

    static constexpr int kSnapPins[] = {2, 5, 12, 14, 15, 19, 21, 22, 32, 35, 36, 37, 39};
    char snap[112] = {};
    size_t sp = 0;
    for (int pin : kSnapPins) {
        if (sp + 8 < sizeof(snap)) {
            sp += static_cast<size_t>(
                std::snprintf(snap + sp, sizeof(snap) - sp, sp == 0 ? "%d=%d" : " %d=%d", pin,
                              gpio_get_level(static_cast<gpio_num_t>(pin))));
        }
    }
    ESP_LOGI(kTag, "GPIO snapshot: %s", snap);

    uint8_t actual_addr = addr;
    if (i2c_master_probe(i2c_bus_, actual_addr, 20) != ESP_OK) {
        static constexpr uint8_t kTasCandidates[] = {0x2C, 0x2D, 0x2E, 0x2F};
        for (uint8_t cand : kTasCandidates) {
            if (cand != addr && i2c_master_probe(i2c_bus_, cand, 20) == ESP_OK) {
                ESP_LOGW(kTag, "TAS5805M missing at 0x%02x, using responding addr 0x%02x", addr,
                         cand);
                actual_addr = cand;
                break;
            }
        }
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = actual_addr,
        .scl_speed_hz = 400000,
        .scl_wait_us = 0,
        .flags = {},
    };
    if (i2c_master_bus_add_device(i2c_bus_, &dev_cfg, &tas5805m_dev_) != ESP_OK) {
        ESP_LOGW(kTag, "Failed adding TAS5805M I2C device at 0x%02x", actual_addr);
        return;
    }

    const size_t total = sizeof(tas5805m_registers) / sizeof(tas5805m_registers[0]);
    bool ok = true;
    for (size_t i = 0; i < total; ++i) {
        const uint8_t reg = tas5805m_registers[i].offset;
        const uint8_t val = tas5805m_registers[i].value;
        if (reg == CFG_META_SWITCH) {
            continue;
        }
        if (reg == CFG_META_DELAY) {
            if (val > 0) {
                vTaskDelay(std::max<TickType_t>(1, pdMS_TO_TICKS(val)));
            }
            continue;
        }
        if (reg == CFG_META_BURST) {
            i += (val / 2) + 1;
            continue;
        }
        if (reg == CFG_END_1 && i + 2 < total && tas5805m_registers[i + 1].offset == CFG_END_2 &&
            tas5805m_registers[i + 2].offset == CFG_END_3) {
            break;
        }
        if (!TasWriteReg(reg, val)) {
            // Immediately after soft-reset ({0x01, 0x11}), TAS5805M may NACK dummy writes
            // until the subsequent CFG_META_DELAY completes (index <= 15).
            if (i < 16) {
                continue;
            }
            ESP_LOGW(kTag, "TAS5805M NACK at idx=%u reg=0x%02x val=0x%02x",
                     static_cast<unsigned>(i), reg, val);
            ok = false;
            break;
        }
    }

    if (ok) {
        tas5805m_ready_ = true;
        uint8_t ctrl2 = 0;
        TasReadReg(kTasRegDeviceCtrl2, &ctrl2);
        ESP_LOGI(kTag, "TAS5805M initialized at 7-bit I2C addr 0x%02x (reg03=0x%02x)", actual_addr,
                 ctrl2);
    } else {
        ESP_LOGW(kTag, "TAS5805M init NACK at 0x%02x; falling back to software I2S volume",
                 actual_addr);
        i2c_master_bus_rm_device(tas5805m_dev_);
        tas5805m_dev_ = nullptr;
    }
}

void Du1906AudioCodec::InitEs7243(uint8_t addr, const char* label) {
    if (i2c_bus_ == nullptr || addr == 0) {
        return;
    }
    i2c_master_dev_handle_t dev = nullptr;
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 100000,
        .scl_wait_us = 0,
        .flags = {},
    };
    if (i2c_master_bus_add_device(i2c_bus_, &dev_cfg, &dev) != ESP_OK) {
        return;
    }

    static constexpr uint8_t kSeq[][2] = {
        {0x00, 0x01}, {0x06, 0x00}, {0x05, 0x1B},
        {0x01, 0x0C}, {0x08, 0x43}, {0x05, 0x13},
    };
    bool ok = true;
    for (const auto& pair : kSeq) {
        if (i2c_master_transmit(dev, pair, 2, 50) != ESP_OK) {
            ok = false;
            break;
        }
    }
    if (ok) {
        ESP_LOGI(kTag, "ES7243 (%s) initialized at 7-bit I2C addr 0x%02x", label, addr);
    } else {
        ESP_LOGW(kTag, "ES7243 (%s) not detected at 0x%02x", label, addr);
    }
    i2c_master_bus_rm_device(dev);
}

void Du1906AudioCodec::SetTasMute(bool mute) {
    if (!tas5805m_ready_) {
        return;
    }
    TasWriteReg(kTasRegBook, 0x00);
    TasWriteReg(kTasRegPage, 0x00);
    uint8_t val = 0x03;
    if (TasReadReg(kTasRegDeviceCtrl2, &val)) {
        if (mute) {
            val |= 0x08;
        } else {
            val &= static_cast<uint8_t>(~0x08);
        }
        TasWriteReg(kTasRegDeviceCtrl2, val);
    }
}

void Du1906AudioCodec::RecoverTasPlayState() {
    if (!tas5805m_ready_) {
        return;
    }
    TasWriteReg(kTasRegBook, 0x00);
    TasWriteReg(kTasRegPage, 0x00);
    TasWriteReg(kTasRegFaultClear, 0x80);
    TasWriteReg(kTasRegDeviceCtrl2, 0x03);
}

void Du1906AudioCodec::Start() {
    AudioCodec::Start();
    SetOutputVolume(output_volume_);
}

void Du1906AudioCodec::SetOutputVolume(int volume) {
    int clamped = std::clamp(volume, 0, 100);
    AudioCodec::SetOutputVolume(clamped);
    if (tas5805m_ready_) {
        std::lock_guard<std::mutex> i2c_lock(i2c_mutex_);
        TasWriteReg(kTasRegBook, 0x00);
        TasWriteReg(kTasRegPage, 0x00);
        const size_t idx = static_cast<size_t>(clamped / 5);
        const size_t max_idx = (sizeof(tas5805m_volume) / sizeof(tas5805m_volume[0])) - 1;
        TasWriteReg(kTasRegMasterVol, tas5805m_volume[std::min(idx, max_idx)]);
    }
}

void Du1906AudioCodec::EnableInput(bool enable) {
    std::lock_guard<std::mutex> rx_lock(rx_mutex_);
    if (enable == input_enabled_) {
        return;
    }
    rx_fifo_count_ = 0;
    if (dsp_ != nullptr && dsp_->IsReady()) {
        if (enable) {
            dsp_->OpenPcm0();
        } else {
            dsp_->ClosePcm0();
        }
    }
    AudioCodec::EnableInput(enable);
}

void Du1906AudioCodec::EnableOutput(bool enable) {
    std::lock_guard<std::mutex> tx_lock(tx_mutex_);
    if (enable == output_enabled_) {
        return;
    }
    if (enable) {
        if (tx_handle_ != nullptr) {
            ESP_ERROR_CHECK(i2s_channel_enable(tx_handle_));
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        {
            std::lock_guard<std::mutex> i2c_lock(i2c_mutex_);
            RecoverTasPlayState();
        }
    } else {
        {
            std::lock_guard<std::mutex> i2c_lock(i2c_mutex_);
            SetTasMute(true);
        }
        if (tx_handle_ != nullptr) {
            ESP_ERROR_CHECK(i2s_channel_disable(tx_handle_));
        }
    }
    AudioCodec::EnableOutput(enable);
}

int Du1906AudioCodec::Write(const int16_t* data, int samples) {
    std::lock_guard<std::mutex> tx_lock(tx_mutex_);
    if (!output_enabled_ || tx_handle_ == nullptr || data == nullptr || samples <= 0) {
        return 0;
    }

    const size_t stereo_samples = static_cast<size_t>(samples) * 2;
    if (tx_stereo_buf_.size() < stereo_samples) {
        tx_stereo_buf_.resize(stereo_samples);
    }

    if (tas5805m_ready_) {
        for (int i = 0; i < samples; ++i) {
#if CONFIG_DU1906_DSP_PINOUT_CUPID
            const int32_t s = static_cast<int32_t>(data[i]) << 16;
#else
            const int16_t s = data[i];
#endif
            tx_stereo_buf_[i * 2] = s;
            tx_stereo_buf_[i * 2 + 1] = s;
        }
    } else {
        const int32_t scale =
            static_cast<int32_t>(std::pow(static_cast<double>(output_volume_) / 100.0, 2.0) * 65536.0);
        for (int i = 0; i < samples; ++i) {
            int32_t v = static_cast<int32_t>((static_cast<int64_t>(data[i]) * scale) >> 16);
            v = std::clamp<int32_t>(v, INT16_MIN, INT16_MAX);
#if CONFIG_DU1906_DSP_PINOUT_CUPID
            const int32_t s = v << 16;
#else
            const int16_t s = static_cast<int16_t>(v);
#endif
            tx_stereo_buf_[i * 2] = s;
            tx_stereo_buf_[i * 2 + 1] = s;
        }
    }

    using SlotSample = decltype(tx_stereo_buf_)::value_type;
    size_t bytes_written = 0;
    esp_err_t ret = i2s_channel_write(tx_handle_, tx_stereo_buf_.data(),
                                      stereo_samples * sizeof(SlotSample), &bytes_written, portMAX_DELAY);
    if (ret != ESP_OK) {
        return 0;
    }
    return static_cast<int>(bytes_written / (2 * sizeof(SlotSample)));
}

int Du1906AudioCodec::Read(int16_t* dest, int samples) {
    if (dest == nullptr || samples <= 0) {
        return 0;
    }
    std::lock_guard<std::mutex> rx_lock(rx_mutex_);
    if (dsp_ == nullptr || !dsp_->IsReady()) {
        vTaskDelay(pdMS_TO_TICKS(20));
        return 0;
    }

    const size_t wanted = std::min(static_cast<size_t>(samples), kRxFifoCapacity);
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(120);

    while (rx_fifo_count_ < wanted) {
        const int got = dsp_->ReadPcm0Frame(pcm_frame_buf_);
        if (got > 0) {
            const size_t room = kRxFifoCapacity - rx_fifo_count_;
            const size_t to_copy = std::min(static_cast<size_t>(got), room);
            std::memcpy(rx_fifo_ + rx_fifo_count_, pcm_frame_buf_, to_copy * sizeof(int16_t));
            rx_fifo_count_ += to_copy;
        } else if (got == 0) {
            if (xTaskGetTickCount() >= deadline) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(4));
        } else {
            return 0;
        }
    }

    if (rx_fifo_count_ < wanted) {
        return 0;
    }
    std::memcpy(dest, rx_fifo_, wanted * sizeof(int16_t));
    const size_t remaining = rx_fifo_count_ - wanted;
    if (remaining > 0) {
        std::memmove(rx_fifo_, rx_fifo_ + wanted, remaining * sizeof(int16_t));
    }
    rx_fifo_count_ = remaining;
    return static_cast<int>(wanted);
}
