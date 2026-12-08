#include "du1906_audio_codec.h"
#include "tas5805m_reg_cfg.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

#include <driver/i2s_common.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace {
constexpr const char* kTag = "Du1906Codec";
constexpr uint8_t kTasRegPage = 0x00;
constexpr uint8_t kTasRegDeviceCtrl2 = 0x03;
constexpr uint8_t kTasRegSapCtrl1 = 0x33;
constexpr uint8_t kTasRegFsMon = 0x37;
constexpr uint8_t kTasRegBckMon = 0x38;
constexpr uint8_t kTasRegClkdetStatus = 0x39;
constexpr uint8_t kTasRegMasterVol = 0x4C;
constexpr uint8_t kTasRegPowerState = 0x68;
constexpr uint8_t kTasRegAutomuteState = 0x69;
constexpr uint8_t kTasRegChanFault = 0x70;
constexpr uint8_t kTasRegGlobalFault1 = 0x71;
constexpr uint8_t kTasRegGlobalFault2 = 0x72;
constexpr uint8_t kTasRegOtWarning = 0x73;
constexpr uint8_t kTasRegFaultClear = 0x78;
constexpr uint8_t kTasRegBook = 0x7F;
}  // namespace

Du1906AudioCodec::Du1906AudioCodec(i2c_master_bus_handle_t i2c_bus, Du1906DspDriver* dsp,
                                   int input_sample_rate, int output_sample_rate,
                                   gpio_num_t bclk, gpio_num_t ws, gpio_num_t dout,
                                   gpio_num_t pa_pin, uint8_t tas5805m_addr,
                                   uint8_t es7243_linein_addr, uint8_t es7243_aecref_addr,
                                   uint8_t es7243e_addr)
    : i2c_bus_(i2c_bus), dsp_(dsp), pa_pin_(pa_pin) {
    duplex_ = false;
    input_reference_ = false;
    input_sample_rate_ = input_sample_rate;
    output_sample_rate_ = output_sample_rate;
    input_channels_ = 1;
    output_channels_ = 1;

    tx_stereo_buf_.reserve(static_cast<size_t>(output_sample_rate_) / 1000 * 60 * 2);
    InitI2sTx(bclk, ws, dout);
    // TAS5805M must receive active I2S BCLK/WS clocks before DSP/play-mode I2C writes.
    if (tx_handle_ != nullptr) {
        ESP_ERROR_CHECK(i2s_channel_enable(tx_handle_));
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (PowerOnPaAndAttachTas(tas5805m_addr)) {
        InitTas5805m();
    }
    if (tas5805m_ready_) {
        std::lock_guard<std::mutex> i2c_lock(i2c_mutex_);
        SetTasMute(true);
    }
    if (tx_handle_ != nullptr) {
        ESP_ERROR_CHECK(i2s_channel_disable(tx_handle_));
    }
    InitEs7243(es7243_linein_addr, "LineIn");
    InitEs7243(es7243_aecref_addr, "AecRef");
    InitEs7243e(es7243e_addr);
    if (es7243e_addr != 0 && dsp_ != nullptr && dsp_->IsReady()) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (dsp_->OpenPcm0()) {
            int frames_got = 0;
            int min_s = INT16_MAX;
            int max_s = INT16_MIN;
            int peak = 0;
            int nonzero = 0;
            int total_samples = 0;
            const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(200);
            while (frames_got < 10 && xTaskGetTickCount() < deadline) {
                const int got = dsp_->ReadPcm0Frame(pcm_frame_buf_);
                if (got > 0) {
                    ++frames_got;
                    for (int i = 0; i < got; ++i) {
                        const int v = pcm_frame_buf_[i];
                        min_s = std::min(min_s, v);
                        max_s = std::max(max_s, v);
                        peak = std::max(peak, std::abs(v));
                        if (v != 0) {
                            ++nonzero;
                        }
                        ++total_samples;
                    }
                } else if (got == 0) {
                    vTaskDelay(pdMS_TO_TICKS(4));
                } else {
                    break;
                }
            }
            dsp_->ClosePcm0();
            ESP_LOGI(kTag,
                     "DSP PCM0 mic self-check: frames=%d min=%d max=%d peak=%d nonzero=%d/%d",
                     frames_got, frames_got > 0 ? min_s : 0, frames_got > 0 ? max_s : 0, peak,
                     nonzero, total_samples);
        }
    }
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

bool Du1906AudioCodec::PowerOnPaAndAttachTas(uint8_t addr) {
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
        return false;
    }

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
        return false;
    }
    return true;
}

void Du1906AudioCodec::LogTas5805mDiag(const char* stage) {
    if (tas5805m_dev_ == nullptr) {
        return;
    }
    TasWriteReg(kTasRegPage, 0x00);
    TasWriteReg(kTasRegBook, 0x00);
    uint8_t ctrl2 = 0, sap1 = 0, fs = 0, bck = 0, clkdet = 0, vol = 0;
    uint8_t pwr = 0, am = 0, flt0 = 0, flt1 = 0, flt2 = 0, ot = 0;
    TasReadReg(kTasRegDeviceCtrl2, &ctrl2);
    TasReadReg(kTasRegSapCtrl1, &sap1);
    TasReadReg(kTasRegFsMon, &fs);
    TasReadReg(kTasRegBckMon, &bck);
    TasReadReg(kTasRegClkdetStatus, &clkdet);
    TasReadReg(kTasRegMasterVol, &vol);
    TasReadReg(kTasRegPowerState, &pwr);
    TasReadReg(kTasRegAutomuteState, &am);
    TasReadReg(kTasRegChanFault, &flt0);
    TasReadReg(kTasRegGlobalFault1, &flt1);
    TasReadReg(kTasRegGlobalFault2, &flt2);
    TasReadReg(kTasRegOtWarning, &ot);
    ESP_LOGI(kTag,
             "TAS5805M[%s] ctrl2=0x%02x sap1=0x%02x fs=0x%02x bck=0x%02x clk=0x%02x "
             "vol=0x%02x pwr=0x%02x am=0x%02x flt=%02x,%02x,%02x,%02x",
             stage, ctrl2, sap1, fs, bck, clkdet, vol, pwr, am, flt0, flt1, flt2, ot);
}

void Du1906AudioCodec::InitTas5805m() {
    if (tas5805m_dev_ == nullptr) {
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
        TasWriteReg(kTasRegPage, 0x00);
        TasWriteReg(kTasRegBook, 0x00);
        TasReadReg(kTasRegDeviceCtrl2, &ctrl2);
        ESP_LOGI(kTag, "TAS5805M initialized (reg03=0x%02x)", ctrl2);
        LogTas5805mDiag("init");
    } else {
        ESP_LOGW(kTag, "TAS5805M init NACK; falling back to software I2S volume");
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

void Du1906AudioCodec::InitEs7243e(uint8_t addr) {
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
        ESP_LOGW(kTag, "Failed adding ES7243E I2C device at 0x%02x", addr);
        return;
    }

    static constexpr uint8_t kSeq[][2] = {
        // Soft reset & clock prep (from espressif__esp_codec_dev es7243e.c)
        {0x01, 0x3A}, {0x00, 0x80}, {0xF9, 0x00}, {0x04, 0x02},
        {0x04, 0x01}, {0xF9, 0x01}, {0x00, 0x1E}, {0x01, 0x00},
        // Slave I2S clock & format config (SCLK/LRCK supplied by DU1906 DSP)
        {0x02, 0x00}, {0x03, 0x20}, {0x04, 0x01}, {0x0D, 0x00},
        {0x05, 0x00}, {0x06, 0x03}, {0x07, 0x00}, {0x08, 0xFF},
        // Analog bias & ADC config
        {0x09, 0xCA}, {0x0A, 0x85}, {0x0B, 0x00}, {0x0E, 0xBF},
        {0x0F, 0x80}, {0x14, 0x0C}, {0x15, 0x0C}, {0x17, 0x02},
        {0x18, 0x26}, {0x19, 0x77}, {0x1A, 0xF4}, {0x1B, 0x66},
        {0x1C, 0x44}, {0x1E, 0x00}, {0x1F, 0x0C},
        // Power up ADC in slave mode with +30 dB PGA gain on both mics
        {0xF9, 0x00}, {0x04, 0x01}, {0x17, 0x01},
        {0x20, 0x1A}, {0x21, 0x1A},
        {0x00, 0x80}, {0x01, 0x3A}, {0x16, 0x3F}, {0x16, 0x00},
    };
    bool ok = true;
    for (size_t i = 0; i < sizeof(kSeq) / sizeof(kSeq[0]); ++i) {
        if (i2c_master_transmit(dev, kSeq[i], 2, 50) != ESP_OK) {
            ESP_LOGW(kTag, "ES7243E write failed at 0x%02x step=%u reg=0x%02x", addr,
                     static_cast<unsigned>(i), kSeq[i][0]);
            ok = false;
            break;
        }
    }
    if (ok) {
        auto read_reg = [dev](uint8_t r) -> uint8_t {
            uint8_t v = 0;
            i2c_master_transmit_receive(dev, &r, 1, &v, 1, 50);
            return v;
        };
        ESP_LOGI(kTag,
                 "ES7243E initialized at 0x%02x (r00=%02x r01=%02x r16=%02x r17=%02x "
                 "r20=%02x r21=%02x)",
                 addr, read_reg(0x00), read_reg(0x01), read_reg(0x16), read_reg(0x17),
                 read_reg(0x20), read_reg(0x21));
    } else {
        ESP_LOGW(kTag, "ES7243E init failed at 0x%02x", addr);
    }
    i2c_master_bus_rm_device(dev);
}

void Du1906AudioCodec::SetTasMute(bool mute) {
    if (!tas5805m_ready_) {
        return;
    }
    TasWriteReg(kTasRegPage, 0x00);
    TasWriteReg(kTasRegBook, 0x00);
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
    TasWriteReg(kTasRegPage, 0x00);
    TasWriteReg(kTasRegBook, 0x00);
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
        TasWriteReg(kTasRegPage, 0x00);
        TasWriteReg(kTasRegBook, 0x00);
        const size_t idx = static_cast<size_t>(clamped / 5);
        const size_t max_idx = (sizeof(tas5805m_volume) / sizeof(tas5805m_volume[0])) - 1;
        TasWriteReg(kTasRegMasterVol, tas5805m_volume[std::min(idx, max_idx)]);
    }
    std::function<void(int)> cb;
    {
        std::lock_guard<std::mutex> cb_lock(vol_cb_mutex_);
        cb = volume_change_cb_;
    }
    if (cb) {
        cb(clamped);
    }
}

void Du1906AudioCodec::SetVolumeChangeCallback(std::function<void(int)> callback) {
    std::lock_guard<std::mutex> cb_lock(vol_cb_mutex_);
    volume_change_cb_ = std::move(callback);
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

void Du1906AudioCodec::UpdateHwOutputStateLocked() {
    const bool want_hw = output_enabled_ || bt_output_enabled_ || chime_output_enabled_;
    if (want_hw == hw_output_enabled_) {
        return;
    }
    if (want_hw) {
        if (tx_handle_ != nullptr) {
            ESP_ERROR_CHECK(i2s_channel_enable(tx_handle_));
            vTaskDelay(pdMS_TO_TICKS(15));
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
    hw_output_enabled_ = want_hw;
}

void Du1906AudioCodec::EnableOutput(bool enable) {
    std::lock_guard<std::mutex> tx_lock(tx_mutex_);
    if (enable == output_enabled_) {
        return;
    }
    AudioCodec::EnableOutput(enable);
    UpdateHwOutputStateLocked();
}

void Du1906AudioCodec::SetBtOutputEnabled(bool enable) {
    std::lock_guard<std::mutex> tx_lock(tx_mutex_);
    if (enable == bt_output_enabled_) {
        return;
    }
    bt_output_enabled_ = enable;
    UpdateHwOutputStateLocked();
}

void Du1906AudioCodec::SetBtDucked(bool ducked) {
    bt_ducked_.store(ducked, std::memory_order_release);
}

void Du1906AudioCodec::SetChimeOutputEnabled(bool enable) {
    std::lock_guard<std::mutex> tx_lock(tx_mutex_);
    if (enable == chime_output_enabled_) {
        return;
    }
    chime_output_enabled_ = enable;
    UpdateHwOutputStateLocked();
}

void Du1906AudioCodec::PlayTone(Du1906Tone tone) {
    struct ToneNote {
        float freq_hz;
        uint16_t duration_ms;
    };

    static constexpr ToneNote kPowerOn[] = {{523.25f, 130}, {659.25f, 130}, {783.99f, 220}};
    static constexpr ToneNote kPowerOff[] = {{783.99f, 140}, {659.25f, 140}, {523.25f, 280}};
    static constexpr ToneNote kModeBt[] = {{659.25f, 90}, {880.00f, 130}};
    static constexpr ToneNote kModeChat[] = {{587.33f, 90}, {739.99f, 130}};
    static constexpr ToneNote kBtConn[] = {{783.99f, 95}, {1046.50f, 145}};
    static constexpr ToneNote kBtDisc[] = {{783.99f, 95}, {587.33f, 145}};
    static constexpr ToneNote kTwsMaster[] = {{523.25f, 90}, {783.99f, 150}};
    static constexpr ToneNote kTwsSlave[] = {{783.99f, 90}, {523.25f, 150}};
    static constexpr ToneNote kTwsStandalone[] = {{659.25f, 200}};
    static constexpr ToneNote kTwsPaired[] = {{659.25f, 70}, {987.77f, 130}};

    const ToneNote* notes = nullptr;
    size_t note_count = 0;
    const char* tone_name = "unknown";
    switch (tone) {
        case Du1906Tone::kPowerOn:
            notes = kPowerOn;
            note_count = sizeof(kPowerOn) / sizeof(kPowerOn[0]);
            tone_name = "PowerOn";
            break;
        case Du1906Tone::kPowerOff:
            notes = kPowerOff;
            note_count = sizeof(kPowerOff) / sizeof(kPowerOff[0]);
            tone_name = "PowerOff";
            break;
        case Du1906Tone::kModeBluetooth:
            notes = kModeBt;
            note_count = sizeof(kModeBt) / sizeof(kModeBt[0]);
            tone_name = "ModeBluetooth";
            break;
        case Du1906Tone::kModeChat:
            notes = kModeChat;
            note_count = sizeof(kModeChat) / sizeof(kModeChat[0]);
            tone_name = "ModeChat";
            break;
        case Du1906Tone::kBtConnected:
            notes = kBtConn;
            note_count = sizeof(kBtConn) / sizeof(kBtConn[0]);
            tone_name = "BtConnected";
            break;
        case Du1906Tone::kBtDisconnected:
            notes = kBtDisc;
            note_count = sizeof(kBtDisc) / sizeof(kBtDisc[0]);
            tone_name = "BtDisconnected";
            break;
        case Du1906Tone::kTwsRoleMaster:
            notes = kTwsMaster;
            note_count = sizeof(kTwsMaster) / sizeof(kTwsMaster[0]);
            tone_name = "TwsRoleMaster";
            break;
        case Du1906Tone::kTwsRoleSlave:
            notes = kTwsSlave;
            note_count = sizeof(kTwsSlave) / sizeof(kTwsSlave[0]);
            tone_name = "TwsRoleSlave";
            break;
        case Du1906Tone::kTwsRoleStandalone:
            notes = kTwsStandalone;
            note_count = sizeof(kTwsStandalone) / sizeof(kTwsStandalone[0]);
            tone_name = "TwsRoleStandalone";
            break;
        case Du1906Tone::kTwsPaired:
            notes = kTwsPaired;
            note_count = sizeof(kTwsPaired) / sizeof(kTwsPaired[0]);
            tone_name = "TwsPaired";
            break;
    }
    if (notes == nullptr || note_count == 0 || output_sample_rate_ <= 0) {
        return;
    }

    ESP_LOGI(kTag, "PlayTone: %s", tone_name);
    std::lock_guard<std::mutex> chime_lock(chime_mutex_);
    chime_active_.store(true, std::memory_order_release);
    SetChimeOutputEnabled(true);

    const int sr = output_sample_rate_;
    const size_t chunk_frames = static_cast<size_t>(sr / 100);  // 10 ms chunks
    if (chime_pcm_buf_.size() < chunk_frames) {
        chime_pcm_buf_.resize(chunk_frames);
    }

    static constexpr float kPi = 3.14159265358979323846f;
    static constexpr float kTwoPi = 2.0f * kPi;
    static constexpr float kPeakAmp = 9000.0f;

    for (size_t n = 0; n < note_count; ++n) {
        const size_t total_frames =
            static_cast<size_t>(notes[n].duration_ms) * static_cast<size_t>(sr) / 1000U;
        const size_t fade_in_frames = std::min(total_frames / 2U, static_cast<size_t>(sr) * 15U / 1000U);
        const size_t fade_out_frames =
            std::min(total_frames / 2U, static_cast<size_t>(sr) * 35U / 1000U);
        const float phase_step = kTwoPi * notes[n].freq_hz / static_cast<float>(sr);
        float phase = 0.0f;

        size_t pos = 0;
        while (pos < total_frames) {
            const size_t count = std::min(chunk_frames, total_frames - pos);
            for (size_t i = 0; i < count; ++i) {
                const size_t idx = pos + i;
                float env = 1.0f;
                if (fade_in_frames > 0 && idx < fade_in_frames) {
                    const float t = static_cast<float>(idx) / static_cast<float>(fade_in_frames);
                    env = 0.5f * (1.0f - std::cosf(kPi * t));
                } else if (fade_out_frames > 0 && idx + fade_out_frames >= total_frames) {
                    const float rem = static_cast<float>(total_frames - 1U - idx) /
                                      static_cast<float>(fade_out_frames);
                    env = 0.5f * (1.0f - std::cosf(kPi * rem));
                }
                const float wave = 0.85f * std::sinf(phase) + 0.15f * std::sinf(2.0f * phase);
                const int32_t sample = static_cast<int32_t>(wave * env * kPeakAmp);
                chime_pcm_buf_[i] =
                    static_cast<int16_t>(std::clamp<int32_t>(sample, INT16_MIN, INT16_MAX));
                phase += phase_step;
                if (phase >= kTwoPi) {
                    phase -= kTwoPi;
                }
            }
            {
                std::lock_guard<std::mutex> tx_lock(tx_mutex_);
                if (hw_output_enabled_ && tx_handle_ != nullptr) {
                    WriteStereoSlotsLocked(chime_pcm_buf_.data(), static_cast<int>(count), true,
                                           pdMS_TO_TICKS(100));
                }
            }
            pos += count;
        }
    }

    // Flush 30 ms of silence before muting hardware output.
    std::fill_n(chime_pcm_buf_.data(), chunk_frames, 0);
    for (int i = 0; i < 3; ++i) {
        std::lock_guard<std::mutex> tx_lock(tx_mutex_);
        if (hw_output_enabled_ && tx_handle_ != nullptr) {
            WriteStereoSlotsLocked(chime_pcm_buf_.data(), static_cast<int>(chunk_frames), true,
                                   pdMS_TO_TICKS(100));
        }
    }

    SetChimeOutputEnabled(false);
    chime_active_.store(false, std::memory_order_release);
}

int Du1906AudioCodec::WriteStereoSlotsLocked(const int16_t* samples, int frames, bool mono_input,
                                             TickType_t timeout_ticks) {
    const size_t stereo_samples = static_cast<size_t>(frames) * 2;
    if (tx_stereo_buf_.size() < stereo_samples) {
        tx_stereo_buf_.resize(stereo_samples);
    }

    auto to_slot = [](int16_t v) {
#if CONFIG_DU1906_DSP_PINOUT_CUPID
        return static_cast<int32_t>(v) << 16;
#else
        return v;
#endif
    };

    if (tas5805m_ready_) {
        if (mono_input) {
            for (int i = 0; i < frames; ++i) {
                const auto s = to_slot(samples[i]);
                tx_stereo_buf_[i * 2] = s;
                tx_stereo_buf_[i * 2 + 1] = s;
            }
        } else {
#if CONFIG_DU1906_DSP_PINOUT_CUPID
            for (size_t i = 0; i < stereo_samples; ++i) {
                tx_stereo_buf_[i] = to_slot(samples[i]);
            }
#else
            std::memcpy(tx_stereo_buf_.data(), samples, stereo_samples * sizeof(int16_t));
#endif
        }
    } else {
        const int32_t scale =
            static_cast<int32_t>(std::pow(static_cast<double>(output_volume_) / 100.0, 2.0) * 65536.0);
        auto scale_sample = [scale](int16_t raw) -> int16_t {
            int32_t v = static_cast<int32_t>((static_cast<int64_t>(raw) * scale) >> 16);
            return static_cast<int16_t>(std::clamp<int32_t>(v, INT16_MIN, INT16_MAX));
        };
        if (mono_input) {
            for (int i = 0; i < frames; ++i) {
                const auto s = to_slot(scale_sample(samples[i]));
                tx_stereo_buf_[i * 2] = s;
                tx_stereo_buf_[i * 2 + 1] = s;
            }
        } else {
            for (size_t i = 0; i < stereo_samples; ++i) {
                tx_stereo_buf_[i] = to_slot(scale_sample(samples[i]));
            }
        }
    }

    using SlotSample = decltype(tx_stereo_buf_)::value_type;
    size_t bytes_written = 0;
    esp_err_t ret = i2s_channel_write(tx_handle_, tx_stereo_buf_.data(),
                                      stereo_samples * sizeof(SlotSample), &bytes_written,
                                      timeout_ticks);
    if (ret != ESP_OK) {
        return 0;
    }
    return static_cast<int>(bytes_written / (2 * sizeof(SlotSample)));
}

int Du1906AudioCodec::Write(const int16_t* data, int samples) {
    std::lock_guard<std::mutex> tx_lock(tx_mutex_);
    if (!hw_output_enabled_ || !output_enabled_ || tx_handle_ == nullptr || data == nullptr ||
        samples <= 0) {
        return 0;
    }
    return WriteStereoSlotsLocked(data, samples, true, portMAX_DELAY);
}

int Du1906AudioCodec::WriteStereo(const int16_t* interleaved_lr, int frames) {
    if (bt_ducked_.load(std::memory_order_acquire) ||
        chime_active_.load(std::memory_order_acquire) ||
        interleaved_lr == nullptr || frames <= 0) {
        return 0;
    }
    std::lock_guard<std::mutex> tx_lock(tx_mutex_);
    if (bt_ducked_.load(std::memory_order_acquire) ||
        chime_active_.load(std::memory_order_acquire) ||
        !hw_output_enabled_ || !bt_output_enabled_ || tx_handle_ == nullptr) {
        return 0;
    }
    return WriteStereoSlotsLocked(interleaved_lr, frames, false, pdMS_TO_TICKS(100));
}

int Du1906AudioCodec::WriteMonoBt(const int16_t* mono_samples, int frames) {
    if (bt_ducked_.load(std::memory_order_acquire) ||
        chime_active_.load(std::memory_order_acquire) ||
        mono_samples == nullptr || frames <= 0) {
        return 0;
    }
    std::lock_guard<std::mutex> tx_lock(tx_mutex_);
    if (bt_ducked_.load(std::memory_order_acquire) ||
        chime_active_.load(std::memory_order_acquire) ||
        !hw_output_enabled_ || !bt_output_enabled_ || tx_handle_ == nullptr) {
        return 0;
    }
    return WriteStereoSlotsLocked(mono_samples, frames, true, pdMS_TO_TICKS(100));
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
