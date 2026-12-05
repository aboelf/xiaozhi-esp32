#include "application.h"
#include "button.h"
#include "config.h"
#include "du1906_audio_codec.h"
#include "du1906_dsp_driver.h"
#include "wifi_board.h"

#include <algorithm>

#include <driver/i2c_master.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_log.h>

namespace {
constexpr const char* kTag = "Esp32KorvoDu1906";
}  // namespace

class Esp32KorvoDu1906Board : public WifiBoard {
private:
    i2c_master_bus_handle_t i2c_bus_ = nullptr;
    adc_oneshot_unit_handle_t adc_handle_ = nullptr;
    Du1906DspDriver dsp_;
    Button boot_button_;
    AdcButton* vol_up_button_ = nullptr;
    AdcButton* vol_down_button_ = nullptr;
    AdcButton* mute_button_ = nullptr;
    AdcButton* set_button_ = nullptr;

    void InitializeI2c() {
        i2c_master_bus_config_t bus_cfg = {
            .i2c_port = I2C_NUM_0,
            .sda_io_num = AUDIO_CODEC_I2C_SDA_PIN,
            .scl_io_num = AUDIO_CODEC_I2C_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &i2c_bus_));
    }

    void InitializeDsp() {
        if (dsp_.Init()) {
            dsp_.StartWakeupListener([](const std::string& word) {
                Application::GetInstance().Schedule([word]() {
                    auto& app = Application::GetInstance();
                    if (app.GetDeviceState() != kDeviceStateStarting) {
                        app.WakeWordInvoke(word);
                    }
                });
            });
        } else {
            ESP_LOGW(kTag,
                     "DU1906 DSP not started; verify dsp_bin partition and board pinout "
                     "(Korvo vs Cupid)");
            dsp_.ReleaseSpi();
            const Du1906DspDriver::Config korvo_probe = {
                .spi_host = SPI2_HOST,
                .mosi_pin = GPIO_NUM_33,
                .miso_pin = GPIO_NUM_34,
                .sclk_pin = GPIO_NUM_25,
                .cs_pin = GPIO_NUM_26,
                .reset_pin = GPIO_NUM_27,
                .irq_pin = GPIO_NUM_38,
                .clock_hz = 2 * 1000 * 1000,
            };
            Du1906DspDriver::ProbeSpiPinout(korvo_probe, "Korvo-2MHz");

            const Du1906DspDriver::Config cupid_probe = {
                .spi_host = SPI2_HOST,
                .mosi_pin = GPIO_NUM_4,
                .miso_pin = GPIO_NUM_13,
                .sclk_pin = GPIO_NUM_14,
                .cs_pin = GPIO_NUM_27,
                .reset_pin = GPIO_NUM_21,
                .irq_pin = GPIO_NUM_35,
                .clock_hz = 2 * 1000 * 1000,
            };
            const uint8_t cupid_st = Du1906DspDriver::ProbeSpiPinout(cupid_probe, "Cupid-2MHz");
            if (cupid_st != 0x00 && cupid_st != 0xFF) {
                ESP_LOGW(kTag,
                         ">>> Cupid DSP pinout responded (st=0x%02x)! Switch to "
                         "esp32-korvo-du1906-cupid <<<",
                         cupid_st);
            }
        }
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });

        adc_oneshot_unit_init_cfg_t init_cfg = {
            .unit_id = ADC_BUTTON_UNIT,
            .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
            .ulp_mode = ADC_ULP_MODE_DISABLE,
        };
        if (adc_oneshot_new_unit(&init_cfg, &adc_handle_) != ESP_OK) {
            ESP_LOGW(kTag, "ADC oneshot init failed; only BOOT button active");
            return;
        }

        button_adc_config_t adc_cfg = {};
        adc_cfg.adc_handle = &adc_handle_;
        adc_cfg.unit_id = ADC_BUTTON_UNIT;
        adc_cfg.adc_channel = ADC_BUTTON_CHANNEL;

        adc_cfg.button_index = 0;
        adc_cfg.min = ADC_BTN_VOLUP_MIN_MV;
        adc_cfg.max = ADC_BTN_VOLUP_MAX_MV;
        vol_up_button_ = new AdcButton(adc_cfg);
        vol_up_button_->OnClick([this]() {
            auto* codec = GetAudioCodec();
            codec->SetOutputVolume(std::min(100, codec->output_volume() + 10));
        });

        adc_cfg.button_index = 1;
        adc_cfg.min = ADC_BTN_VOLDOWN_MIN_MV;
        adc_cfg.max = ADC_BTN_VOLDOWN_MAX_MV;
        vol_down_button_ = new AdcButton(adc_cfg);
        vol_down_button_->OnClick([this]() {
            auto* codec = GetAudioCodec();
            codec->SetOutputVolume(std::max(0, codec->output_volume() - 10));
        });

        adc_cfg.button_index = 2;
        adc_cfg.min = ADC_BTN_MUTE_MIN_MV;
        adc_cfg.max = ADC_BTN_MUTE_MAX_MV;
        mute_button_ = new AdcButton(adc_cfg);
        mute_button_->OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });

        adc_cfg.button_index = 3;
        adc_cfg.min = ADC_BTN_SET_MIN_MV;
        adc_cfg.max = ADC_BTN_SET_MAX_MV;
        set_button_ = new AdcButton(adc_cfg);
        set_button_->OnClick([]() { Application::GetInstance().ToggleChatState(); });
        set_button_->OnLongPress([this]() { EnterWifiConfigMode(); });
    }

public:
    Esp32KorvoDu1906Board()
        : dsp_({
              .spi_host = DSP_SPI_HOST,
              .mosi_pin = DSP_SPI_MOSI_PIN,
              .miso_pin = DSP_SPI_MISO_PIN,
              .sclk_pin = DSP_SPI_SCLK_PIN,
              .cs_pin = DSP_SPI_CS_PIN,
              .reset_pin = DSP_RESET_GPIO,
              .irq_pin = DSP_IRQ_GPIO,
              .clock_hz = DSP_SPI_CLOCK_HZ,
          }),
          boot_button_(BOOT_BUTTON_GPIO) {
        InitializeI2c();
        InitializeDsp();
        InitializeButtons();
    }

    virtual ~Esp32KorvoDu1906Board() {
        delete vol_up_button_;
        delete vol_down_button_;
        delete mute_button_;
        delete set_button_;
        if (adc_handle_ != nullptr) {
            adc_oneshot_del_unit(adc_handle_);
        }
        if (i2c_bus_ != nullptr) {
            i2c_del_master_bus(i2c_bus_);
        }
    }

    virtual AudioCodec* GetAudioCodec() override {
        static Du1906AudioCodec audio_codec(
            i2c_bus_, &dsp_, AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_CODEC_PA_PIN,
            AUDIO_CODEC_TAS5805M_ADDR, AUDIO_CODEC_ES7243_LINEIN_ADDR,
            AUDIO_CODEC_ES7243_AECREF_ADDR, AUDIO_CODEC_ES7243E_ADDR);
        return &audio_codec;
    }
};

DECLARE_BOARD(Esp32KorvoDu1906Board);
