#include "application.h"
#include "button.h"
#include "config.h"
#include "du1906_audio_codec.h"
#include "du1906_bt_a2dp.h"
#include "du1906_dsp_driver.h"
#include "du1906_tws.h"
#include "wifi_board.h"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <mutex>

#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_log.h>
#include <esp_mac.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace {
constexpr const char* kTag = "Esp32KorvoDu1906";
}  // namespace

#if CONFIG_DU1906_DSP_PINOUT_CUPID
class CupidRgbLed {
public:
    enum class Color {
        kOff,
        kBlue,
        kGreen,
        kCyan,
        kPurple,
    };

    enum class BlinkMode {
        kOff,
        kDoubleBlink30s,
        kSlowSingleBlink2s,
    };

    CupidRgbLed() = default;
    ~CupidRgbLed() { Deinit(); }

    void Init() {
        std::lock_guard<std::mutex> lock(mutex_);
        gpio_config_t io_conf = {};
        io_conf.pin_bit_mask = (1ULL << CUPID_LED_RED_GPIO) | (1ULL << CUPID_LED_GREEN_GPIO) |
                               (1ULL << CUPID_LED_BLUE_GPIO);
        io_conf.mode = GPIO_MODE_OUTPUT;
        io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
        io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
        io_conf.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&io_conf);
        ApplyColorLocked(Color::kOff);

        if (timer_ == nullptr) {
            esp_timer_create_args_t timer_args = {
                .callback = &CupidRgbLed::TimerCallback,
                .arg = this,
                .dispatch_method = ESP_TIMER_TASK,
                .name = "cupid_led",
                .skip_unhandled_events = true,
            };
            ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer_));
        }
    }

    void Deinit() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (timer_ != nullptr) {
            (void)esp_timer_stop(timer_);
            esp_timer_delete(timer_);
            timer_ = nullptr;
        }
        mode_ = BlinkMode::kOff;
        color_ = Color::kOff;
        ApplyColorLocked(Color::kOff);
    }

    void SetPattern(Color color, BlinkMode mode, bool blink_now) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (timer_ != nullptr) {
            (void)esp_timer_stop(timer_);
        }
        const bool active = (mode != BlinkMode::kOff) && (color != Color::kOff);
        color_ = active ? color : Color::kOff;
        mode_ = active ? mode : BlinkMode::kOff;

        if (!active) {
            step_ = 0;
            ApplyColorLocked(Color::kOff);
            return;
        }

        if (blink_now) {
            step_ = 1;
            ApplyColorLocked(color_);
            if (timer_ != nullptr) {
                esp_timer_start_once(timer_, kBlinkPulseUs);
            }
        } else {
            step_ = 0;
            ApplyColorLocked(Color::kOff);
            if (timer_ != nullptr) {
                const uint64_t wait_us = (mode_ == BlinkMode::kSlowSingleBlink2s)
                                             ? kSlowSinglePeriodUs
                                             : kBlinkPeriodUs;
                esp_timer_start_once(timer_, wait_us);
            }
        }
    }

private:
    static constexpr uint64_t kBlinkPulseUs = 150ULL * 1000ULL;
    static constexpr uint64_t kBlinkPeriodUs = 30ULL * 1000ULL * 1000ULL;
    static constexpr uint64_t kSlowSinglePeriodUs = 2000ULL * 1000ULL;

    std::mutex mutex_;
    esp_timer_handle_t timer_ = nullptr;
    Color color_ = Color::kOff;
    BlinkMode mode_ = BlinkMode::kOff;
    int step_ = 0;

    static void TimerCallback(void* arg) {
        static_cast<CupidRgbLed*>(arg)->OnTimer();
    }

    static void ApplyColorLocked(Color color) {
        // Active-LOW RGB LEDs: 0=ON, 1=OFF.
        const int r = (color == Color::kPurple) ? 0 : 1;
        const int g = (color == Color::kGreen || color == Color::kCyan) ? 0 : 1;
        const int b = (color == Color::kBlue || color == Color::kCyan || color == Color::kPurple)
                          ? 0
                          : 1;
        gpio_set_level(CUPID_LED_RED_GPIO, r);
        gpio_set_level(CUPID_LED_GREEN_GPIO, g);
        gpio_set_level(CUPID_LED_BLUE_GPIO, b);
    }

    void OnTimer() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (mode_ == BlinkMode::kOff || color_ == Color::kOff || timer_ == nullptr) {
            ApplyColorLocked(Color::kOff);
            return;
        }

        if (mode_ == BlinkMode::kSlowSingleBlink2s) {
            if (step_ == 0) {
                ApplyColorLocked(color_);
                step_ = 1;
                esp_timer_start_once(timer_, kBlinkPulseUs);
            } else {
                ApplyColorLocked(Color::kOff);
                step_ = 0;
                esp_timer_start_once(timer_, kSlowSinglePeriodUs);
            }
            return;
        }

        switch (step_) {
            case 0:
                ApplyColorLocked(color_);
                step_ = 1;
                esp_timer_start_once(timer_, kBlinkPulseUs);
                break;
            case 1:
                ApplyColorLocked(Color::kOff);
                step_ = 2;
                esp_timer_start_once(timer_, kBlinkPulseUs);
                break;
            case 2:
                ApplyColorLocked(color_);
                step_ = 3;
                esp_timer_start_once(timer_, kBlinkPulseUs);
                break;
            default:
                ApplyColorLocked(Color::kOff);
                step_ = 0;
                esp_timer_start_once(timer_, kBlinkPeriodUs);
                break;
        }
    }
};
#endif  // CONFIG_DU1906_DSP_PINOUT_CUPID

class Esp32KorvoDu1906Board : public WifiBoard {
private:
    i2c_master_bus_handle_t i2c_bus_ = nullptr;
    adc_oneshot_unit_handle_t adc_handle_ = nullptr;
    Du1906BtA2dp bt_a2dp_;
    Du1906Tws tws_;
    int state_listener_id_ = -1;
    Du1906DspDriver dsp_;
    AdcButton* vol_up_button_ = nullptr;
    AdcButton* vol_down_button_ = nullptr;
    std::atomic<bool> applying_tws_vol_{false};
    std::atomic<bool> was_tws_paired_{false};
#if CONFIG_DU1906_DSP_PINOUT_CUPID
    CupidRgbLed rgb_led_;
    Button* mute_button_ = nullptr;
    Button* play_button_ = nullptr;
    std::atomic<bool> chat_mode_{false};
    std::atomic<bool> power_ready_{false};
#else
    Button boot_button_;
    AdcButton* mute_button_ = nullptr;
    AdcButton* set_button_ = nullptr;
#endif
    std::atomic<bool> powering_off_{false};

    void PlayToneAsync(Du1906Tone tone) {
        if (powering_off_.load(std::memory_order_acquire)) {
            return;
        }
        Application::GetInstance().Schedule([this, tone]() {
            if (powering_off_.load(std::memory_order_acquire)) {
                return;
            }
            static_cast<Du1906AudioCodec*>(GetAudioCodec())->PlayTone(tone);
        });
    }

#if CONFIG_DU1906_DSP_PINOUT_CUPID
    static bool IsActiveChatState(DeviceState state) {
        switch (state) {
            case kDeviceStateConnecting:
            case kDeviceStateListening:
            case kDeviceStateSpeaking:
            case kDeviceStateNotifying:
            case kDeviceStateAudioTesting:
                return true;
            default:
                return false;
        }
    }

    void UpdateCupidLed(bool blink_now) {
        if (!chat_mode_.load(std::memory_order_acquire)) {
            const auto role = tws_.role();
            const bool peer_online = tws_.IsPeerOnline();
            if (role == Du1906TwsRole::kSlaveRight && !peer_online) {
                rgb_led_.SetPattern(CupidRgbLed::Color::kGreen,
                                    CupidRgbLed::BlinkMode::kSlowSingleBlink2s, blink_now);
            } else if (role != Du1906TwsRole::kStandalone && peer_online) {
                rgb_led_.SetPattern(CupidRgbLed::Color::kCyan,
                                    CupidRgbLed::BlinkMode::kDoubleBlink30s, blink_now);
            } else {
                rgb_led_.SetPattern(CupidRgbLed::Color::kBlue,
                                    CupidRgbLed::BlinkMode::kDoubleBlink30s, blink_now);
            }
            return;
        }
        const auto state = Application::GetInstance().GetDeviceState();
        if (IsActiveChatState(state)) {
            rgb_led_.SetPattern(CupidRgbLed::Color::kOff, CupidRgbLed::BlinkMode::kOff, false);
        } else {
            rgb_led_.SetPattern(CupidRgbLed::Color::kPurple,
                                CupidRgbLed::BlinkMode::kDoubleBlink30s, blink_now);
        }
    }

    void EnterBluetoothMode() {
        chat_mode_.store(false, std::memory_order_release);
        Application::GetInstance().CloseChatSession();
        tws_.SetChatMode(false);
        bt_a2dp_.SetModePaused(false);
        UpdateCupidLed(true);
        PlayToneAsync(Du1906Tone::kModeBluetooth);
        ESP_LOGI(kTag, "Mode -> Bluetooth (Blue/Cyan double-blink / 30s)");
    }

    void EnterChatMode() {
        if (chat_mode_.load(std::memory_order_acquire)) {
            Application::GetInstance().ToggleChatState();
            return;
        }
        chat_mode_.store(true, std::memory_order_release);
        tws_.SetChatMode(true);
        bt_a2dp_.SetModePaused(true);
        UpdateCupidLed(true);
        PlayToneAsync(Du1906Tone::kModeChat);
        ESP_LOGI(kTag, "Mode -> Chat (Purple double-blink / 30s in standby, OFF during talk)");
    }

    void SetTwsRoleAction(Du1906TwsRole role) {
        Application::GetInstance().Schedule([this, role]() {
            tws_.SetRole(role);
            UpdateCupidLed(true);
            Du1906Tone tone = Du1906Tone::kTwsRoleStandalone;
            if (role == Du1906TwsRole::kMasterLeft) {
                tone = Du1906Tone::kTwsRoleMaster;
            } else if (role == Du1906TwsRole::kSlaveRight) {
                tone = Du1906Tone::kTwsRoleSlave;
            }
            PlayToneAsync(tone);
        });
    }

    void PowerOff() {
        if (!power_ready_.load(std::memory_order_acquire) ||
            powering_off_.exchange(true, std::memory_order_acq_rel)) {
            return;
        }
        Application::GetInstance().Schedule([this]() {
            ESP_LOGI(kTag, "Shutting down Cupid v2...");
            rgb_led_.SetPattern(CupidRgbLed::Color::kOff, CupidRgbLed::BlinkMode::kOff, false);
            Application::GetInstance().CloseChatSession();
            if (tws_.role() == Du1906TwsRole::kMasterLeft) {
                tws_.SendPowerOffToSlave();
            } else if (tws_.role() == Du1906TwsRole::kSlaveRight) {
                tws_.SendByeToPeer();
            }
            tws_.Stop();
            bt_a2dp_.SetModePaused(true);
            auto* codec = static_cast<Du1906AudioCodec*>(GetAudioCodec());
            codec->PlayTone(Du1906Tone::kPowerOff);
            vTaskDelay(pdMS_TO_TICKS(100));
            bt_a2dp_.Stop();
            gpio_set_level(AUDIO_CODEC_PA_PIN, 0);
            gpio_set_level(CUPID_POWER_LATCH_GPIO, 0);
            ESP_LOGI(kTag, "Power latch released (GPIO19=0); if USB powered, press Play to reboot");

            while (gpio_get_level(CUPID_PLAY_BUTTON_GPIO) == 0) {
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            while (true) {
                if (gpio_get_level(CUPID_PLAY_BUTTON_GPIO) == 0) {
                    vTaskDelay(pdMS_TO_TICKS(50));
                    if (gpio_get_level(CUPID_PLAY_BUTTON_GPIO) == 0) {
                        esp_restart();
                    }
                }
                vTaskDelay(pdMS_TO_TICKS(50));
            }
        });
    }
#endif  // CONFIG_DU1906_DSP_PINOUT_CUPID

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
            dsp_.StartWakeupListener([this](const std::string& word) {
#if CONFIG_DU1906_DSP_PINOUT_CUPID
                if (!chat_mode_.load(std::memory_order_acquire)) {
                    ESP_LOGI(kTag, "Ignoring wake word in Bluetooth mode: %s", word.c_str());
                    return;
                }
#endif
                bt_a2dp_.NotifyWakeWord();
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
#if CONFIG_DU1906_DSP_PINOUT_CUPID
        mute_button_ = new Button(CUPID_MUTE_BUTTON_GPIO, false, 3000);
        mute_button_->OnClick([this]() { EnterBluetoothMode(); });
        mute_button_->OnLongPress([this]() { EnterWifiConfigMode(); });
        mute_button_->OnMultipleClick([this]() { SetTwsRoleAction(Du1906TwsRole::kStandalone); }, 3);

        button_config_t play_btn_cfg = {
            .long_press_time = 2500,
            .short_press_time = 0,
        };
        button_gpio_config_t play_gpio_cfg = {
            .gpio_num = CUPID_PLAY_BUTTON_GPIO,
            .active_level = 0,
            .enable_power_save = false,
            .disable_pull = true,
        };
        button_handle_t play_handle = nullptr;
        ESP_ERROR_CHECK(iot_button_new_gpio_device(&play_btn_cfg, &play_gpio_cfg, &play_handle));
        play_button_ = new Button(play_handle);
        play_button_->OnClick([this]() { EnterChatMode(); });
        play_button_->OnLongPress([this]() { PowerOff(); });
#else
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
#endif

        adc_oneshot_unit_init_cfg_t init_cfg = {
            .unit_id = ADC_BUTTON_UNIT,
            .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
            .ulp_mode = ADC_ULP_MODE_DISABLE,
        };
        if (adc_oneshot_new_unit(&init_cfg, &adc_handle_) != ESP_OK) {
            ESP_LOGW(kTag, "ADC oneshot init failed; only GPIO buttons active");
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
#if CONFIG_DU1906_DSP_PINOUT_CUPID
        vol_up_button_->OnLongPress([this]() { SetTwsRoleAction(Du1906TwsRole::kMasterLeft); });
#endif

        adc_cfg.button_index = 1;
        adc_cfg.min = ADC_BTN_VOLDOWN_MIN_MV;
        adc_cfg.max = ADC_BTN_VOLDOWN_MAX_MV;
        vol_down_button_ = new AdcButton(adc_cfg);
        vol_down_button_->OnClick([this]() {
            auto* codec = GetAudioCodec();
            codec->SetOutputVolume(std::max(0, codec->output_volume() - 10));
        });
#if CONFIG_DU1906_DSP_PINOUT_CUPID
        vol_down_button_->OnLongPress([this]() { SetTwsRoleAction(Du1906TwsRole::kSlaveRight); });
#endif

#if !CONFIG_DU1906_DSP_PINOUT_CUPID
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
#endif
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
          })
#if !CONFIG_DU1906_DSP_PINOUT_CUPID
          ,
          boot_button_(BOOT_BUTTON_GPIO)
#endif
    {
#if CONFIG_DU1906_DSP_PINOUT_CUPID
        gpio_config_t pwr_conf = {};
        pwr_conf.pin_bit_mask = 1ULL << CUPID_POWER_LATCH_GPIO;
        pwr_conf.mode = GPIO_MODE_OUTPUT;
        pwr_conf.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&pwr_conf);
        gpio_set_level(CUPID_POWER_LATCH_GPIO, 1);
        rgb_led_.Init();
#endif
        InitializeI2c();
        InitializeDsp();
        InitializeButtons();
    }

    virtual ~Esp32KorvoDu1906Board() {
        if (state_listener_id_ >= 0) {
            Application::GetInstance().RemoveStateChangeListener(state_listener_id_);
            state_listener_id_ = -1;
        }
        tws_.Stop();
        bt_a2dp_.Stop();
#if CONFIG_DU1906_DSP_PINOUT_CUPID
        rgb_led_.Deinit();
        delete play_button_;
#else
        delete set_button_;
#endif
        delete vol_up_button_;
        delete vol_down_button_;
        delete mute_button_;
        if (adc_handle_ != nullptr) {
            adc_oneshot_del_unit(adc_handle_);
        }
        if (i2c_bus_ != nullptr) {
            i2c_del_master_bus(i2c_bus_);
        }
    }

    virtual void StartNetwork() override {
        WifiBoard::StartNetwork();
        if (state_listener_id_ < 0) {
            state_listener_id_ = Application::GetInstance().AddStateChangeListener(
                [this](DeviceState /*old_state*/, DeviceState new_state) {
                    bt_a2dp_.OnDeviceStateChanged(new_state);
                    tws_.OnDeviceStateChanged(new_state);
#if CONFIG_DU1906_DSP_PINOUT_CUPID
                    UpdateCupidLed(false);
#endif
                });
        }
        auto* codec = static_cast<Du1906AudioCodec*>(GetAudioCodec());
        codec->SetVolumeChangeCallback([this](int vol) {
            bt_a2dp_.NotifyLocalVolumeChanged(vol);
            if (!applying_tws_vol_.load(std::memory_order_acquire)) {
                tws_.OnLocalVolumeChanged(vol);
            }
        });
        bt_a2dp_.SetConnectionCallback([this](bool connected) {
#if CONFIG_DU1906_DSP_PINOUT_CUPID
            if (IsActiveChatState(Application::GetInstance().GetDeviceState())) {
                return;
            }
#endif
            PlayToneAsync(connected ? Du1906Tone::kBtConnected : Du1906Tone::kBtDisconnected);
        });
#if CONFIG_DU1906_BT_A2DP_ENABLE
        bt_a2dp_.SetStereoOutputCallback(
            [this](const int16_t* lr, int frames) { tws_.FeedMasterStereo(lr, frames); });
        bt_a2dp_.SetStreamStopCallback([this]() { tws_.OnMasterStreamStop(); });

        tws_.SetStateCallback([this](Du1906TwsRole role, bool peer_online) {
            bt_a2dp_.SetBtDisabled(role == Du1906TwsRole::kSlaveRight);
            const bool prev_paired =
                was_tws_paired_.exchange(peer_online, std::memory_order_acq_rel);
#if CONFIG_DU1906_DSP_PINOUT_CUPID
            UpdateCupidLed(true);
            if (!prev_paired && peer_online &&
                !IsActiveChatState(Application::GetInstance().GetDeviceState())) {
                PlayToneAsync(Du1906Tone::kTwsPaired);
            }
#else
            if (!prev_paired && peer_online) {
                PlayToneAsync(Du1906Tone::kTwsPaired);
            }
#endif
        });
        tws_.SetVolumeCallback([this](int vol) {
            Application::GetInstance().Schedule([this, vol]() {
                auto* c = static_cast<Du1906AudioCodec*>(GetAudioCodec());
                if (tws_.role() == Du1906TwsRole::kMasterLeft) {
                    c->SetOutputVolume(vol);
                } else {
                    applying_tws_vol_.store(true, std::memory_order_release);
                    c->SetOutputVolume(vol);
                    applying_tws_vol_.store(false, std::memory_order_release);
                }
            });
        });
#if CONFIG_DU1906_DSP_PINOUT_CUPID
        tws_.SetPowerOffCallback([this]() { PowerOff(); });
#endif
        tws_.Start(codec);
        bt_a2dp_.SetBtDisabled(tws_.role() == Du1906TwsRole::kSlaveRight);

        uint8_t mac[6] = {};
        char bt_name[32] = {};
        if (esp_read_mac(mac, ESP_MAC_WIFI_STA) == ESP_OK) {
            std::snprintf(bt_name, sizeof(bt_name), "XiaoZhi-%02X%02X", mac[4], mac[5]);
        } else {
            std::snprintf(bt_name, sizeof(bt_name), "%s", CONFIG_DU1906_BT_DEVICE_NAME);
        }
        bt_a2dp_.Start(codec, bt_name);
#endif
#if CONFIG_DU1906_DSP_PINOUT_CUPID
        bt_a2dp_.SetModePaused(false);
        UpdateCupidLed(true);
        power_ready_.store(true, std::memory_order_release);
        PlayToneAsync(Du1906Tone::kPowerOn);
#endif
    }

    virtual void SetPowerSaveLevel(PowerSaveLevel level) override {
#if CONFIG_DU1906_BT_A2DP_ENABLE
        if (level == PowerSaveLevel::PERFORMANCE) {
            level = PowerSaveLevel::BALANCED;
        }
#endif
        WifiBoard::SetPowerSaveLevel(level);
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
