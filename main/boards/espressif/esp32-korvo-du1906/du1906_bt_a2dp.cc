#include "du1906_bt_a2dp.h"

#if CONFIG_DU1906_BT_A2DP_ENABLE

#include "application.h"

#include <algorithm>
#include <cinttypes>
#include <cstring>

#include <esp_bt.h>
#include <esp_bt_device.h>
#include <esp_bt_main.h>
#include <esp_log.h>

namespace {
constexpr const char* kTag = "Du1906BtA2dp";

uint8_t VolumePercentToAvrc(int volume_percent) {
    const int clamped = std::clamp(volume_percent, 0, 100);
    return static_cast<uint8_t>((clamped * 127 + 50) / 100);
}

int AvrcVolumeToPercent(uint8_t avrc_volume) {
    const int clamped = std::min<int>(avrc_volume, 127);
    return (clamped * 100 + 63) / 127;
}
}  // namespace

Du1906BtA2dp* Du1906BtA2dp::s_instance_ = nullptr;

Du1906BtA2dp::~Du1906BtA2dp() {
    Stop();
}

void Du1906BtA2dp::GapCallback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param) {
    if (s_instance_ != nullptr) {
        s_instance_->OnGapEvent(event, param);
    }
}

void Du1906BtA2dp::A2dpCallback(esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param) {
    if (s_instance_ != nullptr) {
        s_instance_->OnA2dpEvent(event, param);
    }
}

void Du1906BtA2dp::A2dpDataCallback(const uint8_t* data, uint32_t len) {
    if (s_instance_ != nullptr) {
        s_instance_->OnA2dpData(data, len);
    }
}

void Du1906BtA2dp::AvrcCtCallback(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param) {
    if (s_instance_ != nullptr) {
        s_instance_->OnAvrcCtEvent(event, param);
    }
}

void Du1906BtA2dp::AvrcTgCallback(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t* param) {
    if (s_instance_ != nullptr) {
        s_instance_->OnAvrcTgEvent(event, param);
    }
}

void Du1906BtA2dp::OutputTaskEntry(void* arg) {
    static_cast<Du1906BtA2dp*>(arg)->OutputTask();
}

void Du1906BtA2dp::ResumeTimerCallback(void* arg) {
    static_cast<Du1906BtA2dp*>(arg)->OnResumeTimer();
}

bool Du1906BtA2dp::IsVoiceBusyState(DeviceState state) {
    switch (state) {
        case kDeviceStateConnecting:
        case kDeviceStateListening:
        case kDeviceStateSpeaking:
        case kDeviceStateNotifying:
        case kDeviceStateAudioTesting:
        case kDeviceStateUpgrading:
            return true;
        default:
            return false;
    }
}

bool Du1906BtA2dp::Start(Du1906AudioCodec* codec, const char* device_name) {
    if (started_.load(std::memory_order_acquire)) {
        return true;
    }
    if (codec == nullptr) {
        ESP_LOGE(kTag, "AudioCodec is null; cannot start A2DP");
        return false;
    }

    codec_ = codec;
    s_instance_ = this;
    stopping_.store(false, std::memory_order_release);

    ringbuf_ = xRingbufferCreate(kRingbufBytes, RINGBUF_TYPE_BYTEBUF);
    data_sem_ = xSemaphoreCreateBinary();
    if (ringbuf_ == nullptr || data_sem_ == nullptr) {
        ESP_LOGE(kTag, "Failed to allocate BT ringbuffer or semaphore");
        Stop();
        return false;
    }

    esp_timer_create_args_t timer_args = {
        .callback = &Du1906BtA2dp::ResumeTimerCallback,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "bt_resume",
        .skip_unhandled_events = true,
    };
    if (esp_timer_create(&timer_args, &resume_timer_) != ESP_OK) {
        ESP_LOGE(kTag, "Failed to create BT resume timer");
        Stop();
        return false;
    }

    esp_err_t err = esp_bt_controller_mem_release(ESP_BT_MODE_BLE);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(kTag, "BLE controller memory release returned %s", esp_err_to_name(err));
    }

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    if ((err = esp_bt_controller_init(&bt_cfg)) != ESP_OK) {
        ESP_LOGE(kTag, "BT controller init failed: %s", esp_err_to_name(err));
        Stop();
        return false;
    }
    if ((err = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT)) != ESP_OK) {
        ESP_LOGE(kTag, "BT controller enable failed: %s", esp_err_to_name(err));
        Stop();
        return false;
    }

    esp_bluedroid_config_t bluedroid_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    if ((err = esp_bluedroid_init_with_cfg(&bluedroid_cfg)) != ESP_OK) {
        ESP_LOGE(kTag, "Bluedroid init failed: %s", esp_err_to_name(err));
        Stop();
        return false;
    }
    if ((err = esp_bluedroid_enable()) != ESP_OK) {
        ESP_LOGE(kTag, "Bluedroid enable failed: %s", esp_err_to_name(err));
        Stop();
        return false;
    }

    // SSP "Just Works" so phones pair without PIN prompt, plus legacy PIN fallback.
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE;
    esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &iocap, sizeof(uint8_t));
    esp_bt_pin_code_t pin_code = {'0', '0', '0', '0'};
    esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_FIXED, 4, pin_code);

    // Advertise Audio/Rendering Loudspeaker Class of Device.
    esp_bt_cod_t cod = {};
    cod.major = ESP_BT_COD_MAJOR_DEV_AV;
    cod.minor = 0x05;
    cod.service = ESP_BT_COD_SRVC_AUDIO | ESP_BT_COD_SRVC_RENDERING;
    esp_bt_gap_set_cod(cod, ESP_BT_INIT_COD);

    const char* adv_name = (device_name != nullptr && device_name[0] != '\0')
                               ? device_name
                               : "XiaoZhi-DU1906";
    esp_bt_gap_set_device_name(adv_name);
    esp_bt_gap_register_callback(&Du1906BtA2dp::GapCallback);

    esp_avrc_ct_register_callback(&Du1906BtA2dp::AvrcCtCallback);
    if ((err = esp_avrc_ct_init()) != ESP_OK) {
        ESP_LOGE(kTag, "AVRCP CT init failed: %s", esp_err_to_name(err));
        Stop();
        return false;
    }
    esp_avrc_tg_register_callback(&Du1906BtA2dp::AvrcTgCallback);
    if ((err = esp_avrc_tg_init()) != ESP_OK) {
        ESP_LOGE(kTag, "AVRCP TG init failed: %s", esp_err_to_name(err));
        Stop();
        return false;
    }
    esp_avrc_rn_evt_cap_mask_t evt_set = {};
    esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &evt_set,
                                       ESP_AVRC_RN_VOLUME_CHANGE);
    esp_avrc_tg_set_rn_evt_cap(&evt_set);

    esp_a2d_register_callback(&Du1906BtA2dp::A2dpCallback);
    esp_a2d_sink_register_data_callback(&Du1906BtA2dp::A2dpDataCallback);
    if ((err = esp_a2d_sink_init()) != ESP_OK) {
        ESP_LOGE(kTag, "A2DP sink init failed: %s", esp_err_to_name(err));
        Stop();
        return false;
    }

    if (xTaskCreatePinnedToCore(&Du1906BtA2dp::OutputTaskEntry, "bt_a2dp_out", 4096, this, 5,
                                &output_task_, 1) != pdPASS) {
        ESP_LOGE(kTag, "Failed to create bt_a2dp_out task");
        Stop();
        return false;
    }

    if (bt_disabled_.load(std::memory_order_acquire)) {
        esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
    } else {
        esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
    }
    if (mode_paused_.load(std::memory_order_acquire)) {
        ducked_.store(true, std::memory_order_release);
        codec_->SetBtDucked(true);
    }
    started_.store(true, std::memory_order_release);

    const uint8_t* mac = esp_bt_dev_get_address();
    if (mac != nullptr) {
        ESP_LOGI(kTag,
                 "Classic BT A2DP Sink ready: name=\"%s\" addr=%02x:%02x:%02x:%02x:%02x:%02x",
                 adv_name, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    } else {
        ESP_LOGI(kTag, "Classic BT A2DP Sink ready: name=\"%s\"", adv_name);
    }
    return true;
}

void Du1906BtA2dp::Stop() {
    stopping_.store(true, std::memory_order_release);
    const bool was_started = started_.exchange(false, std::memory_order_acq_rel);

    if (resume_timer_ != nullptr) {
        esp_timer_stop(resume_timer_);
        esp_timer_delete(resume_timer_);
        resume_timer_ = nullptr;
    }

    if (data_sem_ != nullptr) {
        xSemaphoreGive(data_sem_);
    }

    if (output_task_ != nullptr) {
        for (int i = 0; i < 50 && output_task_ != nullptr; ++i) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        if (output_task_ != nullptr) {
            vTaskDelete(output_task_);
            output_task_ = nullptr;
        }
    }

    if (was_started) {
        esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
        esp_a2d_sink_deinit();
        esp_avrc_tg_deinit();
        esp_avrc_ct_deinit();
        if (esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_ENABLED) {
            esp_bluedroid_disable();
        }
        if (esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_INITIALIZED) {
            esp_bluedroid_deinit();
        }
        if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_ENABLED) {
            esp_bt_controller_disable();
        }
        if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_INITED) {
            esp_bt_controller_deinit();
        }
    }

    CloseResampler();
    if (codec_ != nullptr) {
        codec_->SetBtDucked(false);
        codec_->SetBtOutputEnabled(false);
    }

    if (ringbuf_ != nullptr) {
        vRingbufferDelete(ringbuf_);
        ringbuf_ = nullptr;
    }
    if (data_sem_ != nullptr) {
        vSemaphoreDelete(data_sem_);
        data_sem_ = nullptr;
    }

    a2dp_connected_.store(false, std::memory_order_release);
    a2dp_started_.store(false, std::memory_order_release);
    avrc_ct_connected_.store(false, std::memory_order_release);
    avrc_tg_connected_.store(false, std::memory_order_release);
    volume_notify_registered_.store(false, std::memory_order_release);
    paused_by_ducking_.store(false, std::memory_order_release);
    ducked_.store(false, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(ctrl_mutex_);
        has_remote_bda_ = false;
        std::memset(remote_bda_, 0, sizeof(remote_bda_));
    }
    leftover_len_ = 0;

    if (s_instance_ == this) {
        s_instance_ = nullptr;
    }
}

void Du1906BtA2dp::OnGapEvent(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param) {
    switch (event) {
        case ESP_BT_GAP_AUTH_CMPL_EVT:
            if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
                ESP_LOGI(kTag, "BT pairing succeeded: %s", param->auth_cmpl.device_name);
            } else {
                ESP_LOGW(kTag, "BT pairing failed, status=%d", param->auth_cmpl.stat);
            }
            break;
        case ESP_BT_GAP_CFM_REQ_EVT:
            ESP_LOGI(kTag, "SSP confirm numeric value: %06" PRIu32, param->cfm_req.num_val);
            esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
            break;
        case ESP_BT_GAP_ACL_CONN_CMPL_STAT_EVT: {
            const uint8_t* bda = param->acl_conn_cmpl_stat.bda;
            ESP_LOGI(kTag, "ACL connected [%02x:%02x:%02x:%02x:%02x:%02x] status=0x%x",
                     bda[0], bda[1], bda[2], bda[3], bda[4], bda[5],
                     param->acl_conn_cmpl_stat.stat);
            break;
        }
        case ESP_BT_GAP_ACL_DISCONN_CMPL_STAT_EVT: {
            const uint8_t* bda = param->acl_disconn_cmpl_stat.bda;
            ESP_LOGI(kTag, "ACL disconnected [%02x:%02x:%02x:%02x:%02x:%02x] reason=0x%x",
                     bda[0], bda[1], bda[2], bda[3], bda[4], bda[5],
                     param->acl_disconn_cmpl_stat.reason);
            break;
        }
        default:
            break;
    }
}

void Du1906BtA2dp::OnA2dpEvent(esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param) {
    switch (event) {
        case ESP_A2D_CONNECTION_STATE_EVT: {
            const uint8_t* bda = param->conn_stat.remote_bda;
            const auto st = param->conn_stat.state;
            if (st == ESP_A2D_CONNECTION_STATE_CONNECTED) {
                {
                    std::lock_guard<std::mutex> lock(ctrl_mutex_);
                    std::memcpy(remote_bda_, bda, 6);
                    has_remote_bda_ = true;
                }
                esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
                if (bt_disabled_.load(std::memory_order_acquire)) {
                    ESP_LOGI(kTag, "BT disabled (TWS slave); disconnecting incoming A2DP");
                    esp_a2d_sink_disconnect(const_cast<uint8_t*>(bda));
                    break;
                }
                a2dp_connected_.store(true, std::memory_order_release);
                ESP_LOGI(kTag, "A2DP connected [%02x:%02x:%02x:%02x:%02x:%02x]",
                         bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
                std::function<void(bool)> cb;
                {
                    std::lock_guard<std::mutex> lock(ctrl_mutex_);
                    cb = conn_cb_;
                }
                if (cb) {
                    cb(true);
                }
            } else if (st == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
                const bool was_connected = a2dp_connected_.exchange(false, std::memory_order_acq_rel);
                a2dp_started_.store(false, std::memory_order_release);
                paused_by_ducking_.store(false, std::memory_order_release);
                prefetching_.store(true, std::memory_order_release);
                {
                    std::lock_guard<std::mutex> lock(ctrl_mutex_);
                    has_remote_bda_ = false;
                    std::memset(remote_bda_, 0, sizeof(remote_bda_));
                }
                if (codec_ != nullptr) {
                    codec_->SetBtOutputEnabled(false);
                }
                if (data_sem_ != nullptr) {
                    xSemaphoreGive(data_sem_);
                }
                if (bt_disabled_.load(std::memory_order_acquire)) {
                    esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
                } else {
                    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
                }
                ESP_LOGI(kTag, "A2DP disconnected [%02x:%02x:%02x:%02x:%02x:%02x]",
                         bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
                if (was_connected) {
                    std::function<void(bool)> cb;
                    {
                        std::lock_guard<std::mutex> lock(ctrl_mutex_);
                        cb = conn_cb_;
                    }
                    if (cb) {
                        cb(false);
                    }
                }
            }
            break;
        }
        case ESP_A2D_AUDIO_STATE_EVT: {
            if (param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED) {
                a2dp_started_.store(true, std::memory_order_release);
                prefetching_.store(true, std::memory_order_release);
                logged_stream_active_.store(false, std::memory_order_release);
                if ((ducked_.load(std::memory_order_acquire) ||
                     mode_paused_.load(std::memory_order_acquire)) &&
                    data_sem_ != nullptr) {
                    xSemaphoreGive(data_sem_);
                }
                ESP_LOGI(kTag, "A2DP audio stream started");
            } else {
                a2dp_started_.store(false, std::memory_order_release);
                ESP_LOGI(kTag, "A2DP audio stream suspended");
            }
            break;
        }
        case ESP_A2D_AUDIO_CFG_EVT: {
            const auto& mcc = param->audio_cfg.mcc;
            if (mcc.type == ESP_A2D_MCT_SBC) {
                int sample_rate = 44100;
                const uint8_t sf = mcc.cie.sbc_info.samp_freq;
                if (sf & ESP_A2D_SBC_CIE_SF_48K) {
                    sample_rate = 48000;
                } else if (sf & ESP_A2D_SBC_CIE_SF_44K) {
                    sample_rate = 44100;
                } else if (sf & ESP_A2D_SBC_CIE_SF_32K) {
                    sample_rate = 32000;
                } else if (sf & ESP_A2D_SBC_CIE_SF_16K) {
                    sample_rate = 16000;
                }
                const int channels =
                    (mcc.cie.sbc_info.ch_mode & ESP_A2D_SBC_CIE_CH_MODE_MONO) ? 1 : 2;
                src_sample_rate_.store(sample_rate, std::memory_order_release);
                src_channels_.store(channels, std::memory_order_release);
                resampler_dirty_.store(true, std::memory_order_release);
                ESP_LOGI(kTag, "A2DP SBC configured: %d Hz, %d ch", sample_rate, channels);
            }
            break;
        }
        default:
            break;
    }
}

void Du1906BtA2dp::OnA2dpData(const uint8_t* data, uint32_t len) {
    if (data == nullptr || len == 0 || ringbuf_ == nullptr ||
        stopping_.load(std::memory_order_acquire) ||
        ducked_.load(std::memory_order_acquire) ||
        mode_paused_.load(std::memory_order_acquire) ||
        bt_disabled_.load(std::memory_order_acquire) ||
        !a2dp_started_.load(std::memory_order_acquire)) {
        return;
    }

    if (!Application::GetInstance().GetAudioService().IsPlaybackIdle()) {
        return;
    }

    xRingbufferSend(ringbuf_, data, len, 0);

    if (prefetching_.load(std::memory_order_acquire)) {
        size_t waiting = 0;
        vRingbufferGetInfo(ringbuf_, nullptr, nullptr, nullptr, nullptr, &waiting);
        if (waiting >= kPrefetchBytes) {
            prefetching_.store(false, std::memory_order_release);
            if (data_sem_ != nullptr) {
                xSemaphoreGive(data_sem_);
            }
        }
    }
}

void Du1906BtA2dp::OnAvrcCtEvent(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param) {
    switch (event) {
        case ESP_AVRC_CT_CONNECTION_STATE_EVT:
            avrc_ct_connected_.store(param->conn_stat.connected, std::memory_order_release);
            ESP_LOGI(kTag, "AVRCP CT %s",
                     param->conn_stat.connected ? "connected" : "disconnected");
            break;
        case ESP_AVRC_CT_REMOTE_FEATURES_EVT:
            ESP_LOGD(kTag, "AVRCP remote features=0x%" PRIx32 " tg_feat=0x%x",
                     param->rmt_feats.feat_mask, param->rmt_feats.tg_feat_flag);
            break;
        default:
            break;
    }
}

void Du1906BtA2dp::OnAvrcTgEvent(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t* param) {
    switch (event) {
        case ESP_AVRC_TG_CONNECTION_STATE_EVT:
            avrc_tg_connected_.store(param->conn_stat.connected, std::memory_order_release);
            if (!param->conn_stat.connected) {
                volume_notify_registered_.store(false, std::memory_order_release);
            }
            ESP_LOGI(kTag, "AVRCP TG %s",
                     param->conn_stat.connected ? "connected" : "disconnected");
            break;
        case ESP_AVRC_TG_REGISTER_NOTIFICATION_EVT:
            if (param->reg_ntf.event_id == ESP_AVRC_RN_VOLUME_CHANGE) {
                volume_notify_registered_.store(true, std::memory_order_release);
                esp_avrc_rn_param_t rn_param = {};
                const int vol = (codec_ != nullptr) ? codec_->output_volume() : 70;
                rn_param.volume = VolumePercentToAvrc(vol);
                esp_avrc_tg_send_rn_rsp(ESP_AVRC_RN_VOLUME_CHANGE, ESP_AVRC_RN_RSP_INTERIM,
                                        &rn_param);
            }
            break;
        case ESP_AVRC_TG_SET_ABSOLUTE_VOLUME_CMD_EVT: {
            const int pct = AvrcVolumeToPercent(param->set_abs_vol.volume);
            ESP_LOGI(kTag, "AVRCP remote volume -> %d%%", pct);
            if (codec_ != nullptr) {
                applying_remote_vol_.store(true, std::memory_order_release);
                codec_->SetOutputVolume(pct);
                applying_remote_vol_.store(false, std::memory_order_release);
            }
            break;
        }
        default:
            break;
    }
}

void Du1906BtA2dp::NotifyLocalVolumeChanged(int volume_percent) {
    if (applying_remote_vol_.load(std::memory_order_acquire) ||
        !avrc_tg_connected_.load(std::memory_order_acquire)) {
        return;
    }
    if (volume_notify_registered_.exchange(false, std::memory_order_acq_rel)) {
        esp_avrc_rn_param_t rn_param = {};
        rn_param.volume = VolumePercentToAvrc(volume_percent);
        esp_avrc_tg_send_rn_rsp(ESP_AVRC_RN_VOLUME_CHANGE, ESP_AVRC_RN_RSP_CHANGED, &rn_param);
    }
}

void Du1906BtA2dp::SendAvrcPassthrough(uint8_t key_code) {
    if (!avrc_ct_connected_.load(std::memory_order_acquire)) {
        return;
    }
    const uint8_t tl_press = avrc_tl_.fetch_add(1, std::memory_order_relaxed) & 0x0F;
    esp_avrc_ct_send_passthrough_cmd(tl_press, key_code, ESP_AVRC_PT_CMD_STATE_PRESSED);
    const uint8_t tl_release = avrc_tl_.fetch_add(1, std::memory_order_relaxed) & 0x0F;
    esp_avrc_ct_send_passthrough_cmd(tl_release, key_code, ESP_AVRC_PT_CMD_STATE_RELEASED);
}

void Du1906BtA2dp::EnterDuck(bool arm_fallback_timer) {
    std::lock_guard<std::mutex> lock(ctrl_mutex_);
    if (resume_timer_ != nullptr) {
        esp_timer_stop(resume_timer_);
    }

    ducked_.store(true, std::memory_order_release);
    if (codec_ != nullptr) {
        codec_->SetBtDucked(true);
        codec_->SetBtOutputEnabled(false);
    }
    if (data_sem_ != nullptr) {
        xSemaphoreGive(data_sem_);
    }

    if (a2dp_started_.load(std::memory_order_acquire) &&
        avrc_ct_connected_.load(std::memory_order_acquire) &&
        !paused_by_ducking_.load(std::memory_order_acquire)) {
        paused_by_ducking_.store(true, std::memory_order_release);
        SendAvrcPassthrough(ESP_AVRC_PT_CMD_PAUSE);
        ESP_LOGI(kTag, "Ducked BT playback and sent AVRCP PAUSE");
    }

    if (arm_fallback_timer && resume_timer_ != nullptr) {
        esp_timer_start_once(resume_timer_, static_cast<uint64_t>(kWakeFallbackMs) * 1000ULL);
    }
}

void Du1906BtA2dp::ScheduleResume(uint32_t delay_ms) {
    std::lock_guard<std::mutex> lock(ctrl_mutex_);
    if (resume_timer_ == nullptr) {
        return;
    }
    esp_timer_stop(resume_timer_);
    esp_timer_start_once(resume_timer_, static_cast<uint64_t>(delay_ms) * 1000ULL);
}

void Du1906BtA2dp::SetConnectionCallback(std::function<void(bool)> callback) {
    std::lock_guard<std::mutex> lock(ctrl_mutex_);
    conn_cb_ = std::move(callback);
}

void Du1906BtA2dp::SetStereoOutputCallback(StereoOutputCallback callback) {
    std::lock_guard<std::mutex> lock(ctrl_mutex_);
    stereo_out_cb_ = std::move(callback);
}

void Du1906BtA2dp::SetStreamStopCallback(StreamStopCallback callback) {
    std::lock_guard<std::mutex> lock(ctrl_mutex_);
    stream_stop_cb_ = std::move(callback);
}

void Du1906BtA2dp::SetBtDisabled(bool disabled) {
    const bool prev = bt_disabled_.exchange(disabled, std::memory_order_acq_rel);
    if (!started_.load(std::memory_order_acquire)) {
        return;
    }
    if (disabled) {
        esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
        uint8_t bda[6] = {};
        bool has_bda = false;
        {
            std::lock_guard<std::mutex> lock(ctrl_mutex_);
            if (has_remote_bda_) {
                std::memcpy(bda, remote_bda_, 6);
                has_bda = true;
            }
        }
        if (a2dp_connected_.load(std::memory_order_acquire) && has_bda) {
            esp_a2d_sink_disconnect(bda);
        }
        if (data_sem_ != nullptr) {
            xSemaphoreGive(data_sem_);
        }
    } else if (prev && !a2dp_connected_.load(std::memory_order_acquire)) {
        esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
    }
}

void Du1906BtA2dp::SetModePaused(bool paused) {
    mode_paused_.store(paused, std::memory_order_release);
    if (!started_.load(std::memory_order_acquire)) {
        return;
    }
    if (paused) {
        EnterDuck(false);
    } else {
        ScheduleResume(150);
    }
}

void Du1906BtA2dp::NotifyWakeWord() {
    if (!started_.load(std::memory_order_acquire)) {
        return;
    }
    EnterDuck(true);
}

void Du1906BtA2dp::OnDeviceStateChanged(DeviceState new_state) {
    if (!started_.load(std::memory_order_acquire)) {
        return;
    }
    if (IsVoiceBusyState(new_state)) {
        EnterDuck(false);
    } else if (!mode_paused_.load(std::memory_order_acquire) &&
               (ducked_.load(std::memory_order_acquire) ||
                paused_by_ducking_.load(std::memory_order_acquire))) {
        ScheduleResume(kResumeDelayMs);
    }
}

void Du1906BtA2dp::OnResumeTimer() {
    if (!started_.load(std::memory_order_acquire) || stopping_.load(std::memory_order_acquire) ||
        mode_paused_.load(std::memory_order_acquire)) {
        return;
    }
    auto& app = Application::GetInstance();
    if (IsVoiceBusyState(app.GetDeviceState())) {
        return;
    }
    if (!app.GetAudioService().IsPlaybackIdle()) {
        ScheduleResume(kPlaybackDrainRetryMs);
        return;
    }

    std::lock_guard<std::mutex> lock(ctrl_mutex_);
    if (IsVoiceBusyState(app.GetDeviceState())) {
        return;
    }

    ducked_.store(false, std::memory_order_release);
    prefetching_.store(true, std::memory_order_release);
    if (codec_ != nullptr) {
        codec_->SetBtDucked(false);
    }

    if (paused_by_ducking_.exchange(false, std::memory_order_acq_rel) &&
        a2dp_connected_.load(std::memory_order_acquire) &&
        avrc_ct_connected_.load(std::memory_order_acquire) &&
        !a2dp_started_.load(std::memory_order_acquire)) {
        SendAvrcPassthrough(ESP_AVRC_PT_CMD_PLAY);
        ESP_LOGI(kTag, "XiaoZhi idle; un-ducked BT and sent AVRCP PLAY");
    }
}

void Du1906BtA2dp::FlushRingbuf() {
    if (ringbuf_ == nullptr) {
        return;
    }
    while (true) {
        size_t item_size = 0;
        void* item = xRingbufferReceiveUpTo(ringbuf_, &item_size, 0, 4096);
        if (item == nullptr || item_size == 0) {
            break;
        }
        vRingbufferReturnItem(ringbuf_, item);
    }
    leftover_len_ = 0;
}

void Du1906BtA2dp::CloseResampler() {
    if (resampler_ != nullptr) {
        esp_ae_rate_cvt_close(resampler_);
        resampler_ = nullptr;
    }
    resampler_src_rate_ = 0;
}

void Du1906BtA2dp::EnsureResampler(int src_rate) {
    if (resampler_ != nullptr && resampler_src_rate_ == src_rate) {
        return;
    }
    CloseResampler();
    if (src_rate == kOutputSampleRate || src_rate <= 0) {
        resampler_src_rate_ = src_rate;
        return;
    }

    esp_ae_rate_cvt_cfg_t cfg = {
        .src_rate = static_cast<uint32_t>(src_rate),
        .dest_rate = static_cast<uint32_t>(kOutputSampleRate),
        .channel = 2,
        .bits_per_sample = ESP_AUDIO_BIT16,
        .complexity = 2,
        .perf_type = ESP_AE_RATE_CVT_PERF_TYPE_SPEED,
    };
    esp_err_t ret = esp_ae_rate_cvt_open(&cfg, &resampler_);
    if (ret != ESP_OK || resampler_ == nullptr) {
        ESP_LOGE(kTag, "Failed to open stereo resampler (%d -> %d): %d", src_rate,
                 kOutputSampleRate, ret);
        resampler_ = nullptr;
    } else {
        resampler_src_rate_ = src_rate;
        ESP_LOGI(kTag, "Opened stereo resampler: %d -> %d Hz", src_rate, kOutputSampleRate);
    }
}

void Du1906BtA2dp::OutputTask() {
    while (!stopping_.load(std::memory_order_acquire)) {
        if (xSemaphoreTake(data_sem_, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (stopping_.load(std::memory_order_acquire)) {
            break;
        }

        StereoOutputCallback stereo_cb;
        StreamStopCallback stop_cb;
        {
            std::lock_guard<std::mutex> lock(ctrl_mutex_);
            stereo_cb = stereo_out_cb_;
            stop_cb = stream_stop_cb_;
        }

        int idle_timeouts = 0;
        while (!stopping_.load(std::memory_order_acquire)) {
            if (ducked_.load(std::memory_order_acquire) ||
                mode_paused_.load(std::memory_order_acquire) ||
                bt_disabled_.load(std::memory_order_acquire) ||
                !a2dp_connected_.load(std::memory_order_acquire) ||
                !Application::GetInstance().GetAudioService().IsPlaybackIdle()) {
                FlushRingbuf();
                if (stop_cb) {
                    stop_cb();
                } else if (codec_ != nullptr) {
                    codec_->SetBtOutputEnabled(false);
                }
                prefetching_.store(true, std::memory_order_release);
                break;
            }

            size_t item_size = 0;
            uint8_t* item = static_cast<uint8_t*>(
                xRingbufferReceiveUpTo(ringbuf_, &item_size, pdMS_TO_TICKS(50), kReadChunkBytes));

            if (item == nullptr || item_size == 0) {
                if (++idle_timeouts >= 10) {
                    if (stop_cb) {
                        stop_cb();
                    } else if (codec_ != nullptr) {
                        codec_->SetBtOutputEnabled(false);
                    }
                    leftover_len_ = 0;
                    prefetching_.store(true, std::memory_order_release);
                    break;
                }
                continue;
            }
            idle_timeouts = 0;

            const int channels = std::clamp(src_channels_.load(std::memory_order_acquire), 1, 2);
            const int src_rate = src_sample_rate_.load(std::memory_order_acquire);
            const size_t frame_bytes = static_cast<size_t>(channels) * sizeof(int16_t);

            const size_t total_bytes = leftover_len_ + item_size;
            if (raw_buf_.size() < total_bytes) {
                raw_buf_.resize(total_bytes);
            }
            if (leftover_len_ > 0) {
                std::memcpy(raw_buf_.data(), leftover_, leftover_len_);
            }
            std::memcpy(raw_buf_.data() + leftover_len_, item, item_size);
            vRingbufferReturnItem(ringbuf_, item);

            const size_t complete_frames = total_bytes / frame_bytes;
            const size_t aligned_bytes = complete_frames * frame_bytes;
            leftover_len_ = total_bytes - aligned_bytes;
            if (leftover_len_ > 0) {
                std::memcpy(leftover_, raw_buf_.data() + aligned_bytes, leftover_len_);
            }
            if (complete_frames == 0) {
                continue;
            }

            if (resampler_dirty_.exchange(false, std::memory_order_acq_rel) ||
                resampler_src_rate_ != src_rate) {
                EnsureResampler(src_rate);
            }

            const int16_t* stereo_ptr = nullptr;
            if (channels == 1) {
                if (stereo_in_.size() < complete_frames * 2) {
                    stereo_in_.resize(complete_frames * 2);
                }
                const auto* mono = reinterpret_cast<const int16_t*>(raw_buf_.data());
                for (size_t i = 0; i < complete_frames; ++i) {
                    stereo_in_[i * 2] = mono[i];
                    stereo_in_[i * 2 + 1] = mono[i];
                }
                stereo_ptr = stereo_in_.data();
            } else {
                stereo_ptr = reinterpret_cast<const int16_t*>(raw_buf_.data());
            }

            if (codec_ == nullptr && !stereo_cb) {
                continue;
            }
            if (!stereo_cb) {
                codec_->SetBtOutputEnabled(true);
            }

            if (resampler_ != nullptr) {
                uint32_t out_frames = 0;
                esp_ae_rate_cvt_get_max_out_sample_num(
                    resampler_, static_cast<uint32_t>(complete_frames), &out_frames);
                if (stereo_out_.size() < static_cast<size_t>(out_frames) * 2) {
                    stereo_out_.resize(static_cast<size_t>(out_frames) * 2);
                }
                uint32_t actual_out_frames = out_frames;
                esp_err_t cvt_ret = esp_ae_rate_cvt_process(
                    resampler_, reinterpret_cast<esp_ae_sample_t>(const_cast<int16_t*>(stereo_ptr)),
                    static_cast<uint32_t>(complete_frames),
                    reinterpret_cast<esp_ae_sample_t>(stereo_out_.data()), &actual_out_frames);
                if (cvt_ret == ESP_OK && actual_out_frames > 0) {
                    int written = static_cast<int>(actual_out_frames);
                    if (stereo_cb) {
                        stereo_cb(stereo_out_.data(), written);
                    } else {
                        written = codec_->WriteStereo(stereo_out_.data(), written);
                    }
                    if (!logged_stream_active_.exchange(true, std::memory_order_acq_rel)) {
                        ESP_LOGI(kTag,
                                 "A2DP audio output active: src=%dHz %dch -> %dHz (written=%d frames)",
                                 src_rate, channels, kOutputSampleRate, written);
                    }
                } else if (cvt_ret != ESP_OK) {
                    ESP_LOGE(kTag, "Stereo resampler process error: %d", cvt_ret);
                }
            } else {
                int written = static_cast<int>(complete_frames);
                if (stereo_cb) {
                    stereo_cb(stereo_ptr, written);
                } else {
                    written = codec_->WriteStereo(stereo_ptr, written);
                }
                if (!logged_stream_active_.exchange(true, std::memory_order_acq_rel)) {
                    ESP_LOGI(kTag,
                             "A2DP audio output active: src=%dHz %dch -> %dHz (written=%d frames)",
                             src_rate, channels, kOutputSampleRate, written);
                }
            }
        }
    }

    FlushRingbuf();
    CloseResampler();
    output_task_ = nullptr;
    vTaskDelete(nullptr);
}

#endif  // CONFIG_DU1906_BT_A2DP_ENABLE
