#ifndef DU1906_BT_A2DP_H_
#define DU1906_BT_A2DP_H_

#include "device_state.h"
#include "du1906_audio_codec.h"

#include <functional>

#include <sdkconfig.h>

#if CONFIG_DU1906_BT_A2DP_ENABLE

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <vector>

#include <esp_a2dp_api.h>
#include <esp_avrc_api.h>
#include <esp_bt_defs.h>
#include <esp_gap_bt_api.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/ringbuf.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include "esp_ae_rate_cvt.h"

class Du1906BtA2dp {
public:
    Du1906BtA2dp() = default;
    ~Du1906BtA2dp();

    Du1906BtA2dp(const Du1906BtA2dp&) = delete;
    Du1906BtA2dp& operator=(const Du1906BtA2dp&) = delete;

    using StereoOutputCallback = std::function<void(const int16_t* interleaved_lr, int frames)>;
    using StreamStopCallback = std::function<void()>;

    bool Start(Du1906AudioCodec* codec, const char* device_name);
    void Stop();

    void NotifyWakeWord();
    void OnDeviceStateChanged(DeviceState new_state);
    void NotifyLocalVolumeChanged(int volume_percent);
    void SetModePaused(bool paused);
    void SetBtDisabled(bool disabled);
    void SetConnectionCallback(std::function<void(bool)> callback);
    void SetStereoOutputCallback(StereoOutputCallback callback);
    void SetStreamStopCallback(StreamStopCallback callback);

    bool IsConnected() const { return a2dp_connected_.load(std::memory_order_acquire); }

private:
    static constexpr size_t kRingbufBytes = 32 * 1024;
    static constexpr size_t kPrefetchBytes = 8 * 1024;
    static constexpr size_t kReadChunkBytes = 1024;
    static constexpr int kOutputSampleRate = 48000;
    static constexpr uint32_t kWakeFallbackMs = 600;
    static constexpr uint32_t kResumeDelayMs = 400;
    static constexpr uint32_t kPlaybackDrainRetryMs = 200;

    Du1906AudioCodec* codec_ = nullptr;
    RingbufHandle_t ringbuf_ = nullptr;
    SemaphoreHandle_t data_sem_ = nullptr;
    TaskHandle_t output_task_ = nullptr;
    esp_timer_handle_t resume_timer_ = nullptr;
    esp_ae_rate_cvt_handle_t resampler_ = nullptr;
    int resampler_src_rate_ = 0;

    std::atomic<bool> started_{false};
    std::atomic<bool> stopping_{false};
    std::atomic<bool> a2dp_connected_{false};
    std::atomic<bool> a2dp_started_{false};
    std::atomic<bool> avrc_ct_connected_{false};
    std::atomic<bool> avrc_tg_connected_{false};
    std::atomic<bool> volume_notify_registered_{false};
    std::atomic<bool> applying_remote_vol_{false};
    std::atomic<bool> ducked_{false};
    std::atomic<bool> mode_paused_{false};
    std::atomic<bool> bt_disabled_{false};
    std::atomic<bool> paused_by_ducking_{false};
    std::atomic<bool> prefetching_{true};
    std::atomic<bool> logged_stream_active_{false};
    std::atomic<bool> resampler_dirty_{false};
    std::atomic<int> src_sample_rate_{44100};
    std::atomic<int> src_channels_{2};
    std::atomic<uint8_t> avrc_tl_{0};

    std::mutex ctrl_mutex_;
    std::function<void(bool)> conn_cb_;
    StereoOutputCallback stereo_out_cb_;
    StreamStopCallback stream_stop_cb_;
    uint8_t remote_bda_[6] = {};
    bool has_remote_bda_ = false;
    uint8_t leftover_[4] = {};
    size_t leftover_len_ = 0;

    std::vector<uint8_t> raw_buf_;
    std::vector<int16_t> stereo_in_;
    std::vector<int16_t> stereo_out_;

    static Du1906BtA2dp* s_instance_;

    static void GapCallback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param);
    static void A2dpCallback(esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param);
    static void A2dpDataCallback(const uint8_t* data, uint32_t len);
    static void AvrcCtCallback(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param);
    static void AvrcTgCallback(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t* param);
    static void OutputTaskEntry(void* arg);
    static void ResumeTimerCallback(void* arg);

    void OnGapEvent(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param);
    void OnA2dpEvent(esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param);
    void OnA2dpData(const uint8_t* data, uint32_t len);
    void OnAvrcCtEvent(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param);
    void OnAvrcTgEvent(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t* param);
    void OutputTask();
    void OnResumeTimer();

    void EnterDuck(bool arm_fallback_timer);
    void ScheduleResume(uint32_t delay_ms);
    void SendAvrcPassthrough(uint8_t key_code);
    void FlushRingbuf();
    void CloseResampler();
    void EnsureResampler(int src_rate);
    static bool IsVoiceBusyState(DeviceState state);
};

#else  // !CONFIG_DU1906_BT_A2DP_ENABLE

class Du1906BtA2dp {
public:
    using StereoOutputCallback = std::function<void(const int16_t* interleaved_lr, int frames)>;
    using StreamStopCallback = std::function<void()>;

    bool Start(Du1906AudioCodec*, const char*) { return false; }
    void Stop() {}
    void NotifyWakeWord() {}
    void OnDeviceStateChanged(DeviceState) {}
    void NotifyLocalVolumeChanged(int) {}
    void SetModePaused(bool) {}
    void SetBtDisabled(bool) {}
    void SetConnectionCallback(std::function<void(bool)>) {}
    void SetStereoOutputCallback(StereoOutputCallback) {}
    void SetStreamStopCallback(StreamStopCallback) {}
    bool IsConnected() const { return false; }
};

#endif  // CONFIG_DU1906_BT_A2DP_ENABLE

#endif  // DU1906_BT_A2DP_H_
