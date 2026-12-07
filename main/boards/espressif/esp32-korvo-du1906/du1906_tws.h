#ifndef DU1906_TWS_H_
#define DU1906_TWS_H_

#include "device_state.h"
#include "du1906_audio_codec.h"

#include <cstdint>
#include <functional>

#include <sdkconfig.h>

enum class Du1906TwsRole : int32_t {
    kStandalone = 0,
    kMasterLeft = 1,
    kSlaveRight = 2,
};

#if CONFIG_DU1906_BT_A2DP_ENABLE

#include <atomic>
#include <mutex>

#include <esp_netif_types.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <lwip/sockets.h>

class Du1906Tws {
public:
    static constexpr uint16_t kUdpPort = 19060;
    static constexpr int kSampleRate = 48000;
    static constexpr int kFrameSamples = 960;  // 20 ms at 48 kHz
    static constexpr int64_t kFrameUs = 20000;
    static constexpr int kDelayBlocks = 4;       // 80 ms master delay buffer
    static constexpr int kSlaveJitterSlots = 12; // 240 ms ring slots

    Du1906Tws() = default;
    ~Du1906Tws();

    Du1906Tws(const Du1906Tws&) = delete;
    Du1906Tws& operator=(const Du1906Tws&) = delete;

    bool Start(Du1906AudioCodec* codec);
    void Stop();

    void SetRole(Du1906TwsRole role);
    Du1906TwsRole role() const { return static_cast<Du1906TwsRole>(role_.load(std::memory_order_acquire)); }
    bool IsPeerOnline() const { return peer_online_.load(std::memory_order_acquire); }

    void SetChatMode(bool in_chat_mode);
    void OnDeviceStateChanged(DeviceState new_state);

    void FeedMasterStereo(const int16_t* interleaved_lr, int frames);
    void OnMasterStreamStop();

    void OnLocalVolumeChanged(int volume_percent);
    void SendPowerOffToSlave();
    void SendByeToPeer();

    void SetStateCallback(std::function<void(Du1906TwsRole role, bool peer_online)> cb);
    void SetVolumeCallback(std::function<void(int volume_percent)> cb);
    void SetPowerOffCallback(std::function<void()> cb);

private:
    static constexpr int kSyncHistorySize = 16;

    struct MasterDelaySlot {
        int16_t pcm[kFrameSamples];
        int64_t play_us;
    };

    struct SlaveJitterSlot {
        uint32_t stream_id;
        uint32_t seq;
        int64_t master_play_us;
        int16_t pcm[kFrameSamples];
        bool valid;
    };

    struct PsramBuffers {
        int16_t master_l_acc[kFrameSamples];
        int16_t master_r_acc[kFrameSamples];
        MasterDelaySlot master_delay_ring[kDelayBlocks];
        SlaveJitterSlot slave_jitter[kSlaveJitterSlots];
        int16_t slave_out_pcm[kFrameSamples + 2];
        uint8_t master_audio_payload[500];
        uint8_t tx_pkt[540];
        uint8_t rx_pkt[540];
    };

    struct SyncSample {
        int64_t rtt_us;
        int64_t offset_us;
    };

    Du1906AudioCodec* codec_ = nullptr;
    PsramBuffers* psram_ = nullptr;
    int sock_ = -1;
    TaskHandle_t net_task_ = nullptr;
    TaskHandle_t slave_play_task_ = nullptr;
    SemaphoreHandle_t slave_sem_ = nullptr;

    uint8_t local_mac_[6] = {};
    std::atomic<int32_t> role_{static_cast<int32_t>(Du1906TwsRole::kStandalone)};
    std::atomic<bool> started_{false};
    std::atomic<bool> stopping_{false};
    std::atomic<bool> peer_online_{false};
    std::atomic<bool> peer_ready_{false};
    std::atomic<bool> peer_paused_{false};
    std::atomic<bool> chat_mode_{false};
    std::atomic<bool> voice_ducked_{false};
    std::atomic<bool> clock_synced_{false};
    std::atomic<bool> slave_stop_requested_{false};
    std::atomic<bool> applying_peer_vol_{false};

    std::mutex peer_mutex_;
    std::mutex tx_pkt_mutex_;
    struct sockaddr_in peer_addr_ = {};
    uint8_t peer_mac_[6] = {};
    int64_t last_peer_rx_us_ = 0;

    std::mutex sync_mutex_;
    SyncSample sync_samples_[kSyncHistorySize] = {};
    int sync_count_ = 0;
    int sync_write_idx_ = 0;
    int64_t clock_offset_us_ = 0;

    std::mutex master_mutex_;
    int master_acc_len_ = 0;
    int master_delay_head_ = 0;
    int master_delay_count_ = 0;
    uint32_t master_stream_id_ = 0;
    uint32_t master_seq_ = 0;
    uint32_t master_writes_ = 0;
    int64_t master_base_us_ = 0;
    uint8_t master_running_ima_idx_ = 0;
    bool master_stream_active_ = false;

    std::mutex jitter_mutex_;
    uint32_t active_stream_id_ = 0;
    uint32_t latest_seq_ = 0;
    int64_t last_audio_rx_us_ = 0;

    std::mutex cb_mutex_;
    std::function<void(Du1906TwsRole, bool)> state_cb_;
    std::function<void(int)> vol_cb_;
    std::function<void()> power_off_cb_;

    static Du1906TwsRole LoadRoleFromNvs();
    static void SaveRoleToNvs(Du1906TwsRole role);
    static void NetTaskEntry(void* arg);
    static void SlavePlayTaskEntry(void* arg);
    static bool IsVoiceBusyState(DeviceState state);

    void NetTask();
    void SlavePlayTask();
    void EnsureSlavePlayTaskRunning();
    void StopSlavePlayTask();

    bool EnsureSocketOpen();
    void CloseSocket();
    static bool GetStaNetifIp(uint32_t* out_ip_be, uint32_t* out_bcast_be);

    void HandleIncomingPacket(const uint8_t* buf, size_t len, const struct sockaddr_in& src);
    void SendPacketTo(const struct sockaddr_in& dst, uint8_t type, const void* payload, uint16_t payload_len);
    void SendCtrlToPeer(uint8_t cmd, uint8_t arg, int repeats, int interval_ms);

    void ClearPeerState(bool notify);
    void ClearMasterAudioState();
    void ClearSlaveJitter();
    void ProcessMasterBlock();

    void RecordSyncSample(int64_t t1_us, int64_t t2_us, int64_t t3_us);
    int64_t GetClockOffsetUs();
    void NotifyStateChange(Du1906TwsRole role, bool peer_online);
};

#else  // !CONFIG_DU1906_BT_A2DP_ENABLE

class Du1906Tws {
public:
    bool Start(Du1906AudioCodec*) { return false; }
    void Stop() {}
    void SetRole(Du1906TwsRole) {}
    Du1906TwsRole role() const { return Du1906TwsRole::kStandalone; }
    bool IsPeerOnline() const { return false; }
    void SetChatMode(bool) {}
    void OnDeviceStateChanged(DeviceState) {}
    void FeedMasterStereo(const int16_t*, int) {}
    void OnMasterStreamStop() {}
    void OnLocalVolumeChanged(int) {}
    void SendPowerOffToSlave() {}
    void SendByeToPeer() {}
    void SetStateCallback(std::function<void(Du1906TwsRole, bool)>) {}
    void SetVolumeCallback(std::function<void(int)>) {}
    void SetPowerOffCallback(std::function<void()>) {}
};

#endif  // CONFIG_DU1906_BT_A2DP_ENABLE

#endif  // DU1906_TWS_H_
