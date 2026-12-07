#include "du1906_tws.h"

#if CONFIG_DU1906_BT_A2DP_ENABLE

#include "application.h"
#include "settings.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_mac.h>
#include <esp_netif.h>
#include <esp_timer.h>
#include <lwip/netdb.h>

namespace {
constexpr const char* kTag = "Du1906Tws";
constexpr uint32_t kPacketMagic = 0x54575331;  // 'TWS1'
constexpr uint8_t kProtoVersion = 1;

constexpr uint8_t kMsgDiscover = 1;
constexpr uint8_t kMsgAnnounce = 2;
constexpr uint8_t kMsgSyncReq = 3;
constexpr uint8_t kMsgSyncResp = 4;
constexpr uint8_t kMsgAudioFrame = 5;
constexpr uint8_t kMsgCtrl = 6;

constexpr uint8_t kCmdSetVolume = 1;
constexpr uint8_t kCmdReqVolume = 2;
constexpr uint8_t kCmdStreamStop = 3;
constexpr uint8_t kCmdPowerOff = 4;
constexpr uint8_t kCmdBye = 5;

constexpr int64_t kPeerTimeoutUs = 3000000;        // 3 s
constexpr int64_t kDiscoverIntervalUs = 1000000; // 1 s
constexpr int64_t kFastSyncIntervalUs = 100000;  // 100 ms
constexpr int64_t kSlowSyncIntervalUs = 500000;  // 500 ms
constexpr int64_t kInitialLeadUs = 45000;        // ~45 ms initial A2DP prefetch fill time
constexpr int64_t kAudioIdleTimeoutUs = 250000;  // 250 ms

#pragma pack(push, 1)
struct TwsHeader {
    uint32_t magic;
    uint8_t type;
    uint8_t version;
    uint16_t payload_len;
    uint8_t src_mac[6];
};

struct AnnouncePayload {
    uint8_t volume;
    uint8_t paused;
};

struct SyncReqPayload {
    int64_t t1_slave_us;
    uint8_t slave_ready;
};

struct SyncRespPayload {
    int64_t t1_slave_us;
    int64_t t2_master_us;
    uint8_t volume;
    uint8_t paused;
};

struct AudioFramePayload {
    uint32_t stream_id;
    uint32_t seq;
    int64_t master_play_us;
    int16_t ima_predictor;
    uint8_t ima_index;
    uint8_t volume;
    uint8_t adpcm[Du1906Tws::kFrameSamples / 2];
};

struct CtrlPayload {
    uint8_t cmd;
    uint8_t arg;
};
#pragma pack(pop)

static_assert(sizeof(TwsHeader) == 14, "TwsHeader must be 14 bytes");
static_assert(sizeof(AudioFramePayload) == 500, "AudioFramePayload must be 500 bytes");

constexpr int8_t kImaIndexTable[16] = {
    -1, -1, -1, -1, 2, 4, 6, 8,
    -1, -1, -1, -1, 2, 4, 6, 8,
};

constexpr int16_t kImaStepTable[89] = {
    7,     8,     9,     10,    11,    12,    13,    14,    16,    17,    19,    21,
    23,    25,    28,    31,    34,    37,    41,    45,    50,    55,    60,    66,
    73,    80,    88,    97,    107,   118,   130,   143,   157,   173,   190,   209,
    230,   253,   279,   307,   337,   371,   408,   449,   494,   544,   598,   658,
    724,   796,   876,   963,   1060,  1166,  1282,  1411,  1552,  1707,  1878,  2066,
    2272,  2499,  2749,  3024,  3327,  3660,  4026,  4428,  4871,  5358,  5894,  6484,
    7132,  7845,  8630,  9493,  10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350,
    22385, 24623, 27086, 29794, 32767,
};

inline uint8_t EncodeImaNibble(int16_t sample, int32_t& predictor, int32_t& index) {
    int32_t step = kImaStepTable[index];
    int32_t diff = static_cast<int32_t>(sample) - predictor;
    uint8_t nibble = 0;
    if (diff < 0) {
        nibble = 8;
        diff = -diff;
    }

    int32_t delta = step >> 3;
    if (diff >= step) {
        nibble |= 4;
        diff -= step;
        delta += step;
    }
    step >>= 1;
    if (diff >= step) {
        nibble |= 2;
        diff -= step;
        delta += step;
    }
    step >>= 1;
    if (diff >= step) {
        nibble |= 1;
        delta += step;
    }

    if (nibble & 8) {
        predictor -= delta;
    } else {
        predictor += delta;
    }
    predictor = std::clamp<int32_t>(predictor, INT16_MIN, INT16_MAX);

    index = std::clamp<int32_t>(index + kImaIndexTable[nibble & 0x0F], 0, 88);
    return nibble;
}

inline int16_t DecodeImaNibble(uint8_t nibble, int32_t& predictor, int32_t& index) {
    const int32_t step = kImaStepTable[index];
    int32_t delta = step >> 3;
    if (nibble & 4) delta += step;
    if (nibble & 2) delta += step >> 1;
    if (nibble & 1) delta += step >> 2;

    if (nibble & 8) {
        predictor -= delta;
    } else {
        predictor += delta;
    }
    predictor = std::clamp<int32_t>(predictor, INT16_MIN, INT16_MAX);

    index = std::clamp<int32_t>(index + kImaIndexTable[nibble & 0x0F], 0, 88);
    return static_cast<int16_t>(predictor);
}

void EncodeImaBlock(const int16_t* in960, int16_t& out_pred, uint8_t& out_idx,
                    uint8_t* out480, uint8_t& running_idx) {
    out_pred = in960[0];
    out_idx = std::min<uint8_t>(running_idx, 88);
    int32_t pred = out_pred;
    int32_t idx = out_idx;

    // Sample 0 is stored uncompressed as predictor; samples 1..959 pack into 480 bytes (last high nibble = 0).
    for (int i = 1; i < Du1906Tws::kFrameSamples; i += 2) {
        const uint8_t lo = EncodeImaNibble(in960[i], pred, idx);
        const uint8_t hi = (i + 1 < Du1906Tws::kFrameSamples)
                               ? EncodeImaNibble(in960[i + 1], pred, idx)
                               : 0;
        out480[(i - 1) >> 1] = static_cast<uint8_t>((lo & 0x0F) | ((hi & 0x0F) << 4));
    }
    running_idx = static_cast<uint8_t>(idx);
}

void DecodeImaBlock(int16_t pred_init, uint8_t idx_init, const uint8_t* in480, int16_t* out960) {
    out960[0] = pred_init;
    int32_t pred = pred_init;
    int32_t idx = std::min<int32_t>(idx_init, 88);

    for (int i = 1; i < Du1906Tws::kFrameSamples; i += 2) {
        const uint8_t packed = in480[(i - 1) >> 1];
        out960[i] = DecodeImaNibble(packed & 0x0F, pred, idx);
        if (i + 1 < Du1906Tws::kFrameSamples) {
            out960[i + 1] = DecodeImaNibble((packed >> 4) & 0x0F, pred, idx);
        }
    }
}

const char* RoleToStr(Du1906TwsRole role) {
    switch (role) {
        case Du1906TwsRole::kMasterLeft:
            return "Master(L)";
        case Du1906TwsRole::kSlaveRight:
            return "Slave(R)";
        default:
            return "Standalone";
    }
}
}  // namespace

Du1906Tws::~Du1906Tws() {
    Stop();
}

Du1906TwsRole Du1906Tws::LoadRoleFromNvs() {
    Settings settings("du1906_tws", false);
    const int32_t raw = settings.GetInt("role", 0);
    if (raw == static_cast<int32_t>(Du1906TwsRole::kMasterLeft)) {
        return Du1906TwsRole::kMasterLeft;
    }
    if (raw == static_cast<int32_t>(Du1906TwsRole::kSlaveRight)) {
        return Du1906TwsRole::kSlaveRight;
    }
    return Du1906TwsRole::kStandalone;
}

void Du1906Tws::SaveRoleToNvs(Du1906TwsRole role) {
    Settings settings("du1906_tws", true);
    settings.SetInt("role", static_cast<int32_t>(role));
}

bool Du1906Tws::IsVoiceBusyState(DeviceState state) {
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

void Du1906Tws::NetTaskEntry(void* arg) {
    static_cast<Du1906Tws*>(arg)->NetTask();
}

void Du1906Tws::SlavePlayTaskEntry(void* arg) {
    static_cast<Du1906Tws*>(arg)->SlavePlayTask();
}

bool Du1906Tws::Start(Du1906AudioCodec* codec) {
    if (started_.load(std::memory_order_acquire)) {
        return true;
    }
    if (codec == nullptr) {
        return false;
    }

    codec_ = codec;
    stopping_.store(false, std::memory_order_release);
    esp_read_mac(local_mac_, ESP_MAC_WIFI_STA);

    psram_ = static_cast<PsramBuffers*>(
        heap_caps_calloc(1, sizeof(PsramBuffers), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (psram_ == nullptr) {
        psram_ = static_cast<PsramBuffers*>(calloc(1, sizeof(PsramBuffers)));
    }
    if (psram_ == nullptr) {
        ESP_LOGE(kTag, "Failed to allocate TWS buffers (%u bytes)",
                 static_cast<unsigned>(sizeof(PsramBuffers)));
        return false;
    }

    slave_sem_ = xSemaphoreCreateBinary();
    if (slave_sem_ == nullptr) {
        ESP_LOGE(kTag, "Failed to create TWS slave semaphore");
        Stop();
        return false;
    }

    const Du1906TwsRole saved = LoadRoleFromNvs();
    role_.store(static_cast<int32_t>(saved), std::memory_order_release);

    if (xTaskCreatePinnedToCore(&Du1906Tws::NetTaskEntry, "tws_net", 3584, this, 4,
                                &net_task_, 0) != pdPASS) {
        ESP_LOGE(kTag, "Failed to create tws_net task");
        Stop();
        return false;
    }

    if (saved == Du1906TwsRole::kSlaveRight) {
        EnsureSlavePlayTaskRunning();
    }

    started_.store(true, std::memory_order_release);
    ESP_LOGI(kTag, "TWS started: role=%s, mac=%02x:%02x:%02x:%02x:%02x:%02x, PSRAM buf=%u B",
             RoleToStr(saved), local_mac_[0], local_mac_[1], local_mac_[2], local_mac_[3],
             local_mac_[4], local_mac_[5], static_cast<unsigned>(sizeof(PsramBuffers)));
    return true;
}

void Du1906Tws::Stop() {
    stopping_.store(true, std::memory_order_release);
    started_.store(false, std::memory_order_release);

    StopSlavePlayTask();
    CloseSocket();

    if (net_task_ != nullptr) {
        for (int i = 0; i < 40 && net_task_ != nullptr; ++i) {
            vTaskDelay(pdMS_TO_TICKS(15));
        }
        if (net_task_ != nullptr) {
            vTaskDelete(net_task_);
            net_task_ = nullptr;
        }
    }

    if (slave_sem_ != nullptr) {
        vSemaphoreDelete(slave_sem_);
        slave_sem_ = nullptr;
    }

    ClearMasterAudioState();
    ClearSlaveJitter();

    if (psram_ != nullptr) {
        free(psram_);
        psram_ = nullptr;
    }
    codec_ = nullptr;
}

void Du1906Tws::SetRole(Du1906TwsRole role) {
    const Du1906TwsRole prev = this->role();
    if (prev == role) {
        return;
    }

    if (peer_online_.load(std::memory_order_acquire)) {
        SendCtrlToPeer(kCmdBye, 0, 2, 10);
    }

    SaveRoleToNvs(role);
    ClearPeerState(false);
    ClearMasterAudioState();

    if (role != Du1906TwsRole::kSlaveRight) {
        StopSlavePlayTask();
        if (codec_ != nullptr && prev == Du1906TwsRole::kSlaveRight) {
            codec_->SetBtOutputEnabled(false);
        }
    }

    role_.store(static_cast<int32_t>(role), std::memory_order_release);

    if (role == Du1906TwsRole::kSlaveRight && started_.load(std::memory_order_acquire)) {
        EnsureSlavePlayTaskRunning();
    }

    ESP_LOGI(kTag, "TWS role changed: %s -> %s", RoleToStr(prev), RoleToStr(role));
    NotifyStateChange(role, false);
}

void Du1906Tws::SetChatMode(bool in_chat_mode) {
    const bool prev = chat_mode_.exchange(in_chat_mode, std::memory_order_acq_rel);
    if (prev == in_chat_mode) {
        return;
    }

    const auto r = role();
    if (in_chat_mode) {
        if (r == Du1906TwsRole::kMasterLeft && peer_online_.load(std::memory_order_acquire)) {
            SendCtrlToPeer(kCmdStreamStop, 0, 2, 10);
            ClearMasterAudioState();
        } else if (r == Du1906TwsRole::kSlaveRight) {
            if (peer_online_.load(std::memory_order_acquire)) {
                SendCtrlToPeer(kCmdBye, 0, 2, 10);
                ClearPeerState(true);
            }
            slave_stop_requested_.store(true, std::memory_order_release);
            if (slave_sem_ != nullptr) {
                xSemaphoreGive(slave_sem_);
            }
            ClearSlaveJitter();
            if (codec_ != nullptr) {
                codec_->SetBtOutputEnabled(false);
            }
        }
    } else {
        slave_stop_requested_.store(false, std::memory_order_release);
        if (slave_sem_ != nullptr) {
            xSemaphoreGive(slave_sem_);
        }
    }
}

void Du1906Tws::OnDeviceStateChanged(DeviceState new_state) {
    const bool busy = IsVoiceBusyState(new_state);
    const bool prev = voice_ducked_.exchange(busy, std::memory_order_acq_rel);
    if (busy != prev && slave_sem_ != nullptr) {
        if (busy && role() == Du1906TwsRole::kSlaveRight) {
            ClearSlaveJitter();
            if (codec_ != nullptr) {
                codec_->SetBtOutputEnabled(false);
            }
        }
        xSemaphoreGive(slave_sem_);
    }
}

void Du1906Tws::SetStateCallback(std::function<void(Du1906TwsRole, bool)> cb) {
    std::lock_guard<std::mutex> lock(cb_mutex_);
    state_cb_ = std::move(cb);
}

void Du1906Tws::SetVolumeCallback(std::function<void(int)> cb) {
    std::lock_guard<std::mutex> lock(cb_mutex_);
    vol_cb_ = std::move(cb);
}

void Du1906Tws::SetPowerOffCallback(std::function<void()> cb) {
    std::lock_guard<std::mutex> lock(cb_mutex_);
    power_off_cb_ = std::move(cb);
}

void Du1906Tws::NotifyStateChange(Du1906TwsRole role, bool peer_online) {
    std::function<void(Du1906TwsRole, bool)> cb;
    {
        std::lock_guard<std::mutex> lock(cb_mutex_);
        cb = state_cb_;
    }
    if (cb) {
        cb(role, peer_online);
    }
}

void Du1906Tws::ClearPeerState(bool notify) {
    const bool was_online = peer_online_.exchange(false, std::memory_order_acq_rel);
    peer_ready_.store(false, std::memory_order_release);
    peer_paused_.store(false, std::memory_order_release);
    clock_synced_.store(false, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(peer_mutex_);
        std::memset(&peer_addr_, 0, sizeof(peer_addr_));
        std::memset(peer_mac_, 0, sizeof(peer_mac_));
        last_peer_rx_us_ = 0;
    }
    {
        std::lock_guard<std::mutex> lock(sync_mutex_);
        sync_count_ = 0;
        sync_write_idx_ = 0;
        clock_offset_us_ = 0;
    }
    if (was_online && notify) {
        ESP_LOGI(kTag, "TWS peer offline");
        NotifyStateChange(role(), false);
    }
}

void Du1906Tws::ClearMasterAudioState() {
    std::lock_guard<std::mutex> lock(master_mutex_);
    master_acc_len_ = 0;
    master_delay_head_ = 0;
    master_delay_count_ = 0;
    master_writes_ = 0;
    master_base_us_ = 0;
    master_running_ima_idx_ = 0;
    master_stream_active_ = false;
}

void Du1906Tws::ClearSlaveJitter() {
    std::lock_guard<std::mutex> lock(jitter_mutex_);
    if (psram_ != nullptr) {
        for (int i = 0; i < kSlaveJitterSlots; ++i) {
            psram_->slave_jitter[i].valid = false;
        }
    }
    active_stream_id_ = 0;
    latest_seq_ = 0;
    last_audio_rx_us_ = 0;
}

bool Du1906Tws::GetStaNetifIp(uint32_t* out_ip_be, uint32_t* out_bcast_be) {
    esp_netif_t* netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (netif == nullptr || !esp_netif_is_netif_up(netif)) {
        return false;
    }
    esp_netif_ip_info_t info = {};
    if (esp_netif_get_ip_info(netif, &info) != ESP_OK || info.ip.addr == 0) {
        return false;
    }
    if (out_ip_be != nullptr) {
        *out_ip_be = info.ip.addr;
    }
    if (out_bcast_be != nullptr) {
        const uint32_t mask = info.netmask.addr != 0 ? info.netmask.addr : htonl(0xFFFFFF00U);
        *out_bcast_be = (info.ip.addr & mask) | (~mask);
    }
    return true;
}

bool Du1906Tws::EnsureSocketOpen() {
    if (sock_ >= 0) {
        return true;
    }
    uint32_t ip_be = 0;
    if (!GetStaNetifIp(&ip_be, nullptr)) {
        return false;
    }

    int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (fd < 0) {
        ESP_LOGW(kTag, "UDP socket create failed: errno=%d", errno);
        return false;
    }

    int yes = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes));

    struct sockaddr_in bind_addr = {};
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_port = htons(kUdpPort);
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(fd, reinterpret_cast<struct sockaddr*>(&bind_addr), sizeof(bind_addr)) < 0) {
        ESP_LOGW(kTag, "UDP bind(%u) failed: errno=%d", kUdpPort, errno);
        close(fd);
        return false;
    }

    sock_ = fd;
    ESP_LOGI(kTag, "TWS UDP socket ready on port %u", kUdpPort);
    return true;
}

void Du1906Tws::CloseSocket() {
    if (sock_ >= 0) {
        close(sock_);
        sock_ = -1;
    }
}

void Du1906Tws::SendPacketTo(const struct sockaddr_in& dst, uint8_t type,
                             const void* payload, uint16_t payload_len) {
    if (sock_ < 0 || psram_ == nullptr || sizeof(TwsHeader) + payload_len > sizeof(psram_->tx_pkt)) {
        return;
    }
    std::lock_guard<std::mutex> lock(tx_pkt_mutex_);
    if (sock_ < 0) {
        return;
    }
    TwsHeader hdr = {};
    hdr.magic = kPacketMagic;
    hdr.type = type;
    hdr.version = kProtoVersion;
    hdr.payload_len = payload_len;
    std::memcpy(hdr.src_mac, local_mac_, 6);

    std::memcpy(psram_->tx_pkt, &hdr, sizeof(TwsHeader));
    if (payload != nullptr && payload_len > 0) {
        std::memcpy(psram_->tx_pkt + sizeof(TwsHeader), payload, payload_len);
    }
    sendto(sock_, psram_->tx_pkt, sizeof(TwsHeader) + payload_len, 0,
           reinterpret_cast<const struct sockaddr*>(&dst), sizeof(dst));
}

void Du1906Tws::SendCtrlToPeer(uint8_t cmd, uint8_t arg, int repeats, int interval_ms) {
    struct sockaddr_in dst = {};
    {
        std::lock_guard<std::mutex> lock(peer_mutex_);
        if (!peer_online_.load(std::memory_order_acquire) || peer_addr_.sin_addr.s_addr == 0) {
            return;
        }
        dst = peer_addr_;
    }
    CtrlPayload ctrl = {cmd, arg};
    for (int i = 0; i < repeats; ++i) {
        SendPacketTo(dst, kMsgCtrl, &ctrl, sizeof(ctrl));
        if (i + 1 < repeats && interval_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(interval_ms));
        }
    }
}

void Du1906Tws::OnLocalVolumeChanged(int volume_percent) {
    if (applying_peer_vol_.load(std::memory_order_acquire) ||
        !peer_online_.load(std::memory_order_acquire)) {
        return;
    }
    const uint8_t vol = static_cast<uint8_t>(std::clamp(volume_percent, 0, 100));
    const auto r = role();
    if (r == Du1906TwsRole::kMasterLeft) {
        SendCtrlToPeer(kCmdSetVolume, vol, 1, 0);
    } else if (r == Du1906TwsRole::kSlaveRight) {
        SendCtrlToPeer(kCmdReqVolume, vol, 1, 0);
    }
}

void Du1906Tws::SendPowerOffToSlave() {
    if (role() == Du1906TwsRole::kMasterLeft && peer_online_.load(std::memory_order_acquire)) {
        ESP_LOGI(kTag, "Sending linked power-off to TWS slave");
        SendCtrlToPeer(kCmdPowerOff, 0, 3, 30);
    }
}

void Du1906Tws::SendByeToPeer() {
    if (role() != Du1906TwsRole::kStandalone && peer_online_.load(std::memory_order_acquire)) {
        SendCtrlToPeer(kCmdBye, 0, 2, 15);
    }
}

void Du1906Tws::RecordSyncSample(int64_t t1_us, int64_t t2_us, int64_t t3_us) {
    const int64_t rtt = t3_us - t1_us;
    if (rtt <= 0 || rtt > 100000) {
        return;
    }
    // offset = local_time - master_time
    const int64_t offset = ((t1_us + t3_us) / 2) - t2_us;

    std::lock_guard<std::mutex> lock(sync_mutex_);
    sync_samples_[sync_write_idx_] = {rtt, offset};
    sync_write_idx_ = (sync_write_idx_ + 1) % kSyncHistorySize;
    if (sync_count_ < kSyncHistorySize) {
        ++sync_count_;
    }

    // Sort a compact local copy by lowest RTT (<= 16 * 16 = 256 bytes stack) and average top 3.
    SyncSample sorted[kSyncHistorySize];
    for (int i = 0; i < sync_count_; ++i) {
        sorted[i] = sync_samples_[i];
    }
    std::sort(sorted, sorted + sync_count_,
              [](const SyncSample& a, const SyncSample& b) { return a.rtt_us < b.rtt_us; });

    const int use_n = std::min(sync_count_, 3);
    int64_t sum = 0;
    for (int i = 0; i < use_n; ++i) {
        sum += sorted[i].offset_us;
    }
    clock_offset_us_ = sum / use_n;
    clock_synced_.store(true, std::memory_order_release);
}

int64_t Du1906Tws::GetClockOffsetUs() {
    std::lock_guard<std::mutex> lock(sync_mutex_);
    return clock_offset_us_;
}

void Du1906Tws::FeedMasterStereo(const int16_t* interleaved_lr, int frames) {
    if (interleaved_lr == nullptr || frames <= 0 || codec_ == nullptr) {
        return;
    }

    if (role() != Du1906TwsRole::kMasterLeft ||
        !peer_online_.load(std::memory_order_acquire) ||
        !peer_ready_.load(std::memory_order_acquire) ||
        chat_mode_.load(std::memory_order_acquire) ||
        psram_ == nullptr) {
        if (master_stream_active_) {
            ClearMasterAudioState();
        }
        codec_->SetBtOutputEnabled(true);
        codec_->WriteStereo(interleaved_lr, frames);
        return;
    }

    std::lock_guard<std::mutex> lock(master_mutex_);
    int offset = 0;
    while (offset < frames) {
        const int need = kFrameSamples - master_acc_len_;
        const int take = std::min(need, frames - offset);
        for (int i = 0; i < take; ++i) {
            const int src_idx = (offset + i) * 2;
            psram_->master_l_acc[master_acc_len_ + i] = interleaved_lr[src_idx];
            psram_->master_r_acc[master_acc_len_ + i] = interleaved_lr[src_idx + 1];
        }
        master_acc_len_ += take;
        offset += take;

        if (master_acc_len_ == kFrameSamples) {
            ProcessMasterBlock();
            master_acc_len_ = 0;
        }
    }
}

void Du1906Tws::ProcessMasterBlock() {
    if (!master_stream_active_) {
        master_stream_active_ = true;
        ++master_stream_id_;
        master_seq_ = 0;
        master_delay_head_ = 0;
        master_delay_count_ = 0;
        master_writes_ = 0;
        master_running_ima_idx_ = 0;
        master_base_us_ = esp_timer_get_time() + kInitialLeadUs;
        // Pre-enable I2S + TAS5805M during initial buffering so Block 0 write avoids the 15 ms wake delay.
        codec_->SetBtOutputEnabled(true);
    }

    int64_t new_play_us = 0;
    if (master_delay_count_ < kDelayBlocks) {
        new_play_us = master_base_us_ + static_cast<int64_t>(master_delay_count_) * kFrameUs;
        const int tail = (master_delay_head_ + master_delay_count_) % kDelayBlocks;
        std::memcpy(psram_->master_delay_ring[tail].pcm, psram_->master_l_acc,
                    sizeof(psram_->master_l_acc));
        psram_->master_delay_ring[tail].play_us = new_play_us;
        ++master_delay_count_;
    } else {
        MasterDelaySlot& head = psram_->master_delay_ring[master_delay_head_];
        codec_->SetBtOutputEnabled(true);
        codec_->WriteMonoBt(head.pcm, kFrameSamples);
        const int64_t done_us = esp_timer_get_time();

        if (master_writes_ == 0) {
            master_base_us_ = done_us;
        } else {
            const int64_t err = done_us - head.play_us;
            if (std::abs(err) > 40000) {
                master_base_us_ = done_us;
            } else {
                master_base_us_ = head.play_us + err / 8;
            }
        }
        ++master_writes_;

        new_play_us = master_base_us_ + static_cast<int64_t>(kDelayBlocks) * kFrameUs;
        std::memcpy(head.pcm, psram_->master_l_acc, sizeof(psram_->master_l_acc));
        head.play_us = new_play_us;
        master_delay_head_ = (master_delay_head_ + 1) % kDelayBlocks;
    }

    struct sockaddr_in dst = {};
    bool have_peer = false;
    {
        std::lock_guard<std::mutex> plock(peer_mutex_);
        if (peer_online_.load(std::memory_order_acquire) && peer_addr_.sin_addr.s_addr != 0) {
            dst = peer_addr_;
            have_peer = true;
        }
    }
    if (!have_peer) {
        return;
    }

    auto* payload = reinterpret_cast<AudioFramePayload*>(psram_->master_audio_payload);
    payload->stream_id = master_stream_id_;
    payload->seq = master_seq_++;
    payload->master_play_us = new_play_us;
    payload->volume = static_cast<uint8_t>(std::clamp(codec_->output_volume(), 0, 100));
    EncodeImaBlock(psram_->master_r_acc, payload->ima_predictor, payload->ima_index,
                   payload->adpcm, master_running_ima_idx_);
    SendPacketTo(dst, kMsgAudioFrame, payload, sizeof(AudioFramePayload));
}

void Du1906Tws::OnMasterStreamStop() {
    const bool was_active = master_stream_active_;
    ClearMasterAudioState();
    if (was_active && role() == Du1906TwsRole::kMasterLeft &&
        peer_online_.load(std::memory_order_acquire)) {
        SendCtrlToPeer(kCmdStreamStop, 0, 2, 10);
    }
    if (codec_ != nullptr) {
        codec_->SetBtOutputEnabled(false);
    }
}

void Du1906Tws::HandleIncomingPacket(const uint8_t* buf, size_t len,
                                     const struct sockaddr_in& src) {
    if (len < sizeof(TwsHeader)) {
        return;
    }
    TwsHeader hdr = {};
    std::memcpy(&hdr, buf, sizeof(TwsHeader));
    if (hdr.magic != kPacketMagic || hdr.version != kProtoVersion ||
        sizeof(TwsHeader) + hdr.payload_len > len ||
        std::memcmp(hdr.src_mac, local_mac_, 6) == 0) {
        return;
    }

    const uint8_t* payload = buf + sizeof(TwsHeader);
    const int64_t now_us = esp_timer_get_time();
    const auto r = role();

    if (r == Du1906TwsRole::kMasterLeft) {
        switch (hdr.type) {
            case kMsgDiscover: {
                bool became_online = false;
                {
                    std::lock_guard<std::mutex> lock(peer_mutex_);
                    const bool same_peer = peer_online_.load(std::memory_order_acquire) &&
                                           std::memcmp(peer_mac_, hdr.src_mac, 6) == 0;
                    peer_addr_ = src;
                    std::memcpy(peer_mac_, hdr.src_mac, 6);
                    last_peer_rx_us_ = now_us;
                    if (!same_peer) {
                        peer_ready_.store(false, std::memory_order_release);
                        became_online = !peer_online_.exchange(true, std::memory_order_acq_rel);
                    }
                }
                AnnouncePayload ann = {
                    .volume = static_cast<uint8_t>(std::clamp(codec_->output_volume(), 0, 100)),
                    .paused = static_cast<uint8_t>(chat_mode_.load(std::memory_order_acquire) ? 1 : 0),
                };
                SendPacketTo(src, kMsgAnnounce, &ann, sizeof(ann));
                if (became_online) {
                    ESP_LOGI(kTag, "TWS slave discovered [%02x:%02x:%02x:%02x:%02x:%02x]",
                             hdr.src_mac[0], hdr.src_mac[1], hdr.src_mac[2], hdr.src_mac[3],
                             hdr.src_mac[4], hdr.src_mac[5]);
                    NotifyStateChange(r, true);
                }
                break;
            }
            case kMsgSyncReq: {
                if (hdr.payload_len < sizeof(SyncReqPayload)) {
                    break;
                }
                SyncReqPayload req = {};
                std::memcpy(&req, payload, sizeof(req));
                bool became_online = false;
                {
                    std::lock_guard<std::mutex> lock(peer_mutex_);
                    peer_addr_ = src;
                    std::memcpy(peer_mac_, hdr.src_mac, 6);
                    last_peer_rx_us_ = now_us;
                    became_online = !peer_online_.exchange(true, std::memory_order_acq_rel);
                }
                peer_ready_.store(req.slave_ready != 0, std::memory_order_release);

                SyncRespPayload resp = {
                    .t1_slave_us = req.t1_slave_us,
                    .t2_master_us = now_us,
                    .volume = static_cast<uint8_t>(std::clamp(codec_->output_volume(), 0, 100)),
                    .paused = static_cast<uint8_t>(chat_mode_.load(std::memory_order_acquire) ? 1 : 0),
                };
                SendPacketTo(src, kMsgSyncResp, &resp, sizeof(resp));
                if (became_online) {
                    NotifyStateChange(r, true);
                }
                break;
            }
            case kMsgCtrl: {
                if (hdr.payload_len < sizeof(CtrlPayload)) {
                    break;
                }
                CtrlPayload ctrl = {};
                std::memcpy(&ctrl, payload, sizeof(ctrl));
                {
                    std::lock_guard<std::mutex> lock(peer_mutex_);
                    last_peer_rx_us_ = now_us;
                }
                if (ctrl.cmd == kCmdReqVolume) {
                    std::function<void(int)> vcb;
                    {
                        std::lock_guard<std::mutex> lock(cb_mutex_);
                        vcb = vol_cb_;
                    }
                    if (vcb) {
                        vcb(std::clamp<int>(ctrl.arg, 0, 100));
                    }
                } else if (ctrl.cmd == kCmdBye) {
                    ClearPeerState(true);
                }
                break;
            }
            default:
                break;
        }
    } else if (r == Du1906TwsRole::kSlaveRight) {
        switch (hdr.type) {
            case kMsgAnnounce: {
                if (hdr.payload_len < sizeof(AnnouncePayload)) {
                    break;
                }
                AnnouncePayload ann = {};
                std::memcpy(&ann, payload, sizeof(ann));
                bool new_peer = false;
                {
                    std::lock_guard<std::mutex> lock(peer_mutex_);
                    const bool same_peer = peer_online_.load(std::memory_order_acquire) &&
                                           std::memcmp(peer_mac_, hdr.src_mac, 6) == 0;
                    peer_addr_ = src;
                    std::memcpy(peer_mac_, hdr.src_mac, 6);
                    last_peer_rx_us_ = now_us;
                    if (!same_peer) {
                        new_peer = true;
                        peer_online_.store(true, std::memory_order_release);
                    }
                }
                peer_paused_.store(ann.paused != 0, std::memory_order_release);

                if (new_peer) {
                    {
                        std::lock_guard<std::mutex> slock(sync_mutex_);
                        sync_count_ = 0;
                        sync_write_idx_ = 0;
                        clock_offset_us_ = 0;
                        clock_synced_.store(false, std::memory_order_release);
                    }
                    ClearSlaveJitter();
                    ESP_LOGI(kTag, "Paired with TWS master [%02x:%02x:%02x:%02x:%02x:%02x]",
                             hdr.src_mac[0], hdr.src_mac[1], hdr.src_mac[2], hdr.src_mac[3],
                             hdr.src_mac[4], hdr.src_mac[5]);
                    NotifyStateChange(r, true);

                    std::function<void(int)> vcb;
                    {
                        std::lock_guard<std::mutex> lock(cb_mutex_);
                        vcb = vol_cb_;
                    }
                    if (vcb) {
                        applying_peer_vol_.store(true, std::memory_order_release);
                        vcb(std::clamp<int>(ann.volume, 0, 100));
                        applying_peer_vol_.store(false, std::memory_order_release);
                    }
                }

                SyncReqPayload req = {
                    .t1_slave_us = esp_timer_get_time(),
                    .slave_ready = static_cast<uint8_t>(clock_synced_.load(std::memory_order_acquire) ? 1 : 0),
                };
                SendPacketTo(src, kMsgSyncReq, &req, sizeof(req));
                break;
            }
            case kMsgSyncResp: {
                if (hdr.payload_len < sizeof(SyncRespPayload)) {
                    break;
                }
                SyncRespPayload resp = {};
                std::memcpy(&resp, payload, sizeof(resp));
                {
                    std::lock_guard<std::mutex> lock(peer_mutex_);
                    if (std::memcmp(peer_mac_, hdr.src_mac, 6) != 0) {
                        break;
                    }
                    last_peer_rx_us_ = now_us;
                }
                RecordSyncSample(resp.t1_slave_us, resp.t2_master_us, now_us);
                const bool master_paused = (resp.paused != 0);
                peer_paused_.store(master_paused, std::memory_order_release);
                if (master_paused) {
                    slave_stop_requested_.store(true, std::memory_order_release);
                    if (slave_sem_ != nullptr) {
                        xSemaphoreGive(slave_sem_);
                    }
                }
                break;
            }
            case kMsgAudioFrame: {
                if (hdr.payload_len < sizeof(AudioFramePayload) || psram_ == nullptr ||
                    chat_mode_.load(std::memory_order_acquire) ||
                    voice_ducked_.load(std::memory_order_acquire) ||
                    !peer_online_.load(std::memory_order_acquire)) {
                    break;
                }
                const auto* frame = reinterpret_cast<const AudioFramePayload*>(payload);
                {
                    std::lock_guard<std::mutex> lock(peer_mutex_);
                    if (std::memcmp(peer_mac_, hdr.src_mac, 6) != 0) {
                        break;
                    }
                    last_peer_rx_us_ = now_us;
                }

                {
                    std::lock_guard<std::mutex> jlock(jitter_mutex_);
                    if (frame->stream_id != active_stream_id_) {
                        for (int i = 0; i < kSlaveJitterSlots; ++i) {
                            psram_->slave_jitter[i].valid = false;
                        }
                        active_stream_id_ = frame->stream_id;
                        slave_stop_requested_.store(false, std::memory_order_release);
                    }
                    SlaveJitterSlot& slot = psram_->slave_jitter[frame->seq % kSlaveJitterSlots];
                    slot.stream_id = frame->stream_id;
                    slot.seq = frame->seq;
                    slot.master_play_us = frame->master_play_us;
                    DecodeImaBlock(frame->ima_predictor, frame->ima_index, frame->adpcm, slot.pcm);
                    slot.valid = true;
                    if (frame->seq > latest_seq_ || last_audio_rx_us_ == 0) {
                        latest_seq_ = frame->seq;
                    }
                    last_audio_rx_us_ = now_us;
                }
                if (slave_sem_ != nullptr) {
                    xSemaphoreGive(slave_sem_);
                }
                break;
            }
            case kMsgCtrl: {
                if (hdr.payload_len < sizeof(CtrlPayload)) {
                    break;
                }
                CtrlPayload ctrl = {};
                std::memcpy(&ctrl, payload, sizeof(ctrl));
                {
                    std::lock_guard<std::mutex> lock(peer_mutex_);
                    if (std::memcmp(peer_mac_, hdr.src_mac, 6) != 0) {
                        break;
                    }
                    last_peer_rx_us_ = now_us;
                }
                if (ctrl.cmd == kCmdSetVolume) {
                    std::function<void(int)> vcb;
                    {
                        std::lock_guard<std::mutex> lock(cb_mutex_);
                        vcb = vol_cb_;
                    }
                    if (vcb) {
                        applying_peer_vol_.store(true, std::memory_order_release);
                        vcb(std::clamp<int>(ctrl.arg, 0, 100));
                        applying_peer_vol_.store(false, std::memory_order_release);
                    }
                } else if (ctrl.cmd == kCmdStreamStop) {
                    slave_stop_requested_.store(true, std::memory_order_release);
                    if (slave_sem_ != nullptr) {
                        xSemaphoreGive(slave_sem_);
                    }
                } else if (ctrl.cmd == kCmdPowerOff) {
                    std::function<void()> pcb;
                    {
                        std::lock_guard<std::mutex> lock(cb_mutex_);
                        pcb = power_off_cb_;
                    }
                    ESP_LOGI(kTag, "Received linked power-off from TWS master");
                    if (pcb) {
                        pcb();
                    }
                } else if (ctrl.cmd == kCmdBye) {
                    ClearPeerState(true);
                    slave_stop_requested_.store(true, std::memory_order_release);
                    if (slave_sem_ != nullptr) {
                        xSemaphoreGive(slave_sem_);
                    }
                }
                break;
            }
            default:
                break;
        }
    }
}

void Du1906Tws::NetTask() {
    int64_t last_discover_us = 0;
    int64_t last_sync_us = 0;

    while (!stopping_.load(std::memory_order_acquire)) {
        const auto r = role();
        if (r == Du1906TwsRole::kStandalone) {
            CloseSocket();
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        if (!EnsureSocketOpen()) {
            vTaskDelay(pdMS_TO_TICKS(250));
            continue;
        }

        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(sock_, &rfds);
        struct timeval tv = {.tv_sec = 0, .tv_usec = 20000};
        const int ready = select(sock_ + 1, &rfds, nullptr, nullptr, &tv);
        if (ready > 0 && FD_ISSET(sock_, &rfds) && psram_ != nullptr) {
            for (int burst = 0; burst < 8; ++burst) {
                struct sockaddr_in src = {};
                socklen_t srclen = sizeof(src);
                const ssize_t n = recvfrom(sock_, psram_->rx_pkt, sizeof(psram_->rx_pkt),
                                           MSG_DONTWAIT,
                                           reinterpret_cast<struct sockaddr*>(&src), &srclen);
                if (n <= 0) {
                    break;
                }
                HandleIncomingPacket(psram_->rx_pkt, static_cast<size_t>(n), src);
            }
        }

        const int64_t now_us = esp_timer_get_time();
        if (peer_online_.load(std::memory_order_acquire)) {
            int64_t last_rx = 0;
            {
                std::lock_guard<std::mutex> lock(peer_mutex_);
                last_rx = last_peer_rx_us_;
            }
            if (last_rx > 0 && (now_us - last_rx) > kPeerTimeoutUs) {
                ClearPeerState(true);
            }
        }

        if (r == Du1906TwsRole::kSlaveRight && !chat_mode_.load(std::memory_order_acquire)) {
            if (!peer_online_.load(std::memory_order_acquire)) {
                if ((now_us - last_discover_us) >= kDiscoverIntervalUs) {
                    uint32_t bcast_be = 0;
                    if (GetStaNetifIp(nullptr, &bcast_be)) {
                        struct sockaddr_in dst = {};
                        dst.sin_family = AF_INET;
                        dst.sin_port = htons(kUdpPort);
                        dst.sin_addr.s_addr = bcast_be;
                        SendPacketTo(dst, kMsgDiscover, nullptr, 0);
                    }
                    last_discover_us = now_us;
                }
            } else {
                int s_cnt = 0;
                {
                    std::lock_guard<std::mutex> slock(sync_mutex_);
                    s_cnt = sync_count_;
                }
                const int64_t interval =
                    (s_cnt < 8) ? kFastSyncIntervalUs : kSlowSyncIntervalUs;
                if ((now_us - last_sync_us) >= interval) {
                    struct sockaddr_in dst = {};
                    {
                        std::lock_guard<std::mutex> plock(peer_mutex_);
                        dst = peer_addr_;
                    }
                    if (dst.sin_addr.s_addr != 0) {
                        SyncReqPayload req = {
                            .t1_slave_us = esp_timer_get_time(),
                            .slave_ready = static_cast<uint8_t>(
                                clock_synced_.load(std::memory_order_acquire) ? 1 : 0),
                        };
                        SendPacketTo(dst, kMsgSyncReq, &req, sizeof(req));
                    }
                    last_sync_us = now_us;
                }
            }
        }
    }

    CloseSocket();
    net_task_ = nullptr;
    vTaskDelete(nullptr);
}

void Du1906Tws::EnsureSlavePlayTaskRunning() {
    if (slave_play_task_ != nullptr || stopping_.load(std::memory_order_acquire)) {
        return;
    }
    if (xTaskCreatePinnedToCore(&Du1906Tws::SlavePlayTaskEntry, "tws_slave", 3584, this, 5,
                                &slave_play_task_, 1) != pdPASS) {
        ESP_LOGE(kTag, "Failed to create tws_slave task");
    }
}

void Du1906Tws::StopSlavePlayTask() {
    slave_stop_requested_.store(true, std::memory_order_release);
    if (slave_sem_ != nullptr) {
        xSemaphoreGive(slave_sem_);
    }
    if (slave_play_task_ != nullptr) {
        for (int i = 0; i < 40 && slave_play_task_ != nullptr; ++i) {
            vTaskDelay(pdMS_TO_TICKS(15));
        }
        if (slave_play_task_ != nullptr) {
            vTaskDelete(slave_play_task_);
            slave_play_task_ = nullptr;
        }
    }
}

void Du1906Tws::SlavePlayTask() {
    while (!stopping_.load(std::memory_order_acquire) &&
           role() == Du1906TwsRole::kSlaveRight) {
        if (slave_sem_ != nullptr) {
            xSemaphoreTake(slave_sem_, pdMS_TO_TICKS(100));
        } else {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        if (stopping_.load(std::memory_order_acquire) ||
            role() != Du1906TwsRole::kSlaveRight) {
            break;
        }
        if (chat_mode_.load(std::memory_order_acquire) ||
            voice_ducked_.load(std::memory_order_acquire) ||
            slave_stop_requested_.load(std::memory_order_acquire) ||
            !clock_synced_.load(std::memory_order_acquire) ||
            codec_ == nullptr || psram_ == nullptr ||
            !Application::GetInstance().GetAudioService().IsPlaybackIdle()) {
            continue;
        }

        // Wait until at least 2 valid frames are buffered in the jitter ring.
        uint32_t stream_id = 0;
        uint32_t start_seq = 0;
        int64_t start_play_us = 0;
        int valid_count = 0;
        {
            std::lock_guard<std::mutex> jlock(jitter_mutex_);
            stream_id = active_stream_id_;
            for (int i = 0; i < kSlaveJitterSlots; ++i) {
                const auto& slot = psram_->slave_jitter[i];
                if (slot.valid && slot.stream_id == stream_id) {
                    if (valid_count == 0 || static_cast<int32_t>(slot.seq - start_seq) < 0) {
                        start_seq = slot.seq;
                        start_play_us = slot.master_play_us;
                    }
                    ++valid_count;
                }
            }
        }
        if (valid_count < 2) {
            continue;
        }

        // Pre-enable I2S + TAS5805M before target wait so Block 0 hits empty DMA without 15 ms delay.
        codec_->SetBtOutputEnabled(true);

        auto should_abort = [this]() -> bool {
            return stopping_.load(std::memory_order_acquire) ||
                   role() != Du1906TwsRole::kSlaveRight ||
                   chat_mode_.load(std::memory_order_acquire) ||
                   voice_ducked_.load(std::memory_order_acquire) ||
                   slave_stop_requested_.load(std::memory_order_acquire) ||
                   !Application::GetInstance().GetAudioService().IsPlaybackIdle();
        };

        // Wait until local clock reaches master_play_us + offset_us.
        while (!should_abort()) {
            const int64_t target_us = start_play_us + GetClockOffsetUs();
            const int64_t wait_us = target_us - esp_timer_get_time();
            if (wait_us <= 1500 || wait_us > 250000) {
                break;
            }
            const uint32_t delay_ms = (wait_us > 4000) ? 2 : 1;
            vTaskDelay(pdMS_TO_TICKS(delay_ms));
        }
        if (should_abort()) {
            codec_->SetBtOutputEnabled(false);
            continue;
        }

        uint32_t next_seq = start_seq;
        int64_t last_done_us = 0;
        int64_t err_ema_us = 0;
        bool have_last_done = false;
        int16_t last_sample = 0;
        int consecutive_misses = 0;

        ESP_LOGI(kTag, "TWS slave playback active (stream=%" PRIu32 ", start_seq=%" PRIu32 ")",
                 stream_id, next_seq);

        while (!should_abort()) {
            bool hit = false;
            bool newer_queued = false;
            int64_t frame_play_us = 0;
            int64_t last_rx_us = 0;
            {
                std::lock_guard<std::mutex> jlock(jitter_mutex_);
                if (active_stream_id_ != stream_id) {
                    break;
                }
                last_rx_us = last_audio_rx_us_;
                auto& slot = psram_->slave_jitter[next_seq % kSlaveJitterSlots];
                if (slot.valid && slot.stream_id == stream_id && slot.seq == next_seq) {
                    std::memcpy(psram_->slave_out_pcm, slot.pcm, kFrameSamples * sizeof(int16_t));
                    frame_play_us = slot.master_play_us;
                    slot.valid = false;
                    hit = true;
                } else {
                    for (int i = 0; i < kSlaveJitterSlots; ++i) {
                        const auto& s = psram_->slave_jitter[i];
                        if (s.valid && s.stream_id == stream_id &&
                            static_cast<int32_t>(s.seq - next_seq) > 0) {
                            newer_queued = true;
                            break;
                        }
                    }
                }
            }

            if (hit) {
                consecutive_misses = 0;
                int out_len = kFrameSamples;
                if (have_last_done) {
                    const int64_t target_us = frame_play_us + GetClockOffsetUs();
                    const int64_t projected_done_us = last_done_us + kFrameUs;
                    const int64_t err_us = projected_done_us - target_us;

                    if (err_us > 30000) {
                        // More than 30 ms late: skip this frame without writing to I2S.
                        ++next_seq;
                        continue;
                    }
                    if (err_us < -30000) {
                        // More than 30 ms early: insert 20 ms of silence and keep next_seq.
                        std::memset(psram_->slave_out_pcm, 0, kFrameSamples * sizeof(int16_t));
                        codec_->WriteMonoBt(psram_->slave_out_pcm, kFrameSamples);
                        last_done_us = esp_timer_get_time();
                        last_sample = 0;
                        continue;
                    }

                    err_ema_us = (err_ema_us * 7 + err_us) / 8;
                    if (err_ema_us > 400) {
                        // Slightly late: drop 1 sample smoothly at midpoint.
                        psram_->slave_out_pcm[479] = static_cast<int16_t>(
                            (static_cast<int32_t>(psram_->slave_out_pcm[479]) +
                             psram_->slave_out_pcm[480]) / 2);
                        std::memmove(&psram_->slave_out_pcm[480], &psram_->slave_out_pcm[481],
                                     479 * sizeof(int16_t));
                        out_len = kFrameSamples - 1;
                        err_ema_us -= 20;
                    } else if (err_ema_us < -400) {
                        // Slightly early: insert 1 interpolated sample smoothly at midpoint.
                        std::memmove(&psram_->slave_out_pcm[481], &psram_->slave_out_pcm[480],
                                     480 * sizeof(int16_t));
                        psram_->slave_out_pcm[480] = static_cast<int16_t>(
                            (static_cast<int32_t>(psram_->slave_out_pcm[479]) +
                             psram_->slave_out_pcm[481]) / 2);
                        out_len = kFrameSamples + 1;
                        err_ema_us += 20;
                    }
                }

                codec_->WriteMonoBt(psram_->slave_out_pcm, out_len);
                last_done_us = esp_timer_get_time();
                have_last_done = true;
                last_sample = psram_->slave_out_pcm[out_len - 1];
                ++next_seq;
            } else {
                if ((esp_timer_get_time() - last_rx_us) > kAudioIdleTimeoutUs) {
                    break;
                }
                if (newer_queued || consecutive_misses >= 1) {
                    // PLC: smooth linear fade from last_sample to silence.
                    for (int i = 0; i < kFrameSamples; ++i) {
                        const int32_t remain = kFrameSamples - 1 - i;
                        psram_->slave_out_pcm[i] = static_cast<int16_t>(
                            (static_cast<int32_t>(last_sample) * remain) / kFrameSamples);
                    }
                    codec_->WriteMonoBt(psram_->slave_out_pcm, kFrameSamples);
                    last_done_us = esp_timer_get_time();
                    have_last_done = true;
                    last_sample = 0;
                    ++next_seq;
                } else {
                    vTaskDelay(pdMS_TO_TICKS(5));
                }
                ++consecutive_misses;
            }
        }

        // Flush 20 ms silence cleanly and release I2S output.
        std::memset(psram_->slave_out_pcm, 0, kFrameSamples * sizeof(int16_t));
        codec_->WriteMonoBt(psram_->slave_out_pcm, kFrameSamples);
        codec_->SetBtOutputEnabled(false);
        ClearSlaveJitter();
    }

    slave_play_task_ = nullptr;
    vTaskDelete(nullptr);
}

#endif  // CONFIG_DU1906_BT_A2DP_ENABLE
