#ifndef DU1906_DSP_DRIVER_H_
#define DU1906_DSP_DRIVER_H_

#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>

#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <esp_partition.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

class Du1906DspDriver {
public:
    static constexpr size_t kPcmFrameBytes = 256;
    static constexpr size_t kPcmFrameSamples = kPcmFrameBytes / sizeof(int16_t);
    static constexpr uint32_t kRegInfoBaseAddr = 0xA007FF00;
    static constexpr uint32_t kRegInfoMagic = 0x55AABEEF;

    struct Config {
        spi_host_device_t spi_host;
        gpio_num_t mosi_pin;
        gpio_num_t miso_pin;
        gpio_num_t sclk_pin;
        gpio_num_t cs_pin;
        gpio_num_t reset_pin;
        gpio_num_t irq_pin;
        int clock_hz = 16 * 1000 * 1000;
    };

    struct HostRegInfo {
        uint32_t magic_number;
        uint32_t version;
        uint32_t host_cmd_que_addr;
        uint32_t host_cmd_cnt_reg;
        uint32_t host_cmd_que_depth;
        uint32_t host_cmd_que_stride;
        uint32_t dsp_cmd_que_addr;
        uint32_t dsp_cmd_cnt_reg;
        uint32_t dsp_cmd_que_depth;
        uint32_t dsp_cmd_que_stride;
        uint32_t ori_audio_base_addr;
        uint32_t ori_audio_counter_reg;
        uint32_t ori_aduio_depth;
        uint32_t ori_audio_stride;
        uint32_t ver_base_addr;
        uint32_t ver_info_len;
        uint32_t opus_backoff_fno;
        uint32_t feat_backoff_fno;
        uint32_t dsp_dump_reg_array;
        uint32_t dsp_dump_reg_num;
        uint32_t spi_wr_protect_array;
        uint32_t spi_wr_protect_num;
        uint32_t spi_in_audio_base_addr;
        uint32_t spi_in_audio_counter_reg;
        uint32_t spi_in_audio_depth;
        uint32_t spi_in_audio_stride;
    };
    static_assert(sizeof(HostRegInfo) == 104, "HostRegInfo must be 104 bytes");

    explicit Du1906DspDriver(const Config& config);
    ~Du1906DspDriver();

    Du1906DspDriver(const Du1906DspDriver&) = delete;
    Du1906DspDriver& operator=(const Du1906DspDriver&) = delete;

    bool Init();
    void ReleaseSpi();
    static uint8_t ProbeSpiPinout(const Config& cfg, const char* label);
    bool IsReady() const { return ready_; }

    void Reset();

    bool ReadReg(uint32_t addr, uint32_t* value);
    bool WriteReg(uint32_t addr, uint32_t value);
    bool ReadBlock(uint32_t addr, uint8_t* dst, size_t len);
    bool WriteBlock(uint32_t addr, const uint8_t* src, size_t len);
    bool ReadMemory(uint32_t addr, uint8_t* dst, size_t len);
    bool WriteMemory(uint32_t addr, const uint8_t* src, size_t len);

    bool OpenPcm0();
    int ReadPcm0Frame(int16_t* out_samples);
    void ClosePcm0();

    bool SendHostCommand(uint8_t type, uint16_t len, uint32_t data_or_addr);
    bool StartWakeupListener(std::function<void(const std::string&)> on_wakeup);
    void StopWakeupListener();

private:
    struct BinHeader {
        uint8_t header[3];
        uint8_t type;
        uint32_t src_addr;
        uint32_t dst_addr;
        uint32_t len;
        uint8_t md5[16];
        uint32_t sram_addr;
        uint32_t index;
        uint32_t total;
        uint8_t padding[20];
    };
    static_assert(sizeof(BinHeader) == 64, "BinHeader must be 64 bytes");

    Config config_;
    spi_device_handle_t spi_dev_ = nullptr;
    bool spi_bus_owned_ = false;
    bool ready_ = false;

    std::mutex spi_mutex_;
    uint8_t* dma_tx_buf_ = nullptr;
    uint8_t* dma_rx_buf_ = nullptr;
    uint8_t* dl_chunk_buf_ = nullptr;

    HostRegInfo reg_info_ = {};
    uint32_t pcm_base_addr_ = 0;
    uint32_t pcm_frame_cnt_ = 0;
    bool pcm_opened_ = false;

    QueueHandle_t irq_queue_ = nullptr;
    TaskHandle_t irq_task_ = nullptr;
    volatile bool irq_running_ = false;
    uint32_t sdk_read_cmd_cnt_ = 0;
    uint32_t next_host_cmd_id_ = 1;
    std::function<void(const std::string&)> on_wakeup_;

    bool InitGpioAndSpi();
    bool LoadFirmwareFromPartition();
    bool DownloadSegment(const BinHeader& hdr, const esp_partition_t* part);
    bool RunDsp(uint32_t run0_addr, uint32_t run1_addr);
    bool WaitForReadyRegInfo();

    bool SpiWriteRaw(const uint8_t* data, size_t len);
    bool SpiReadRaw(const uint8_t* cmd, size_t cmd_len, uint8_t* rx, size_t rx_len);
    uint8_t GetSpiStatusLocked(uint8_t* raw_out = nullptr);
    bool SpiTransferLocked(uint8_t opcode, uint32_t addr, uint8_t* data, size_t len);

    static void IRAM_ATTR GpioIsrHandler(void* arg);
    static void WakeupTaskEntry(void* arg);
    void WakeupTaskLoop();
};

#endif // DU1906_DSP_DRIVER_H_
