#ifndef DU1906_AUDIO_CODEC_H_
#define DU1906_AUDIO_CODEC_H_

#include "audio_codec.h"
#include "du1906_dsp_driver.h"

#include <cstdint>
#include <mutex>
#include <vector>

#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <sdkconfig.h>

class Du1906AudioCodec : public AudioCodec {
public:
    Du1906AudioCodec(i2c_master_bus_handle_t i2c_bus, Du1906DspDriver* dsp,
                     int input_sample_rate, int output_sample_rate, gpio_num_t bclk,
                     gpio_num_t ws, gpio_num_t dout, gpio_num_t pa_pin, uint8_t tas5805m_addr,
                     uint8_t es7243_linein_addr, uint8_t es7243_aecref_addr);
    virtual ~Du1906AudioCodec();

    virtual void Start() override;
    virtual void SetOutputVolume(int volume) override;
    virtual void EnableInput(bool enable) override;
    virtual void EnableOutput(bool enable) override;

protected:
    virtual int Read(int16_t* dest, int samples) override;
    virtual int Write(const int16_t* data, int samples) override;

private:
    static constexpr size_t kRxFifoCapacity = 2048;

    i2c_master_bus_handle_t i2c_bus_ = nullptr;
    i2c_master_dev_handle_t tas5805m_dev_ = nullptr;
    Du1906DspDriver* dsp_ = nullptr;
    gpio_num_t pa_pin_ = GPIO_NUM_NC;

    bool tas5805m_ready_ = false;
    bool logged_play_diag_ = false;
    std::mutex tx_mutex_;
    std::mutex rx_mutex_;
    std::mutex i2c_mutex_;

#if CONFIG_DU1906_DSP_PINOUT_CUPID
    std::vector<int32_t> tx_stereo_buf_;
#else
    std::vector<int16_t> tx_stereo_buf_;
#endif
    int16_t rx_fifo_[kRxFifoCapacity] = {};
    size_t rx_fifo_count_ = 0;
    int16_t pcm_frame_buf_[Du1906DspDriver::kPcmFrameSamples] = {};

    void InitI2sTx(gpio_num_t bclk, gpio_num_t ws, gpio_num_t dout);
    bool PowerOnPaAndAttachTas(uint8_t addr);
    void InitTas5805m();
    void LogTas5805mDiag(const char* stage);
#if CONFIG_DU1906_DSP_PINOUT_CUPID
    bool ProbeCupidI2sClock(gpio_num_t* bclk, gpio_num_t* ws);
    void ProbeCupidI2sDout(gpio_num_t bclk, gpio_num_t ws, gpio_num_t* dout);
#endif
    void InitEs7243(uint8_t addr, const char* label);
    bool TasWriteReg(uint8_t reg, uint8_t val);
    bool TasReadReg(uint8_t reg, uint8_t* val);
    void SetTasMute(bool mute);
    void RecoverTasPlayState();
};

#endif // DU1906_AUDIO_CODEC_H_
