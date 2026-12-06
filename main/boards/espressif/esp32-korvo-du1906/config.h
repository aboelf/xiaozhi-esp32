#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <esp_adc/adc_oneshot.h>

// Audio sample rates: DU1906 DSP delivers 16 kHz mono AEC+BF+NS mic audio;
// TAS5805M speaker DAC runs cleanly at 48 kHz stereo I2S.
#define AUDIO_INPUT_SAMPLE_RATE  16000
#define AUDIO_OUTPUT_SAMPLE_RATE 48000

// DU1906 DSP SPI / Control pins
#define DSP_SPI_HOST             SPI2_HOST
#define DSP_SPI_CLOCK_HZ         (8 * 1000 * 1000)

#if CONFIG_DU1906_DSP_PINOUT_CUPID
// Reverse-engineered from du1906/components/bds_light/lib/libbds_light_sdk_cupid.a
#define DSP_SPI_MOSI_PIN         GPIO_NUM_4
#define DSP_SPI_MISO_PIN         GPIO_NUM_13
#define DSP_SPI_SCLK_PIN         GPIO_NUM_14
#define DSP_SPI_CS_PIN           GPIO_NUM_27
#define DSP_RESET_GPIO           GPIO_NUM_21
#define DSP_IRQ_GPIO             GPIO_NUM_35

// Cupid v2 I2S0 Speaker Output & PA (hardware-verified on live Cupid v2 speaker:
// 48 kHz / 64fs BCLK locked on TAS5805M 0x2E, zero clock/channel faults).
#define AUDIO_I2S_GPIO_MCLK      I2S_GPIO_UNUSED
#define AUDIO_I2S_GPIO_BCLK      GPIO_NUM_5
#define AUDIO_I2S_GPIO_WS        GPIO_NUM_25
#define AUDIO_I2S_GPIO_DOUT      GPIO_NUM_26
#define AUDIO_I2S_GPIO_DIN       I2S_GPIO_UNUSED

// Live-verified on Cupid hardware: GPIO2 enables TAS5805M at 0x2E, and 0x10 is ES7243E.
#define AUDIO_CODEC_PA_PIN             GPIO_NUM_2
#define AUDIO_CODEC_ES7243E_ADDR       0x10  // 8-bit 0x20 (dual-mic ADC -> DU1906 DSP)
#define AUDIO_CODEC_ES7243_LINEIN_ADDR 0
#define AUDIO_CODEC_ES7243_AECREF_ADDR 0

// Verified Cupid v2 power latch, active-LOW RGB LEDs, and button mapping
#define CUPID_POWER_LATCH_GPIO         GPIO_NUM_19
#define CUPID_LED_RED_GPIO             GPIO_NUM_33
#define CUPID_LED_GREEN_GPIO           GPIO_NUM_32
#define CUPID_LED_BLUE_GPIO            GPIO_NUM_16
#define CUPID_MUTE_BUTTON_GPIO         GPIO_NUM_0
#define CUPID_PLAY_BUTTON_GPIO         GPIO_NUM_38
#else
// Reverse-engineered from du1906/components/bds_light/lib/libbds_light_sdk.a
#define DSP_SPI_MOSI_PIN         GPIO_NUM_33
#define DSP_SPI_MISO_PIN         GPIO_NUM_34
#define DSP_SPI_SCLK_PIN         GPIO_NUM_25
#define DSP_SPI_CS_PIN           GPIO_NUM_26
#define DSP_RESET_GPIO           GPIO_NUM_27
#define DSP_IRQ_GPIO             GPIO_NUM_38

// Korvo-DU1906 I2S0 Speaker Output (du1906/components/boards/krovo_du1906)
#define AUDIO_I2S_GPIO_MCLK      I2S_GPIO_UNUSED
#define AUDIO_I2S_GPIO_BCLK      GPIO_NUM_4
#define AUDIO_I2S_GPIO_WS        GPIO_NUM_13
#define AUDIO_I2S_GPIO_DOUT      GPIO_NUM_16
#define AUDIO_I2S_GPIO_DIN       I2S_GPIO_UNUSED

#define AUDIO_CODEC_PA_PIN             GPIO_NUM_12
#define AUDIO_CODEC_ES7243E_ADDR       0
#define AUDIO_CODEC_ES7243_LINEIN_ADDR 0x12  // 8-bit 0x24
#define AUDIO_CODEC_ES7243_AECREF_ADDR 0x13  // 8-bit 0x26
#endif

// Codec & Power Amplifier I2C (7-bit addresses on I2C_NUM_0)
#define AUDIO_CODEC_I2C_SDA_PIN        GPIO_NUM_18
#define AUDIO_CODEC_I2C_SCL_PIN        GPIO_NUM_23
#define AUDIO_CODEC_TAS5805M_ADDR      0x2E  // 8-bit 0x5C

#if CONFIG_DU1906_DSP_PINOUT_CUPID
// Cupid v2 buttons: Vol+/Vol- on GPIO39 (ADC1_CH3), Mute on GPIO0, Play on GPIO38
#define BOOT_BUTTON_GPIO         GPIO_NUM_NC
#define ADC_BUTTON_UNIT          ADC_UNIT_1
#define ADC_BUTTON_CHANNEL       ADC_CHANNEL_3
#define ADC_BTN_VOLUP_MIN_MV     1250
#define ADC_BTN_VOLUP_MAX_MV     2000
#define ADC_BTN_VOLDOWN_MIN_MV   600
#define ADC_BTN_VOLDOWN_MAX_MV   1249
#else
// Buttons: GPIO36 (ADC1_CH0) 4-key resistor ladder + fallback GPIO0 BOOT key
#define BOOT_BUTTON_GPIO         GPIO_NUM_0
#define ADC_BUTTON_UNIT          ADC_UNIT_1
#define ADC_BUTTON_CHANNEL       ADC_CHANNEL_0

// ADC ladder thresholds (mV) matching ESP-ADF btn_array {200, 900, 1500, 2100, 2930}
// where each step i matches (step[i], step[i+1]].
#define ADC_BTN_VOLUP_MIN_MV     200
#define ADC_BTN_VOLUP_MAX_MV     900
#define ADC_BTN_VOLDOWN_MIN_MV   901
#define ADC_BTN_VOLDOWN_MAX_MV   1500
#define ADC_BTN_MUTE_MIN_MV      1501
#define ADC_BTN_MUTE_MAX_MV      2100
#define ADC_BTN_SET_MIN_MV       2101
#define ADC_BTN_SET_MAX_MV       2930
#endif

#endif // _BOARD_CONFIG_H_
