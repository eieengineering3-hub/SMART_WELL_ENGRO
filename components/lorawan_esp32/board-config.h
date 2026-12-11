/*!
 * \file      board-config.h
 * \brief     Board configuration for ESP32-S3 + SX1262
 */
#ifndef __BOARD_CONFIG_H__
#define __BOARD_CONFIG_H__

#ifdef __cplusplus
extern "C"
{
#endif

// Hardware pins for SX1262 (E22-900M30S module)
#define RADIO_NSS       41
#define RADIO_RESET     1
#define RADIO_BUSY      42
#define RADIO_DIO_1     2

#define RADIO_MOSI      11
#define RADIO_MISO      13
#define RADIO_SCLK      12

// SPI host - MUST match ATM90E32 (SPI2_HOST = 1)
// WARNING: Do NOT use 2 here - that is SPI3_HOST in ESP-IDF v5.x,
// which creates a SECOND SPI controller on the same GPIO pins!
#define RADIO_SPI_HOST  1  // SPI2_HOST (shared with ATM90E32)

// TCXO configuration (E22 modules use TCXO on DIO3)
#define BOARD_TCXO_WAKEUP_TIME  5  // ms

// Misc
#define LED_GPIO        19

#ifdef __cplusplus
}
#endif

#endif // __BOARD_CONFIG_H__
