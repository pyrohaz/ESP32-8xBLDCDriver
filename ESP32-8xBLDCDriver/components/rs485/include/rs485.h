#ifndef RS485_H
#define RS485_H

#include <stdbool.h>
#include <stdint.h>

#define DEV_ADDR_MIN        0x01
#define DEV_ADDR_MAX        0x08
#define DEV_ADDR_BROADCAST  0x00

#define REG_ADDR_MIN        0x00
#define REG_ADDR_MAX        0xFF

/*
 * ASCII-hex protocol at 500 kbaud, 8N1:
 *   Read request:  type, 1 hex address, 2 hex register
 *   Write request: type, 1 hex address, 2 hex register, data, 2 hex CRC
 *   Read reply:    data, 2 hex CRC
 * Types r/R, s/S, t/T and u/U select 8, 16, 32 and 64 bits; lowercase reads,
 * uppercase writes. Multi-byte values occupy consecutive registers in
 * big-endian order. CRC-8 polynomial 0x07 covers the type character, binary
 * address, binary register, and binary data bytes. Read requests have no CRC.
 * Addresses 1-8 are unicast; address 0 broadcasts writes only.
 */
/* Uses UART1 with hardware direction control for RS485 half-duplex. */
bool rs485_init(void);

typedef enum {
    RS485_WIDTH_8 = 8,
    RS485_WIDTH_16 = 16,
    RS485_WIDTH_32 = 32,
    RS485_WIDTH_64 = 64
} rs485_width_t;

/* Writes are unacknowledged; broadcast address 0 is accepted for writes. */
bool rs485_write(uint8_t dev_addr, uint8_t reg_addr, rs485_width_t width,
                 uint64_t value);
bool rs485_read(uint8_t dev_addr, uint8_t reg_addr, rs485_width_t width,
                uint64_t *value);

#endif //RS485_H