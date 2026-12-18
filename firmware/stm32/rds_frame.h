#ifndef RDS_FRAME_H
#define RDS_FRAME_H
#include <stdint.h>
#define RDS_FRAME_SIZE 26u

/* ADC snapshot order: encoder boom, arm, tool, then pressure boom, arm, tool.
 * Return zero on an invalid sample. Send exactly the returned byte count. */
static inline unsigned rds_pack(uint8_t out[RDS_FRAME_SIZE], uint32_t seq,
                                uint32_t ms, const uint16_t adc[6]) {
    out[0] = 'R'; out[1] = 'D'; out[2] = 'S'; out[3] = '1';
    for (unsigned i = 0; i < 4; ++i) {
        out[4+i] = (uint8_t)(seq >> (8*i));
        out[8+i] = (uint8_t)(ms >> (8*i));
    }
    for (unsigned i = 0; i < 6; ++i) {
        if (adc[i] > 4095u) return 0;
        out[12+2*i] = (uint8_t)adc[i];
        out[13+2*i] = (uint8_t)(adc[i] >> 8);
    }
    uint16_t crc = 0xffff;
    for (unsigned i = 0; i < 24; ++i) {
        crc ^= (uint16_t)(out[i] << 8);
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
    out[24] = (uint8_t)crc;
    out[25] = (uint8_t)(crc >> 8);
    return RDS_FRAME_SIZE;
}
#endif
