#include "motor_crc_hg.h"

void get_crc(unitree_hg::msg::LowCmd& msg) {
    LowCmd raw{};

    raw.modePr      = msg.mode_pr;
    raw.modeMachine = msg.mode_machine;

    for (int i = 0; i < 35; i++) {
        raw.motorCmd[i].mode    = msg.motor_cmd[i].mode;
        raw.motorCmd[i].q       = msg.motor_cmd[i].q;
        raw.motorCmd[i].dq      = msg.motor_cmd[i].dq;
        raw.motorCmd[i].tau     = msg.motor_cmd[i].tau;
        raw.motorCmd[i].Kp      = msg.motor_cmd[i].kp;
        raw.motorCmd[i].Kd      = msg.motor_cmd[i].kd;
        raw.motorCmd[i].reserve = msg.motor_cmd[i].reserve;
    }

    memcpy(&raw.reserve[0], &msg.reserve[0], 4);

    raw.crc = crc32_core(reinterpret_cast<uint32_t*>(&raw),
                         (sizeof(LowCmd) >> 2) - 1);
    msg.crc = raw.crc;
}

uint32_t crc32_core(uint32_t* ptr, uint32_t len) {
    uint32_t       xbit       = 0;
    uint32_t       data       = 0;
    uint32_t       crc        = 0xFFFFFFFF;
    const uint32_t polynomial = 0x04c11db7;

    for (uint32_t i = 0; i < len; i++) {
        xbit = 1u << 31;
        data = ptr[i];
        for (uint32_t bits = 0; bits < 32; bits++) {
            if (crc & 0x80000000) {
                crc <<= 1;
                crc ^= polynomial;
            } else {
                crc <<= 1;
            }
            if (data & xbit) crc ^= polynomial;
            xbit >>= 1;
        }
    }
    return crc;
}
