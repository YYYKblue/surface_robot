/* Native IO for the production V4 bus scheduler, host control, IMU and motors. */
#include <stdint.h>
#include <string.h>
#include "bus_app.h"
#include "bus_port.h"
#include "bus_protocol.h"
#include "host_control.h"
#include "rc_input.h"
#include "remote_control.h"
#include "node_config.h"
#include "motor_hw.h"
#include "imu.h"

static uint32_t now, rx_at;
static uint8_t rx[512], tx[512];
static unsigned rx_size, pos, tx_size;
static unsigned outputs[4];
uint32_t BootStore_Next(void) { return 215; }
int Port_Init(void) { return 1; }
uint32_t Port_Now(void) { return now; }
int Port_Idle(void) { return 1; }
uint32_t Port_Quiet(void) { return now - rx_at; }
int Port_Service(void) { return 0; }
int Port_Read(uint8_t *b, uint32_t *at) {
    if (pos == rx_size) return 0;
    *b = rx[pos++]; *at = rx_at; return 1;
}
int Port_Send(const uint8_t *p, uint16_t n) {
    if (tx_size || n > sizeof(tx)) return 0;
    memcpy(tx, p, n); tx_size = n; return 1;
}
int ImuPort_Init(void) { return 1; }
int ImuPort_ReadByte(uint8_t *b, uint32_t *at) { (void)b; (void)at; return 0; }
int ImuPort_TakeFault(void) { return 0; }
uint64_t ImuPort_LastReadUs(void) { return (uint64_t)now * 1000; }
int MotorHw_Init(void) { return 1; }
uint32_t MotorHw_NowMs(void) { return now; }
void MotorHw_PrepareSafePins(void) {}
void MotorHw_EmergencyStop(void) { memset(outputs, 0, sizeof(outputs)); }
#if BUS_MODEL == 2
void MotorHw_SetPulses(const uint16_t p[MOTOR_COUNT]) {
    for (unsigned i = 0; i < MOTOR_COUNT; ++i)
        outputs[i] = p[i] >= 1500 ? p[i] - 1500 : 1500 - p[i];
}
#else
void MotorHw_SetBldc(MotorId id, uint8_t fr, uint8_t duty) { (void)fr; outputs[id] = duty; }
void MotorHw_SetTopPulse(uint16_t p) { outputs[MOTOR_TOP] = p - 1000; }
#endif
void test_init(void) { Motor_Init(); Imu_Init(); BusApp_Init(); }
void test_tick(uint32_t at) {
    static uint32_t imu_at;
    static const uint8_t packet[24] = {0xa5, 0xa5};
    now = at;
    if (at - imu_at >= 20) {
        for (unsigned i = 0; i < sizeof(packet); ++i) Imu_InputByte(packet[i], at);
        imu_at = at;
    }
    Imu_Process(at); RcInput_Process(at); BusApp_Process(at);
    Remote_Process(at); HostControl_Process(at); Motor_Process();
}
void test_feed(const uint8_t *p, unsigned n, uint32_t at) {
    if (n > sizeof(rx)) return;
    memcpy(rx, p, n); pos = 0; rx_size = n; rx_at = at;
}
unsigned test_read(char *p) { unsigned n = tx_size; memcpy(p, tx, n); tx_size = 0; return n; }
unsigned test_output(unsigned id) { return outputs[id]; }
unsigned test_model(void) { return BUS_MODEL; }
