#include "pc_usb_link.h"

#include "main.h"
#include "bsp_log.h"
#include "usbd_cdc_if.h"
#include "usb_device.h"
#include "mech_flu.h"

#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;

volatile PcUsbDebug g_pc_usb_debug;

#if PC_LINK_ENABLE
#include "IMU.h"
#define PC_USB_RX_CAPACITY 512U
#define PC_USB_TX_PERIOD_MS 2U

static uint8_t rx_queue[PC_USB_RX_CAPACITY];
static uint32_t rx_time[PC_USB_RX_CAPACITY];
static volatile uint16_t write_pos, read_pos;
static volatile bool ready, reset_requested;
static SpVisionParser parser;
static PcUsbSnapshot published;
static SpGimbalState state;
static bool state_ready;
static uint8_t tx[SP_VISION_TX_BYTES];
static uint32_t last_tx;
static uint32_t last_log;

/* Solver → mechanical FLU for MiniPC (same map as WorldYaw protocol pitch). */
static void CopyVisionGimbalQuaternion(float out[4], const float solver_q[4])
{
    MechFluFromSolverQ(solver_q, out);
}

void PcUsbReceiveISR(const uint8_t *bytes, uint32_t len)
{
    if (!ready || bytes == NULL || reset_requested) return;
    const unsigned free_bytes =
        (read_pos + PC_USB_RX_CAPACITY - write_pos - 1U) % PC_USB_RX_CAPACITY;
    if (len > free_bytes) {
        ++g_pc_usb_debug.rx_overflows;
        reset_requested = true;
        return;
    }
    const uint32_t now = HAL_GetTick();
    uint16_t write = write_pos;
    for (uint32_t i = 0; i < len; ++i) {
        rx_queue[write] = bytes[i];
        rx_time[write] = now;
        write = (write + 1U) % PC_USB_RX_CAPACITY;
    }
    __DMB();
    write_pos = write;
    g_pc_usb_debug.rx_bytes += len;
}

void PcUsbDisconnectISR(void) { reset_requested = true; }
void PcUsbRearmErrorISR(void) { ++g_pc_usb_debug.rx_rearm_errors; }
void PcUsbLineCodingISR(uint32_t baud) { g_pc_usb_debug.line_baud = baud; }

void PcUsbInit(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    ready = false;
    write_pos = read_pos = 0U;
    reset_requested = false;
    SpVisionParserInit(&parser);
    memset(&published, 0, sizeof(published));
    memset((void *)&g_pc_usb_debug, 0, sizeof(g_pc_usb_debug));
    state_ready = false;
    last_tx = 0U;
    last_log = 0U;
    ready = true;
    __set_PRIMASK(mask);
}

void PcUsbRead(PcUsbSnapshot *out)
{
    if (out == NULL) return;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = published;
    if (reset_requested) memset(out, 0, sizeof(*out));
    __set_PRIMASK(mask);

    if (!out->online ||
        (uint32_t)(HAL_GetTick() - out->command_received_ms) >= SP_VISION_TIMEOUT_MS) {
        memset(out, 0, sizeof(*out));
        return;
    }
    out->command_valid = out->command.mode != SP_VISION_IDLE;
}

void PcUsbSetState(const SpGimbalState *new_state)
{
    uint8_t check[SP_VISION_TX_BYTES];
    if (!SpVisionEncodeState(new_state, check)) return;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    state = *new_state;
    state_ready = true;
    __set_PRIMASK(mask);
}

void PcUsbTaskStep(void)
{
    if (!ready) return;
    if (reset_requested) {
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        read_pos = write_pos;
        SpVisionParserInit(&parser);
        memset(&published, 0, sizeof(published));
        state_ready = false;
        reset_requested = false;
        __set_PRIMASK(mask);
    }

    for (unsigned count = 0U;
         count < PC_USB_RX_CAPACITY && read_pos != write_pos; ++count) {
        const uint16_t read = read_pos;
        __DMB();
        const uint8_t byte = rx_queue[read];
        const uint32_t received = rx_time[read];
        __DMB();
        read_pos = (read + 1U) % PC_USB_RX_CAPACITY;
        SpVisionParserFeed(&parser, &byte, 1U, received);
    }

    const uint32_t now = HAL_GetTick();
    PcUsbSnapshot next = {0};
    next.online = SpVisionCommandRead(&parser, now, &next.command);
    next.command_valid = next.online && next.command.mode != SP_VISION_IDLE;
    next.command_received_ms = parser.command_ms;
    next.command_count = parser.command_count;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    published = next;
    __set_PRIMASK(mask);

    g_pc_usb_debug.command_frames = parser.command_count;
    g_pc_usb_debug.crc_errors = parser.crc_errors;
    g_pc_usb_debug.invalid_frames = parser.invalid_frames;

    if ((uint32_t)(now - last_log) >= 1000U) {
        last_log = now;
        LOGINFO("[vision] online=%u mode=%u rx=%lu frame=%lu crc=%lu invalid=%lu overflow=%lu rearm=%lu tx=%lu busy=%lu baud=%lu",
            (unsigned)next.online, (unsigned)next.command.mode,
            (unsigned long)g_pc_usb_debug.rx_bytes,
            (unsigned long)g_pc_usb_debug.command_frames,
            (unsigned long)g_pc_usb_debug.crc_errors,
            (unsigned long)g_pc_usb_debug.invalid_frames,
            (unsigned long)g_pc_usb_debug.rx_overflows,
            (unsigned long)g_pc_usb_debug.rx_rearm_errors,
            (unsigned long)g_pc_usb_debug.tx_started,
            (unsigned long)g_pc_usb_debug.tx_busy,
            (unsigned long)g_pc_usb_debug.line_baud);
    }

    if ((uint32_t)(now - last_tx) < PC_USB_TX_PERIOD_MS) return;
    last_tx = now;
    SpGimbalState snapshot;
    mask = __get_PRIMASK();
    __disable_irq();
    const bool have_state = state_ready;
    snapshot = state;
    __set_PRIMASK(mask);
    if (!have_state) return;
    /* Euler yaw/pitch/rates are published by the gimbal loop with real pitch/small
     * joints (PublishPcPose). Do NOT re-observe with joint=0 here — that breaks
     * TX after board remount and fights the joint-aware pose used for control.
     * Only refresh the quaternion to the mechanical FLU frame for MiniPC. */
    IMUAttitude_t attitude;
    if (IMU_ReadAttitude(&attitude)) {
        CopyVisionGimbalQuaternion(snapshot.q, attitude.q);
    } else {
        float solver_q[4];
        memcpy(solver_q, snapshot.q, sizeof(solver_q));
        CopyVisionGimbalQuaternion(snapshot.q, solver_q);
    }
    if (!SpVisionEncodeState(&snapshot, tx)) return;

    mask = __get_PRIMASK();
    __disable_irq();
    USBD_CDC_HandleTypeDef *cdc =
        (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED || cdc == NULL) {
        ++g_pc_usb_debug.tx_not_ready;
    } else if (cdc->TxState != 0U) {
        ++g_pc_usb_debug.tx_busy;
    } else {
        const uint8_t result = CDC_Transmit_FS(tx, SP_VISION_TX_BYTES);
        if (result == USBD_OK) ++g_pc_usb_debug.tx_started;
        else if (result == USBD_BUSY) ++g_pc_usb_debug.tx_busy;
        else ++g_pc_usb_debug.tx_not_ready;
    }
    __set_PRIMASK(mask);
}

#else
void PcUsbReceiveISR(const uint8_t *bytes, uint32_t len)
{ (void)bytes; (void)len; }
void PcUsbDisconnectISR(void) {}
void PcUsbRearmErrorISR(void) {}
void PcUsbLineCodingISR(uint32_t baud) { (void)baud; }
void PcUsbInit(void) {}
void PcUsbTaskStep(void) {}
void PcUsbRead(PcUsbSnapshot *out)
{ if (out != NULL) memset(out, 0, sizeof(*out)); }
void PcUsbSetState(const SpGimbalState *new_state) { (void)new_state; }
#endif
