#include "bsp_can.h"
#include <stddef.h>

#define CAN_TX_HARD_ABORT_MS 20U
/* Soft reclaim for CAN1: Pitch/DJI share three mailboxes. A 1 kHz shoot
 * stream plus AutoRetransmission can hold all boxes for tens of ms; reclaim
 * sooner so EL05 motion frames are not starved into FEEDBACK_TIMEOUT. */
#define CAN1_TX_SOFT_ABORT_MS 5U

static uint32_t can1_queued_ms[3];
static uint32_t can2_queued_ms[3];
volatile uint32_t can1_tx_expired;
volatile uint32_t can2_tx_expired;

static unsigned AbortStaleMailboxes(CAN_HandleTypeDef *hcan, uint32_t *queued_ms,
                                    uint32_t max_age_ms, volatile uint32_t *expired)
{
    const uint32_t now = HAL_GetTick();
    unsigned freed = 0U;
    for (unsigned i = 0U; i < 3U; ++i) {
        const uint32_t mailbox = 1U << i;
        if (!HAL_CAN_IsTxMessagePending(hcan, mailbox)) continue;
        if ((uint32_t)(now - queued_ms[i]) < max_age_ms) continue;
        if (HAL_CAN_AbortTxRequest(hcan, mailbox) != HAL_OK) continue;
        queued_ms[i] = now;
        if (expired != NULL) (*expired)++;
        freed++;
    }
    return freed;
}

void CAN1_ServiceTx(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    (void)AbortStaleMailboxes(&hcan1, can1_queued_ms, CAN_TX_HARD_ABORT_MS, &can1_tx_expired);
    __set_PRIMASK(mask);
}

void CAN2_ServiceTx(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    (void)AbortStaleMailboxes(&hcan2, can2_queued_ms, CAN_TX_HARD_ABORT_MS, &can2_tx_expired);
    __set_PRIMASK(mask);
}

HAL_StatusTypeDef can_filter_init(void)
{
    CAN_FilterTypeDef can_filter_st = {0};
    can_filter_st.SlaveStartFilterBank = 14;
    can_filter_st.FilterActivation = ENABLE;
    can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_st.FilterIdHigh = 0x0000;
    can_filter_st.FilterIdLow = 0x0000;
    can_filter_st.FilterMaskIdHigh = 0x0000;
    can_filter_st.FilterMaskIdLow = 0x0000;
    can_filter_st.FilterBank = 0;
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
    if (HAL_CAN_ConfigFilter(&hcan1, &can_filter_st) != HAL_OK) return HAL_ERROR;
    if (HAL_CAN_Start(&hcan1) != HAL_OK) return HAL_ERROR;
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) return HAL_ERROR;

    can_filter_st.FilterBank = 14;
    if (HAL_CAN_ConfigFilter(&hcan2, &can_filter_st) != HAL_OK) return HAL_ERROR;
    if (HAL_CAN_Start(&hcan2) != HAL_OK) return HAL_ERROR;
    if (HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) return HAL_ERROR;
    return HAL_OK;
}

/**
 * @brief          发送控制数据
 * @param[in]      can_handle 选择CAN1或CAN2
 * @param[in]      tx_header  CAN发送数据header
 * @param[in]      tx_data    发送数据
 * @return         none
 */
HAL_StatusTypeDef CAN_SendTxMessage(CanCtrlData_s *data)
{
    if (data == NULL || (data->hcan != &hcan1 && data->hcan != &hcan2)) return HAL_ERROR;
    uint32_t mailbox, mask = __get_PRIMASK();
    __disable_irq();
    if (data->hcan == &hcan1)
        (void)AbortStaleMailboxes(&hcan1, can1_queued_ms, CAN1_TX_SOFT_ABORT_MS, &can1_tx_expired);
    HAL_StatusTypeDef result = HAL_CAN_GetTxMailboxesFreeLevel(data->hcan) == 0 ? HAL_BUSY :
        HAL_CAN_AddTxMessage(data->hcan, &data->tx_header, data->tx_data, &mailbox);
    /* One soft reclaim + retry: prefer a fresh Pitch/GM6020 frame over a
     * mailbox stuck behind AutoRetransmission of an older DJI command. */
    if (result == HAL_BUSY && data->hcan == &hcan1 &&
        AbortStaleMailboxes(&hcan1, can1_queued_ms, CAN1_TX_SOFT_ABORT_MS, &can1_tx_expired) > 0U)
        result = HAL_CAN_GetTxMailboxesFreeLevel(data->hcan) == 0 ? HAL_BUSY :
            HAL_CAN_AddTxMessage(data->hcan, &data->tx_header, data->tx_data, &mailbox);
    if (result == HAL_OK && data->hcan == &hcan1) {
        for (unsigned i = 0U; i < 3U; ++i)
            if (mailbox == (1U << i)) can1_queued_ms[i] = HAL_GetTick();
    }
    if (result == HAL_OK && data->hcan == &hcan2) {
        for (unsigned i = 0U; i < 3U; ++i)
            if (mailbox == (1U << i)) can2_queued_ms[i] = HAL_GetTick();
    }
    __set_PRIMASK(mask);
    return result;
}
