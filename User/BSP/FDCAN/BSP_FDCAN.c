#include "BSP_FDCAN.h"
#include "BSP_DWT.h"

/**
 * @brief FDCAN外设配置函数
 * @param hfdcan FDCAN句柄
 * @param fifo   选择接收FIFO（FDCAN_RX_FIFO0或FDCAN_RX_FIFO1）
 * @note 该函数只负责：
 *       1. 配置过滤器：接收所有标准帧到指定FIFO
 *       2. 配置全局过滤器
 *       3. 开启接收、协议错误及Bus-Off中断
 *       4. 启动FDCAN
 *
 *       FDCAN的初始化只由MX_FDCANx_Init()完成一次；
 *       此处不得再次HAL_FDCAN_DeInit()/HAL_FDCAN_Init()。
 */
void FDCAN_Config(FDCAN_HandleTypeDef *hfdcan, uint32_t fifo)
{
    if ((hfdcan == NULL) ||
        ((fifo != FDCAN_RX_FIFO0) && (fifo != FDCAN_RX_FIFO1)))
    {
        Error_Handler();
        return;
    }

    FDCAN_FilterTypeDef sFilterConfig = {0};

    /*
     * 标准帧掩码过滤器：
     * FilterID1 = 0，FilterID2 = 0，表示所有标准ID均匹配。
     */
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.FilterConfig =
        (fifo == FDCAN_RX_FIFO0) ?
        FDCAN_FILTER_TO_RXFIFO0 :
        FDCAN_FILTER_TO_RXFIFO1;
    sFilterConfig.FilterID1 = 0x000U;
    sFilterConfig.FilterID2 = 0x000U;

    if (HAL_FDCAN_ConfigFilter(hfdcan, &sFilterConfig) != HAL_OK)
    {
        Error_Handler();
        return;
    }

    /*
     * 不匹配的标准帧和扩展帧全部拒绝；
     * 远程帧也全部拒绝。
     *
     * 由于上面的标准帧过滤器掩码为0，
     * 所有标准数据帧都会先匹配并进入指定FIFO。
     */
    if (HAL_FDCAN_ConfigGlobalFilter(
            hfdcan,
            FDCAN_REJECT,
            FDCAN_REJECT,
            FDCAN_FILTER_REMOTE,
            FDCAN_FILTER_REMOTE) != HAL_OK)
    {
        Error_Handler();
        return;
    }

    /*
     * 先保留协议错误和Bus-Off中断，
     * 再根据FIFO选择叠加对应的接收中断。
     *
     * 这里必须使用 |=，不能使用 =，
     * 否则会覆盖前面的错误中断位。
     */
    uint32_t it_source =
        FDCAN_IT_BUS_OFF |
        FDCAN_IT_ARB_PROTOCOL_ERROR |
        FDCAN_IT_DATA_PROTOCOL_ERROR;

    if (fifo == FDCAN_RX_FIFO0)
    {
        it_source |=
            FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
            FDCAN_IT_RX_FIFO0_FULL |
            FDCAN_IT_RX_FIFO0_MESSAGE_LOST;
    }
    else
    {
        it_source |=
            FDCAN_IT_RX_FIFO1_NEW_MESSAGE |
            FDCAN_IT_RX_FIFO1_FULL |
            FDCAN_IT_RX_FIFO1_MESSAGE_LOST;
    }

    if (HAL_FDCAN_ActivateNotification(hfdcan, it_source, 0U) != HAL_OK)
    {
        Error_Handler();
        return;
    }

    if (HAL_FDCAN_Start(hfdcan) != HAL_OK)
    {
        Error_Handler();
    }
}

/**
 * @brief 将字节长度转换为FDCAN DLC值
 * @param len 数据长度（字节）
 * @return 对应的DLC值
 */
uint32_t Bytes_To_DLC(uint32_t len)
{
    switch (len)
    {
        case 0:  return FDCAN_DLC_BYTES_0;
        case 1:  return FDCAN_DLC_BYTES_1;
        case 2:  return FDCAN_DLC_BYTES_2;
        case 3:  return FDCAN_DLC_BYTES_3;
        case 4:  return FDCAN_DLC_BYTES_4;
        case 5:  return FDCAN_DLC_BYTES_5;
        case 6:  return FDCAN_DLC_BYTES_6;
        case 7:  return FDCAN_DLC_BYTES_7;
        case 8:  return FDCAN_DLC_BYTES_8;
        case 12: return FDCAN_DLC_BYTES_12;
        case 16: return FDCAN_DLC_BYTES_16;
        case 20: return FDCAN_DLC_BYTES_20;
        case 24: return FDCAN_DLC_BYTES_24;
        case 32: return FDCAN_DLC_BYTES_32;
        case 48: return FDCAN_DLC_BYTES_48;
        case 64: return FDCAN_DLC_BYTES_64;
        default: return FDCAN_DLC_BYTES_8;
    }
}

/**
 * @brief 将FDCAN硬件DLC宏转换为实际字节长度
 * @param dlc FDCAN DLC宏
 * @return 实际字节长度
 */
uint8_t DLC_To_Bytes(uint32_t dlc)
{
    switch (dlc)
    {
        case FDCAN_DLC_BYTES_0:  return 0;
        case FDCAN_DLC_BYTES_1:  return 1;
        case FDCAN_DLC_BYTES_2:  return 2;
        case FDCAN_DLC_BYTES_3:  return 3;
        case FDCAN_DLC_BYTES_4:  return 4;
        case FDCAN_DLC_BYTES_5:  return 5;
        case FDCAN_DLC_BYTES_6:  return 6;
        case FDCAN_DLC_BYTES_7:  return 7;
        case FDCAN_DLC_BYTES_8:  return 8;
        case FDCAN_DLC_BYTES_12: return 12;
        case FDCAN_DLC_BYTES_16: return 16;
        case FDCAN_DLC_BYTES_20: return 20;
        case FDCAN_DLC_BYTES_24: return 24;
        case FDCAN_DLC_BYTES_32: return 32;
        case FDCAN_DLC_BYTES_48: return 48;
        case FDCAN_DLC_BYTES_64: return 64;
        default: return 8;
    }
}

/**
 * @brief FDCAN发送通用函数
 * @param hfdcan FDCAN句柄
 * @param id     标准帧ID
 * @param data   数据指针
 * @param len    数据长度（字节）
 * @return 0：成功加入发送FIFO；1：加入失败
 *
 * @note 返回0只代表发送请求已成功写入FDCAN发送FIFO，
 *       不代表总线传输已经完成，也不代表已经收到ACK。
 */
uint8_t FDCAN_Send_Msg(
    FDCAN_HandleTypeDef *hfdcan,
    uint32_t id,
    uint8_t *data,
    uint32_t len)
{
    if ((hfdcan == NULL) ||
        (data == NULL) ||
        (id > 0x7FFU) ||
        (len > 64U))
    {
        return 1U;
    }

    FDCAN_TxHeaderTypeDef TxHeader =
    {
        .Identifier = id,
        .IdType = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = Bytes_To_DLC(len),
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = (len > 8U) ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
        .MessageMarker = 0U
    };

    return
        (HAL_FDCAN_AddMessageToTxFifoQ(
            hfdcan,
            &TxHeader,
            data) == HAL_OK) ?
        0U :
        1U;
}

/**
 * @brief FDCAN错误状态回调
 * @param hfdcan         发生错误的FDCAN句柄
 * @param ErrorStatusITs 触发的错误状态中断
 *
 * @note Bus-Off属于Error Status Interrupt，
 *       必须在HAL_FDCAN_ErrorStatusCallback()中处理，
 *       不能放在HAL_FDCAN_ErrorCallback()中。
 */
void HAL_FDCAN_ErrorStatusCallback(
    FDCAN_HandleTypeDef *hfdcan,
    uint32_t ErrorStatusITs)
{
    if ((hfdcan == NULL) || (hfdcan->Instance == NULL))
    {
        return;
    }

    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U)
    {
        CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
    }
}

extern const Auto_CAN_Reg_t __start_CAN_Reg_Sec;
extern const Auto_CAN_Reg_t __stop_CAN_Reg_Sec;

void BSP_CAN_Auto_Init(void)
{
    const Auto_CAN_Reg_t *node = &__start_CAN_Reg_Sec;

    for (; node < &__stop_CAN_Reg_Sec; node++)
    {
        FDCAN_HandleTypeDef temp_hfdcan =
        {
            .Instance = node->instance
        };

        BSP_CAN_Register_Slot(
            &temp_hfdcan,
            node->id,
            node->device_ptr,
            node->resolve);
    }
}

#define CAN_HASH_SIZE  16U
#define CAN_HASH_MASK  (CAN_HASH_SIZE - 1U)
#define CAN_BUS_NUM    3U

static BSP_CAN_Hash_Node_t
    BSP_Hash_Table[CAN_BUS_NUM][CAN_HASH_SIZE] = {0};

static inline uint8_t Get_CAN_Bus_Index(
    FDCAN_HandleTypeDef *hfdcan)
{
    if ((hfdcan != NULL) && (hfdcan->Instance == FDCAN1))
    {
        return 0U;
    }

    if ((hfdcan != NULL) && (hfdcan->Instance == FDCAN2))
    {
        return 1U;
    }

    if ((hfdcan != NULL) && (hfdcan->Instance == FDCAN3))
    {
        return 2U;
    }

    return 0U;
}

void BSP_CAN_Register_Slot(
    FDCAN_HandleTypeDef *hfdcan,
    uint32_t id,
    void *device_ptr,
    BSP_CAN_Callback_t callback)
{
    if ((hfdcan == NULL) ||
        (hfdcan->Instance == NULL) ||
        (callback == NULL))
    {
        return;
    }

    uint8_t bus_idx = Get_CAN_Bus_Index(hfdcan);
    uint32_t hash_idx = id & CAN_HASH_MASK;
    uint32_t start_idx = hash_idx;

    while (BSP_Hash_Table[bus_idx][hash_idx].id != 0U)
    {
        if (BSP_Hash_Table[bus_idx][hash_idx].id == id)
        {
            break;
        }

        hash_idx = (hash_idx + 1U) & CAN_HASH_MASK;

        if (hash_idx == start_idx)
        {
            return;
        }
    }

    BSP_Hash_Table[bus_idx][hash_idx].id = id;
    BSP_Hash_Table[bus_idx][hash_idx].device_ptr = device_ptr;
    BSP_Hash_Table[bus_idx][hash_idx].resolve = callback;
}

void CAN_App_Frame_Dispatch(
    FDCAN_HandleTypeDef *hfdcan,
    uint32_t identifier,
    uint8_t *data,
    uint32_t len)
{
    (void)len;

    if ((hfdcan == NULL) || (data == NULL))
    {
        return;
    }

    uint8_t bus_idx = Get_CAN_Bus_Index(hfdcan);
    uint32_t hash_idx = identifier & CAN_HASH_MASK;
    uint32_t start_idx = hash_idx;

    while (BSP_Hash_Table[bus_idx][hash_idx].id != 0U)
    {
        if (BSP_Hash_Table[bus_idx][hash_idx].id == identifier)
        {
            if (BSP_Hash_Table[bus_idx][hash_idx].resolve != NULL)
            {
                BSP_Hash_Table[bus_idx][hash_idx].resolve(
                    BSP_Hash_Table[bus_idx][hash_idx].device_ptr,
                    data);
            }

            return;
        }

        hash_idx = (hash_idx + 1U) & CAN_HASH_MASK;

        if (hash_idx == start_idx)
        {
            return;
        }
    }
}

CAN_Stats_t can1_stats;
CAN_Stats_t can2_stats;
CAN_Stats_t can3_stats;

static inline void FDCAN_Rx_FIFO_Process(
    FDCAN_HandleTypeDef *hfdcan,
    uint32_t fifo,
    uint32_t its,
    CAN_Stats_t *stats)
{
    FDCAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[64];
    uint32_t fill_level;

    if (stats != NULL)
    {
        const uint32_t full_it =
            (fifo == FDCAN_RX_FIFO0) ?
            FDCAN_IT_RX_FIFO0_FULL :
            FDCAN_IT_RX_FIFO1_FULL;

        const uint32_t lost_it =
            (fifo == FDCAN_RX_FIFO0) ?
            FDCAN_IT_RX_FIFO0_MESSAGE_LOST :
            FDCAN_IT_RX_FIFO1_MESSAGE_LOST;

        if ((its & full_it) != 0U)
        {
            stats->fifo_full_count++;
        }

        if ((its & lost_it) != 0U)
        {
            stats->msg_lost_count++;
        }
    }

    while ((fill_level =
        HAL_FDCAN_GetRxFifoFillLevel(hfdcan, fifo)) > 0U)
    {
        if (HAL_FDCAN_GetRxMessage(
                hfdcan,
                fifo,
                &rx_header,
                rx_data) != HAL_OK)
        {
            if (stats != NULL)
            {
                stats->error_count++;
            }

            break;
        }

        if (stats != NULL)
        {
            stats->rx_count++;
        }

        CAN_App_Frame_Dispatch(
            hfdcan,
            rx_header.Identifier,
            rx_data,
            DLC_To_Bytes(rx_header.DataLength));

        if (fill_level > 64U)
        {
            break;
        }
    }
}

void HAL_FDCAN_RxFifo0Callback(
    FDCAN_HandleTypeDef *hfdcan,
    uint32_t RxFifo0ITs)
{
    CAN_Stats_t *stats = NULL;

    if (hfdcan->Instance == FDCAN1)
    {
        stats = &can1_stats;
    }
    else if (hfdcan->Instance == FDCAN3)
    {
        stats = &can3_stats;
    }

    FDCAN_Rx_FIFO_Process(
        hfdcan,
        FDCAN_RX_FIFO0,
        RxFifo0ITs,
        stats);
}

void HAL_FDCAN_RxFifo1Callback(
    FDCAN_HandleTypeDef *hfdcan,
    uint32_t RxFifo1ITs)
{
    CAN_Stats_t *stats = NULL;

    if (hfdcan->Instance == FDCAN2)
    {
        stats = &can2_stats;
    }

    FDCAN_Rx_FIFO_Process(
        hfdcan,
        FDCAN_RX_FIFO1,
        RxFifo1ITs,
        stats);
}