#include "SBUS.h"
#include <string.h>

static uint8_t SBUS_IsKnownEndByte(uint8_t endbyte)
{
  return (uint8_t)(
      (endbyte == 0x00U) ||
      (endbyte == 0x04U) ||
      (endbyte == 0x14U) ||
      (endbyte == 0x24U) ||
      (endbyte == 0x34U));
}

SBUS_ERROR_CODE_TypeDef SBUS_decode(uint8_t* raw, SBUS_DATA_typedef* data, uint8_t len)
{
  if ((raw == NULL) || (data == NULL)) {
    return SBUS_INVALID_PARAM;
  }

  if (len != SBUS_FRAME_LENGTH) {
    return SBUS_DATA_LENGTH_ERROR;
  }

  data->startbyte = raw[0];

  if (data->startbyte != 0x0FU)
  {
    return SBUS_STARTBYTE_ERROR;
  }

  data->CH[0] = (raw[1] | (int16_t)raw[2] << 8) & 0x7FF;
  data->CH[1] = (raw[2] >> 3 | (int16_t)raw[3] << 5) & 0x7FF;
  data->CH[2] = (raw[3] >> 6 | (int16_t)raw[4] << 2 | (int16_t)raw[5] << 10) & 0x7FF;
  data->CH[3] = (raw[5] >> 1 | (int16_t)raw[6] << 7) & 0x7FF;
  data->CH[4] = (raw[6] >> 4 | (int16_t)raw[7] << 4) & 0x7FF;
  data->CH[5] = (raw[7] >> 7 | (int16_t)raw[8] << 1 | (int16_t)raw[9] << 9) & 0x7FF;
  data->CH[6] = (raw[9] >> 2 | (int16_t)raw[10] << 6) & 0x7FF;
  data->CH[7] = (raw[10] >> 5 | (int16_t)raw[11] << 3) & 0x7FF;

  data->CH[8] = (raw[12] | (int16_t)raw[13] << 8) & 0x7FF;
  data->CH[9] = (raw[13] >> 3 | (int16_t)raw[14] << 5) & 0x7FF;
  data->CH[10] = (raw[14] >> 6 | (int16_t)raw[15] << 2 | (int16_t)raw[16] << 10) & 0x7FF;
  data->CH[11] = (raw[16] >> 1 | (int16_t)raw[17] << 7) & 0x7FF;
  data->CH[12] = (raw[17] >> 4 | (int16_t)raw[18] << 4) & 0x7FF;
  data->CH[13] = (raw[18] >> 7 | (int16_t)raw[19] << 1 | (int16_t)raw[20] << 9) & 0x7FF;
  data->CH[14] = (raw[20] >> 2 | (int16_t)raw[21] << 6) & 0x7FF;
  data->CH[15] = (raw[21] >> 5 | (int16_t)raw[22] << 3) & 0x7FF;

  for (uint8_t i = 0; i < SBUS_CHANNEL_COUNT; i++)
  {
    data->CH[i] -= 1024;
  }

  data->flags = raw[23];
  data->endbyte = raw[24];
  data->frame_lost =
      ((data->flags & SBUS_FLAG_FRAME_LOST) != 0U) ? 1U : 0U;
  data->failsafe_active =
      ((data->flags & SBUS_FLAG_FAILSAFE) != 0U) ? 1U : 0U;

  if (SBUS_IsKnownEndByte(data->endbyte) == 0U)
  {
    return SBUS_ENDBYTE_ERROR;
  }

  if (data->failsafe_active != 0U)
  {
    return SBUS_FAILSAFE_ACTIVE;
  }

  if (data->frame_lost != 0U)
  {
    return SBUS_FRAME_LOST;
  }

  return SBUS_SUCCESS;
}

static void SBUS_CommitFrame(
    SBUS_DATA_typedef *destination,
    const SBUS_DATA_typedef *decoded,
    SBUS_ERROR_CODE_TypeDef result)
{
  destination->startbyte = decoded->startbyte;
  memcpy(destination->CH, decoded->CH, sizeof(destination->CH));
  destination->flags = decoded->flags;
  destination->endbyte = decoded->endbyte;
  destination->frame_lost = decoded->frame_lost;
  destination->failsafe_active = decoded->failsafe_active;

  if (result == SBUS_SUCCESS)
  {
    destination->offline.last_feed_tick = HAL_GetTick();
    destination->offline.is_online = true;
    destination->valid_frame_count++;
  }
  else
  {
    destination->error_frame_count++;
    if ((result == SBUS_FRAME_LOST) ||
        (result == SBUS_FAILSAFE_ACTIVE))
    {
      destination->offline.is_online = false;
    }
  }
}

static void SBUS_Resynchronize(SBUS_DATA_typedef *data)
{
  uint8_t new_start = SBUS_FRAME_LENGTH;

  for (uint8_t i = 1U; i < SBUS_FRAME_LENGTH; i++)
  {
    if (data->stream_frame[i] == 0x0FU)
    {
      new_start = i;
      break;
    }
  }

  if (new_start < SBUS_FRAME_LENGTH)
  {
    const uint8_t remaining =
        (uint8_t)(SBUS_FRAME_LENGTH - new_start);
    memmove(
        data->stream_frame,
        &data->stream_frame[new_start],
        remaining);
    data->stream_index = remaining;
  }
  else
  {
    data->stream_index = 0U;
  }
}

/**
 * @brief 接收任意长度的 UART DMA 新增数据，并按 25 字节 S.BUS 帧重组。
 */
void SBUS_Resolved(uint8_t *raw, void *device_ptr, uint16_t size)
{
  SBUS_DATA_typedef *data = (SBUS_DATA_typedef *)device_ptr;

  if ((raw == NULL) || (data == NULL) || (size == 0U))
  {
    return;
  }

  for (uint16_t i = 0U; i < size; i++)
  {
    const uint8_t byte = raw[i];

    if ((data->stream_index == 0U) && (byte != 0x0FU))
    {
      continue;
    }

    data->stream_frame[data->stream_index++] = byte;

    if (data->stream_index == SBUS_FRAME_LENGTH)
    {
      SBUS_DATA_typedef decoded = {0};
      const SBUS_ERROR_CODE_TypeDef result =
          SBUS_decode(data->stream_frame, &decoded, SBUS_FRAME_LENGTH);

      SBUS_CommitFrame(data, &decoded, result);

      if ((result == SBUS_STARTBYTE_ERROR) ||
          (result == SBUS_ENDBYTE_ERROR))
      {
        SBUS_Resynchronize(data);
      }
      else
      {
        data->stream_index = 0U;
      }
    }
  }
}

uint8_t SBUS_GetSnapshot(
    const SBUS_DATA_typedef *source,
    SBUS_DATA_typedef *snapshot)
{
  if ((source == NULL) || (snapshot == NULL))
  {
    return 0U;
  }

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  memcpy(snapshot, source, sizeof(*snapshot));
  __set_PRIMASK(primask);
  return 1U;
}

uint8_t SBUS_IsOnline(const SBUS_DATA_typedef *data, uint32_t timeout_ms)
{
  if ((data == NULL) ||
      (data->valid_frame_count == 0U) ||
      (data->frame_lost != 0U) ||
      (data->failsafe_active != 0U))
  {
    return 0U;
  }

  return ((HAL_GetTick() - data->offline.last_feed_tick) <= timeout_ms) ?
      1U : 0U;
}

int16_t SBUS_GetChannelValue(SBUS_DATA_typedef* data, SBUS_Channel_t Channel)
{
  if (data == NULL || Channel >= SBUS_CHANNEL_COUNT)
  {
    return 0;
  }
  return data->CH[Channel];
}

SBUS_ChannelState SBUS_GetChannelState(SBUS_DATA_typedef* data, SBUS_Channel_t Channel)
{
  if (data == NULL || Channel >= SBUS_CHANNEL_COUNT)
  {
    return SBUS_SW_Error;
  }

  if (data->CH[Channel] > 500)
  {
    return SBUS_SW_Down;
  }

  else if (data->CH[Channel] < -500)
  {
    return SBUS_SW_UP;
  }

  else
  {
    return SBUS_SW_Cen;
  }

}
