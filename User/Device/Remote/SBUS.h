#ifndef _SBUS_H_
#define _SBUS_H_

#include "main.h"
#include "Offline_Detector.h"


typedef enum
{
  SBUS_SUCCESS = 0,
  SBUS_INVALID_PARAM = 1,
  SBUS_DATA_LENGTH_ERROR = 2,
  SBUS_STARTBYTE_ERROR = 3,
  SBUS_ENDBYTE_ERROR = 4,
  SBUS_FRAME_LOST = 5,
  SBUS_FAILSAFE_ACTIVE = 6
}SBUS_ERROR_CODE_TypeDef;

#define SBUS_FRAME_LENGTH       25U
#define SBUS_CHANNEL_COUNT      16U
#define SBUS_FLAG_FRAME_LOST    (1U << 2)
#define SBUS_FLAG_FAILSAFE      (1U << 3)


typedef struct
{
  Offline_Check_t offline;
  uint8_t startbyte;
  int16_t CH[SBUS_CHANNEL_COUNT];
  uint8_t flags;
  uint8_t endbyte;
  uint8_t frame_lost;
  uint8_t failsafe_active;
  uint8_t stream_index;
  uint8_t stream_frame[SBUS_FRAME_LENGTH];
  volatile uint32_t valid_frame_count;
  volatile uint32_t error_frame_count;
}SBUS_DATA_typedef;


typedef enum
{
  SBUS_SW_UP=1,
  SBUS_SW_Down,
  SBUS_SW_Cen,
  SBUS_SW_Error,
}SBUS_ChannelState;

typedef enum
{
  SBUS_Channel_1=0,
  SBUS_Channel_2,
  SBUS_Channel_3,
  SBUS_Channel_4,
  SBUS_Channel_5,
  SBUS_Channel_6,
  SBUS_Channel_7,
  SBUS_Channel_8,
  SBUS_Channel_9,
  SBUS_Channel_10,
  SBUS_Channel_11,
  SBUS_Channel_12,
  SBUS_Channel_13,
  SBUS_Channel_14,
  SBUS_Channel_15,
  SBUS_Channel_16,
}SBUS_Channel_t;

SBUS_ERROR_CODE_TypeDef SBUS_decode(uint8_t *raw,  SBUS_DATA_typedef* data,uint8_t len);
void SBUS_Resolved(uint8_t *raw, void *device_ptr, uint16_t size);
uint8_t SBUS_GetSnapshot(const SBUS_DATA_typedef *source, SBUS_DATA_typedef *snapshot);
uint8_t SBUS_IsOnline(const SBUS_DATA_typedef *data, uint32_t timeout_ms);
int16_t SBUS_GetChannelValue( SBUS_DATA_typedef* data, SBUS_Channel_t Channel);
SBUS_ChannelState SBUS_GetChannelState( SBUS_DATA_typedef* data, SBUS_Channel_t Channel);

#endif
