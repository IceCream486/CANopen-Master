/**
 * @file CANOpen_Lite.h
 * @author lx
 * @date 2026-3-10
 * @brief CANOpen stack for embedded systems.
 */
#ifndef __CANOPEN_LITE_H
#define __CANOPEN_LITE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif /* __cplusplus */

typedef enum
{
    COL_OK = 0,
    COL_ERR,
    COL_BUSY,
    COL_ERR_ID,
    COL_ERR_HAL
} col_status_t;

/* max node */
#define COL_MAX_NODE_COUNT 8
/*  rx fifo item size */
#define COL_RX_ITEM_SIZE 20
/* version */
#define COL_VERSION "1.0.0"

/* heart-beat time out callback type */
typedef void (*col_hb_timeout_cb)(void);
/* tpdo callback type (do not block) */
typedef void (*col_tpdo_callback_t)(uint8_t pdo_num, const uint8_t *data, uint8_t len);
/* sdo callback type (do not block) */
typedef void (*col_sdo_callback_t)(uint16_t index, uint8_t sub_index, uint8_t *data, uint8_t data_size, uint32_t abort_code);
/* sdo time out callback type (do not block) */
typedef void (*col_sdo_time_out_cb)(uint16_t index, uint8_t sub_index);
/* emcy message callback type */
typedef void (*col_emcy_cb)(uint16_t error_code, uint8_t error_reg, const uint8_t *vendor_data, uint8_t vendor_data_len);

/* NMT command */
typedef enum
{
    NMT_CMD_START = 0x01,        // set node operation mode (PDO allowed)
    NMT_CMD_STOP = 0x02,         // stop node (only NMT allowed)
    NMT_CMD_ENTER_PRE_OP = 0x80, // set pre-operation mode (PDO not allowed)
    NMT_CMD_RESET_NODE = 0x81,   // reset node
    NMT_CMD_RESET_COMM = 0x82    // reset communication
} COL_NMT_command_t;

/** node state
 * @note: not totally same as COL_NMT_command_t
 */
typedef enum
{
    NMT_STATE_BOOTUP = 0x00,
    NMT_STATE_STOPPED = 0x04,
    NMT_STATE_OPERATIONAL = 0x05,
    NMT_STATE_PRE_OPERATIONAL = 0x7F,
    NMT_STATE_UNKNOWN = 0xFF
} e_nmt_state;

col_status_t col_init(void);
void col_run(void);
col_status_t col_node_register(uint8_t node_id);
col_status_t col_nmt_send(uint8_t node_id, COL_NMT_command_t command);
col_status_t col_sync_send(void);
col_status_t col_rpdo_send(uint8_t node_id, uint8_t rpdo_num, uint8_t *data, uint8_t data_size);
col_status_t col_sdo_read(uint8_t node_id, uint16_t index, uint8_t sub_index, col_sdo_callback_t cb);
col_status_t col_sdo_write(uint8_t node_id, uint16_t index, uint8_t sub_index, uint8_t *data, uint8_t data_size, col_sdo_callback_t cb);
/* call this function in ISR but others can not called form ISR */
void col_receive_from_isr(uint32_t cob_id, uint8_t *data, uint8_t data_size);
/* port function need to be implemented somewhere by user */
extern int8_t col_send(uint32_t cob_id, uint8_t *data, uint8_t data_size);
extern uint32_t col_get_ms(void);
/* other API */
void col_set_hb_timeout_cb(uint8_t node_id, col_hb_timeout_cb cb);
void col_set_tpdo_callback(uint8_t node_id, col_tpdo_callback_t cb);
void col_set_sdo_time_out_cb(uint8_t node_id, col_sdo_time_out_cb cb);
void col_set_emcy_cb(uint8_t node_id, col_emcy_cb cb);
void col_set_hb_interval(uint8_t node_id, uint16_t interval);
e_nmt_state col_get_node_state(uint8_t node_id);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif // __CANOPEN_LITE_H