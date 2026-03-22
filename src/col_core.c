#include "CANOpen_Lite.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include <stdint.h>
#include <string.h>

/* col time out ms */
#define COL_SDO_TIMEOUT_MS 1000
/* torrence of time delayed of heart-beat*/
#define COL_HEARTBEAT_MARGIN_MS 200

/* debug */
#define COL_DEBUG_ENABLE 1
#if (COL_DEBUG_ENABLE == 1)
#include "log.h"
#define COL_DEBUG(fmt,...) LOG_DEBUG(fmt, ##__VA_ARGS__)
#else
#define COL_DEBUG(fmt,...)
#endif 

/* receive message struct */
typedef struct
{
    uint8_t data[8];
    uint8_t data_len;
    uint32_t cob_id;
} col_msg_t;

typedef struct
{
    /* --- 1. basic info --- */
    uint8_t node_id;        // node id
    e_nmt_state node_state; // node state
    /* --- 2. SDO manager --- */
    struct
    {
        uint16_t index;
        uint8_t sub_index;
        uint8_t data[4];
        uint8_t data_len;
        uint8_t is_busy;
        uint32_t last_tick;
        col_sdo_callback_t sdo_callback;
        col_sdo_time_out_cb sdo_time_out_cb;
    } sdo_client;
    /* --- 3. PDO manager --- */
    struct
    {
        uint8_t tpdo_data[4][8]; // received from node
        col_tpdo_callback_t tpdo_callback;
    } pdo_manager;
    /* 4. heart-beat and boot-up */
    struct
    {
        uint16_t expected_hb_interval; //  expected node heart-beat interval
        uint32_t last_heartbeat;       // last heart-beat received time
        uint8_t is_alive;              // node is alive
        uint8_t bootup_received;       // boot-up received
        col_hb_timeout_cb hb_timeout_cb;
    } monitor;
    /* 5. EMCY */
    struct
    {
        uint16_t last_err_code; // 最近一次错误代码
        uint8_t error_register; // 0x1001 错误寄存器状态
        uint8_t manufacturer_specific[5];
        col_emcy_cb emcy_callback;
    } emcy_log;
} col_node_t;

/*  node list manager */
static col_node_t node_list[COL_MAX_NODE_COUNT];
static uint8_t node_count = 0;
/* message queue */
static QueueHandle_t col_mes_queue;
/* col task */
static TaskHandle_t col_task_handle;

// static function declaration

/* heart-beat process */
static void col_heartbeat_process(const col_msg_t *msg);

/* tpdo process */
static void col_tpdo_process(const col_msg_t *msg);

/* sdo process */
static void col_sdo_process(const col_msg_t *msg);

/* emcy process */
static void col_emcy_process(const col_msg_t *msg);

/*  message dispatch */
static void col_msg_dispatch(void);

/* fine node */
static col_node_t *col_find_node(uint8_t node_id);

/* check sdo time out */
static void col_sdo_check_timeout(void);

/* check heartbeat time out */
static void col_heartbeat_check_timeout(void);

/* col task */
static void col_task(void *pvParameters);

// public function implementation

/**
 * @brief init canopen stack
 * @note call this function before using col_run
 */
col_status_t col_init(void)
{
    node_count = 0;
    memset(node_list, 0, sizeof(node_list));

    // 2. create a receive queue
    col_mes_queue = xQueueCreate(COL_RX_ITEM_SIZE, sizeof(col_msg_t));

    if (col_mes_queue == NULL)
    {
        return COL_BUSY;
    }
    // task to run col_run
    if (xTaskCreate(col_task, "col_task", 256, NULL, 2, &col_task_handle) != pdPASS)
    {
        return COL_BUSY;
    }
    return COL_OK;
}

/**
 * @brief core function
 * @note suggest call this function in a task
 */
void col_run(void)
{
    // 1. process all message in the queue
    col_msg_dispatch();

    // 2. check time out by 10ms
    static uint32_t last_check_tick = 0;
    uint32_t current_tick = col_get_ms();

    if (current_tick - last_check_tick >= 10)
    {
        last_check_tick = current_tick;
        // check sdo time out
        col_sdo_check_timeout();
        // check heartbeat time out
        col_heartbeat_check_timeout();
    }
}

/**
 * @brief register a node into the array
 * @param node_id  ID (1-127)
 */
col_status_t col_node_register(uint8_t node_id)
{
    // basic check
    if (node_id == 0 || node_id > 127 || node_count >= COL_MAX_NODE_COUNT)
    {
        return COL_ERR_ID;
    }
    // check if the node is already in the array
    for (uint8_t i = 0; i < node_count; i++)
    {
        if (node_list[i].node_id == (uint8_t)node_id)
        {
            return COL_ERR_ID;
        }
    }
    // new node
    col_node_t *new_node = &node_list[node_count];
    memset(new_node, 0, sizeof(col_node_t));
    // basic settings
    new_node->node_id = (uint8_t)node_id;
    new_node->node_state = NMT_STATE_UNKNOWN;
    new_node->monitor.is_alive = 0;
    new_node->sdo_client.is_busy = 0;
    // update
    node_count++;
    return COL_OK;
}

/**
 * @brief send a nmt message to node-id or boardcast
 * @param node_id  ID (1-127)
 * @param command @COL_NMT_command_t
 */
col_status_t col_nmt_send(uint8_t node_id, COL_NMT_command_t command)
{
    if (col_find_node(node_id) == NULL)
        return COL_ERR_ID;
    // perpare data
    uint8_t data[2];
    data[0] = (uint8_t)command;
    data[1] = node_id;
    // send message
    if(col_send(0x000, data, 2) > 0)
        return COL_OK;
    return COL_ERR_HAL;
}

/**
 * @brief send SYNC
 * @note do not need data
 */
col_status_t col_sync_send(void)
{
    if(col_send(0x080, NULL, 0) > 0)
        return COL_OK;
    return COL_ERR_HAL;
}

/**
 * @brief send a rpdo to node
 * @param node_id  ID (1-127)
 * @param rpdo_num 1-4
 * @param data  pointor to the data
 * @param data_size data len
 */
col_status_t col_rpdo_send(uint8_t node_id, uint8_t rpdo_num, uint8_t *data, uint8_t data_size)
{
    if (col_find_node(node_id) == NULL)
        return COL_ERR_ID;
    if (rpdo_num < 1 || rpdo_num > 4 || data_size > 8)
    {
        return COL_ERR;
    }
    // 1. pepare data
    uint32_t cob_id = (0x100 + (rpdo_num * 0x100)) + node_id;
    // 2. send message
    if(col_send(cob_id, data, data_size) > 0)
        return COL_OK;
    return COL_ERR_HAL;
}

/**
 * @brief send a sdo message to node
 * @param node_id  ID (1-127)
 * @param index  index of the object
 * @param sub_index  sub-index of the object
 * @param data  pointor to the data
 * @param data_size data len
 * @param cb  callback function when the sdo message is received
 */
col_status_t col_sdo_read(uint8_t node_id, uint16_t index, uint8_t sub_index, col_sdo_callback_t cb)
{
    /* check params */
    col_node_t *node = col_find_node(node_id);
    if (node == NULL)
        return COL_ERR_ID;
    /* check state */
    if (node->sdo_client.is_busy)
    {
        return COL_BUSY;
    }
    /* update client info */
    node->sdo_client.index = index;
    node->sdo_client.sub_index = sub_index;
    node->sdo_client.sdo_callback = cb;
    node->sdo_client.is_busy = 1;
    node->sdo_client.last_tick = col_get_ms();
    /* prepare message */
    uint8_t data[8] = {0};
    data[0] = 0x40;                           // Initiate Upload Request
    data[1] = (uint8_t)(index & 0xFF);        // Index low byte
    data[2] = (uint8_t)((index >> 8) & 0xFF); // Index high byte
    data[3] = sub_index;                      // Sub-Index

    uint32_t cob_id = 0x600 + node_id;

    if(col_send(cob_id, data, 8) > 0)
        return COL_OK;
    return COL_ERR_HAL;
}

/**
 * @brief send a sdo message to node
 * @param node_id  ID (1-127)
 * @param index  index of the object
 * @param sub_index  sub-index of the object
 * @param data  pointor to the data
 * @param data_size data len
 * @param cb  callback function when the sdo message is received
 */
col_status_t col_sdo_write(uint8_t node_id, uint16_t index, uint8_t sub_index,
                   uint8_t *data, uint8_t data_len, col_sdo_callback_t cb)
{
    /* check params */
    col_node_t *node = col_find_node(node_id);
    if (node == NULL || node->sdo_client.is_busy || data_len > 4)
    {
        return COL_ERR_ID;
    }
    /*  update client info */
    node->sdo_client.index = index;
    node->sdo_client.sub_index = sub_index;
    node->sdo_client.sdo_callback = cb;
    node->sdo_client.is_busy = 1;
    node->sdo_client.last_tick = col_get_ms();

    // prepare message
    uint8_t sdo_frame[8] = {0};

    sdo_frame[0] = 0x23 | ((4 - data_len) << 2) | 0x02;
    sdo_frame[1] = (uint8_t)(index & 0xFF);        // Index low byte
    sdo_frame[2] = (uint8_t)((index >> 8) & 0xFF); // Index high byte
    sdo_frame[3] = sub_index;                      // Sub-Index

    // copy data in LSB
    for (uint8_t i = 0; i < data_len; i++)
    {
        sdo_frame[4 + i] = data[i];
    }
    uint32_t cob_id = 0x600 + node_id;
    if(col_send(cob_id, sdo_frame, 8) > 0)
        return COL_OK;
    return COL_ERR_HAL;
}

/**
 * @brief input a message to the col module
 * @param cob_id  COB-ID
 * @param data  pointor to the data
 * @param data_size data len
 */
void col_receive_from_isr(uint32_t cob_id, uint8_t *data, uint8_t data_size)
{
    // 1. preapare data
    col_msg_t msg;
    msg.cob_id = cob_id;
    memcpy(msg.data, data, data_size);
    msg.data_len = data_size;

    // 2. send to the queue
    xQueueSendFromISR(col_mes_queue, &msg, NULL);
}

void col_set_hb_timeout_cb(uint8_t node_id, col_hb_timeout_cb cb)
{
    col_node_t *node = col_find_node(node_id);
    if (node == NULL)
        return;
    node->monitor.hb_timeout_cb = cb;
}
void col_set_tpdo_callback(uint8_t node_id, col_tpdo_callback_t cb)
{
    col_node_t *node = col_find_node(node_id);
    if (node == NULL)
        return;
    node->pdo_manager.tpdo_callback = cb;
}
void col_set_sdo_time_out_cb(uint8_t node_id, col_sdo_time_out_cb cb)
{
    col_node_t *node = col_find_node(node_id);
    if (node == NULL)
        return;
    node->sdo_client.sdo_time_out_cb = cb;
}
void col_set_emcy_cb(uint8_t node_id, col_emcy_cb cb)
{
    col_node_t *node = col_find_node(node_id);
    if (node == NULL)
        return;
    node->emcy_log.emcy_callback = cb;
}
void col_set_hb_interval(uint8_t node_id, uint16_t interval)
{
    col_node_t *node = col_find_node(node_id);
    if (node == NULL)
        return;
    node->monitor.expected_hb_interval = interval;
}

e_nmt_state col_get_node_state(uint8_t node_id)
{
    col_node_t *node = col_find_node(node_id);
    if (node == NULL)
    {
        return NMT_STATE_UNKNOWN;
    }
    return node->node_state;
}

// static function implementation

/**
 * @brief heart-beat message process (0x700 + NodeID)
 * @param msg pointer to the message
 */
static void col_heartbeat_process(const col_msg_t *msg)
{
    // 1. prase Node-ID
    uint8_t node_id = (uint8_t)(msg->cob_id & 0x7F);

    // 2. check node-id exists
    col_node_t *node = col_find_node(node_id);
    if (node == NULL)
    {
        return;
    }

    // 3. prase NMT state
    uint8_t nmt_state = msg->data[0];

    // 4. update node state
    if (nmt_state == 0x00)
    {
        node->node_state = NMT_STATE_PRE_OPERATIONAL;
    }
    else
    {
        node->node_state = (e_nmt_state)nmt_state;
    }

    // 5. update heart beat time
    node->monitor.last_heartbeat = col_get_ms();
    node->monitor.is_alive = 1;
}

/**
 * @brief: TPDO process
 * @param: msg - received message
 */
static void col_tpdo_process(const col_msg_t *msg)
{
    // parse node-id from the message
    uint8_t node_id = (uint8_t)(msg->cob_id & 0x7F);
    // parse function code from the message
    uint16_t func_code = (uint16_t)(msg->cob_id & 0x780);
    // get the node
    col_node_t *node = col_find_node(node_id);
    if (node == NULL)
        return;
    // save the data to the node
    uint8_t pdo_index = 0;
    switch (func_code)
    {
    case 0x180:
        pdo_index = 0;
        break; // TPDO 1
    case 0x280:
        pdo_index = 1;
        break; // TPDO 2
    case 0x380:
        pdo_index = 2;
        break; // TPDO 3
    case 0x480:
        pdo_index = 3;
        break; // TPDO 4
    default:
        return;
    }
    for (uint8_t i = 0; i < msg->data_len && i < 8; i++)
    {
        node->pdo_manager.tpdo_data[pdo_index][i] = msg->data[i];
    }
    // update the last update time
    if (node->pdo_manager.tpdo_callback != NULL)
    {
        node->pdo_manager.tpdo_callback(pdo_index + 1, msg->data, msg->data_len);
    }
}

/**
 * @brief prase sdo message
 * @param msg pointer to the message
 */
static void col_sdo_process(const col_msg_t *msg)
{
    // 1. prase Node-ID
    uint8_t node_id = (uint8_t)(msg->cob_id & 0x7F);
    COL_DEBUG("node:%u", node_id);
    // 2. check states
    col_node_t *node = col_find_node(node_id);
    if (node == NULL || !node->sdo_client.is_busy)
    {
        return;
    }

    uint8_t cs = msg->data[0];
    uint16_t index = msg->data[1] | (msg->data[2] << 8);
    uint8_t sub_index = msg->data[3];

    // 3. chech index and sub-index match
    if (index != node->sdo_client.index || sub_index != node->sdo_client.sub_index)
    {
        return;
    }

    uint32_t abort_code = 0;
    uint8_t data_len = 0;
    // copy msg data
    uint8_t payload[4] = {0};

    // 4. check result
    if (cs == 0x60)
    {
        /* Write Success */
        abort_code = 0;
        data_len = 0;
    }
    else if ((cs & 0x40) == 0x40)
    {
        /* Read Success - Expedited
         * Bit 0: size specified, Bit 1: expedited
         */
        abort_code = 0;
        // calculate data length
        data_len = 4 - ((cs >> 2) & 0x03);
        memcpy(payload, &msg->data[4], data_len);
    }
    else if (cs == 0x80)
    {
        /* Abort Transfer */
        abort_code = (uint32_t)msg->data[4] | (msg->data[5] << 8) |
                     (msg->data[6] << 16) | (msg->data[7] << 24);
    }

    // 5. callback
    col_sdo_callback_t callback = node->sdo_client.sdo_callback;

    node->sdo_client.is_busy = 0;

    if (callback != NULL)
    {
        callback(index, sub_index, payload, data_len, abort_code);
    }
}

/**
 * @brief emergency message process (EMCY: 0x080 + NodeID)
 * @param msg pointer to the message
 */
static void col_emcy_process(const col_msg_t *msg)
{
    // prase Node-ID
    uint8_t node_id = (uint8_t)(msg->cob_id & 0x7F);
    // check valid
    col_node_t *node = col_find_node(node_id);
    if (node == NULL)
    {
        return;
    }

    // prase Emergency Error Code
    uint16_t error_code = (uint16_t)(msg->data[0] | (msg->data[1] << 8));
    // prase Error Register
    uint8_t error_reg = msg->data[2];
    // update node
    node->emcy_log.last_err_code = error_code;
    node->emcy_log.error_register = error_reg;
    uint8_t vendor_data_len = msg->data_len - 3;

    if (node->emcy_log.emcy_callback != NULL)
    {
        // vendor data
        node->emcy_log.emcy_callback(error_code, error_reg, &msg->data[3], vendor_data_len);
    }
}

/**
 * @brief dispaatch message into its process function
 */
static void col_msg_dispatch(void)
{
    col_msg_t msg;

    // 0. receive from queue
    while (xQueueReceive(col_mes_queue, &msg, 0) == pdTRUE)
    {
        // 1. prase the function code
        uint16_t func_code = msg.cob_id & 0x780;

        if (msg.cob_id == 0x080)
        {
            return;
        }

        // 3. dispatch message
        switch (func_code)
        {
        case 0x080: // EMCY: 0x081 - 0x0FF
            col_emcy_process(&msg);
            break;

        case 0x180: // TPDO 1
        case 0x280: // TPDO 2
        case 0x380: // TPDO 3
        case 0x480: // TPDO 4
            col_tpdo_process(&msg);
            break;

        case 0x580: // SDO Response
            col_sdo_process(&msg);
            break;

        case 0x700: // Heartbeat and Boot-up
            col_heartbeat_process(&msg);
            break;

        default:
            // unknow
            break;
        }
    }
}

static col_node_t *col_find_node(uint8_t node_id)
{
    for (uint8_t i = 0; i < node_count; i++)
    {
        if (node_list[i].node_id == node_id)
        {
            return &node_list[i];
        }
    }
    return NULL;
}

/**
 * @brief check sdo time out
 * @note if time out reset the sdo state
 */
static void col_sdo_check_timeout(void)
{
    uint32_t current_tick = col_get_ms();

    for (uint8_t i = 0; i < node_count; i++)
    {
        col_node_t *node = &node_list[i];

        // 1. only deal with the busy
        if (node->sdo_client.is_busy)
        {

            // 2. calculate time
            if ((current_tick - node->sdo_client.last_tick) >= COL_SDO_TIMEOUT_MS)
            {

                // 3. prepare time out sdo message info
                uint16_t timeout_index = node->sdo_client.index;
                uint8_t timeout_sub = node->sdo_client.sub_index;
                col_sdo_time_out_cb timeout_cb = node->sdo_client.sdo_time_out_cb;

                // 4. reset the state
                node->sdo_client.is_busy = 0;

                // 5. call the time out callback function
                if (timeout_cb != NULL)
                {
                    timeout_cb(timeout_index, timeout_sub);
                }
            }
        }
    }
}

/**
 * @brief check heartbeat time out
 * @note if time out reset the node state to unknown
 */
static void col_heartbeat_check_timeout(void)
{
    uint32_t current_tick = col_get_ms();

    for (uint8_t i = 0; i < node_count; i++)
    {
        col_node_t *node = &node_list[i];
        /* do not check heart-beat time out */
        if (node->monitor.expected_hb_interval == 0)
            continue;
        if (node->monitor.is_alive)
        {
            uint32_t allowed_interval = (node->monitor.expected_hb_interval + COL_HEARTBEAT_MARGIN_MS);

            if ((current_tick - node->monitor.last_heartbeat) > allowed_interval)
            {

                node->monitor.is_alive = 0;
                node->node_state = NMT_STATE_UNKNOWN;

                col_hb_timeout_cb timeout_cb = node->monitor.hb_timeout_cb;
                if (timeout_cb != NULL)
                {
                    timeout_cb();
                }
            }
        }
    }
}


static void col_task(void *pvParameters)
{
    while (1)
    {
        col_run();
        vTaskDelay(1);
    }
}


