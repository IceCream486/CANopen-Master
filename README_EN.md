# CANopen-Master-Lite

`Version 1.0.0`

## 🚀 Environment
* [x] **FreeRTOS**: Native support (Recommended).
* [ ] **Bare-Metal**: Not supported out-of-the-box. For non-RTOS usage, it is suggested to modify the task scheduling and semaphore logic (AI assistance can be helpful for this migration).

---

## 🛠️ Quick Start

In a **FreeRTOS** environment:
1.  **Initialization**: Call `col_init()`.
2.  **Auto-Run**: The module automatically creates the necessary tasks and invokes `col_run()` internally.
3.  **No Manual Tasking**: There is no need to manually create a dedicated task to run the protocol stack.

---

## 📖 API Reference

### 1. Core & Lifecycle
* `col_status_t col_init(void);`
    * Must be called before using the module to initialize system resources.
* `void col_run(void);`
    * **Core Execution Engine**. Automatically executes every **1ms** after task creation. **Do not call this manually.**

### 2. Node Management
* `col_status_t col_node_register(uint8_t node_id);`
    * Registers a node. Only registered nodes will have their CANopen messages processed; others will be ignored.
* `e_nmt_state col_get_node_state(uint8_t node_id);`
    * Retrieves the current state of a node (dependent on Heartbeat frames).

### 3. NMT & Sync Control
* `col_status_t col_nmt_send(uint8_t node_id, COL_NMT_command_t command);`
    * Sends an NMT command. (Note: Broadcasting to Node 0 is not yet implemented but can be added manually).
* `col_status_t col_sync_send(void);`
    * Sends a single SYNC message. To send SYNC periodically, add the call within the `col_run` loop.

### 4. PDO Communication
* `col_status_t col_rpdo_send(uint8_t node_id, uint8_t rpdo_num, uint8_t *data, uint8_t data_size);`
    * Sends an RPDO. Note: `rpdo_num` is capped at **4** per standard CANopen specifications.

### 5. SDO Read/Write (Asynchronous)
> **Note**: Only one pending SDO operation is allowed per node at any given time.
* `col_status_t col_sdo_read(uint8_t node_id, uint16_t index, uint8_t sub_index, col_sdo_callback_t cb);`
    * Initiates an SDO Read. The `cb` function is triggered upon completion or failure. Timeouts are handled automatically.
* `col_status_t col_sdo_write(uint8_t node_id, uint16_t index, uint8_t sub_index, uint8_t *data, uint8_t data_size, col_sdo_callback_t cb);`
    * Initiates an SDO Write. Same behavior as the Read operation.

### 6. Low-Level Interfaces & Callbacks

#### 📥 Data Input
* `void col_receive_from_isr(uint32_t cob_id, uint8_t *data, uint8_t data_size);`
    * **Use inside the CAN RX Interrupt**. Pushes received frames into the module's processing queue.

#### 📤 Required Extern Implementations
* `extern int8_t col_send(uint32_t cob_id, uint8_t *data, uint8_t data_size);`
    * **Required**: Your hardware-specific CAN transmit implementation. It is recommended to add a short wait-state if the TX mailboxes are full.
* `extern uint32_t col_get_ms(void);`
    * **Required**: Function to return the current system time in milliseconds.

#### 🔔 Callbacks Configuration
| Feature               | Configuration Function    | Description                                            |
| :-------------------- | :------------------------ | :----------------------------------------------------- |
| **Heartbeat Timeout** | `col_set_hb_timeout_cb`   | Node-specific; triggered on heartbeat loss.            |
| **TPDO Reception**    | `col_set_tpdo_callback`   | All TPDOs for a single node trigger the same callback. |
| **SDO Timeout**       | `col_set_sdo_time_out_cb` | Handles SDO response timeouts per node.                |
| **Emergency (EMCY)**  | `col_set_emcy_cb`         | Callback for Emergency messages.                       |

#### ⚙️ Parameter Configuration
* `void col_set_hb_interval(uint8_t node_id, uint16_t interval);`
    * Sets the expected Heartbeat interval (in ms) for a specific node.


