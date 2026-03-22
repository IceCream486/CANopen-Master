# CANopen-Master-Lite

`Version 1.0.0`

## 🚀 运行环境
* [x] **FreeRTOS**: 原生支持（推荐）。
* [ ] **Bare-Metal (裸机)**: 暂时未直接适配。若需在裸机环境下使用，建议将相关逻辑（如任务调度和信号量）交由 AI 进行针对性修改。

---

## 🛠️ 快速开始

在 **FreeRTOS** 环境下，使用流程非常简单：
1.  **初始化**：调用 `col_init()`。
2.  **自动运行**：该模块会自动创建必要的任务并内部调用 `col_run()`。
3.  **无需手动创建任务**：模块已处理好任务调度逻辑，开发者无需干预。

---

## 📖 API 使用说明

### 1. 核心与初始化
* `col_status_t col_init(void);`
    * 使用模块前的必选函数，用于创建和初始化必要的系统资源。
* `void col_run(void);`
    * **核心运行函数**。任务创建后每 **1ms** 自动执行一次，**无需手动调用**。

### 2. 节点管理
* `col_status_t col_node_register(uint8_t node_id);`
    * 注册节点。只有注册后的节点报文才会被处理，未注册的节点报文将被忽略。
* `e_nmt_state col_get_node_state(uint8_t node_id);`
    * 获取指定节点的状态（依赖于心跳报文反馈）。

### 3. NMT 与 同步控制
* `col_status_t col_nmt_send(uint8_t node_id, COL_NMT_command_t command);`
    * 发送 NMT 指令。目前未实现 0 节点广播，如有需求可自行扩展。
* `col_status_t col_sync_send(void);`
    * 发送一次同步报文。如需周期性同步，建议在 `col_run` 中添加逻辑。

### 4. PDO 报文传输
* `col_status_t col_rpdo_send(uint8_t node_id, uint8_t rpdo_num, uint8_t *data, uint8_t data_size);`
    * 发送 RPDO。注意：按照标准 `rpdo_num` 最大为 **4**。

### 5. SDO 读写（异步回调）
> **注意**：同一个节点在同一时间只能处理一条 SDO 指令。
* `col_status_t col_sdo_read(uint8_t node_id, uint16_t index, uint8_t sub_index, col_sdo_callback_t cb);`
    * 发送 SDO 读请求，结束后自动触发 `cb`。超时逻辑由模块自动处理。
* `col_status_t col_sdo_write(uint8_t node_id, uint16_t index, uint8_t sub_index, uint8_t *data, uint8_t data_size, col_sdo_callback_t cb);`
    * 发送 SDO 写请求，特性同上。

### 6. 底层接口与回调配置

#### 📥 数据输入
* `void col_receive_from_isr(uint32_t cob_id, uint8_t *data, uint8_t data_size);`
    * **在 CAN 接收中断中使用**。将接收到的原始报文压入处理队列。

#### 📤 需要开发者实现的接口 (Extern)
* `extern int8_t col_send(uint32_t cob_id, uint8_t *data, uint8_t data_size);`
    * **必选**：具体的 CAN 发送实现。建议在发送邮箱满时添加短时等待。
* `extern uint32_t col_get_ms(void);`
    * **必选**：获取系统时间（毫秒）。

#### 🔔 回调函数配置
| 功能          | 设置函数                  | 说明                                |
| :------------ | :------------------------ | :---------------------------------- |
| **心跳超时**  | `col_set_hb_timeout_cb`   | 每个节点私有，不共享。              |
| **TPDO 接收** | `col_set_tpdo_callback`   | 同一节点的所有 PDO 触发同一个函数。 |
| **SDO 超时**  | `col_set_sdo_time_out_cb` | 配置节点的 SDO 超时处理。           |
| **紧急报文**  | `col_set_emcy_cb`         | 配置 EMCY 报文处理。                |

#### ⚙️ 参数配置
* `void col_set_hb_interval(uint8_t node_id, uint16_t interval);`
    * 设置期望的心跳周期（单位：ms）。




