// UART1 loopback integration tests.
// By default UART1 TX is looped back to RX inside the chip, so no jumper is
// needed. Set TEST_UART_INTERNAL_LOOPBACK to 0 to test the real pins with a
// wire from COMM_UART_TX_PIN to COMM_UART_RX_PIN.
// UART0 remains dedicated to the ESP-IDF / Unity console.

#include "unity.h"

#include "comms_protocol.h"
#include "comms_handler.h"
#include "comms_serial.h"
#include "config.h"
#include "robot_state.h"
#include "task_comms.h"

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define COMMS_TASK_STACK_SIZE 4096
#define COMMS_TASK_PRIORITY   5
#define TEST_RX_TIMEOUT_MS   1500
#define TEST_UART_INTERNAL_LOOPBACK 1

static TaskHandle_t s_comms_task = NULL;
static bool s_comms_started = false;

// Test-only packet counter. The linker option --wrap=comm_serial_receive (see
// CMakeLists.txt) routes every call, including those from task_comms, through
// this wrapper, so the firmware needs no extra function.
bool __real_comm_serial_receive(CommPacket *out);

static volatile uint32_t s_rx_count[256];

bool __wrap_comm_serial_receive(CommPacket *out)
{
    bool received = __real_comm_serial_receive(out);
    if (received) s_rx_count[out->msg_type]++;
    return received;
}

static uint32_t rx_count(uint8_t msg_type)
{
    return s_rx_count[msg_type];
}

static bool comms_start_once(void)
{
    if (s_comms_started) {
        return s_comms_task != NULL && eTaskGetState(s_comms_task) != eDeleted;
    }

    // Looped-back telemetry reaches the handler as "Unknown MsgType". Hide
    // those warnings so they do not flood the console and slow the task.
    esp_log_level_set("COMMS_HANDLER", ESP_LOG_ERROR);

    robot_state_init();
    comm_serial_init();
#if TEST_UART_INTERNAL_LOOPBACK
    if (uart_set_loop_back(COMM_UART_PORT, true) != ESP_OK) return false;
#endif

    // Same core as the test task, with a higher priority: whenever test code
    // runs, the comms task is blocked, so TC16 can suspend it safely.
    BaseType_t created = xTaskCreatePinnedToCore(task_comms, "task_comms_test",
                                                 COMMS_TASK_STACK_SIZE, NULL,
                                                 COMMS_TASK_PRIORITY, &s_comms_task,
                                                 xPortGetCoreID());
    if (created != pdPASS || s_comms_task == NULL) return false;

    s_comms_started = true;
    vTaskDelay(pdMS_TO_TICKS(100));
    return true;
}

static bool comms_task_is_alive(void)
{
    return s_comms_task != NULL && eTaskGetState(s_comms_task) != eDeleted;
}

static bool wait_for_command_sequence(uint32_t sequence, uint32_t timeout_ms)
{
    TickType_t start = xTaskGetTickCount();
    TickType_t timeout = pdMS_TO_TICKS(timeout_ms);
    do {
        robot_state_t state;
        robot_state_get(&state);
        if (state.motor.last_applied_cmd_sequence == sequence) return true;
        vTaskDelay(pdMS_TO_TICKS(5));
    } while ((xTaskGetTickCount() - start) < timeout);
    return false;
}

static bool wait_for_rx_count(uint8_t msg_type, uint32_t previous,
                              uint32_t timeout_ms)
{
    TickType_t start = xTaskGetTickCount();
    TickType_t timeout = pdMS_TO_TICKS(timeout_ms);
    do {
        if (rx_count(msg_type) > previous) return true;
        vTaskDelay(pdMS_TO_TICKS(5));
    } while ((xTaskGetTickCount() - start) < timeout);
    return false;
}

static bool command_values_match(uint32_t sequence, float left, float right,
                                 bool enabled)
{
    robot_state_t state;
    robot_state_get(&state);
    return state.motor.last_applied_cmd_sequence == sequence &&
           fabsf(state.cmd_vel_left - left) <= 0.0001f &&
           fabsf(state.cmd_vel_right - right) <= 0.0001f &&
           state.enable_drive == enabled;
}

// Build a wire-format packet and send it through UART1 TX. The physical jumper
// returns those bytes through UART1 RX, where task_comms consumes them using
// the normal driver/event-queue/COBS/CRC/handler path.
static size_t encode_wire_packet(uint8_t msg_type, const uint8_t *payload,
                                 uint8_t payload_len, uint8_t version,
                                 bool corrupt_crc, uint8_t *encoded,
                                 size_t encoded_capacity)
{
    uint8_t raw[5 + COMM_MAX_PAYLOAD] = {0};
    uint8_t crc_input[3 + COMM_MAX_PAYLOAD] = {0};
    if (payload_len > COMM_MAX_PAYLOAD || encoded_capacity < 2) return 0;

    raw[0] = version;
    raw[1] = msg_type;
    raw[2] = payload_len;
    if (payload_len && payload) memcpy(&raw[3], payload, payload_len);

    crc_input[0] = version;
    crc_input[1] = msg_type;
    crc_input[2] = payload_len;
    if (payload_len && payload) memcpy(&crc_input[3], payload, payload_len);
    uint16_t crc = comm_crc16(crc_input, (uint8_t)(3 + payload_len));
    if (corrupt_crc) crc ^= 0x0001;

    raw[3 + payload_len] = (uint8_t)(crc >> 8);
    raw[4 + payload_len] = (uint8_t)crc;

    size_t encoded_len = cobsEncode(raw, (size_t)(5 + payload_len), encoded);
    if (encoded_len == 0 || encoded_len >= encoded_capacity) return 0;
    encoded[encoded_len++] = COMM_END_BYTE;
    return encoded_len;
}

static bool send_wire_packet(uint8_t msg_type, const uint8_t *payload,
                             uint8_t payload_len, uint8_t version,
                             bool corrupt_crc)
{
    uint8_t encoded[7 + COMM_MAX_PAYLOAD] = {0};
    size_t encoded_len = encode_wire_packet(msg_type, payload, payload_len,
                                            version, corrupt_crc, encoded,
                                            sizeof(encoded));
    if (encoded_len == 0) return false;
    int written = uart_write_bytes(COMM_UART_PORT, (const char *)encoded,
                                   encoded_len);
    if (written != (int)encoded_len) return false;
    return uart_wait_tx_done(COMM_UART_PORT, pdMS_TO_TICKS(250)) == ESP_OK;
}

static bool send_drive_command(uint32_t sequence, float left, float right,
                               uint8_t flags)
{
    PayloadCmdVelocity cmd = {
        .sequence = sequence,
        .left_velocity = left,
        .right_velocity = right,
        .drive_flags = flags,
    };
    return send_wire_packet(CMD_DRIVE, (const uint8_t *)&cmd, sizeof(cmd),
                            COMM_VERSION, false);
}

// Proves the RX path still works, not merely that the task exists.
static bool command_path_works(uint32_t sequence)
{
    return send_drive_command(sequence, 0.1f, 0.1f, 1) &&
           wait_for_command_sequence(sequence, TEST_RX_TIMEOUT_MS);
}

static bool inject_uart_event(uart_event_type_t event_type)
{
    QueueHandle_t queue = comm_serial_get_event_queue();
    if (queue == NULL) return false;
    uart_event_t event = {0};
    event.type = event_type;
    return xQueueSend(queue, &event, pdMS_TO_TICKS(100)) == pdTRUE;
}

// TC01-TC02: lifecycle and idle behaviour.
TEST_CASE("TC01 communication task initialises and starts", "[comms][task]")
{
    TEST_ASSERT_TRUE_MESSAGE(comms_start_once(), "UART1/task initialisation failed");
    TEST_ASSERT_NOT_NULL(s_comms_task);
    TEST_ASSERT_TRUE(comms_task_is_alive());
    TEST_ASSERT_NOT_NULL(comm_serial_get_event_queue());
}

TEST_CASE("TC02 communication task remains alive", "[comms][task]")
{
    TEST_ASSERT_TRUE(comms_start_once());
    vTaskDelay(pdMS_TO_TICKS(300));
    TEST_ASSERT_TRUE(comms_task_is_alive());
}

// TC03-TC06: command path over the actual UART1 pins.
TEST_CASE("TC03 valid drive command traverses UART1 loopback", "[comms][rx][loopback]")
{
    TEST_ASSERT_TRUE(comms_start_once());
    TEST_ASSERT_TRUE(send_drive_command(0xC003, 0.42f, -0.31f, 1));
    TEST_ASSERT_TRUE_MESSAGE(wait_for_command_sequence(0xC003, TEST_RX_TIMEOUT_MS),
                             "Drive command did not return through UART1 loopback");
    TEST_ASSERT_TRUE(command_values_match(0xC003, 0.42f, -0.31f, true));
    TEST_ASSERT_TRUE(robot_state_get_cmd_fresh());
}

TEST_CASE("TC04 invalid drive payload length is ignored", "[comms][rx][validation]")
{
    TEST_ASSERT_TRUE(comms_start_once());
    robot_state_t before, after;
    robot_state_get(&before);
    const uint8_t bad_payload[] = {0x11, 0x22, 0x33};
    TEST_ASSERT_TRUE(send_wire_packet(CMD_DRIVE, bad_payload, sizeof(bad_payload),
                                      COMM_VERSION, false));
    vTaskDelay(pdMS_TO_TICKS(100));
    robot_state_get(&after);
    TEST_ASSERT_EQUAL_UINT32(before.motor.last_applied_cmd_sequence,
                             after.motor.last_applied_cmd_sequence);
}

TEST_CASE("TC05 PING request is received over UART1 loopback", "[comms][rx][tx]")
{
    TEST_ASSERT_TRUE(comms_start_once());
    uint32_t pong_count = rx_count(PONG);
    TEST_ASSERT_TRUE(send_wire_packet(PING, NULL, 0, COMM_VERSION, false));
    TEST_ASSERT_TRUE_MESSAGE(wait_for_rx_count(PONG, pong_count, TEST_RX_TIMEOUT_MS),
                             "PONG response did not return through UART1 loopback");
    TEST_ASSERT_TRUE(comms_task_is_alive());
}

TEST_CASE("TC06 unknown message type does not stop communication task",
          "[comms][rx][recovery]")
{
    TEST_ASSERT_TRUE(comms_start_once());
    TEST_ASSERT_TRUE(send_wire_packet(0x7F, NULL, 0, COMM_VERSION, false));
    vTaskDelay(pdMS_TO_TICKS(100));
    TEST_ASSERT_TRUE(comms_task_is_alive());
    TEST_ASSERT_TRUE(command_path_works(0xC006));
}

// Counts telemetry frames over one window, using the measured duration.
typedef struct {
    uint32_t imu, odom, gripper;
    uint32_t elapsed_ms;
} telemetry_counts_t;

static telemetry_counts_t count_telemetry(uint32_t window_ms)
{
    uint32_t imu = rx_count(FBK_IMU);
    uint32_t odom = rx_count(FBK_DRIVE);
    uint32_t gripper = rx_count(FBK_GRIPPER);
    TickType_t start = xTaskGetTickCount();

    vTaskDelay(pdMS_TO_TICKS(window_ms));

    telemetry_counts_t c = {
        .imu = rx_count(FBK_IMU) - imu,
        .odom = rx_count(FBK_DRIVE) - odom,
        .gripper = rx_count(FBK_GRIPPER) - gripper,
        .elapsed_ms = pdTICKS_TO_MS(xTaskGetTickCount() - start),
    };
    return c;
}

static void print_rate(const char *name, uint32_t frames, uint32_t elapsed_ms,
                       uint32_t period_ms)
{
    printf("  %-8s %lu frames in %lu ms (expected ~%lu), "
           "average period %.2f ms (nominal %lu)\n",
           name, (unsigned long)frames, (unsigned long)elapsed_ms,
           (unsigned long)(elapsed_ms / period_ms),
           frames ? (double)elapsed_ms / frames : 0.0,
           (unsigned long)period_ms);
}

// TC07-TC10: task remains operational while its independent telemetry
// deadlines continue to elapse. UART1 TX is physically looped back to RX.
TEST_CASE("TC07 IMU telemetry scheduling does not stop the task", "[comms][telemetry]")
{
    TEST_ASSERT_TRUE(comms_start_once());
    telemetry_counts_t c = count_telemetry(1200);
    print_rate("IMU", c.imu, c.elapsed_ms, IMU_PERIOD_MS);
    TEST_ASSERT_TRUE(comms_task_is_alive());
    TEST_ASSERT_TRUE_MESSAGE(c.imu >= 70,
                             "Too few IMU telemetry frames returned over loopback");
}

TEST_CASE("TC08 odometry telemetry scheduling does not stop the task", "[comms][telemetry]")
{
    TEST_ASSERT_TRUE(comms_start_once());
    telemetry_counts_t c = count_telemetry(1200);
    print_rate("Odometry", c.odom, c.elapsed_ms, ODOM_PERIOD_MS);
    TEST_ASSERT_TRUE(comms_task_is_alive());
    TEST_ASSERT_TRUE_MESSAGE(c.odom >= 35,
                             "Too few odometry telemetry frames returned over loopback");
}

TEST_CASE("TC09 gripper telemetry scheduling does not stop the task", "[comms][telemetry]")
{
    TEST_ASSERT_TRUE(comms_start_once());
    telemetry_counts_t c = count_telemetry(1600);
    print_rate("Gripper", c.gripper, c.elapsed_ms, GRIPPER_PERIOD_MS);
    TEST_ASSERT_TRUE(comms_task_is_alive());
    TEST_ASSERT_TRUE_MESSAGE(c.gripper >= 15,
                             "Too few gripper telemetry frames returned over loopback");
}

TEST_CASE("TC10 telemetry deadlines operate independently", "[comms][telemetry]")
{
    TEST_ASSERT_TRUE(comms_start_once());
    telemetry_counts_t c = count_telemetry(1600);
    print_rate("IMU", c.imu, c.elapsed_ms, IMU_PERIOD_MS);
    print_rate("Odometry", c.odom, c.elapsed_ms, ODOM_PERIOD_MS);
    print_rate("Gripper", c.gripper, c.elapsed_ms, GRIPPER_PERIOD_MS);
    TEST_ASSERT_TRUE(comms_task_is_alive());
    TEST_ASSERT_TRUE(c.imu >= 70);
    TEST_ASSERT_TRUE(c.odom >= 35);
    TEST_ASSERT_TRUE(c.gripper >= 15);
}

// TC11-TC12 exercise explicit UART error-event branches. These enqueue event
// values in the real driver event queue; they do not force peripheral overflow.
TEST_CASE("TC11 task handles UART FIFO overflow event", "[comms][uart][recovery]")
{
    TEST_ASSERT_TRUE(comms_start_once());
    TEST_ASSERT_TRUE(inject_uart_event(UART_FIFO_OVF));
    vTaskDelay(pdMS_TO_TICKS(150));
    TEST_ASSERT_TRUE(comms_task_is_alive());
    TEST_ASSERT_TRUE(command_path_works(0xC011));
}

TEST_CASE("TC12 task handles UART buffer-full event", "[comms][uart][recovery]")
{
    TEST_ASSERT_TRUE(comms_start_once());
    TEST_ASSERT_TRUE(inject_uart_event(UART_BUFFER_FULL));
    vTaskDelay(pdMS_TO_TICKS(150));
    TEST_ASSERT_TRUE(comms_task_is_alive());
    TEST_ASSERT_TRUE(command_path_works(0xC012));
}

// TC13-TC16: malformed, fragmented, and sustained RX traffic.
TEST_CASE("TC13 corrupted CRC and unsupported version are rejected",
          "[comms][rx][validation]")
{
    TEST_ASSERT_TRUE(comms_start_once());
    robot_state_t before, after;
    robot_state_get(&before);
    PayloadCmdVelocity cmd = {.sequence = 0xC013, .left_velocity = 0.9f,
                              .right_velocity = 0.9f, .drive_flags = 1};
    TEST_ASSERT_TRUE(send_wire_packet(CMD_DRIVE, (uint8_t *)&cmd, sizeof(cmd),
                                      COMM_VERSION, true));
    TEST_ASSERT_TRUE(send_wire_packet(CMD_DRIVE, (uint8_t *)&cmd, sizeof(cmd),
                                      0x7E, false));
    vTaskDelay(pdMS_TO_TICKS(150));
    robot_state_get(&after);
    TEST_ASSERT_EQUAL_UINT32(before.motor.last_applied_cmd_sequence,
                             after.motor.last_applied_cmd_sequence);
}

TEST_CASE("TC14 task remains responsive under sustained invalid RX traffic",
          "[comms][rx][stress]")
{
    TEST_ASSERT_TRUE(comms_start_once());
    for (unsigned i = 0; i < 80; ++i) {
        TEST_ASSERT_TRUE(send_wire_packet(CMD_GRIPPER, NULL, 0, 0x7E, false));
    }
    vTaskDelay(pdMS_TO_TICKS(300));
    TEST_ASSERT_TRUE(comms_task_is_alive());
    TEST_ASSERT_TRUE(command_path_works(0xC014));
}

TEST_CASE("TC15 task recovers after a large invalid-frame burst",
          "[comms][rx][stress]")
{
    TEST_ASSERT_TRUE(comms_start_once());
    for (unsigned i = 0; i < 300; ++i) {
        TEST_ASSERT_TRUE(send_wire_packet(CMD_GRIPPER, NULL, 0, 0x7E, false));
    }
    vTaskDelay(pdMS_TO_TICKS(400));
    TEST_ASSERT_TRUE(comms_task_is_alive());
    TEST_ASSERT_TRUE(command_path_works(0xC015));
}

TEST_CASE("TC16 fragmented frame is accumulated across UART reads",
          "[comms][rx][framing]")
{
    TEST_ASSERT_TRUE(comms_start_once());
    PayloadCmdVelocity cmd = {.sequence = 0xC016, .left_velocity = 0.16f,
                              .right_velocity = -0.16f, .drive_flags = 1};
    uint8_t raw[5 + sizeof(cmd)] = {COMM_VERSION, CMD_DRIVE, sizeof(cmd)};
    memcpy(&raw[3], &cmd, sizeof(cmd));
    uint8_t crc_input[3 + sizeof(cmd)] = {COMM_VERSION, CMD_DRIVE, sizeof(cmd)};
    memcpy(&crc_input[3], &cmd, sizeof(cmd));
    uint16_t crc = comm_crc16(crc_input, sizeof(crc_input));
    raw[3 + sizeof(cmd)] = (uint8_t)(crc >> 8);
    raw[4 + sizeof(cmd)] = (uint8_t)crc;
    uint8_t encoded[7 + sizeof(cmd)] = {0};
    size_t n = cobsEncode(raw, sizeof(raw), encoded);
    TEST_ASSERT_TRUE(n > 2);
    encoded[n++] = COMM_END_BYTE;
    size_t split = n / 2;

    // Telemetry shares UART1 TX, so its frames would land between the two
    // halves. Stop the task and drive the production receiver from here.
    vTaskSuspend(s_comms_task);
    CommPacket pkt;
    uart_wait_tx_done(COMM_UART_PORT, pdMS_TO_TICKS(250));
    vTaskDelay(pdMS_TO_TICKS(30));
    while (comm_serial_receive(&pkt)) {}   // drain looped-back telemetry

    int first = uart_write_bytes(COMM_UART_PORT, (const char *)encoded, split);
    uart_wait_tx_done(COMM_UART_PORT, pdMS_TO_TICKS(250));
    vTaskDelay(pdMS_TO_TICKS(40));
    bool early = comm_serial_receive(&pkt);

    int second = uart_write_bytes(COMM_UART_PORT, (const char *)&encoded[split],
                                  n - split);
    uart_wait_tx_done(COMM_UART_PORT, pdMS_TO_TICKS(250));
    vTaskDelay(pdMS_TO_TICKS(40));
    bool complete = comm_serial_receive(&pkt);

    // Resume before asserting, so a failure cannot leave the task suspended.
    vTaskResume(s_comms_task);

    TEST_ASSERT_EQUAL((int)split, first);
    TEST_ASSERT_EQUAL((int)(n - split), second);
    TEST_ASSERT_FALSE_MESSAGE(early, "Half a frame was accepted as a packet");
    TEST_ASSERT_TRUE_MESSAGE(complete, "Fragmented frame was not reassembled");
    comm_handler_process(&pkt);
    TEST_ASSERT_TRUE(command_values_match(0xC016, 0.16f, -0.16f, true));
}

TEST_CASE("TC17 two valid packets in one UART burst are both processed",
          "[comms][rx][framing]")
{
    TEST_ASSERT_TRUE(comms_start_once());
    PayloadCmdVelocity first = {.sequence = 0xC170, .left_velocity = 0.10f,
                                .right_velocity = 0.20f, .drive_flags = 1};
    PayloadCmdVelocity second = {.sequence = 0xC171, .left_velocity = 0.42f,
                                 .right_velocity = -0.31f, .drive_flags = 1};
    uint8_t burst[2 * (7 + sizeof(PayloadCmdVelocity))] = {0};
    size_t first_len = encode_wire_packet(CMD_DRIVE, (uint8_t *)&first,
                                          sizeof(first), COMM_VERSION, false,
                                          burst, sizeof(burst));
    TEST_ASSERT_TRUE(first_len > 0);
    size_t second_len = encode_wire_packet(CMD_DRIVE, (uint8_t *)&second,
                                           sizeof(second), COMM_VERSION, false,
                                           &burst[first_len], sizeof(burst) - first_len);
    TEST_ASSERT_TRUE(second_len > 0);
    size_t burst_len = first_len + second_len;
    TEST_ASSERT_EQUAL((int)burst_len,
        uart_write_bytes(COMM_UART_PORT, (const char *)burst, burst_len));
    TEST_ASSERT_EQUAL(ESP_OK, uart_wait_tx_done(COMM_UART_PORT, pdMS_TO_TICKS(250)));
    TEST_ASSERT_TRUE_MESSAGE(wait_for_command_sequence(0xC171, TEST_RX_TIMEOUT_MS),
                             "Second packet in the same UART burst was not processed");
    TEST_ASSERT_TRUE(command_values_match(0xC171, 0.42f, -0.31f, true));
}


// TC18-TC19: does a continuous command stream at the maximum real rate hold up
// telemetry?
#define COMMAND_PERIOD_MS      20     // 50 Hz
#define FLOOD_WARMUP_MS        200
#define FLOOD_WINDOW_MS        2000

typedef struct {
    uint8_t msg_type;
    telemetry_counts_t telemetry;
    uint32_t sent, processed;
    volatile bool done;
} flood_t;

static flood_t s_flood;

// Runs on the other core, so a busy comms task cannot stop the flood or the
// measurement. It always stops by itself.
static void flood_task(void *arg)
{
    flood_t *f = arg;
    const PayloadCmdVelocity cmd = {.sequence = 0xF100};
    uint8_t frame[7 + sizeof(cmd)];
    size_t len = encode_wire_packet(f->msg_type, (const uint8_t *)&cmd,
                                    sizeof(cmd), COMM_VERSION, false,
                                    frame, sizeof(frame));

    uint32_t imu = 0, odom = 0, gripper = 0, processed = 0, sent = 0;
    bool measuring = false;
    TickType_t start = xTaskGetTickCount();
    TickType_t wake = start;
    TickType_t window_start = start;

    while (true) {
        TickType_t now = xTaskGetTickCount();
        if (!measuring && now - start >= pdMS_TO_TICKS(FLOOD_WARMUP_MS)) {
            measuring = true;
            window_start = now;
            imu = rx_count(FBK_IMU);
            odom = rx_count(FBK_DRIVE);
            gripper = rx_count(FBK_GRIPPER);
            processed = rx_count(f->msg_type);
            sent = 0;
        }
        if (measuring && now - window_start >= pdMS_TO_TICKS(FLOOD_WINDOW_MS)) break;

        if (uart_write_bytes(COMM_UART_PORT, (const char *)frame, len) == (int)len) sent++;
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(COMMAND_PERIOD_MS));
    }

    // FBK_GRIPPER differs from the CMD_GRIPPER type used by the flood.
    f->telemetry.imu = rx_count(FBK_IMU) - imu;
    f->telemetry.odom = rx_count(FBK_DRIVE) - odom;
    f->telemetry.gripper = rx_count(FBK_GRIPPER) - gripper;
    f->telemetry.elapsed_ms = pdTICKS_TO_MS(xTaskGetTickCount() - window_start);
    f->processed = rx_count(f->msg_type) - processed;
    f->sent = sent;
    f->done = true;
    vTaskDelete(NULL);
}

static void run_flood(uint8_t msg_type, uint32_t sequence_after)
{
    TEST_ASSERT_TRUE(comms_start_once());
    memset(&s_flood, 0, sizeof(s_flood));
    s_flood.msg_type = msg_type;
    TEST_ASSERT_EQUAL(pdPASS, xTaskCreatePinnedToCore(flood_task, "flood", 4096,
                      &s_flood, 4, NULL, 1 - xPortGetCoreID()));
    while (!s_flood.done) vTaskDelay(pdMS_TO_TICKS(100));
    vTaskDelay(pdMS_TO_TICKS(1000));   // let the backlog drain

    telemetry_counts_t c = s_flood.telemetry;
    printf("  flood: %lu frames sent, %lu processed during the window\n",
           (unsigned long)s_flood.sent, (unsigned long)s_flood.processed);
    print_rate("IMU", c.imu, c.elapsed_ms, IMU_PERIOD_MS);
    print_rate("Odometry", c.odom, c.elapsed_ms, ODOM_PERIOD_MS);
    print_rate("Gripper", c.gripper, c.elapsed_ms, GRIPPER_PERIOD_MS);

    // Recovery is checked first, so it is verified even if the rates fail.
    TEST_ASSERT_TRUE(command_path_works(sequence_after));

    // Every command handled (one may still be in flight at the window edge).
    TEST_ASSERT_TRUE_MESSAGE(s_flood.processed + 1 >= s_flood.sent,
                             "Commands were lost or backed up");

    // At least 90% of the nominal rate.
    TEST_ASSERT_TRUE_MESSAGE(c.imu * IMU_PERIOD_MS * 10 >= c.elapsed_ms * 9,
                             "IMU telemetry was held up");
    TEST_ASSERT_TRUE_MESSAGE(c.odom * ODOM_PERIOD_MS * 10 >= c.elapsed_ms * 9,
                             "Odometry telemetry was held up");
    TEST_ASSERT_TRUE_MESSAGE(c.gripper * GRIPPER_PERIOD_MS * 10 >= c.elapsed_ms * 9,
                             "Gripper telemetry was held up");
}

TEST_CASE("TC18 telemetry with quiet commands at 50 Hz", "[comms][stress]")
{
    run_flood(CMD_GRIPPER, 0xC018);
}

TEST_CASE("TC19 telemetry with drive commands at 50 Hz", "[comms][stress]")
{
    run_flood(CMD_DRIVE, 0xC019);
}