#include "task_comms.h"
#include "comms_serial.h"
#include "comms_handler.h"
#include "config.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include <stdbool.h>
#include <stdint.h>

static const char* TAG = "TASK_COMMS";

static inline TickType_t min_ticks(TickType_t a, TickType_t b) {
    return (a < b) ? a : b;
}

// Ticks left until a deadline, or 0 if it has already passed.
static inline TickType_t ticks_until(TickType_t next, TickType_t now) {
    int32_t remaining = (int32_t)(next - now);
    return remaining > 0 ? (TickType_t)remaining : 0;
}

// Move to the next period that is still in the future, skipping missed ones.
static inline void schedule_next(TickType_t *next, TickType_t period) {
    TickType_t now = xTaskGetTickCount();
    do {
        *next += period;
    } while (ticks_until(*next, now) == 0);
}

void task_comms(void* pvParams) {
    ESP_LOGI(TAG, "Comms task running");

    QueueHandle_t uart_queue = comm_serial_get_event_queue();
    uart_event_t  event;
    CommPacket    pkt;

    const TickType_t imu_period = pdMS_TO_TICKS(IMU_PERIOD_MS);
    const TickType_t odom_period = pdMS_TO_TICKS(ODOM_PERIOD_MS);
    const TickType_t gripper_period = pdMS_TO_TICKS(GRIPPER_PERIOD_MS);

    TickType_t next_imu = xTaskGetTickCount() + imu_period;
    TickType_t next_odom = xTaskGetTickCount() + odom_period;
    TickType_t next_gripper = xTaskGetTickCount() + gripper_period;

    while (true) {
        TickType_t now = xTaskGetTickCount();
        TickType_t imu_deadline = ticks_until(next_imu, now);
        TickType_t odom_deadline = ticks_until(next_odom, now);
        TickType_t gripper_deadline = ticks_until(next_gripper, now);

        // Only wait till it is time for the nearest deadline
        TickType_t wait = min_ticks(imu_deadline, min_ticks(odom_deadline, gripper_deadline));

        // Block until UART event OR nearest deadline expires — no busy polling
        if (xQueueReceive(uart_queue, &event, wait) == pdTRUE) {
            if (event.type == UART_DATA) {
                while (comm_serial_receive(&pkt))         // might be a potential bug if data is received at a high frequency. Execution will be blocked and telemetry will not be sent as long as data is being recevied.
                    comm_handler_process(&pkt);
            } else if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL) {
                ESP_LOGW(TAG, "UART overflow — flushing");
                uart_flush_input(COMM_UART_PORT);
                xQueueReset(uart_queue);
            }
        }

        // Send IMU data
        if (ticks_until(next_imu, xTaskGetTickCount()) == 0) {
            comm_builder_reset();
            comm_builder_add_imu();
            comm_builder_send(FBK_IMU);
            schedule_next(&next_imu, imu_period);
        }

        // Send Odom data
        if (ticks_until(next_odom, xTaskGetTickCount()) == 0) {
            comm_builder_reset();
            comm_builder_add_odom();
            comm_builder_send(FBK_DRIVE);
            schedule_next(&next_odom, odom_period);
        }

        // Send Gripper data
        if (ticks_until(next_gripper, xTaskGetTickCount()) == 0) {
            comm_builder_reset();
            comm_builder_add_gripper();
            comm_builder_send(FBK_GRIPPER);
            schedule_next(&next_gripper, gripper_period);
        }
    }
}