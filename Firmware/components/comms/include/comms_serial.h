#pragma once
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "comms_protocol.h"
#include "config.h"
#include <string.h>
#include <stddef.h>
#include <stdbool.h>

#include <stdint.h>
#include <assert.h>

void comm_serial_init(void);
bool comm_serial_send(MsgType type, const uint8_t* payload, uint8_t payload_len);
bool comm_serial_receive(CommPacket* out);
QueueHandle_t comm_serial_get_event_queue(void);

size_t cobsEncode(const void *data, size_t length, uint8_t *buffer);
size_t cobsDecode(const uint8_t *buffer, size_t length, void *data);