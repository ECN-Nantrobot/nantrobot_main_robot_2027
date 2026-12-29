#include "comms_serial.h"
#include "driver/uart.h"
#include "esp_log.h"
#include <string.h>
#include <stdint.h>

static const char* TAG = "COMMS_SERIAL";

#define UART_EVENT_QUEUE_SIZE  10

static QueueHandle_t s_uart_event_queue = NULL;

static CommPacket s_pkt         = {0};
static uint8_t    s_payload_idx = 0;
static uint16_t   s_crc_recv    = 0;

static uint8_t receive_bfr[7 + COMM_MAX_PAYLOAD];
static uint8_t idx_encoded = 0;


// ── COBS ENCODING/DECODING algorithm ───────────────────────────────────────────────────────

/** COBS encode data to buffer
	@param data Pointer to input data to encode
	@param length Number of bytes to encode
	@param buffer Pointer to encoded output buffer
	@return Encoded buffer length in bytes
	@note Does not output delimiter byte
*/
size_t cobsEncode(const void *data, size_t length, uint8_t *buffer)
{
	assert(data && buffer);

	uint8_t *encode = buffer; // Encoded byte pointer
	uint8_t *codep = encode++; // Output code pointer
	uint8_t code = 1; // Code value

	for (const uint8_t *byte = (const uint8_t *)data; length--; ++byte)
	{
		if (*byte) // Byte not zero, write it
			*encode++ = *byte, ++code;

		if (!*byte || code == 0xff) // Input is zero or block completed, restart
		{
			*codep = code, code = 1, codep = encode;
			if (!*byte || length)
				++encode;
		}
	}
	*codep = code; // Write final code value

	return (size_t)(encode - buffer);
}

/** COBS decode data from buffer
	@param buffer Pointer to encoded input bytes
	@param length Number of bytes to decode
	@param data Pointer to decoded output data
	@return Number of bytes successfully decoded
	@note Stops decoding if delimiter byte is found
*/
size_t cobsDecode(const uint8_t *buffer, size_t length, void *data)
{
	assert(buffer && data);

	const uint8_t *byte = buffer; // Encoded input byte pointer
	uint8_t *decode = (uint8_t *)data; // Decoded output byte pointer

	for (uint8_t code = 0xff, block = 0; byte < buffer + length; --block)
	{
		if (block) // Decode block byte
			*decode++ = *byte++;
		else
		{
			block = *byte++;             // Fetch the next block length
			if (block && (code != 0xff)) // Encoded zero, write it unless it's delimiter.
				*decode++ = 0;
			code = block;
			if (!code) // Delimiter code found
				break;
		}
	}

	return (size_t)(decode - (uint8_t *)data);
}

// ── Init ─────────────────────────────────────────────────────
void comm_serial_init(void) {
    uart_config_t cfg = {0};
    cfg.baud_rate  = COMM_UART_BAUD;
    cfg.data_bits  = UART_DATA_8_BITS;
    cfg.parity     = UART_PARITY_DISABLE;
    cfg.stop_bits  = UART_STOP_BITS_1;
    cfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;

    ESP_ERROR_CHECK(uart_param_config(COMM_UART_PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(COMM_UART_PORT,
                                 COMM_UART_TX_PIN, COMM_UART_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(COMM_UART_PORT,
                                        COMM_UART_BUF_SIZE,
                                        COMM_UART_BUF_SIZE,
                                        UART_EVENT_QUEUE_SIZE,
                                        &s_uart_event_queue,
                                        0));
    ESP_LOGI(TAG, "UART init done");
}

QueueHandle_t comm_serial_get_event_queue(void) {
    return s_uart_event_queue;
}

// ── TX ───────────────────────────────────────────────────────
bool comm_serial_send(MsgType type, const uint8_t* payload, uint8_t payload_len) {
    if (payload_len > COMM_MAX_PAYLOAD) return false;

    uint8_t crc_buf[3 + COMM_MAX_PAYLOAD];
    crc_buf[0] = COMM_VERSION;
    crc_buf[1] = (uint8_t)type;
    crc_buf[2] = payload_len;
    if (payload_len > 0) memcpy(&crc_buf[3], payload, payload_len);
    uint16_t crc = comm_crc16(crc_buf, 3 + payload_len);

    uint8_t frame[5 + COMM_MAX_PAYLOAD];
    uint8_t i = 0;
    frame[i++] = COMM_VERSION;
    frame[i++] = (uint8_t)type;
    frame[i++] = payload_len;
    if (payload_len > 0) { memcpy(&frame[i], payload, payload_len); i += payload_len; }
    frame[i++] = (crc >> 8) & 0xFF;
    frame[i++] = crc & 0xFF;

    uint8_t encoded_pkt[7 + COMM_MAX_PAYLOAD];  // encode packet has one extra header byte (true as long as packet size is less than 255 bytes) and one delimiter byte
    size_t length_encoded = cobsEncode(&frame[0], i, &encoded_pkt[0]);
    encoded_pkt[length_encoded++] = COMM_END_BYTE;

    return uart_write_bytes(COMM_UART_PORT, (const char*)encoded_pkt, length_encoded) == length_encoded;
}

// ── RX state machine (call after data event) ─────────────────
bool comm_serial_receive(CommPacket* out) {
    uint8_t byte;
    uint8_t decoded_pkt[5 + COMM_MAX_PAYLOAD];
    while (uart_read_bytes(COMM_UART_PORT, &byte, 1, 0) == 1) {     
        if (idx_encoded >= sizeof(receive_bfr)) idx_encoded = 0;
        receive_bfr[idx_encoded++] = byte;
        if (byte == COMM_END_BYTE){

            size_t length_decoded = cobsDecode(&receive_bfr[0], idx_encoded, &decoded_pkt[0]);

            uint8_t idx_decoded = 0;
            // Validate version
            if(decoded_pkt[idx_decoded] == COMM_VERSION){
                s_pkt.version = decoded_pkt[idx_decoded++];
            }else{
                // discard data
                idx_encoded = 0;
                continue;
            }

            s_pkt.msg_type = decoded_pkt[idx_decoded++];

            // Discard data packet if the size of the decoded packet doesn't match the expected size
            uint8_t payload_len = decoded_pkt[idx_decoded];
            if(length_decoded == 5 + payload_len && payload_len <= COMM_MAX_PAYLOAD){
                s_pkt.payload_len = payload_len;
                idx_decoded++;
            }else{
                // discard data
                idx_encoded = 0;
                continue;
            }
            
            // Copy payload
            if (payload_len > 0) { 
                memcpy(&s_pkt.payload[0], &decoded_pkt[idx_decoded], payload_len); 
                idx_decoded += payload_len; 
            }

            s_crc_recv = (uint16_t)decoded_pkt[idx_decoded++] << 8;
            s_crc_recv |= decoded_pkt[idx_decoded++];

            // Validate crc 
            
            uint8_t crc_buf[3 + COMM_MAX_PAYLOAD];
            crc_buf[0] = s_pkt.version;
            crc_buf[1] = s_pkt.msg_type;
            crc_buf[2] = s_pkt.payload_len;
            memcpy(&crc_buf[3], s_pkt.payload, s_pkt.payload_len);
            uint16_t expected = comm_crc16(crc_buf, 3 + s_pkt.payload_len);
            if (expected != s_crc_recv) {
                ESP_LOGW(TAG, "CRC fail: got 0x%04X exp 0x%04X",
                            s_crc_recv, expected);
                // discard data
                idx_encoded = 0;
                continue;
            }

            s_pkt.crc = s_crc_recv;
            *out = s_pkt;
            idx_encoded = 0;
            return true;

        }


    }
    return false;
}


