#ifndef HOST_PROTOCOL_H
#define HOST_PROTOCOL_H
#include <stddef.h>
#include <stdint.h>
typedef struct {
    char line[64];
    uint8_t used;
    uint8_t dropping;
} host_parser_t;
/* valid=0 reports one rejected line; y is the first wire value. */
typedef void (*host_line_callback_t)(void *context, int valid, int32_t y, int32_t x);
void host_parser_reset(host_parser_t *parser);
void host_parser_feed(host_parser_t *parser, const uint8_t *data, size_t length,
                      host_line_callback_t callback, void *context);
/* Extended wire packets: P,query and T,session,sequence,forward_mm,left_mm,final.
 * R,session,id,forward,left is a direction-only response-test request.
 * kind 0=invalid, 1=legacy relative cm, 2=pose request, 3=absolute field goal,
 * 4=bounded response test (rejected by normal firmware). */
typedef void (*host_packet_callback_t)(void *context, int kind, const int32_t values[5]);
void host_parser_feed_packets(host_parser_t *parser, const uint8_t *data, size_t length,
                              host_packet_callback_t callback, void *context);
#endif
