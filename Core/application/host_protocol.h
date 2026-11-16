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
#endif
