#include "host_protocol.h"

void host_parser_reset(host_parser_t *parser)
{
    parser->used = 0;
    parser->dropping = 0;
}
static void spaces(const char *s, size_t n, size_t *pos)
{
    while (*pos < n && (s[*pos] == ' ' || s[*pos] == '\t')) ++*pos;
}
static int integer(const char *s, size_t n, size_t *pos, int32_t *value)
{
    spaces(s, n, pos);
    int negative = 0;
    if (*pos < n && (s[*pos] == '-' || s[*pos] == '+')) {
        negative = s[*pos] == '-';
        ++*pos;
    }
    size_t start = *pos;
    uint32_t magnitude = 0;
    uint32_t limit = negative ? 2147483648U : 2147483647U;
    while (*pos < n && s[*pos] >= '0' && s[*pos] <= '9') {
        uint32_t digit = (uint32_t)(s[*pos] - '0');
        if (magnitude > (limit - digit) / 10U) return 0;
        magnitude = magnitude * 10U + digit;
        ++*pos;
    }
    if (*pos == start) return 0;
    *value = negative ? (magnitude == 2147483648U ? INT32_MIN : -(int32_t)magnitude)
                      : (int32_t)magnitude;
    spaces(s, n, pos);
    return 1;
}
static int coordinates(const char *s, size_t n, int32_t *y, int32_t *x)
{
    size_t pos = 0;
    if (n && s[n - 1] == '\r') --n;
    if (!integer(s, n, &pos, y) || pos == n || s[pos++] != ',') return 0;
    return integer(s, n, &pos, x) && pos == n;
}
void host_parser_feed(host_parser_t *parser, const uint8_t *data, size_t length,
                      host_line_callback_t callback, void *context)
{
    for (size_t i = 0; i < length; ++i) {
        if (data[i] == '\n') {
            if (parser->used || parser->dropping) {
                int32_t y = 0, x = 0;
                int valid = !parser->dropping && coordinates(parser->line, parser->used, &y, &x);
                callback(context, valid, y, x);
            }
            host_parser_reset(parser);
        } else if (!parser->dropping) {
            if (parser->used < sizeof(parser->line) - 1U) {
                parser->line[parser->used++] = (char)data[i];
            } else {
                /* Discard the entire oversized line, including valid-looking suffixes. */
                parser->dropping = 1;
            }
        }
    }
}

void host_parser_feed_packets(host_parser_t *parser, const uint8_t *data, size_t length,
                              host_packet_callback_t callback, void *context)
{
    for (size_t i = 0; i < length; ++i) {
        if (data[i] == '\n') {
            if (parser->used || parser->dropping) {
                int32_t values[5] = {0};
                size_t n = parser->used, pos = 0;
                if (n && parser->line[n - 1] == '\r') --n;
                int kind = 1, count = 2, valid = !parser->dropping;
                if (n >= 2 && parser->line[1] == ',') {
                    if (parser->line[0] == 'P') { kind = 2; count = 1; pos = 2; }
                    if (parser->line[0] == 'T') { kind = 3; count = 5; pos = 2; }
                    if (parser->line[0] == 'R') { kind = 4; count = 4; pos = 2; }
                }
                for (int k = 0; valid && k < count; ++k) {
                    if (k && (pos == n || parser->line[pos++] != ',')) valid = 0;
                    if (valid && !integer(parser->line, n, &pos, &values[k])) valid = 0;
                }
                callback(context, valid && pos == n ? kind : 0, values);
            }
            host_parser_reset(parser);
        } else if (!parser->dropping) {
            if (parser->used < sizeof(parser->line) - 1U)
                parser->line[parser->used++] = (char)data[i];
            else parser->dropping = 1;
        }
    }
}
