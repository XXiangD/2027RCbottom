#include "host_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct { int valid; int32_t y, x; } result_t;
static result_t results[64];
static size_t count;
static int packet_kind;
static int32_t packet_values[5];
static void packet(void *context, int kind, const int32_t values[5])
{ (void)context; packet_kind = kind; memcpy(packet_values, values, sizeof packet_values); ++count; }
static void test_packets(void)
{
    const char *lines[] = {"P,42\n", "T,12,2,1200,-800,1\r\n", "120,80\n",
                          "T,1,2,2147483648,0,1\n", "T,1,2,3,4,1junk\n", "P,1,2\n",
                          "R,7,1,-1,0\r\n", "R,7,1,1\n", "R,7,1,1,0,3\n",
                          "R,7,1,2147483648,0\n"};
    for (size_t i = 0; i < sizeof lines / sizeof *lines; ++i) {
        for (size_t split = 1; split <= strlen(lines[i]); ++split) {
            host_parser_t p = {0}; count = 0;
            for (size_t j = 0; j < strlen(lines[i]); j += split) {
                size_t n = strlen(lines[i]) - j; if (n > split) n = split;
                host_parser_feed_packets(&p, (const uint8_t *)lines[i] + j, n, packet, NULL);
            }
            assert(count == 1);
            assert(packet_kind == (i == 0 ? 2 : i == 1 ? 3 : i == 2 ? 1 : i == 6 ? 4 : 0));
            if (i == 1) assert(packet_values[0] == 12 && packet_values[2] == 1200 && packet_values[3] == -800);
            if (i == 6) assert(packet_values[0] == 7 && packet_values[2] == -1 && packet_values[3] == 0);
        }
    }
    puts("OPS/target packet splitting, strict arity and overflow passed");
}
static void collect(void *context, int valid, int32_t y, int32_t x)
{
    (void)context;
    assert(count < sizeof(results) / sizeof(results[0]));
    results[count++] = (result_t){valid, y, x};
}
static void feed(host_parser_t *parser, const char *text)
{ host_parser_feed(parser, (const uint8_t *)text, strlen(text), collect, NULL); }

int main(void)
{
    test_packets();
    const char stream[] = "120,80\n-7,+12\r\n 2147483647 , -2147483648 \n";
    for (size_t chunk = 1; chunk <= sizeof(stream); ++chunk) {
        host_parser_t p = {0};
        count = 0;
        for (size_t pos = 0; pos < strlen(stream); pos += chunk) {
            size_t n = strlen(stream) - pos;
            if (n > chunk) n = chunk;
            host_parser_feed(&p, (const uint8_t *)stream + pos, n, collect, NULL);
        }
        assert(count == 3);
        assert(results[0].valid && results[0].y == 120 && results[0].x == 80);
        assert(results[1].valid && results[1].y == -7 && results[1].x == 12);
        assert(results[2].valid && results[2].y == INT32_MAX && results[2].x == INT32_MIN);
    }
    host_parser_t p = {0};
    count = 0;
    feed(&p, "2147483648,0\n0,-2147483649\n1,2junk\n1\n,2\n1,\n1.0,2\n--1,2\n");
    assert(count == 8);
    for (size_t i = 0; i < count; ++i) assert(!results[i].valid);
    const uint8_t binary[] = {'1', ',', '2', 0, '3', '\n'};
    host_parser_feed(&p, binary, sizeof(binary), collect, NULL);
    assert(!results[8].valid);
    count = 0;
    char long_line[100];
    memset(long_line, '9', sizeof(long_line));
    host_parser_feed(&p, (const uint8_t *)long_line, sizeof(long_line), collect, NULL);
    feed(&p, "120,80\n3,4\n");
    assert(count == 2 && !results[0].valid);
    assert(results[1].valid && results[1].y == 3 && results[1].x == 4);
    count = 0;
    feed(&p, "120,");
    assert(count == 0);
    host_parser_reset(&p); /* Reconnect must not join old and new sessions. */
    feed(&p, "80\n120,80\n");
    assert(count == 2 && !results[0].valid && results[1].valid);
    puts("USB coordinate parser: packet splits, batched lines, signed limits, invalid input, overflow and reconnect passed");
    return 0;
}
