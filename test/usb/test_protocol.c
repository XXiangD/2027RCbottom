#include "host_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct { int valid; int32_t y, x; } result_t;
static result_t results[64];
static size_t count;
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
