#ifndef DIAGNOSTIC_EVENT_H
#define DIAGNOSTIC_EVENT_H
#include <stdint.h>

/* Only MOVING/BRAKING chatter is coalesced. Arming, steering, motion detection,
 * faults and completion retain their first observed timestamp. */
static inline uint8_t diagnostic_event_due(uint32_t previous, uint32_t next,
                                           uint32_t elapsed_ms)
{
    if (previous == next) return 0;
    unsigned a = (previous >> 4) & 15U, b = (next >> 4) & 15U;
    uint8_t chatter = (a == 2U || a == 3U) && (b == 2U || b == 3U) &&
        (previous & ~0xf0U) == (next & ~0xf0U);
    return !chatter || elapsed_ms >= 50U;
}
#endif
