#include "usbd_desc.h"
#include "usbd_ctlreq.h"

/* ST's CDC demo VID/PID, used on this STM32 development board. */
static uint8_t device_descriptor[] = {
    18, USB_DESC_TYPE_DEVICE, 0x00, 0x02, 0x02, 0x02, 0x00, 64,
    0x83, 0x04, 0x40, 0x57, 0x00, 0x01, 1, 2, 3, 1
};
static uint8_t language[] = {4, USB_DESC_TYPE_STRING, 0x09, 0x04};
static uint8_t string_descriptor[USBD_MAX_STR_DESC_SIZ];

static uint8_t *device(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    *length = sizeof(device_descriptor);
    return device_descriptor;
}
static uint8_t *lang(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    *length = sizeof(language);
    return language;
}
static uint8_t *string(const char *text, uint16_t *length)
{
    USBD_GetString((uint8_t *)text, string_descriptor, length);
    return string_descriptor;
}
static uint8_t *manufacturer(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    return string("RM Volleyball", length);
}
static uint8_t *product(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    return string("RM C Board USB CDC", length);
}
static uint8_t *serial(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    static const char hex[] = "0123456789ABCDEF";
    char value[25];
    const uint32_t uid[] = {HAL_GetUIDw0(), HAL_GetUIDw1(), HAL_GetUIDw2()};
    for (unsigned word = 0; word < 3; ++word) {
        for (unsigned digit = 0; digit < 8; ++digit) {
            value[word * 8 + digit] = hex[(uid[word] >> (28 - digit * 4)) & 15];
        }
    }
    value[24] = '\0';
    return string(value, length);
}
static uint8_t *configuration(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    return string("CDC Configuration", length);
}
static uint8_t *interface(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    return string("Coordinates and diagnostics", length);
}
USBD_DescriptorsTypeDef FS_Desc = {
    device, lang, manufacturer, product, serial, configuration, interface
};
