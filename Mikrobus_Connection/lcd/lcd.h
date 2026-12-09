#ifndef LCD_H
#define LCD_H
#include <stdint.h>
#include <stdbool.h>

void lcd_init(void);
void lcd_draw_dashboard(
    float rpm,
    float requested_rpm,
    unsigned int position,
    float iu,
    float iv,
    float iw,
    int state,
    int enabled,
    bool rtc_valid,
    int rtc_hour,
    int rtc_minute,
    int rtc_second,
    uint32_t faults,
    bool connected
);

void lcd_deinit(void);

#endif // LCD_H