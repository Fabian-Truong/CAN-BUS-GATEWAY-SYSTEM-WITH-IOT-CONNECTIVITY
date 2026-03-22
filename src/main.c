#include "stm32f1xx.h"
#include "tft_ili9341.h"

/* CỘT */
#define COL_W 80
#define COL1 40
#define COL2 120
#define COL3 200

void draw_static(void)
{
    ili_fill(0,0,240,320,COLOR_WHITE);

    draw_center(COL1,10,"CAN ID",COLOR_BLACK,1);
    draw_center(COL2,10,"CAN ID",COLOR_BLACK,1);
    draw_center(COL3,10,"CAN ID",COLOR_BLACK,1);

    draw_center(COL1,30,"A",COLOR_BLUE,1);
    draw_center(COL2,30,"B",COLOR_BLUE,1);
    draw_center(COL3,30,"C",COLOR_BLUE,1);

    draw_center(COL1,220,"SPEED",COLOR_BLUE,1);
    draw_center(COL2,220,"RPM",COLOR_BLUE,1);
    draw_center(COL3,220,"TEMP",COLOR_BLUE,1);
}

void draw_values(uint16_t a,uint16_t b,uint16_t c)
{
    char buf[6];

    ili_fill(0,70,240,120,COLOR_WHITE);

    sprintf(buf,"%u",a);
    draw_center(COL1,110,buf,COLOR_RED,4);

    sprintf(buf,"%u",b);
    draw_center(COL2,110,buf,COLOR_RED,4);

    sprintf(buf,"%u",c);
    draw_center(COL3,110,buf,COLOR_RED,4);
}

int main(void)
{
    ili_init();
    draw_static();

    while(1)
    {
        draw_values(487,718,35);
        for(volatile int i=0;i<500000;i++);
    }
}
