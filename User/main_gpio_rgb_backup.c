#include "stm32f10x.h"

typedef unsigned char uint8;
typedef unsigned int  uint16;

//??????
void SoftDelay_ms(u16 ms)
{
    u16 i, j;
    for(i = 0; i < ms; i++)
        for(j = 0; j < 7200; j++);
}

//PB5(R) PB0(G) PB1(B) ??IO????,?????
void RGB_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    //??LED,??????(?????)
    GPIO_SetBits(GPIOB, GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_5);
}

void RGB_Set(u8 r, u8 g, u8 b)
{
    if(r) GPIO_ResetBits(GPIOB, GPIO_Pin_5);
    else  GPIO_SetBits(GPIOB, GPIO_Pin_5);

    if(g) GPIO_ResetBits(GPIOB, GPIO_Pin_0);
    else  GPIO_SetBits(GPIOB, GPIO_Pin_0);

    if(b) GPIO_ResetBits(GPIOB, GPIO_Pin_1);
    else  GPIO_SetBits(GPIOB, GPIO_Pin_1);
}

int main(void)
{
    RGB_GPIO_Init();
    while(1)
    {
        RGB_Set(1,0,0); SoftDelay_ms(300); //?
        RGB_Set(0,1,0); SoftDelay_ms(300); //?
        RGB_Set(0,0,1); SoftDelay_ms(300); //?
        RGB_Set(1,1,0); SoftDelay_ms(300); //?
        RGB_Set(1,0,1); SoftDelay_ms(300); //??
        RGB_Set(0,1,1); SoftDelay_ms(300); //?
        RGB_Set(1,1,1); SoftDelay_ms(300); //?
    }
}