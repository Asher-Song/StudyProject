/*----Encode with UTF-8----*/

#ifndef __OLED_H__
#define __OLED_H__

#ifdef __cplusplus
extern "C"{
#endif
/*-------------------------------------*/
#include "gpio.h"
	
#define OLED_Address 0x78						//OLED的IIC地址

/*中文字符字节宽度*/
#define OLED_CHN_CHAR_WIDTH			3		//UTF-8编码格式给3，GB2312编码格式给2




void OLED_SetCursor(uint8_t X,uint8_t Page);
void OLED_Init();
void OLED_Clear();
void OLED_ShowChar(uint8_t X,uint8_t Y,char Char,uint8_t FontSize);
void OLED_ShowString(uint8_t X,uint8_t Y,char *String,uint8_t FontSize);
void OLED_ShowImage(uint8_t X,uint8_t Y,uint8_t Width,uint8_t Height,const uint8_t *Image);
void OLED_ShowChinese(uint8_t X,uint8_t Y,char *Chinese);
void OLED_Update();
void OLED_DrawPoint(uint8_t X,uint8_t Y);
uint8_t OLED_GetPoint(uint8_t X,uint8_t Y);
void OLED_Printf(uint8_t X,uint8_t Y,char *format,...);


/*-------------------------------------*/
#ifdef __cplusplus
}
#endif
#endif
