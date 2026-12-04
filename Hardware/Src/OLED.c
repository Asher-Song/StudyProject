#include <string.h>
#include <stdarg.h>
#include <stdio.h>
#include "i2c.h"
#include "OLED.h"
#include "oledfont.h"


/*
	使用方法:
	
		OLED_Init();
		OLED_Clear();
		......
		
		OLED_Update();
*/

uint8_t OLED_DisplayBuff[8][128];		//OLED显示缓冲区

//OLED写入命令
void OLED_WriteCommand(uint8_t command)
{
	HAL_I2C_Mem_Write(&hi2c1,OLED_Address,0x00,I2C_MEMADD_SIZE_8BIT,&command,1,50);
}

//OLED连续写入数据
void OLED_WriteData(uint8_t *data,uint8_t Count)
{
	HAL_I2C_Mem_Write(&hi2c1,OLED_Address,0x40,I2C_MEMADD_SIZE_8BIT,data,Count,50);
}

//OLED初始化
void OLED_Init()
{
	
	HAL_Delay(100);
	OLED_WriteCommand(0xAE);
	OLED_WriteCommand(0xD5);
	OLED_WriteCommand(0x80);
	OLED_WriteCommand(0xA8);
	OLED_WriteCommand(0x3F);
	OLED_WriteCommand(0xD3);
	OLED_WriteCommand(0x00);
	OLED_WriteCommand(0x40);
	OLED_WriteCommand(0xA1);
	OLED_WriteCommand(0xC8);
	OLED_WriteCommand(0xDA);
	OLED_WriteCommand(0x12);
	OLED_WriteCommand(0x81);
	OLED_WriteCommand(0xCF);
	OLED_WriteCommand(0xD9);
	OLED_WriteCommand(0xF1);
	OLED_WriteCommand(0xDB);
	OLED_WriteCommand(0x30);
	OLED_WriteCommand(0xA4);
	OLED_WriteCommand(0xA6);
	OLED_WriteCommand(0x8D);
	OLED_WriteCommand(0x14);
	OLED_WriteCommand(0xAF);
	HAL_Delay(100);
}

//将缓存数组的内容刷新到OLED中
void OLED_Update()
{
	for(uint8_t i=0;i < 8;i++)
	{
		OLED_SetCursor(0,i);
		OLED_WriteData(OLED_DisplayBuff[i],128);
	}
}


/**
	* @brief	设置光标位置
	* @param	X：横坐标(0~127)
	* @param	Page：页数(0~7)
  **/
void OLED_SetCursor(uint8_t X,uint8_t Page)
{
	/*如果使用此程序驱动1.3寸的OLED显示屏，则需要解除此注释*/
	/*因为1.3寸的OLED驱动芯片（SH1106）有132列*/
	/*屏幕的起始列接在了第2列，而不是第0列*/
	/*所以需要将X加2，才能正常显示*/
//	X += 2;
	OLED_WriteCommand(0x00 | (X & 0x0F));
	OLED_WriteCommand(0x10 | ((X & 0xF0)>>4));
	OLED_WriteCommand(0xB0 | Page);
}

//清屏函数
void OLED_Clear()
{
	for(uint8_t j=0;j<8;j++)
	{
		OLED_SetCursor(0,j);
		for(uint8_t i=0;i<128;i++)
			OLED_DisplayBuff[j][i] = 0;
	}
	OLED_Update();
}

/**
	* @brief	显示一个字符
  * @param	X：横坐标 (0~127)
	* @param	Y：纵坐标 (0~63)
	* @param	Char：ASCII码值
	* @param	FontSize：字体大小
						6 --> 6*8点阵
						8 --> 8*16点阵
  **/
void OLED_ShowChar(uint8_t X,uint8_t Y,char Char,uint8_t FontSize)
{
	if(FontSize == 6)
	{
		OLED_ShowImage(X,Y,6,8,F6x8[Char - ' ']);
	}
	else if(FontSize == 8)
	{
		OLED_ShowImage(X,Y,8,16,F8x16[Char - ' ']);
	}
}

/**
	* @brief	显示字符串
  * @param	X：横坐标 (0~127)
	* @param	Y：纵坐标 (0~63)
	* @param	*String：字符串
	* @param	FontSize：字体大小
						6 --> 6*8点阵
						8 --> 8*16点阵
  **/
void OLED_ShowString(uint8_t X,uint8_t Y,char *String,uint8_t FontSize)
{
	for(uint8_t i=0;String[i] != '\0';i++)
	{
		OLED_ShowChar(X + i * FontSize,Y,String[i],FontSize);
	}
}

void OLED_ClearArea(uint8_t X,uint8_t Y,uint8_t Width,uint8_t Height)
{
	for (uint8_t j = Y;j < Y +Height;j ++)
	{
		for (uint8_t i = X;i < X + Width;i ++)
		{
			OLED_DisplayBuff[j / 8][i] &= ~(0x01 << (j % 8));
		}
	}
	
}


/**
	* @brief	显示图像
  * @param	X：横坐标 (0~127)
	* @param	Y：纵坐标 (0~63)
	* @param	Width：图像宽度
	* @param	Height：图像高度
	* @param	*Image：图像数组
  **/
void OLED_ShowImage(uint8_t X,uint8_t Y,uint8_t Width,uint8_t Height,const uint8_t *Image)
{
	//清空区域保证为叠加显示
	OLED_ClearArea(X,Y,Width,Height);
	
	for (uint8_t j=0; j < (Height - 1) / 8 + 1;j ++)
	{
		for (uint8_t i=0;i < Width; i ++)
		{
			OLED_DisplayBuff[Y / 8 + j][X + i] |= Image[j * Width + i] << (Y % 8);
			OLED_DisplayBuff[Y / 8 + j + 1][X + i] |= Image[j * Width + i] >> (8 - Y % 8);
		}
	}
}

/**
	* @brief	显示汉字
  * @param	X：横坐标 (0~127)
	* @param	Y：纵坐标 (0~63)
	* @param	*Chinese：汉字
  **/
void OLED_ShowChinese(uint8_t X,uint8_t Y,char *Chinese)
{
	char SingleChinese[OLED_CHN_CHAR_WIDTH+1]={0};
	uint8_t pChinese = 0;
	uint8_t pIndex;
	
	for(uint8_t i = 0;Chinese[i] !='\0';i++)
	{
		SingleChinese[pChinese] = Chinese[i];
		pChinese ++;
		
		if(pChinese >= OLED_CHN_CHAR_WIDTH)
		{
			pChinese = 0;
			for(pIndex = 0;strcmp(OLED_CF16x16[pIndex].Index,"") !=0;pIndex ++){
				if(strcmp(OLED_CF16x16[pIndex].Index,SingleChinese) == 0){
					break;
				}
			}
			OLED_ShowImage(X + ((i+1)/OLED_CHN_CHAR_WIDTH - 1)*16,Y,16,16,OLED_CF16x16[pIndex].Data);
		}	
	}
}

/**
  * @brief	在指定坐标画一个点
  * @param	X：横坐标 (0~127)
	* @param	Y：纵坐标 (0~63)	
  **/
void OLED_DrawPoint(uint8_t X,uint8_t Y)
{
	OLED_DisplayBuff[Y / 8][X] |= 0x01 << (Y % 8); 
}

/**
  * @brief	获取指定点是否被点亮
  * @param	X：横坐标 (0~127)
	* @param	Y：纵坐标 (0~63)	
  * @retval	1 --> 点亮
						0 --> 熄灭
  **/
uint8_t OLED_GetPoint(uint8_t X,uint8_t Y)
{
	if(OLED_DisplayBuff[Y / 8][X] & 0x01 << (Y % 8))
		return 1;
	return 0;
}

/**
* @brief	显示字符串(使用了sprintf,默认字体大小为6*8)
  * @param	X：横坐标 (0~127)
	* @param	Y：纵坐标 (0~63)
	* @param	*format：字符串
	* @param	...：参数
  **/
void OLED_Printf(uint8_t X,uint8_t Y,char *format,...)
{
	char String[200];
	va_list arg;
	va_start(arg,format);
	vsprintf(String,format,arg);
	va_end(arg);
	OLED_ShowString(X,Y,String,6);
	OLED_Update();
}