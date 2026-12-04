#ifndef __DELAY_H
#define __DELAY_H

#ifdef __cplusplus
extern "C"{
#endif
/*-------------------------*/

	#define HCLK_Frq 72     //HCLK的时钟频率

	void Delay_us(unsigned int us);
	void Delay_ms(unsigned int ms);
	void Delay_s(unsigned int s);


/*-------------------------*/
#ifdef __cplusplus
}
#endif
#endif
