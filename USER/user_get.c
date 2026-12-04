#include "user_get.h"
#include "LTC6804-1.h"
#include "led.h"
#include "delay.h"
#include "key.h"
#include "sys.h"
#include "usart.h"
#include "timer.h"
#include "motor.h"
#include "24l01.h" 
#include "lcd.h"
#include "drive_car.h"
#include "LTC6804-1.h"
#include "temp.h"
#include "stm32f10x.h"
#include "math.h"
 #include "kalman.h"
 #include "filter.h"

//unsigned char cell_zu=1;//一共几组电池
uint16_t    stat_codes[15][6];    //存储rdstat 等信息
uint16_t    aux_codes[15][6];  //存储GPIO1-5 VREF等信息
uint16_t    cell_codes[15][12];//调用adcvax和rdcv后，电池电压存在这个数组中
unsigned int cell_voltage[50];  //这个数组用来显示电池电压的
unsigned int cell_voltage1[20][50];  //这个数组用来显示电池电压的


unsigned char shang[500]={0xAA,0x01};
unsigned char shang1[50]={0xAA,0x02};
unsigned char shang2[50]={0xAA,0x03};
unsigned char shang3[50]={0xAA,0x04};

unsigned char can_buf1[8]={0xAA,0x01};
unsigned char can_buf2[8]={0xAA,0x02};
unsigned char can_buf3[8]={0xAA,0x03};
unsigned char can_buf4[8]={0xAA,0x04};
unsigned char can_buf5[8]={0xAA,0x05};
unsigned char can_buf6[8]={0xAA,0x06};
unsigned char can_buf7[8]={0xAA,0x07};

unsigned char bmsbuf[255] = {0};
unsigned char bmsbuf1[255] = {0};
unsigned char temp[255] = {0};

int SOC;
unsigned int Max,Min;
float curren_mA = 0;
uint16_t MAX_mask = 0;
uint16_t MIN_mask = 0;
//extern int Batt[50];

void Get_Update_ALL_Data(void)
{
	#if 0    //所有电池相加计算总压
	int Sum_val;
	Sum_val= cell_voltage[0]+cell_voltage[1]+cell_voltage[2]+cell_voltage[3]+cell_voltage[4]+cell_voltage[5]
	+cell_voltage[6]+cell_voltage[7]+cell_voltage[8]	+cell_voltage[9]
	+cell_voltage[10]+cell_voltage[11];
	
	cell_voltage[12] = Sum_val;
	
	shang[32]=(char)(cell_voltage[12] >> 8);
  shang[33]=(char)(cell_voltage[12] &0XFF);
	#else    //内部寄存器采集总压
	//**********************总压*************************
	cell_voltage[12] = stat_codes[0][0]*20*0.0001*1000;   //mV
	shang[32]=(char)(cell_voltage[12] >> 8);
	shang[33]=(char)(cell_voltage[12] &0XFF);
	#endif
	
  shang2[14]=(char)shang[32];
  shang2[15]=(char)shang[33];
	
	can_buf6[2]=(char)shang[32];
	can_buf6[3]=(char)shang[33];
	

}

void Get_Cell_Voltage_Max_Min(void)
{
	char i;
	
	Max=cell_voltage[0];
	Min=cell_voltage[0];
	for(i=1;i<12;i++)
	{
		if(cell_voltage[i]>Max)
		{
			Max=cell_voltage[i];
		}
		if(cell_voltage[i]<Min)
		{
			Min=cell_voltage[i];
		}				
	}
	shang[41]=(char)(Max >> 8);
	shang[42]=(char)(Max & 0x00FF);

	shang[43]=(char)(Min >> 8);
	shang[44]=(char)(Min & 0x00FF);
}


void Get_SOC(void)
{
  if(	cell_voltage[12] >(4180*12)){SOC=100;}
	else if((	cell_voltage[12] >(4169*12))&&(cell_voltage[12] <(4180*12))){SOC=99;}
	else if((	cell_voltage[12] >(4157*12))&&(cell_voltage[12] <(4169*12))){SOC=98;}
	else if((	cell_voltage[12] >(4146*12))&&(cell_voltage[12] <(4157*12))){SOC=97;}
	else if((	cell_voltage[12] >(4134*12))&&(cell_voltage[12] <(4146*12))){SOC=96;}
	else if((	cell_voltage[12] >(4123*12))&&(cell_voltage[12] <(4134*12))){SOC=95;}
	else if((	cell_voltage[12] >(4111*12))&&(cell_voltage[12] <(4123*12))){SOC=94;}
	else if((	cell_voltage[12] >(4099*12))&&(cell_voltage[12] <(4111*12))){SOC=93;}
	else if((	cell_voltage[12] >(4088*12))&&(cell_voltage[12] <(4099*12))){SOC=92;}
	else if((	cell_voltage[12] >(4076*12))&&(cell_voltage[12] <(4088*12))){SOC=91;}
	else if(( cell_voltage[12] >(4063*12))&&(cell_voltage[12] <(4076*12))){SOC=90;}
	else if(( cell_voltage[12] >(4051*12))&&(cell_voltage[12] <(4063*12))){SOC=89;}
	else if((cell_voltage[12] >(4040*12))&&(cell_voltage[12] <(4051*12))){SOC=88;}
	else if((cell_voltage[12] >(4028*12))&&(cell_voltage[12] <(4040*12))){SOC=87;}
	else if((cell_voltage[12] >(4017*12))&&(cell_voltage[12] <(4028*12))){SOC=86;}
	else if((cell_voltage[12] >(4005*12))&&(cell_voltage[12] <(4017*12))){SOC=85;}
	else if((cell_voltage[12] >(3994*12))&&(cell_voltage[12] <(4005*12))){SOC=84;}
	else if((cell_voltage[12] >(3982*12))&&(cell_voltage[12] <(3994*12))){SOC=83;}
	else if((cell_voltage[12] >(3971*12))&&(cell_voltage[12] <(3982*12))){SOC=82;}
	else if((cell_voltage[12] >(3960*12))&&(cell_voltage[12] <(3971*12))){SOC=81;}
	else if((cell_voltage[12] >(3949*12))&&(cell_voltage[12] <(3960*12))){SOC=80;}
	else if((cell_voltage[12] >(3938*12))&&(cell_voltage[12] <(3949*12))){SOC=79;}
	else if((cell_voltage[12] >(3927*12))&&(cell_voltage[12] <(3938*12))){SOC=78;}
	else if((cell_voltage[12] >(3916*12))&&(cell_voltage[12] <(3927*12))){SOC=77;}
	else if((cell_voltage[12] >(3906*12))&&(cell_voltage[12] <(3916*12))){SOC=76;}
	else if((cell_voltage[12] >(3895*12))&&(cell_voltage[12] <(3906*12))){SOC=75;}
	else if((cell_voltage[12] >(3885*12))&&(cell_voltage[12] <(3895*12))){SOC=74;}
	else if((cell_voltage[12] >(3875*12))&&(cell_voltage[12] <(3885*12))){SOC=73;}
	else if((cell_voltage[12] >(3865*12))&&(cell_voltage[12] <(3875*12))){SOC=72;}
	else if((cell_voltage[12] >(3855*12))&&(cell_voltage[12] <(3865*12))){SOC=71;}
	else if((cell_voltage[12] >(3845*12))&&(cell_voltage[12] <(3855*12))){SOC=70;}
	else if((cell_voltage[12] >(3836*12))&&(cell_voltage[12] <(3845*12))){SOC=69;}
	else if((cell_voltage[12] >(3827*12))&&(cell_voltage[12] <(3836*12))){SOC=68;}
	else if((cell_voltage[12] >(3818*12))&&(cell_voltage[12] <(3827*12))){SOC=67;}
	else if((cell_voltage[12] >(3809*12))&&(cell_voltage[12] <(3818*12))){SOC=66;}
	else if((cell_voltage[12] >(3800*12))&&(cell_voltage[12] <(3809*12))){SOC=65;}
	else if((cell_voltage[12] >(3792*12))&&(cell_voltage[12] <(3800*12))){SOC=64;}
	else if((cell_voltage[12] >(3784*12))&&(cell_voltage[12] <(3792*12))){SOC=63;}
	else if((cell_voltage[12] >(3775*12))&&(cell_voltage[12] <(3784*12))){SOC=62;}
	else if((cell_voltage[12] >(3768*12))&&(cell_voltage[12] <(3775*12))){SOC=61;}
	else if((cell_voltage[12] >(3760*12))&&(cell_voltage[12] <(3768*12))){SOC=60;}
	else if((cell_voltage[12] >(3753*12))&&(cell_voltage[12] <(3768*12))){SOC=59;}
	else if((cell_voltage[12] >(3745*12))&&(cell_voltage[12] <(3753*12))){SOC=58;}
	else if((cell_voltage[12] >(3738*12))&&(cell_voltage[12] <(3745*12))){SOC=57;}
	else if((cell_voltage[12] >(3732*12))&&(cell_voltage[12] <(3738*12))){SOC=56;}
	else if((cell_voltage[12] >(3725*12))&&(cell_voltage[12] <(3732*12))){SOC=55;}
	else if((cell_voltage[12] >(3719*12))&&(cell_voltage[12] <(3725*12))){SOC=54;}
	else if((cell_voltage[12] >(3713*12))&&(cell_voltage[12] <(3719*12))){SOC=53;}
	else if((cell_voltage[12] >(3707*12))&&(cell_voltage[12] <(3713*12))){SOC=52;}
	else if((cell_voltage[12] >(3701*12))&&(cell_voltage[12] <(3707*12))){SOC=51;}
	else if((cell_voltage[12] >(3695*12))&&(cell_voltage[12] <(3701*12))){SOC=50;}
	else if((cell_voltage[12] >(3690*12))&&(cell_voltage[12] <(3695*12))){SOC=49;}
	else if((cell_voltage[12] >(3685*12))&&(cell_voltage[12] <(3690*12))){SOC=48;}
	else if((cell_voltage[12] >(3679*12))&&(cell_voltage[12] <(3685*12))){SOC=47;}
	else if((cell_voltage[12] >(3675*12))&&(cell_voltage[12] <(3679*12))){SOC=46;}
	else if((cell_voltage[12] >(3670*12))&&(cell_voltage[12] <(3675*12))){SOC=45;}
	else if((cell_voltage[12] >(3665*12))&&(cell_voltage[12] <(3670*12))){SOC=44;}
	else if((cell_voltage[12] >(3661*12))&&(cell_voltage[12] <(3665*12))){SOC=43;}
	else if((cell_voltage[12] >(3657*12))&&(cell_voltage[12] <(3661*12))){SOC=42;}
	else if((cell_voltage[12] >(3652*12))&&(cell_voltage[12] <(3657*12))){SOC=41;}
	else if((cell_voltage[12] >(3648*12))&&(cell_voltage[12] <(3652*12))){SOC=40;}
	else if((cell_voltage[12] >(3645*12))&&(cell_voltage[12] <(3648*12))){SOC=39;}
	else if((cell_voltage[12] >(3641*12))&&(cell_voltage[12] <(3645*12))){SOC=38;}
	else if((cell_voltage[12] >(3637*12))&&(cell_voltage[12] <(3641*12))){SOC=37;}
	else if((cell_voltage[12] >(3633*12))&&(cell_voltage[12] <(3637*12))){SOC=36;}
	else if((cell_voltage[12] >(3630*12))&&(cell_voltage[12] <(3633*12))){SOC=35;}
	else if((cell_voltage[12] >(3626*12))&&(cell_voltage[12] <(3630*12))){SOC=34;}
	else if((cell_voltage[12] >(3623*12))&&(cell_voltage[12] <(3626*12))){SOC=33;}
	else if((cell_voltage[12] >(3619*12))&&(cell_voltage[12] <(3623*12))){SOC=32;}
	else if((cell_voltage[12] >(3616*12))&&(cell_voltage[12] <(3619*12))){SOC=31;}
	else if((cell_voltage[12] >(3613*12))&&(cell_voltage[12] <(3616*12))){SOC=30;}
	else if((cell_voltage[12] >(3609*12))&&(cell_voltage[12] <(3613*12))){SOC=29;}
	else if((cell_voltage[12] >(3606*12))&&(cell_voltage[12] <(3609*12))){SOC=28;}
	else if((cell_voltage[12] >(3602*12))&&(cell_voltage[12] <(3606*12))){SOC=27;}
	else if((cell_voltage[12] >(3599*12))&&(cell_voltage[12] <(3602*12))){SOC=26;}
	else if((cell_voltage[12] >(3595*12))&&(cell_voltage[12] <(3599*12))){SOC=25;}
	else if((cell_voltage[12] >(3592*12))&&(cell_voltage[12] <(3595*12))){SOC=24;}
	else if((cell_voltage[12] >(3588*12))&&(cell_voltage[12] <(3292*12))){SOC=23;}
	else if((cell_voltage[12] >(3584*12))&&(cell_voltage[12] <(3588*12))){SOC=22;}
	else if((cell_voltage[12] >(3580*12))&&(cell_voltage[12] <(3584*12))){SOC=21;}
	else if((cell_voltage[12] >(3576*12))&&(cell_voltage[12] <(3580*12))){SOC=20;}
	else if((cell_voltage[12] >(3571*12))&&(cell_voltage[12] <(3576*12))){SOC=19;}
	else if((cell_voltage[12] >(3567*12))&&(cell_voltage[12] <(3571*12))){SOC=18;}
	else if((cell_voltage[12] >(3562*12))&&(cell_voltage[12] <(3567*12))){SOC=17;}
	else if((cell_voltage[12] >(3557*12))&&(cell_voltage[12] <(3562*12))){SOC=16;}
	else if((cell_voltage[12] >(3552*12))&&(cell_voltage[12] <(3557*12))){SOC=15;}
	else if((cell_voltage[12] >(3546*12))&&(cell_voltage[12] <(3552*12))){SOC=14;}
	else if((cell_voltage[12] >(3540*12))&&(cell_voltage[12] <(3546*12))){SOC=13;}
	else if((cell_voltage[12] >(3534*12))&&(cell_voltage[12] <(3540*12))){SOC=12;}
	else if((cell_voltage[12] >(3528*12))&&(cell_voltage[12] <(3534*12))){SOC=11;}
	else if((cell_voltage[12] >(3521*12))&&(cell_voltage[12] <(3528*12))){SOC=10;}
	else if((cell_voltage[12] >(3513*12))&&(cell_voltage[12] <(3521*12))){SOC=9;}
	else if((cell_voltage[12] >(3506*12))&&(cell_voltage[12] <(3513*12))){SOC=8;}
	else if((cell_voltage[12] >(3498*12))&&(cell_voltage[12] <(3506*12))){SOC=7;}
	else if((cell_voltage[12] >(3489*12))&&(cell_voltage[12] <(3498*12))){SOC=6;}
	else if((cell_voltage[12] >(3480*12))&&(cell_voltage[12] <(3489*12))){SOC=5;}
	else if((cell_voltage[12] >(3470*12))&&(cell_voltage[12] <(3480*12))){SOC=4;}
	else if((cell_voltage[12] >(3460*12))&&(cell_voltage[12] <(3470*12))){SOC=3;}
	else if((cell_voltage[12] >(3449*12))&&(cell_voltage[12] <(3460*12))){SOC=2;}
	else if((cell_voltage[12] >(3438*12))&&(cell_voltage[12] <(3449*12))){SOC=1;}
	else if( cell_voltage[12] <(3438*12)){SOC=0;}
	
	cell_voltage[13] = SOC;
	
  shang[34]=(char)(cell_voltage[13] >> 8);
  shang[35]=(char)(cell_voltage[13] &0XFF);

	
	shang2[16]=(char)shang[34];
  shang2[17]=(char)shang[35];
	
	can_buf6[4]=(char)shang[34];
	can_buf6[5]=(char)shang[35];

}
 void Get_Cell_Voltage(void)
{
			char vi;
	char l = 0;
	
	unsigned int sum = 0;
    int n = 0;
	int i;
			
	for(l;l<2;l++)
	{
				for(vi=0;vi<12;vi++)
		{	
		 cell_voltage1[l][vi]=cell_codes[l][vi]/10;
			
		 shang[vi+2+vi]=(char)(cell_voltage[vi]>>8);
		 shang[vi+3+vi]=(char)(cell_voltage[vi]&0X00FF);
		
		}
	}
	
	bmsbuf[0] = 0xAA;
	bmsbuf[1] = 0x55;
	bmsbuf[2] = 0x01;
	bmsbuf[3] = 0x03;
	bmsbuf[4] = 0x58;
	bmsbuf[5] = cell_voltage1[0][0]&0x00ff;
	bmsbuf[6] = (cell_voltage1[0][0]&0xff00)>>8;
	bmsbuf[9] = cell_voltage1[0][1];
	bmsbuf[13] = cell_voltage1[0][2];
	bmsbuf[17] = cell_voltage1[0][3];
	bmsbuf[21] = cell_voltage1[0][6];
	bmsbuf[25] = cell_voltage1[0][7];
	bmsbuf[29] = cell_voltage1[0][8];
	bmsbuf[33] = cell_voltage1[0][9];
	bmsbuf[93] = 0x7C;
	
	bmsbuf1[0] = 0xAA;
	bmsbuf1[1] = 0x55;
	bmsbuf1[2] = 0x02;
	bmsbuf1[3] = 0x03;
	bmsbuf1[4] = 0x58;
	bmsbuf1[5] = cell_voltage1[1][0];
	bmsbuf1[9] = cell_voltage1[1][1];
	bmsbuf1[13] = cell_voltage1[1][2];
	bmsbuf1[17] = cell_voltage1[1][3];
	bmsbuf1[21] = cell_voltage1[1][6];
	bmsbuf1[25] = cell_voltage1[1][7];
	bmsbuf1[29] = cell_voltage1[1][8];
	bmsbuf1[33] = cell_voltage1[1][9];
	bmsbuf1[93] = 0x7C;
	
	
	

    bmsbuf[n++] = 0xAA;      /* ??1 */
    bmsbuf[n++] = 0x55;      /* ??2 */
    bmsbuf[n++] = 0x01;      /* ??? */
    bmsbuf[n++] = 0x03;      /* ??? */
    bmsbuf[n++] = 0x58;      /* ???? 88 */

    /* 32 ???,??:????? */
    for (i = 0; i < 32; i++) {
        bmsbuf[n++] = (unsigned char)((cell_voltage1[0][i]) & 0xFF);
        bmsbuf[n++] = (unsigned char)((cell_voltage1[0][i] >> 8) & 0xFF);
    }

    /* 12 ???,???,?? */
    for (i = 0; i < 12; i++) {
        unsigned short u = (unsigned short)temp[i];
        bmsbuf[n++] = (unsigned char)(u & 0xFF);
        bmsbuf[n++] = (unsigned char)((u >> 8) & 0xFF);
    }
    /* ?? n == 93 */

    /* ???:? bmsbuf[0] ? bmsbuf[92] */
    for (i = 0; i < n; i++) sum += bmsbuf[i];
    bmsbuf[n++] = (unsigned char)(sum & 0xFF);   /* n == 94 */

    Usart_Send_Array(USART1, bmsbuf, 94);   /* ???? 94,?? sizeof */
	
	
	n = 0;sum = 0;i = 0;
	    bmsbuf[n++] = 0xAA;      /* ??1 */
    bmsbuf[n++] = 0x55;      /* ??2 */
    bmsbuf[n++] = 0x02;      /* ??? */
    bmsbuf[n++] = 0x03;      /* ??? */
    bmsbuf[n++] = 0x58;      /* ???? 88 */

    /* 32 ???,??:????? */
    for (i = 0; i < 32; i++) {
        bmsbuf[n++] = (unsigned char)((cell_voltage1[1][i]) & 0xFF);
        bmsbuf[n++] = (unsigned char)((cell_voltage1[1][i] >> 8) & 0xFF);
    }

    /* 12 ???,???,?? */
    for (i = 0; i < 12; i++) {
        unsigned short u = (unsigned short)temp[i];
        bmsbuf[n++] = (unsigned char)(u & 0xFF);
        bmsbuf[n++] = (unsigned char)((u >> 8) & 0xFF);
    }
    /* ?? n == 93 */

    /* ???:? bmsbuf[0] ? bmsbuf[92] */
    for (i = 0; i < n; i++) sum += bmsbuf[i];
    bmsbuf[n++] = (unsigned char)(sum & 0xFF);   /* n == 94 */

    Usart_Send_Array(USART1, bmsbuf, 94);   /* ???? 94,?? sizeof */
}

	/*
		INA282固定增益G=50。REF=2.5V因此
     Vout=(Isense x Rshunt x 50)+ 2.5V
	*/
void Get_BQ_Current(void)           //计算电流        这里应该做滤波，取一段时间内的数据，做平滑滤波      2.5	V	基准
{
	//**********************电流计算*************************
	/*
	INA282固定增益G=50。REF=2.5V因此
	Vout=(Isense x Rshunt x 50)+ 2.5V
	*/
	static int state_i =10;
	curren_mA = (aux_codes[0][0]);
	//curren_mA = (25000 - curren_mA) ;       //REF3225 2.5V基准    实际基准电压误差 = （2.5-2.4964）/2.5 = 0.144%
	curren_mA = (30000 - curren_mA) ;       //VREF2 3V基准    
	
	if(state_i==10)     //剔除因卡尔曼滤波前期导致的异常数据
	{
		while(state_i--)
		{
		 //curren_mA = KalmanFilter_1ADC(curren_mA );   //原始数据经过卡尔曼滤波
		 //curren_mA = KalmanFilter_2ADC(curren_mA );   //原始数据经过卡尔曼滤波
	   //curren_mA  = MovMiddle((uint16_t)curren_mA);             //中值滤波
			curren_mA = filter((uint16_t)curren_mA);      //中位值平均滤波法（防脉冲干扰平均滤波法）
		}
	}
//	if(abs((int)curren_mA)<10)curren_mA=0;        //取绝对值，小电流忽略不计
	
	shang[36]=(uint32_t)curren_mA >> 8;     //无符号  上位机不支持显示有符号
	shang[37]=(uint32_t)curren_mA & 0X00FF;
	
}

uint8_t Make_Balance_Decision(int mv)     //是否满足开启均衡的条件   mv 为 压差  可设置
{
	uint8_t balance_switch;
	if( (Max-Min)>mv )//均衡开启条件  
	{
		balance_switch=1;
	}
	else
	{
		balance_switch=0;
	}
	return(balance_switch);
}

void  Balance_task(uint16_t mv)    //计算哪个电池需要均衡          代码尚未完成，需要求出需要均衡的电池标号
{
	char i;
	uint16_t V_mask = 0;	
	uint8_t balance_switch = 0;
	balance_switch = Make_Balance_Decision(mv);    //判断最大最小压差＞100mv  则开启均衡
	for(i=0;i<12;i++)
	{
		if(cell_voltage[i]==Max)     //输出所有最大值的位置
		{
			MAX_mask = i+1; 
		}	
		if(cell_voltage[i]==Min)     //输出所有最大值的位置
		{
			MIN_mask = i+1; 
		}			
	}
	V_mask = 0x0001 << (MAX_mask-1);
//	printf("电压最大的编码：%d \r\n",MAX_mask);
//	printf("电压最小的编码：%d \r\n",MIN_mask);
	if(balance_switch)                           //若满足均衡条件
	{
		
		Write_Balance_Commond(V_mask);	  //均衡控制     1为开启，0为关闭  总共12位，
	}
	else 
	{
		Write_Balance_Commond(0x0000);	  //均衡控制     1为开启，0为关闭  总共12位，
	}
}
/***************均衡***********************
//注意：开启均衡后会影响上一节电压，检测电压会偏大，实际测量电压正常，后面再优化
————————该问题已经解决：开启滤波模式MD_FILTERED测量但是温度采集有问题
***********************************************/
//void Balance_Bat(uint16_t mask)
//{
//	uint16_t V_mask = 0;		
//	
//	V_mask = 0x0001 << (mask-1);

//	Write_Balance_Commond(V_mask);	  //均衡控制     1为开启，0为关闭  总共12位，
//	//delay_ms(500);
//	//Write_Balance_Commond(0x0000);	  //均衡控制     1为开启，0为关闭  总共12位，
//}
uint16_t adow_test(void)          //断线检测
{
	uint16_t    adow_pu_codes[15][12];
	uint16_t    adow_pd_codes[15][12];
  int num;
	char i;
	
	uint16_t   buf = 0x0000;
	LTC6804_adcv();      //Starts cell voltage conversion 
	LTC6804_adow_set_pup();        //断线  检测 上拉
	LTC6804_adow_set_pup();        //断线  检测 上拉
	LTC6804_adow_set_pup();        //断线  检测 上拉
	LTC6804_rdcv(0,cell_zu,adow_pu_codes);        //6804获取12节电池电压  

	LTC6804_adow_reset_pup();        //断线  检测 下拉
	LTC6804_adow_reset_pup();        //断线  检测 下拉
	LTC6804_adow_reset_pup();        //断线  检测 下拉
	LTC6804_rdcv(0,cell_zu,adow_pd_codes);        //6804获取12节电池电压 
	
	#ifdef DEBUG
	for(i = 0;i<12;i++)
		{
			printf("电池%d电压：%d mv ; 电池电压：%d mv ;\r\n",(i+1),adow_pu_codes[0][i],adow_pd_codes[0][i]);
		}
	#endif
	
	for(i=1;i<12;i++)
	{
		//num = adow_pu_codes[0][i]-adow_pd_codes[0][i];
		num = abs(adow_pu_codes[0][i]-adow_pd_codes[0][i]);       //求绝对值
		if(num > 4000)
		{
			buf = buf|(0x0001<<i); 	
		}
		if(buf)
		{
			printf("请检查电池连接线，有断线情况，故障码：0x%x \r\n",buf);
		}
	}
	
	return buf;
}


void A1_Init(void)
{
 
 GPIO_InitTypeDef  GPIO_InitStructure;
 	
 RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA|RCC_APB2Periph_GPIOE, ENABLE);	 //使能PB,PE端口时钟
	
 GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1;				 //LED0-->PB.5 端口配置
 GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP; 		 //推挽输出
 GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;		 //IO口速度为50MHz
 GPIO_Init(GPIOA, &GPIO_InitStructure);					 //根据设定参数初始化GPIOB.5
 GPIO_SetBits(GPIOA,GPIO_Pin_1);						 //PB.5 输出高


	
	
	
 
	
}



