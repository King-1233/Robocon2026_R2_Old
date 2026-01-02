#ifndef __EMM_V5_H
#define __EMM_V5_H

#include "usart.h"
#include "stdbool.h"

/**********************************************************
***	Emm_V6.0�����ջ���������
***	��д���ߣ�ZHANGDATOU
***	����֧�֣��Ŵ�ͷ�ջ��ŷ�
***	�Ա����̣�https://zhangdatou.taobao.com
***	CSDN���ͣ�http s://blog.csdn.net/zhangdatou666
***	qq����Ⱥ��262438510
**********************************************************/

#define		ABS(x)		((x) > 0 ? (x) : -(x)) 

typedef enum {
	S_VER2   = 0,			/* ��ȡ�̼��汾�Ͷ�Ӧ��Ӳ���汾 */
	S_RL2   = 1,			/* ��ȡ��ȡ���������� */
	S_PID2   = 2,			/* ��ȡPID���� */
	S_VBUS2  = 3,			/* ��ȡ���ߵ�ѹ */
	S_CPHA2  = 5,			/* ��ȡ����� */
	S_ENCL2  = 7,			/* ��ȡ�������Ի�У׼��ı�����ֵ */
	S_TPOS2  = 8,			/* ��ȡ���Ŀ��λ�ýǶ� */
	S_VEL2   = 9,			/* ��ȡ���ʵʱת�� */
	S_CPOS2  = 10,			/* ��ȡ���ʵʱλ�ýǶ� */
	S_PERR2  = 11,			/* ��ȡ���λ�����Ƕ� */
	S_FLAG2 = 13,			/* ��ȡʹ��/��λ/��ת״̬��־λ */
	S_Conf2  = 14,			/* ��ȡ�������� */
	S_State2 = 15,			/* ��ȡϵͳ״̬���� */
	S_ORG2   = 16,     /* ��ȡ���ڻ���/����ʧ��״̬��־λ */
}SysParams_t2;


/**********************************************************
*** ע�⣺ÿ�������Ĳ����ľ���˵��������Ķ�Ӧ������ע��˵��
**********************************************************/
void Emm_V5_Reset_CurPos_To_Zero(uint8_t addr); // ����ǰλ������
void Emm_V5_Reset_Clog_Pro(uint8_t addr); // �����ת����
void Emm_V5_Read_Sys_Params(uint8_t addr, SysParams_t2 s); // ��ȡ����
void Emm_V5_Modify_Ctrl_Mode(uint8_t addr, bool svF, uint8_t ctrl_mode); // ���������޸Ŀ���/�ջ�����ģʽ
void Emm_V5_En_Control(uint8_t addr, bool state, bool snF); // ���ʹ�ܿ���
void Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, bool snF); // �ٶ�ģʽ����
void Emm_V5_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, uint32_t clk, bool raF, bool snF); // λ��ģʽ����
void Emm_V5_Stop_Now(uint8_t addr, bool snF); // �õ������ֹͣ�˶�
void Emm_V5_Synchronous_motion(uint8_t addr); // �������ͬ����ʼ�˶�
void Emm_V5_Origin_Set_O(uint8_t addr, bool svF); // ���õ�Ȧ��������λ��
void Emm_V5_Origin_Modify_Params(uint8_t addr, bool svF, uint8_t o_mode, uint8_t o_dir, uint16_t o_vel, uint32_t o_tm, uint16_t sl_vel, uint16_t sl_ma, uint16_t sl_ms, bool potF); // �޸Ļ������
void Emm_V5_Origin_Trigger_Return(uint8_t addr, uint8_t o_mode, bool snF); // �������������
void Emm_V5_Origin_Interrupt(uint8_t addr); // ǿ���жϲ��˳�����

#endif
