#include "emm_v5.h"
#include "offline.h"

static bool tx_failed;
bool Emm_TxFailed(void) { return tx_failed; }

static UART_HandleTypeDef *s_emm_uart = NULL;

static void Emm_V5_SendBytes(const uint8_t *buf, uint16_t len)
{
    if (s_emm_uart == NULL || buf == NULL || len == 0) {
        tx_failed = true;
        return;
    }
    if ((tx_failed || Offline_KeyStop()) && buf[1] != 0xFE && buf[1] != 0x9C) return;
    if (HAL_UART_Transmit(s_emm_uart, (uint8_t *)buf, len, 10) != HAL_OK) tx_failed = true;
}

void Emm_V5_Init(UART_HandleTypeDef *huart)
{
    s_emm_uart = huart;
}

void Emm_V5_En_Control(uint8_t addr, bool state, bool snF)
{
    uint8_t cmd[6];
    cmd[0] = addr;
    cmd[1] = 0xF3;
    cmd[2] = 0xAB;
    cmd[3] = (uint8_t)(state ? 0x01 : 0x00);
    cmd[4] = (uint8_t)(snF ? 0x01 : 0x00);
    cmd[5] = EMM_V5_CHECKSUM;

    Emm_V5_SendBytes(cmd, sizeof(cmd));
}

void Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, bool snF)
{
    uint8_t cmd[8];
    cmd[0] = addr;
    cmd[1] = 0xF6;
    cmd[2] = dir;
    cmd[3] = (uint8_t)((vel >> 8) & 0xFF);
    cmd[4] = (uint8_t)(vel & 0xFF);
    cmd[5] = acc;
    cmd[6] = (uint8_t)(snF ? 0x01 : 0x00);
    cmd[7] = EMM_V5_CHECKSUM;

    Emm_V5_SendBytes(cmd, sizeof(cmd));
}

void Emm_V5_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc,
                        uint32_t clk, bool raF, bool snF)
{
    uint8_t cmd[13];
    cmd[0]  = addr;
    cmd[1]  = 0xFD;
    cmd[2]  = dir;
    cmd[3]  = (uint8_t)((vel >> 8) & 0xFF);
    cmd[4]  = (uint8_t)(vel & 0xFF);
    cmd[5]  = acc;
    cmd[6]  = (uint8_t)((clk >> 24) & 0xFF);
    cmd[7]  = (uint8_t)((clk >> 16) & 0xFF);
    cmd[8]  = (uint8_t)((clk >> 8)  & 0xFF);
    cmd[9]  = (uint8_t)(clk & 0xFF);
    cmd[10] = (uint8_t)(raF ? 0x01 : 0x00);
    cmd[11] = (uint8_t)(snF ? 0x01 : 0x00);
    cmd[12] = EMM_V5_CHECKSUM;

    Emm_V5_SendBytes(cmd, sizeof(cmd));
}

void Emm_V5_Synchronous_motion(uint8_t addr)
{
    uint8_t cmd[4];
    cmd[0] = addr;
    cmd[1] = 0xFF;
    cmd[2] = 0x66;
    cmd[3] = EMM_V5_CHECKSUM;

    Emm_V5_SendBytes(cmd, sizeof(cmd));
}

void Emm_V5_Stop_Now(uint8_t addr, bool snF)
{
    uint8_t cmd[5];
    cmd[0] = addr;
    cmd[1] = 0xFE;
    cmd[2] = 0x98;
    cmd[3] = (uint8_t)(snF ? 0x01 : 0x00);
    cmd[4] = EMM_V5_CHECKSUM;

    Emm_V5_SendBytes(cmd, sizeof(cmd));
}

void Emm_V5_Reset_CurPos_To_Zero(uint8_t addr)
{
    uint8_t cmd[4];
    cmd[0] = addr;
    cmd[1] = 0x0A;
    cmd[2] = 0x6D;
    cmd[3] = EMM_V5_CHECKSUM;

    Emm_V5_SendBytes(cmd, sizeof(cmd));
}

void Emm_V5_Reset_Clog_Pro(uint8_t addr)
{
    uint8_t cmd[4];
    cmd[0] = addr;
    cmd[1] = 0x0E;
    cmd[2] = 0x52;
    cmd[3] = EMM_V5_CHECKSUM;

    Emm_V5_SendBytes(cmd, sizeof(cmd));
}

void Emm_V5_Origin_Set_O(uint8_t addr, bool svF)
{
    uint8_t cmd[5];
    cmd[0] = addr;
    cmd[1] = 0x93;
    cmd[2] = 0x88;
    cmd[3] = (uint8_t)(svF ? 0x01 : 0x00);
    cmd[4] = EMM_V5_CHECKSUM;

    Emm_V5_SendBytes(cmd, sizeof(cmd));
}

void Emm_V5_Origin_Modify_Params(uint8_t addr, bool svF, uint8_t o_mode,
                                 uint8_t o_dir, uint16_t o_vel, uint32_t o_tm,
                                 uint16_t sl_vel, uint16_t sl_ma, uint16_t sl_ms, bool potF)
{
    uint8_t cmd[20];
    cmd[0]  = addr;
    cmd[1]  = 0x4C;
    cmd[2]  = 0xAE;
    cmd[3]  = (uint8_t)(svF ? 0x01 : 0x00);
    cmd[4]  = o_mode;
    cmd[5]  = o_dir;
    cmd[6]  = (uint8_t)((o_vel >> 8) & 0xFF);
    cmd[7]  = (uint8_t)(o_vel & 0xFF);
    cmd[8]  = (uint8_t)((o_tm >> 24) & 0xFF);
    cmd[9]  = (uint8_t)((o_tm >> 16) & 0xFF);
    cmd[10] = (uint8_t)((o_tm >> 8)  & 0xFF);
    cmd[11] = (uint8_t)(o_tm & 0xFF);
    cmd[12] = (uint8_t)((sl_vel >> 8) & 0xFF);
    cmd[13] = (uint8_t)(sl_vel & 0xFF);
    cmd[14] = (uint8_t)((sl_ma >> 8) & 0xFF);
    cmd[15] = (uint8_t)(sl_ma & 0xFF);
    cmd[16] = (uint8_t)((sl_ms >> 8) & 0xFF);
    cmd[17] = (uint8_t)(sl_ms & 0xFF);
    cmd[18] = (uint8_t)(potF ? 0x01 : 0x00);
    cmd[19] = EMM_V5_CHECKSUM;

    Emm_V5_SendBytes(cmd, sizeof(cmd));
}

void Emm_V5_Origin_Trigger_Return(uint8_t addr, uint8_t o_mode, bool snF)
{
    uint8_t cmd[5];
    cmd[0] = addr;
    cmd[1] = 0x9A;
    cmd[2] = o_mode;
    cmd[3] = (uint8_t)(snF ? 0x01 : 0x00);
    cmd[4] = EMM_V5_CHECKSUM;

    Emm_V5_SendBytes(cmd, sizeof(cmd));
}

void Emm_V5_Origin_Interrupt(uint8_t addr)
{
    uint8_t cmd[4];
    cmd[0] = addr;
    cmd[1] = 0x9C;
    cmd[2] = 0x48;
    cmd[3] = EMM_V5_CHECKSUM;

    Emm_V5_SendBytes(cmd, sizeof(cmd));
}
