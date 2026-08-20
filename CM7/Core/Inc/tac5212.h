/*
 * tac5212.h
 *
 *  Created on: 23-Jun-2026
 *      Author: govin
 */

#ifndef INC_TAC5212_H_
#define INC_TAC5212_H_

#include "main.h"   /* for HAL_StatusTypeDef, I2C_HandleTypeDef */

/* 7-bit I2C address of the TAC5212 with ADDR pin/jumper J75 shorted to ground.
 * HAL_I2C functions expect the address already shifted left by 1 (8-bit form). */
#define TAC5212_I2C_ADDR        (0x50U << 1)
uint8_t TAC5212_ReadReg(I2C_HandleTypeDef *hi2c, uint8_t reg);
/* Returns HAL_OK if every register write in the init sequence succeeded.
 * Returns the first HAL error code encountered otherwise (and aborts early). */
HAL_StatusTypeDef TAC5212_Init(I2C_HandleTypeDef *hi2c);

/* Convenience: mute (power down DAC outputs) / unmute (re-power DAC outputs). */
HAL_StatusTypeDef TAC5212_Mute(I2C_HandleTypeDef *hi2c, uint8_t mute);


#endif /* INC_TAC5212_H_ */
