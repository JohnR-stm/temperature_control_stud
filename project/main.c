/**
 * Copyright (c) 2026 IvanRomanov
 * Licensed under the MIT License. See LICENSE file in the project root.
 */

#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>


#include "system_init.h"
#include "stm32f4xx_ll_bus.h"
#include "stm32f4xx_ll_gpio.h"
#include "stm32f4xx_ll_usart.h"
#include "stm32f4xx_ll_dma.h"
#include "stm32f4xx_ll_spi.h"


char string_A[] = "Hello, I'm STM32G070! \r\n";
char string_B[] = "I am glad to see you! \r\n";


#define START_PACKET    0x3A
#define END_PACKET      0x0D


uint32_t pwm = 100;
#define PULSE_WIDTH 255

// ----- PID ----///
uint8_t PID_flag = 0;
float T_set = 0.0f;
float T_err = 0.0f;
const float PID_Kp = 8.8f;
const float PID_Kidt = 0.0025f; // Ki * dt
float PID_P = 0.0f;
float PID_I = 0.0f;
float PID_Imin = 0.0f;
float MIN_I = 0.0f;
float K0_rev = 0.51f;
float Room_temp = 20.0f;
#define INT_WINDOW 40.0f
// ---------------///

float Int_min(void);

// ---------------///

uint32_t calc_pwm(float Temp)
{
  float pwm_rel = 0.0f;
  float err = 0.0f;
  uint32_t pwm_ = 0;

  err = T_set - Temp;
  // PID_I = Int_min();
  if (err < INT_WINDOW)
  {
    PID_I = PID_I + PID_Kidt * err;
    if (PID_I < PID_Imin)
      PID_I = PID_Imin;
  }
  else PID_I = PID_Imin;
  PID_P = PID_Kp * err;
  
  pwm_rel = PID_P + PID_I;
  
  if (pwm_rel > 255.0f)
    pwm_rel = 255.0f;
  else if (pwm_rel < 0.0f)
    pwm_rel = 0.0f;
  //pwm_rel = pwm_rel * 255;
  pwm_ = (uint32_t)pwm_rel;
  if (pwm_ > PULSE_WIDTH) pwm_ = PULSE_WIDTH;
  return pwm_;
}

// ---------------///

float Int_min(void)
{
  float int_min = 0.0f;
  int_min = K0_rev * (T_set - Room_temp);
  if (int_min <= 0.0f) return 0.0f;
  return int_min;
}

// ---------------///

volatile uint8_t received_byte = 0;

#define RX_BUF_SIZE 64
uint8_t rx_dma_buffer[RX_BUF_SIZE]; // for DMA

#define  MB_BUF_SIZE    20
typedef struct {
    uint8_t     buffer[MB_BUF_SIZE];
    uint8_t     pos;
    _Bool       frameReady;
} DataBuf_t;

DataBuf_t data_buf;


uint16_t last_pos = 0;              




void pwm_init(void);
void uart_init(void);
void SPI1_MAX6675_Init(void);
void UART1_SendString(const char *str);

void MB_fill_buffer(DataBuf_t *mb);
void check_command(DataBuf_t *mb);

uint16_t Read_Temperature(void);
float MAX6675_Read_Temperature(void);

volatile bool system_active = false;
volatile uint32_t custom_value = 0;


//----------------------------------------------------------------------------
// MAIN
//----------------------------------------------------------------------------

int main(void)
{
  char tx_buffer[32];
  float current_temperature = 0.0f;
  
  system_clock_config();
  pwm_init();
  uart_init();
  SPI1_MAX6675_Init();    
  system_delay(500);
    
  while (1)
  {
    if(system_active)
    {
      current_temperature = MAX6675_Read_Temperature();
      if (current_temperature == -999.0f)
      {
        snprintf(tx_buffer, sizeof(tx_buffer), "ERROR: NO SENSOR\r\n");
        current_temperature = 300;
      }
      else
      {
        snprintf(tx_buffer, sizeof(tx_buffer), "%.2f\r\n", current_temperature);
      }
      UART1_SendString(tx_buffer);
        
      if (PID_flag == 1)
        pwm = calc_pwm(current_temperature);
      else PID_I = 0.0f;
      
      LL_GPIO_SetOutputPin(GPIOA, LL_GPIO_PIN_6);
      system_delay(pwm);
      LL_GPIO_ResetOutputPin(GPIOA, LL_GPIO_PIN_6);
      system_delay(PULSE_WIDTH - pwm);
    }
    else
    {
      system_delay(100);
      LL_GPIO_ResetOutputPin(GPIOA, LL_GPIO_PIN_6);
    }
  }
  
    
}



void pwm_init(void)
{

  LL_GPIO_InitTypeDef GPIO_InitStruct = {0};

  //--- GPIO Ports Clock Enable ---//
  if  ( LL_AHB1_GRP1_IsEnabledClock(LL_AHB1_GRP1_PERIPH_GPIOA) )
  { } else LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOA);
  
  //--- GREEN LED Init ---//
  LL_GPIO_ResetOutputPin(GPIOA, LL_GPIO_PIN_6 | LL_GPIO_PIN_7);
  GPIO_InitStruct.Pin = LL_GPIO_PIN_6 | LL_GPIO_PIN_7;
  GPIO_InitStruct.Mode = LL_GPIO_MODE_OUTPUT;
  GPIO_InitStruct.Speed = LL_GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
  GPIO_InitStruct.Pull = LL_GPIO_PULL_NO;
  LL_GPIO_Init(GPIOA, &GPIO_InitStruct); 
}


//--- UART ---///

void uart_init(void)
{
    if  ( LL_AHB1_GRP1_IsEnabledClock(LL_AHB1_GRP1_PERIPH_GPIOA) )
  { } else LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOA);
  
    //--- RX  TX   Init ---//
  LL_GPIO_InitTypeDef GPIO_InitStruct = {0};
  LL_GPIO_ResetOutputPin(GPIOA, LL_GPIO_PIN_9 | LL_GPIO_PIN_10);
  GPIO_InitStruct.Pin = LL_GPIO_PIN_9 | LL_GPIO_PIN_10;
  GPIO_InitStruct.Mode = LL_GPIO_MODE_ALTERNATE;
  GPIO_InitStruct.Speed = LL_GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Pull = LL_GPIO_PULL_NO;
  GPIO_InitStruct.Alternate = LL_GPIO_AF_7;
  LL_GPIO_Init(GPIOA, &GPIO_InitStruct); 
  
  //---- interrupts init ----//
  NVIC_SetPriority(USART1_IRQn, 5);
  NVIC_EnableIRQ(USART1_IRQn);
  
  //----- DMA -------//
  /* DMA controller clock enable */
  LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA2);
  /* DMA Config */
  LL_DMA_SetChannelSelection(DMA2, LL_DMA_STREAM_2, LL_DMA_CHANNEL_4);
  LL_DMA_SetDataTransferDirection(DMA2, LL_DMA_STREAM_2, LL_DMA_DIRECTION_PERIPH_TO_MEMORY);
  LL_DMA_SetStreamPriorityLevel(DMA2, LL_DMA_STREAM_2, LL_DMA_PRIORITY_LOW);
  LL_DMA_SetMode(DMA2, LL_DMA_STREAM_2, LL_DMA_MODE_CIRCULAR);
  LL_DMA_SetPeriphIncMode(DMA2, LL_DMA_STREAM_2, LL_DMA_PERIPH_NOINCREMENT);
  LL_DMA_SetMemoryIncMode(DMA2, LL_DMA_STREAM_2, LL_DMA_MEMORY_INCREMENT);
  LL_DMA_SetPeriphSize(DMA2, LL_DMA_STREAM_2, LL_DMA_PDATAALIGN_BYTE);
  LL_DMA_SetMemorySize(DMA2, LL_DMA_STREAM_2, LL_DMA_MDATAALIGN_BYTE);
  LL_DMA_DisableFifoMode(DMA2, LL_DMA_STREAM_2);
  /* DMA Interrupts  */
  /* DMA2_Stream2_IRQn interrupt configuration */
 // NVIC_SetPriority(DMA2_Stream2_IRQn, NVIC_EncodePriority(NVIC_GetPriorityGrouping(),0, 0));
 // NVIC_EnableIRQ(DMA2_Stream2_IRQn);
  /* DMA memory */
  LL_DMA_ConfigAddresses(DMA2, LL_DMA_STREAM_2, 
                         LL_USART_DMA_GetRegAddr(USART1), 
                         (uint32_t)rx_dma_buffer, 
                         LL_DMA_DIRECTION_PERIPH_TO_MEMORY);
  
  LL_DMA_SetDataLength(DMA2, LL_DMA_STREAM_2, RX_BUF_SIZE);
  /* Enable DMA and interrupt */
  LL_DMA_EnableStream(DMA2, LL_DMA_STREAM_2);
 
  
  //---- USART1 ------//
  LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_USART1);
  
  LL_USART_InitTypeDef Uart1 = {0};
  Uart1.BaudRate = 115200;
  Uart1.DataWidth = LL_USART_DATAWIDTH_8B;
  Uart1.HardwareFlowControl= LL_USART_HWCONTROL_NONE;
  Uart1.OverSampling = LL_USART_OVERSAMPLING_16;
  Uart1.Parity = LL_USART_PARITY_NONE;
  Uart1.StopBits = LL_USART_STOPBITS_1;
  Uart1.TransferDirection = LL_USART_DIRECTION_TX_RX;
  LL_USART_Init(USART1, &Uart1);
  
  LL_USART_EnableDMAReq_RX(USART1);
  LL_USART_EnableIT_IDLE(USART1);
  
  LL_USART_Enable(USART1);
}






//--- UART HANDLER ---///

void USART1_IRQHandler(void)
{
    if (LL_USART_IsActiveFlag_IDLE(USART1) && LL_USART_IsEnabledIT_IDLE(USART1))
    {
        //received_byte = LL_USART_ReceiveData8(USART1); 
      MB_fill_buffer(&data_buf);
        LL_USART_ClearFlag_IDLE(USART1);
    }

    if (LL_USART_IsActiveFlag_ORE(USART1))
    {
        LL_USART_ClearFlag_ORE(USART1);
    }
}





//---- SPI -----//

void SPI1_MAX6675_Init(void)
{
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOB);
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SPI1);

    LL_GPIO_InitTypeDef gpio_init = {0};
    gpio_init.Pin = LL_GPIO_PIN_3 | LL_GPIO_PIN_4;
    gpio_init.Mode = LL_GPIO_MODE_ALTERNATE;
    gpio_init.Speed = LL_GPIO_SPEED_FREQ_HIGH;
    gpio_init.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
    gpio_init.Pull = LL_GPIO_PULL_NO;
    gpio_init.Alternate = LL_GPIO_AF_5; // AF5 —  SPI1 
    LL_GPIO_Init(GPIOB, &gpio_init);

    gpio_init.Pin = LL_GPIO_PIN_5;
    gpio_init.Mode = LL_GPIO_MODE_OUTPUT;
    gpio_init.Pull = LL_GPIO_PULL_UP;
    LL_GPIO_Init(GPIOB, &gpio_init);
    LL_GPIO_SetOutputPin(GPIOB, LL_GPIO_PIN_5);


    LL_SPI_InitTypeDef spi_init = {0};
    spi_init.TransferDirection = LL_SPI_FULL_DUPLEX; 
    spi_init.Mode = LL_SPI_MODE_MASTER;              
    spi_init.DataWidth = LL_SPI_DATAWIDTH_16BIT;     // MAX6675  16 bit!
    spi_init.ClockPolarity = LL_SPI_POLARITY_LOW;    // CPOL = 0
    spi_init.ClockPhase = LL_SPI_PHASE_1EDGE;        // CPHA = 0
    spi_init.NSS = LL_SPI_NSS_SOFT;                  // Program CS

    spi_init.BaudRate = LL_SPI_BAUDRATEPRESCALER_DIV32; 
    spi_init.BitOrder = LL_SPI_MSB_FIRST;
    spi_init.CRCCalculation = LL_SPI_CRCCALCULATION_DISABLE;
    
    LL_SPI_Init(SPI1, &spi_init);
    LL_SPI_Enable(SPI1); 
}



float MAX6675_Read_Temperature(void)
{
    uint16_t raw_data = 0;
    LL_GPIO_ResetOutputPin(GPIOB, LL_GPIO_PIN_5);
    LL_SPI_TransmitData16(SPI1, 0xFFFF);
    while (!LL_SPI_IsActiveFlag_RXNE(SPI1));
    raw_data = LL_SPI_ReceiveData16(SPI1);
    LL_GPIO_SetOutputPin(GPIOB, LL_GPIO_PIN_5);
    if (raw_data & 0x0004) 
    {
        return -999.0f; 
    }
    raw_data >>= 3;
    return (float)raw_data * 0.25f;
}


uint16_t Read_Temperature(void)
{
    uint16_t raw_data = 0;
    LL_GPIO_ResetOutputPin(GPIOB, LL_GPIO_PIN_5);
    LL_SPI_TransmitData16(SPI1, 0xFFFF);
    while (!LL_SPI_IsActiveFlag_RXNE(SPI1));
    raw_data = LL_SPI_ReceiveData16(SPI1);
    LL_GPIO_SetOutputPin(GPIOB, LL_GPIO_PIN_5);
    if (raw_data & 0x0004) 
    {
        return 0; 
    }
    raw_data >>= 3;
    return raw_data;
}


///////////////////////////////////////////////////////////////////


//////////////////////////////////////////////////////////////////


void MB_fill_buffer(DataBuf_t *mb)
{
  ///--- current DMA position ---///
  uint16_t current_pos = RX_BUF_SIZE - LL_DMA_GetDataLength(DMA2, LL_DMA_STREAM_2);

  ///--- start from last position ---///
  while(last_pos != current_pos)
  {
    uint8_t byte = rx_dma_buffer[last_pos];
    
    ///--- beginning of the package ---///
    if (byte == START_PACKET) 
    {
      mb->pos = 0;
      mb->frameReady = false;
    }
    
    if (byte == END_PACKET && mb->pos > 1) 
    {
      ///--- equate 'END_PACKET' to '\0' ---///
      mb->buffer[mb->pos] = '\0';
      mb->frameReady = true;
#ifdef EXEC_ALL_CMD
      MB_check_command(mb);
#endif
    }
    else
      mb->buffer[mb->pos] = byte;
    last_pos++;
    mb->pos++;
    if (last_pos >= RX_BUF_SIZE) last_pos = 0;  /// Cycle buffer
    if (mb->pos >= MB_BUF_SIZE) mb->pos = 0;    /// Overflow protection
  }
  
  ///--- comand processing ---///
  check_command(mb);
}




void check_command(DataBuf_t *mb)
{
    if (!mb->frameReady || mb->pos == 0) 
    {
        return;
    }
    
    uint32_t parsed_val = 0;
    
    //char *cmd_str = (char*)mb->buffer;

    if (strcmp((char*)mb->buffer, ":start") == 0)
    {
      PID_I = Int_min();
      PID_Imin = PID_I;
      system_active = true;
    }
    

    else if (strcmp((char*)mb->buffer, ":stop") == 0)
    {
      system_active = false;
      pwm = 0;
      PID_flag = 0;
    }
    
    else if (strcmp((char*)mb->buffer, ":off") == 0)
    {
      pwm = 0;
      PID_flag = 0;
    }
    
    
    else if (strncmp((char*)mb->buffer, ":set ", 5) == 0) 
    {
      if (sscanf((char*)mb->buffer, ":set %ld", &parsed_val) == 1)  
      {
        if(parsed_val < 256)
        {
          if(parsed_val < 5)
            parsed_val = 5;
          PID_flag = 0;
          pwm = parsed_val;
        }
      }
    }
    
    else if (strncmp((char*)mb->buffer, ":temp ", 6) == 0) 
    {
      if (sscanf((char*)mb->buffer, ":temp %ld", &parsed_val) == 1)  
      {
        if(parsed_val > 280)
          parsed_val = 280;
        else if(parsed_val < 45)
          parsed_val = 45;
       T_set = (float)parsed_val;
       PID_flag = 1;    
      }
    }


    else
    {

    }
    mb->pos = 0;
    mb->frameReady = false;
}



////////////////////////////////////////////////////////////////////////////////////

void UART1_SendString(const char *str)
{
    while (*str)
    {
        while (!LL_USART_IsActiveFlag_TXE(USART1));
        LL_USART_TransmitData8(USART1, (uint8_t)*str++);
    }

    while (!LL_USART_IsActiveFlag_TC(USART1));
}


