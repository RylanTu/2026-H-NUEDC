#include "serial_links.h"

#include "misc.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"

#define CAMERA_RX_SIZE  128U
#define CAMERA_TX_SIZE   64U
#define M0_RX_SIZE      256U
#define M0_TX_SIZE      256U

typedef struct
{
    uint8_t *data;
    uint16_t size;
    volatile uint16_t head;
    volatile uint16_t tail;
} ByteRing_t;

static uint8_t s_camera_rx_data[CAMERA_RX_SIZE];
static uint8_t s_camera_tx_data[CAMERA_TX_SIZE];
static uint8_t s_m0_rx_data[M0_RX_SIZE];
static uint8_t s_m0_tx_data[M0_TX_SIZE];

static ByteRing_t s_camera_rx = {
    s_camera_rx_data, CAMERA_RX_SIZE, 0U, 0U
};
static ByteRing_t s_camera_tx = {
    s_camera_tx_data, CAMERA_TX_SIZE, 0U, 0U
};
static ByteRing_t s_m0_rx = {
    s_m0_rx_data, M0_RX_SIZE, 0U, 0U
};
static ByteRing_t s_m0_tx = {
    s_m0_tx_data, M0_TX_SIZE, 0U, 0U
};

static volatile uint16_t s_camera_rx_overflow = 0U;
static volatile uint16_t s_m0_rx_overflow = 0U;
static volatile uint16_t s_tx_overflow = 0U;

static bool RingPush(ByteRing_t *ring, uint8_t byte)
{
    uint16_t next = (uint16_t)(ring->head + 1U);
    if (next >= ring->size)
    {
        next = 0U;
    }
    if (next == ring->tail)
    {
        return false;
    }
    ring->data[ring->head] = byte;
    ring->head = next;
    return true;
}

static bool RingPop(ByteRing_t *ring, uint8_t *byte)
{
    uint16_t next;

    if ((byte == 0) || (ring->head == ring->tail))
    {
        return false;
    }
    *byte = ring->data[ring->tail];
    next = (uint16_t)(ring->tail + 1U);
    if (next >= ring->size)
    {
        next = 0U;
    }
    ring->tail = next;
    return true;
}

static bool RingWrite(ByteRing_t *ring,
                      const uint8_t *data,
                      uint16_t length)
{
    uint16_t used;
    uint16_t free_bytes;
    uint16_t index;

    if ((data == 0) || (length == 0U))
    {
        return false;
    }

    if (ring->head >= ring->tail)
    {
        used = (uint16_t)(ring->head - ring->tail);
    }
    else
    {
        used = (uint16_t)(ring->size - ring->tail + ring->head);
    }
    free_bytes = (uint16_t)(ring->size - used - 1U);
    if (free_bytes < length)
    {
        return false;
    }

    for (index = 0U; index < length; ++index)
    {
        (void)RingPush(ring, data[index]);
    }
    return true;
}

static void SerialLinks_InitUsart(USART_TypeDef *usart,
                                  uint32_t baudrate)
{
    USART_InitTypeDef init;

    USART_StructInit(&init);
    init.USART_BaudRate = baudrate;
    init.USART_WordLength = USART_WordLength_8b;
    init.USART_StopBits = USART_StopBits_1;
    init.USART_Parity = USART_Parity_No;
    init.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    init.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(usart, &init);
    USART_ITConfig(usart, USART_IT_RXNE, ENABLE);
    USART_Cmd(usart, ENABLE);
}

void SerialLinks_Init(void)
{
    GPIO_InitTypeDef gpio;
    NVIC_InitTypeDef nvic;

    s_camera_rx.head = s_camera_rx.tail = 0U;
    s_camera_tx.head = s_camera_tx.tail = 0U;
    s_m0_rx.head = s_m0_rx.tail = 0U;
    s_m0_tx.head = s_m0_tx.tail = 0U;
    s_camera_rx_overflow = 0U;
    s_m0_rx_overflow = 0U;
    s_tx_overflow = 0U;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                          RCC_APB2Periph_GPIOB |
                          RCC_APB2Periph_USART1,
                          ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Pin = GPIO_Pin_9;
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_10;
    GPIO_Init(GPIOB, &gpio);

    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    gpio.GPIO_Pin = GPIO_Pin_10;
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_11;
    GPIO_Init(GPIOB, &gpio);

    SerialLinks_InitUsart(USART1, 115200U);
    SerialLinks_InitUsart(USART3, 115200U);

    nvic.NVIC_IRQChannelPreemptionPriority = 1U;
    nvic.NVIC_IRQChannelSubPriority = 0U;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    nvic.NVIC_IRQChannel = USART1_IRQn;
    NVIC_Init(&nvic);
    nvic.NVIC_IRQChannel = USART3_IRQn;
    NVIC_Init(&nvic);
}

bool SerialLinks_CameraReadByte(uint8_t *byte)
{
    return RingPop(&s_camera_rx, byte);
}

bool SerialLinks_M0ReadByte(uint8_t *byte)
{
    return RingPop(&s_m0_rx, byte);
}

bool SerialLinks_CameraWrite(const uint8_t *data, uint16_t length)
{
    bool ok;

    USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
    ok = RingWrite(&s_camera_tx, data, length);
    if (ok)
    {
        USART_ITConfig(USART1, USART_IT_TXE, ENABLE);
    }
    else
    {
        ++s_tx_overflow;
    }
    return ok;
}

bool SerialLinks_M0Write(const uint8_t *data, uint16_t length)
{
    bool ok;

    USART_ITConfig(USART3, USART_IT_TXE, DISABLE);
    ok = RingWrite(&s_m0_tx, data, length);
    if (ok)
    {
        USART_ITConfig(USART3, USART_IT_TXE, ENABLE);
    }
    else
    {
        ++s_tx_overflow;
    }
    return ok;
}

void SerialLinks_USART1_IRQHandler(void)
{
    uint8_t byte;

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        byte = (uint8_t)USART_ReceiveData(USART1);
        if (!RingPush(&s_camera_rx, byte))
        {
            ++s_camera_rx_overflow;
        }
    }
    if (USART_GetITStatus(USART1, USART_IT_TXE) != RESET)
    {
        if (RingPop(&s_camera_tx, &byte))
        {
            USART_SendData(USART1, byte);
        }
        else
        {
            USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
        }
    }
}

void SerialLinks_USART3_IRQHandler(void)
{
    uint8_t byte;

    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
    {
        byte = (uint8_t)USART_ReceiveData(USART3);
        if (!RingPush(&s_m0_rx, byte))
        {
            ++s_m0_rx_overflow;
        }
    }
    if (USART_GetITStatus(USART3, USART_IT_TXE) != RESET)
    {
        if (RingPop(&s_m0_tx, &byte))
        {
            USART_SendData(USART3, byte);
        }
        else
        {
            USART_ITConfig(USART3, USART_IT_TXE, DISABLE);
        }
    }
}

uint16_t SerialLinks_GetCameraRxOverflow(void)
{
    return s_camera_rx_overflow;
}

uint16_t SerialLinks_GetM0RxOverflow(void)
{
    return s_m0_rx_overflow;
}

uint16_t SerialLinks_GetTxOverflow(void)
{
    return s_tx_overflow;
}
