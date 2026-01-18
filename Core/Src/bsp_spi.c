#include "bsp_spi.h"
#include "main.h"
#include "stm32g4xx_hal_dma.h"

extern SPI_HandleTypeDef hspi2;
extern DMA_HandleTypeDef hdma_spi2_rx;
extern DMA_HandleTypeDef hdma_spi2_tx;

void spi2_DMA_init(uint32_t tx_buf, uint32_t rx_buf, uint16_t num)
{
    // 1. 开启 SPI 的 DMA 请求
    SET_BIT(hspi2.Instance->CR2, SPI_CR2_TXDMAEN);
    SET_BIT(hspi2.Instance->CR2, SPI_CR2_RXDMAEN);

    __HAL_SPI_ENABLE(&hspi2);

    // ===============================================
    // 配置 RX DMA (从 SPI -> 内存)
    // ===============================================

    // 失效 DMA
    __HAL_DMA_DISABLE(&hdma_spi2_rx);
    
    // STM32G4 使用 CCR (Channel Configuration Register) 判断使能状态
    while(hdma_spi2_rx.Instance->CCR & DMA_CCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_spi2_rx);
    }

    // 清除传输完成标志 (使用 HAL 宏自动获取对应通道的标志位索引)
    __HAL_DMA_CLEAR_FLAG(&hdma_spi2_rx, __HAL_DMA_GET_TC_FLAG_INDEX(&hdma_spi2_rx));

    // 设置外设地址 (CPAR: Channel Peripheral Address Register)
    // 注意：G4 系列数据寄存器通常为 DR，需强制转换为 uint32_t 地址
    hdma_spi2_rx.Instance->CPAR = (uint32_t) & (hspi2.Instance->DR);
    
    // 设置内存地址 (CMAR: Channel Memory Address Register)
    // 原代码 M0AR 是 F4/F7 架构的寄存器，G4 应使用 CMAR
    hdma_spi2_rx.Instance->CMAR = (uint32_t)(rx_buf);
    
    // 设置数据长度 (CNDTR: Channel Number of Data to Transfer Register)
    // __HAL_DMA_SET_COUNTER 宏底层就是操作 CNDTR，通用
    hdma_spi2_rx.Instance->CNDTR=num;

    // 开启传输完成中断
    __HAL_DMA_ENABLE_IT(&hdma_spi2_rx, DMA_IT_TC);


    // ===============================================
    // 配置 TX DMA (从 内存 -> SPI)
    // ===============================================

    // 失效 DMA
    __HAL_DMA_DISABLE(&hdma_spi2_tx);
    
    // 原代码此处使用了 CR，G4 需改为 CCR
    while(hdma_spi2_tx.Instance->CCR & DMA_CCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_spi2_tx);
    }

    // 清除传输完成标志
    __HAL_DMA_CLEAR_FLAG(&hdma_spi2_tx, __HAL_DMA_GET_TC_FLAG_INDEX(&hdma_spi2_tx));

    // 设置外设地址 (CPAR)
    hdma_spi2_tx.Instance->CPAR = (uint32_t) & (hspi2.Instance->DR);
    
    // 设置内存地址 (CMAR)
    hdma_spi2_tx.Instance->CMAR = (uint32_t)(tx_buf);
    
    // 设置数据长度
    hdma_spi2_tx.Instance->CNDTR=num;
}

void spi2_DMA_enable(uint32_t tx_buf, uint32_t rx_buf, uint16_t ndtr)
{
    // 1. 使用 Abort 函数安全停止 DMA 并清除所有中断标志位
    // 这行代码替代了原代码中手写的 Disable 循环和 Clear Flag 操作
    HAL_DMA_Abort(&hdma_spi2_rx);
    HAL_DMA_Abort(&hdma_spi2_tx);

    // 2. 开启 RX DMA (从外设 -> 内存)
    // 使用 _IT 后缀版本，因为原代码中 RX 开启了中断 (DMA_IT_TC)
    // 参数顺序：Handle, 源地址(外设), 目标地址(内存), 长度
    HAL_DMA_Start_IT(&hdma_spi2_rx, (uint32_t)&hspi2.Instance->DR, rx_buf, ndtr);

    // 3. 开启 TX DMA (从内存 -> 外设)
    // 使用普通版本，因为原代码中 TX 不需要中断
    // 参数顺序：Handle, 源地址(内存), 目标地址(外设), 长度
    HAL_DMA_Start(&hdma_spi2_tx, tx_buf, (uint32_t)&hspi2.Instance->DR, ndtr);
}
