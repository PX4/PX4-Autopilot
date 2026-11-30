/************************************************************************************
 * nuttx-config/include/board_dma_map.h
 ************************************************************************************/
#pragma once
// DMA1 (_0): latency-sensitive devices
// SPI1 - IMU1 ICM42688P (PA5/6/7)
#define DMAMAP_SPI1_RX    DMAMAP_DMA12_SPI1RX_0
#define DMAMAP_SPI1_TX    DMAMAP_DMA12_SPI1TX_0

// SPI4 - IMU2 ICM42605 (PE2/5/6)
#define DMAMAP_SPI4_RX    DMAMAP_DMA12_SPI4RX_0
#define DMAMAP_SPI4_TX    DMAMAP_DMA12_SPI4TX_0

// UART4 - GPS1 (PB8/PB9)
#define DMAMAP_UART4_RX   DMAMAP_DMA12_UART4RX_0
#define DMAMAP_UART4_TX   DMAMAP_DMA12_UART4TX_0

// USART3 - TEL1 (PD8/PD9)
#define DMAMAP_USART3_RX  DMAMAP_DMA12_USART3RX_0
#define DMAMAP_USART3_TX  DMAMAP_DMA12_USART3TX_0

// DMA2 (_1): the rest
// SPI2 - OSD AT7456E (PB13/14/15)
#define DMAMAP_SPI2_RX    DMAMAP_DMA12_SPI2RX_1
#define DMAMAP_SPI2_TX    DMAMAP_DMA12_SPI2TX_1

// SPI3 - Flash W25N (PB3/4/5)
#define DMAMAP_SPI3_RX    DMAMAP_DMA12_SPI3RX_1
#define DMAMAP_SPI3_TX    DMAMAP_DMA12_SPI3TX_1

// UART7 - TEL2 (PE7/PE8)
#define DMAMAP_UART7_RX   DMAMAP_DMA12_UART7RX_1
#define DMAMAP_UART7_TX   DMAMAP_DMA12_UART7TX_1

// No DMA (interrupt-driven): USART1 VTX, USART2 extra, UART8 camera, USART6 RC
