#ifndef _SPI_H_
#define _SPI_H_

#include <stdint.h>

// SPI 相关宏 (原定义在 main.cpp, 提取到头文件供 spi.cpp 使用)
#ifndef SPI_SEND_MAX
#define SPI_SEND_MAX 170 // equal to stm32 spi send cnt all
#endif
#ifndef MEM_SIZE
#define MEM_SIZE 2048
#endif
#ifndef DELAY_SPI
#define DELAY_SPI 2000 // us 500Hz
#endif

#ifdef __cplusplus
extern "C" {
#endif


int SPIDataRW (int channel, uint8_t *tx_data,uint8_t *rx_data, int len) ;

int SPISetupMode (int channel, int speed, int mode) ;

int SPISetup (int channel, int speed) ;


#ifdef __cplusplus
}
#endif

#ifdef __cplusplus
// 全局变量 extern 声明 (定义在 main.cpp)
extern uint8_t spi_tx_buf[];
extern uint8_t spi_rx_buf[];
extern int spi_tx_cnt;
extern int spi_rx_cnt;
extern int spi_tx_cnt_show;
extern uint8_t rx[];
extern int use_usb_imu;
extern int spi_connect;
extern float spi_loss_cnt;
extern uint32_t speed;

// 数据函数 (定义在 spi.cpp, 去除 static 以供 main.cpp 调用)
float To_180_degrees(float x);
char charFromData_spi(unsigned char *data, int *anal_cnt);
float floatFromData_spi(unsigned char *data, int *anal_cnt);
#endif

#endif
