Phiên bản SimpleFOC: 2.4.0

Cấu hình: 
PWM A: PA8
PWM B: PA9
PWM C: PA10
Enable Gate: PB15

I2C   
SDA: PB11
SCL: PB10

SPI
Chip Select: PA4
SCK: PA5
MISO: PA6
MOSI: PA7


! Note:
Nếu bạn sử dụng SimpleFOC v2.4.0, khi build cho STM32 có thể sẽ gặp lỗi  
error: cannot convert 'TIM_HandleTypeDef*' to 'TIM_TypeDef*'
-> Hãy vào \.pio\libdeps\genericSTM32F103C8\Simple FOC\src\drivers\hardware_specific\stm32\stm32_mcu.cpp
-> Dòng 216: enableTimerClock(handle);
-> Sửa thành: enableTimerClock(handle->Instance);