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

## Chạy công cụ tuner

Công cụ `tuner.py` cần Python 3.10 trở lên và các thư viện được liệt kê trong
`requirements.txt`. Tkinter thường được cài kèm Python; hãy đảm bảo bản Python
của bạn có Tkinter.

Mở terminal tại thư mục dự án và cài các thư viện bằng lệnh:

```bash
py -m pip install -r requirements.txt
```

Sau khi kết nối board, chạy tuner với cổng serial tương ứng (ví dụ `COM5` trên
Windows):

```bash
py tuner.py COM5
```

Có thể thay `COM5` bằng cổng serial của board trên máy bạn.
